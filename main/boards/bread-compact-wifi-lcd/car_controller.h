// car_controller.h —— 小车主控制器：组装各模块 + 注册 MCP 语音工具 + 协调逻辑
// 模块文件：motor_driver.h（电机） tof_sensor.h（激光） servo.h（舵机）
//           line_sensor.h（循迹） battery_monitor.h（电量） i2c_bus.h（共享I2C）
// 语音工具：前进/后退/左转/右转/停、测距、摇头、扫描、可选循迹开关、电量查询
#pragma once
#include <cstdio>
#include <cstring>
#include <expected>
#include <mutex>
#include <string>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "mcp_server.h"
#include "motor_driver.h"
#include "tof_sensor.h"
#include "servo.h"
#include "line_sensor.h"
#include "battery_monitor.h"

class CarController {
public:
    explicit CarController(void (*notify)(const char*) = nullptr) : notify_(notify) {
        motor_.Init();
        const bool tof_ready = tof_.Init();
        servo_.Init();
        battery_.Init();
        if constexpr (ENABLE_LINE_FOLLOW) {
            line_.Init();
            ESP_ERROR_CHECK(xTaskCreate(&CarController::LineTask, "line_follow", 3072,
                                        this, 5, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
        }
        ESP_ERROR_CHECK(xTaskCreate(&CarController::ObstacleTask, "obstacle", 5120,
                                    this, 5, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
        RegisterTools();
        if (!tof_ready) ESP_LOGW("Car", "ToF init failed; manual drive has no obstacle detection");
    }
    // 网络断开时立即停车，重连后只接受新的行驶指令，不恢复旧指令。
    void SetRemoteControlAvailable(bool available) {
        std::lock_guard lock(control_mutex_);
        remote_control_available_ = available;
        if (!available) {
            if (motor_.moving() || line_following_) {
                ESP_LOGW("Car", "Control connection lost, stopping");
            }
            StopLocked();
        }
    }

    // BOOT 键在行驶时作为本地停车键；静止时保留原有功能。
    bool StopIfMoving() {
        std::lock_guard lock(control_mutex_);
        if (!motor_.moving() && !line_following_ && !checking_range_ && cruise_ == Cruise::Off) return false;
        StopLocked();
        ESP_LOGI("Car", "Stopped by BOOT button");
        return true;
    }

private:
    MotorDriver motor_;
    TofSensor tof_;
    Servo servo_;
    LineSensor line_;
    BatteryMonitor battery_;
    std::mutex control_mutex_;
    std::mutex tof_mutex_;
    bool line_following_ = false;
    bool scan_in_progress_ = false;
    bool remote_control_available_ = false;
    bool checking_range_ = false;
    bool recovering_ = false;
    bool range_fault_ = false;
    const char* range_warning_ = nullptr;
    uint32_t motion_epoch_ = 0;

    // 当前底盘未安装 TCRT5000，不配置 GPIO8/9，也不向模型提供循迹工具。
    static constexpr bool ENABLE_LINE_FOLLOW = false;
    static constexpr int DEFAULT_DRIVE_SPEED = 80;
    static constexpr int DEFAULT_DRIVE_DURATION_MS = 1000;
    static constexpr int DEFAULT_TURN_DURATION_MS = 500;
    static constexpr int MIN_DRIVE_DURATION_MS = 100;
    static constexpr int MAX_DRIVE_DURATION_MS = 10000;
    static constexpr int CONTINUOUS_FORWARD_MS = 60000;
    static constexpr int OBSTACLE_STOP_DISTANCE_MM = 150;

    // 避障任务驱动巡航状态机。所有状态更新均持有 control_mutex_。
    // 注意：舵机安装方向与车身左右相反（实车验证），舵机 0 度是车右、
    // 180 度是车左。下面的 Left/Right 状态指车身左右，角度已按此对应。
    enum class Cruise { Off, Driving, Left, Right, Center, Turning, Recheck };
    Cruise cruise_ = Cruise::Off;
    static constexpr int CRUISE_SERVO_DPS = 120;
    // 两侧净空阈值 180mm：实车验证左右 175/217mm 被原 300mm 阈值误拦停车，
    // 肉眼有空间却不肯转；180mm 对本车车宽够用，再低容易蹭障碍。
    static constexpr int SIDE_CLEARANCE_MM = 180;
    // 实车验证：履带车原地差速转向摩擦大，速度 65、400ms 转三次
    // 车头几乎没偏，前方仍 116mm。改为一次大扭矩转向：速度 90、
    // 转 0.5 秒（实车反馈逐步调整：1.5 秒转过头，0.8 秒仍偏大，定为 0.5 秒），不再小步重试。
    static constexpr int AUTO_TURN_MS = 500;
    static constexpr int AUTO_TURN_SPEED = 90;
    // 简化逻辑：扫左右选有空间一侧，一次转 0.5 秒，回正复检，
    // 前方通畅继续巡航前进，仍有障碍停车。不做增量重试。
    static constexpr int MAX_TURN_ATTEMPTS = 1;
    int cruise_speed_ = 0;
    int left_mm_ = 0;
    bool turn_left_ = false;
    // 本次避障已执行的转向次数；每次新遇障扫描选向时清零。
    int turn_attempts_ = 0;
    int64_t cruise_end_us_ = 0;
    int64_t head_timeout_us_ = 0;
    int64_t settled_us_ = 0;
    void (*notify_)(const char*) = nullptr;

    void AimLocked(Cruise state, int angle) {
        cruise_ = state;
        settled_us_ = 0;
        head_timeout_us_ = esp_timer_get_time() + 3000000;
        servo_.MoveTo(angle, CRUISE_SERVO_DPS);
    }

    void EndCruiseLocked(const char* reason) {
        StopLocked();
        ESP_LOGI("Car", "Cruise stopped: %s", reason);
        if (notify_) notify_(reason);
    }

    // 执行一次差速转向并进入 Turning 状态。
    // 调用方须持有 control_mutex_；停车/断网/手动接管经 StopLocked 把
    // cruise_ 置 Off 并递增 epoch，本函数不会在取消后被调用到。
    void StartTurnLocked(int64_t now) {
        // 剩余巡航时间不够完成一次转向就正常结束，不半途而废。
        if (cruise_end_us_ - now <= AUTO_TURN_MS * 1000LL) {
            return EndCruiseLocked("巡航结束");
        }
        // 没有编码器，一次 0.5 秒大扭矩差速转向转够角度。
        int s = turn_left_ ? -AUTO_TURN_SPEED : AUTO_TURN_SPEED;
        if (!motor_.Move(s, -s, AUTO_TURN_MS)) {
            return EndCruiseLocked("转向失败，已停车");
        }
        ++turn_attempts_;
        cruise_ = Cruise::Turning;
        ESP_LOGI("Car", "Cruise turn=%s attempt=%d/%d",
                 turn_left_ ? "left" : "right", turn_attempts_, MAX_TURN_ATTEMPTS);
    }

    ToolResult StartCruise(int speed) {
        std::lock_guard lock(control_mutex_);
        if (!remote_control_available_ || scan_in_progress_ || recovering_) {
            return std::unexpected("当前无法巡航，请检查连接、扫描或传感器恢复状态");
        }
        if (cruise_ != Cruise::Off && esp_timer_get_time() < cruise_end_us_) {
            return std::unexpected("正在巡航，未延长计时");
        }
        StopLocked();
        turn_attempts_ = 0;
        cruise_speed_ = speed;
        cruise_end_us_ = esp_timer_get_time() + CONTINUOUS_FORWARD_MS * 1000LL;
        // 用户要求：巡航启动直接走，不做启动前扫描/静止测距。
        // 舵机回正的同时立即前进，行驶中持续测距，只在前方遇障
        // （<150mm）时才停车扫描左右选向绕行。
        servo_.MoveTo(90, CRUISE_SERVO_DPS);
        cruise_ = Cruise::Driving;
        if (!motor_.Move(cruise_speed_, cruise_speed_, CONTINUOUS_FORWARD_MS)) {
            EndCruiseLocked("电机启动失败，已停车");
            return std::unexpected("巡航启动失败：电机定时失败");
        }
        ESP_LOGI("Car", "Cruise started speed=%d duration_ms=%d", speed, CONTINUOUS_FORWARD_MS);
        ESP_LOGI("Car", "Cruise forward remaining_ms=%d", CONTINUOUS_FORWARD_MS);
        return ReturnValue(std::string("已开始自动巡航，最多60秒，遇障停车扫描后尝试绕行。"));
    }

    void CruiseStep(std::unique_lock<std::mutex>& lock) {
        const auto now = esp_timer_get_time();
        if (now >= cruise_end_us_) return EndCruiseLocked("巡航结束");
        if (cruise_ == Cruise::Turning) {
            if (!motor_.moving()) AimLocked(Cruise::Recheck, 90);
            return;
        }
        const bool driving = cruise_ == Cruise::Driving;
        if (!driving) {
            if (now >= head_timeout_us_) return EndCruiseLocked("转头超时，已停车");
            if (!servo_.AtTarget()) return;
            // 舵机带屏幕+激光负载，实际转动慢于指令推算角度，
            // 到位后等 400ms 机构稳定再测距，避免还没转到位就读数。
            if (!settled_us_) settled_us_ = now + 400000;
            if (now < settled_us_) return;
        }
        if (cruise_ == Cruise::Center) {
            StartTurnLocked(now);
            return;
        }

        // 不持控制锁等待 I2C，停车或手动接管会使本次结果失效。
        const auto epoch = motion_epoch_;
        lock.unlock();
        TofSensor::Reading r;
        {
            std::lock_guard sensor_lock(tof_mutex_);
            r = driving ? tof_.Read() : tof_.ReadStationary();
        }
        lock.lock();
        if (epoch != motion_epoch_ || cruise_ == Cruise::Off) return;
        const int remaining_ms = static_cast<int>((cruise_end_us_ - esp_timer_get_time()) / 1000);
        if (remaining_ms <= 0) return EndCruiseLocked("巡航结束");
        if (r.error) return EndCruiseLocked("巡航测距异常，已停车");
        if (cruise_ == Cruise::Left) {
            left_mm_ = r.mm;
            AimLocked(Cruise::Right, 0);  // 车右（舵机 0 度）
            return;
        }
        if (cruise_ == Cruise::Right) {
            ESP_LOGI("Car", "Cruise left_mm=%d right_mm=%d", left_mm_, r.mm);
            // 无回波（mm<0）是超量程，按通畅处理，等效大距离参与比较和选向，
            // 与前方障碍判断（mm>0 才算障碍）保持一致；只有真实读数 <180mm
            // 才算空间不足。已知取舍：黑色吸光面、玻璃也可能无回波被误判通畅，
            // 转向后回正复检兜底，仍有障碍停车。
            constexpr int NO_ECHO_CLEAR_MM = 2000;
            const int left_clear_mm = left_mm_ < 0 ? NO_ECHO_CLEAR_MM : left_mm_;
            const int right_clear_mm = r.mm < 0 ? NO_ECHO_CLEAR_MM : r.mm;
            if (left_clear_mm < SIDE_CLEARANCE_MM && right_clear_mm < SIDE_CLEARANCE_MM) {
                return EndCruiseLocked("两侧通行空间不足，已停车");
            }
            // 朝距离远的一侧转向（用户要求）：车左距离（舵机 180 度）
            // >= 车右距离（舵机 0 度）时左转，否则右转；无回波按
            // 2000mm 参与比较，即最远。两侧都无回波时相等，默认左转。
            turn_left_ = left_clear_mm >= right_clear_mm;
            turn_attempts_ = 0;  // 新一次避障，转向次数重新计
            AimLocked(Cruise::Center, 90);
            return;
        }
        if (r.mm > 0 && r.mm < OBSTACLE_STOP_DISTANCE_MM) {
            motor_.Stop();
            if (cruise_ == Cruise::Recheck) {
                // 一次 0.5 秒转向后回正复检仍有障碍：停车收工，
                // 不再重试，避免原地打转蹭障碍。
                if (turn_attempts_ < MAX_TURN_ATTEMPTS) {
                    StartTurnLocked(esp_timer_get_time());
                    return;
                }
                return EndCruiseLocked("转向后仍有障碍，已停车");
            }
            ESP_LOGI("Car", "Cruise obstacle=%d mm, scanning", r.mm);
            AimLocked(Cruise::Left, 180);  // 车左（舵机 180 度）
            return;
        }
        if (!driving) {
            if (!motor_.Move(cruise_speed_, cruise_speed_, remaining_ms)) {
                return EndCruiseLocked("电机定时失败，已停车");
            }
            cruise_ = Cruise::Driving;
            ESP_LOGI("Car", "Cruise forward remaining_ms=%d", remaining_ms);
        }
    }

    void StopLocked() {
        ++motion_epoch_;
        checking_range_ = false;
        line_following_ = false;
        motor_.Stop();
        if (cruise_ != Cruise::Off) {
            cruise_ = Cruise::Off;
            servo_.MoveTo(90, CRUISE_SERVO_DPS);
        }
    }

    // 先停车，释放控制锁再等待激光新帧。BOOT、断网或其他指令可取消此次启动。
    std::expected<void, std::string> CheckForward(std::unique_lock<std::mutex>& lock) {
        StopLocked();
        if (!servo_.AtTarget() || servo_.angle() != 90) {
            servo_.MoveTo(90);
            return std::unexpected("Head is returning to center; retry when it is stable");
        }
        const auto epoch = motion_epoch_;
        checking_range_ = true;
        lock.unlock();
        TofSensor::Reading reading;
        {
            std::lock_guard sensor_lock(tof_mutex_);
            reading = tof_.ReadStationary();
        }
        lock.lock();
        if (epoch != motion_epoch_) return std::unexpected("Drive cancelled during range check");
        checking_range_ = false;
        if (StopForRangeLocked(reading)) {
            return std::unexpected("Obstacle detected at " + std::to_string(reading.mm) + " mm");
        }
        ESP_LOGI("Car", "Preflight %s mm=%d raw_status=%d", reading.State(), reading.mm, reading.raw_status);
        return {};
    }

    // 手动行驶（会退出循迹模式）
    ToolResult Drive(int left, int right, int duration_ms) {
        std::unique_lock lock(control_mutex_);
        if (scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
        if (!remote_control_available_) return std::unexpected("Remote control connection is unavailable");
        const bool forward = left > 0 && right > 0;

        const int limit = forward ? CONTINUOUS_FORWARD_MS : MAX_DRIVE_DURATION_MS;
        if (duration_ms < MIN_DRIVE_DURATION_MS || duration_ms > limit) {
            return std::unexpected("Duration outside supported range");
        }
        if (forward) {
            ESP_LOGI("Car", "Forward requested duration_ms=%d speed=%d", duration_ms, left);
            auto check = CheckForward(lock);
            if (!check) return std::unexpected(check.error());
        } else {
            StopLocked();
        }
        if (!motor_.Move(left, right, duration_ms)) return std::unexpected("Unable to start motor timer");
        ESP_LOGI("Car", "Drive left=%d right=%d duration_ms=%d (%s)", left, right,
                 duration_ms, "timed");
        if ((left < 0) != (right < 0)) {
            return ReturnValue(std::string("已开始原地转向，计划时长") + std::to_string(duration_ms) +
                "毫秒。原方向测距已失效。转完后请重新调用测距工具，不能沿用上次障碍信息。");
        }
        if (forward && range_fault_) {
            return ReturnValue(std::string("已启动。") + range_warning_ + "当前无法确认障碍距离，请随时准备停车。");
        }
        return ReturnValue(true);
    }

    TofSensor::Reading ReadDistance() {
        std::lock_guard lock(tof_mutex_);
        return tof_.Read();
    }

    // 只改变 MCP 解释，不将弱回波当作道路畅通，也不改变停车判据。
    static const char* RangeMessage(const TofSensor::Reading& r) {
        if (!r.error) return r.mm < 0 ? "量程内未检测到目标，可能距离较远。" : "测距成功";
        if (std::strcmp(r.error, "not_initialized") == 0) return "测距模块未初始化。";
        if (std::strncmp(r.error, "i2c_", 4) == 0) return "测距模块通信异常。";
        if (r.raw_status >= 1 && r.raw_status <= 3) return "测距模块报告硬件异常。";
        if (r.raw_status == 4 || r.raw_status == 5 || r.raw_status == 6 ||
            r.raw_status == 7 || r.raw_status == 9) {
            return "这次没测准，可能距离太远或反射信号不稳定。";
        }
        return "这次没有得到可靠的距离读数。";
    }

    bool StopForRangeLocked(const TofSensor::Reading& reading) {
        if (reading.error) {
            if (!range_fault_) {
                ESP_LOGW("Car", "Range fault: %s raw_status=%d raw_mm=%d; driving without obstacle detection",
                         reading.error, reading.raw_status, reading.raw_mm);
            }
            range_warning_ = RangeMessage(reading);
            range_fault_ = true;
            return false;
        }
        if (range_fault_) {
            range_fault_ = false;
            ESP_LOGI("Car", "Range monitoring restored");
        }
        if (reading.mm > 0 && reading.mm < OBSTACLE_STOP_DISTANCE_MM) {
            StopLocked();
            ESP_LOGW("Car", "Obstacle at %d mm, stopped (raw_status=%d)",
                     reading.mm, reading.raw_status);
            return true;
        }
        return false;
    }

    ToolResult Scan(int speed_dps) {
        {
            std::lock_guard lock(control_mutex_);
            if (scan_in_progress_) return std::unexpected("Car is already scanning");
            if (recovering_) return std::unexpected("Range sensor recovering");
            scan_in_progress_ = true;
            StopLocked();
        }
        TofSensor::Reading d[3] = {};
        // 手动扫描看车左/正前/车右；舵机与车身左右相反，故角度为 180/90/0，
        // 返回 JSON 的 left/right 才是车身左右，与巡航一致。
        const int angles[3] = {180, 90, 0};
        bool completed = true;
        for (int i = 0; i < 3; i++) {
            servo_.MoveTo(angles[i], speed_dps);
            if (!servo_.WaitForTarget()) {
                completed = false;
                break;
            }
            // 指令角度到达后等待机构稳定，再刷新并读取测距结果。
            vTaskDelay(pdMS_TO_TICKS(450));
            std::lock_guard sensor_lock(tof_mutex_);
            d[i] = tof_.ReadStationary();
        }
        servo_.MoveTo(90, speed_dps);
        if (!servo_.WaitForTarget()) completed = false;
        vTaskDelay(pdMS_TO_TICKS(450));
        {
            std::lock_guard lock(control_mutex_);
            scan_in_progress_ = false;
        }
        if (!completed) return std::unexpected("Servo scan timed out");
        // 保留原有三个数值字段。说明文字均为固定常量，不含 JSON 特殊字符。
        std::string result = "{\"left\":" + std::to_string(d[0].mm) +
            ",\"center\":" + std::to_string(d[1].mm) + ",\"right\":" + std::to_string(d[2].mm) +
            ",\"left_status\":\"" + RangeMessage(d[0]) + "\",\"center_status\":\"" +
            RangeMessage(d[1]) + "\",\"right_status\":\"" + RangeMessage(d[2]) + "\"}";
        return ReturnValue(result);
    }
    // 循迹任务：20ms 轮询左右传感器，差速修正方向
    static void LineTask(void* arg) {
        auto* self = static_cast<CarController*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(20));
            std::lock_guard lock(self->control_mutex_);
            if (!self->line_following_ || self->scan_in_progress_) continue;
            bool l = self->line_.LeftBlack();
            bool r = self->line_.RightBlack();
            if (l && r) {
                self->motor_.SetMotors(0, 0);    // 双压线：十字路口/终点，停车
            } else if (l) {
                self->motor_.SetMotors(10, 55);  // 左压线说明车偏右，向左修正
            } else if (r) {
                self->motor_.SetMotors(55, 10);  // 右压线说明车偏左，向右修正
            } else {
                self->motor_.SetMotors(50, 50);  // 都没压线：直行
            }
        }
    }
    // 监测与启动共用同一传感器。故障恢复只修复测距，绝不重放行驶命令。
    static void ObstacleTask(void* arg) {
        auto* self = static_cast<CarController*>(arg);
        int64_t next_log_us = 0;
        int64_t next_recovery_us = 0;
        int faults = 0;
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(50));
            uint32_t epoch;
            {
                std::unique_lock lock(self->control_mutex_);
                if (self->scan_in_progress_ || self->checking_range_) continue;
                if (self->cruise_ != Cruise::Off) {
                    self->CruiseStep(lock);
                    continue;
                }
                epoch = self->motion_epoch_;
            }
            auto reading = self->ReadDistance();
            const auto now = esp_timer_get_time();
            bool recover = false;
            {
                std::lock_guard lock(self->control_mutex_);
                if (epoch != self->motion_epoch_ || self->scan_in_progress_ || self->checking_range_) continue;
                if (self->motor_.moving_forward() || self->line_following_ || self->range_fault_) {
                    if (self->motor_.moving_forward() || self->line_following_) {
                        self->StopForRangeLocked(reading);
                    } else if (!reading.error) {
                        self->range_fault_ = false;
                        ESP_LOGI("Car", "Range monitoring restored");
                    }
                }
                // 光学信号异常只重测；连续通信失败、未初始化或停更才重新初始化。
                if (reading.error && reading.raw_status < 0) {
                    if (faults < 5) ++faults;
                } else {
                    faults = 0;
                }
                if (faults >= 5 && now >= next_recovery_us) {
                    self->recovering_ = true;
                    recover = true;
                    next_recovery_us = now + 5000000;
                    faults = 0;
                }
            }
            if (recover) {
                bool ok;
                {
                    std::lock_guard lock(self->tof_mutex_);
                    ok = self->tof_.Init();
                }
                std::lock_guard lock(self->control_mutex_);
                self->recovering_ = false;
                ESP_LOGI("ToF", "Recovery %s; no automatic restart", ok ? "ready" : "failed");
            } else if (!reading.error && now >= next_log_us) {
                ESP_LOGI("ToF", "%s mm=%d raw_status=%d raw_mm=%d angle=%d cached=%d",
                         reading.State(), reading.mm, reading.raw_status, reading.raw_mm,
                         self->servo_.angle(), static_cast<int>(reading.cached));
                next_log_us = now + 1000000;
            }
        }
    }
    // 注册全部 MCP 语音工具（小智大模型通过这些工具控制小车）
    void RegisterTools() {
        auto& mcp = McpServer::GetInstance();
        auto props = [](int default_duration_ms, int min_duration_ms = MIN_DRIVE_DURATION_MS,
                        int max_duration_ms = MAX_DRIVE_DURATION_MS) {
            return PropertyList({
                Property("speed", kPropertyTypeInteger, DEFAULT_DRIVE_SPEED, 10, 100),
                Property("duration_ms", kPropertyTypeInteger, default_duration_ms, min_duration_ms, max_duration_ms),
            });
        };
        mcp.AddTool("self.car.forward",
            "用户要求前进时调用本工具，设备会重新测距，不根据历史障碍信息拒绝前进。明确时长优先，即使有“一直/持续”也按秒数乘1000传 duration_ms。"
            "持续前进10秒、一直往前走十秒均传 duration_ms=10000，5秒传5000。"
            "定时前进100-60000毫秒，遇障停车。持续前进、一直走未指定时间时调用 self.car.cruise。"
            "普通往前走省略时长，默认1000毫秒。speed 为百分比，默认80。"
            "成功仅表示启动，不能据此声称已走完或推测障碍距离。按返回信息提醒用户，未测准不等于设备故障。",
            props(DEFAULT_DRIVE_DURATION_MS, 0, CONTINUOUS_FORWARD_MS),
            [this](const PropertyList& p) -> ToolResult {
                int s = p["speed"].value<int>();
                const int duration = p["duration_ms"].value<int>();
                if (duration == 0) return StartCruise(s);
                return Drive(s, s, duration);
            });
        mcp.AddTool("self.car.cruise",
            "持续前进、一直往前走、开启自动巡航、自动避障行驶。未指定时长时调用一次，"
            "最多60秒，自动扫描绕行，禁止自动续发。指定时长用 self.car.forward。"
            "停止用 self.car.stop。speed 是速度百分比，默认80。",
            PropertyList({Property("speed", kPropertyTypeInteger, DEFAULT_DRIVE_SPEED, 10, 100)}),
            [this](const PropertyList& p) -> ToolResult {
                return StartCruise(p["speed"].value<int>());
            });
        mcp.AddTool("self.car.backward",
            "Drive the car backward, including simple requests like 往后走. Defaults to 80% speed for 1000 ms if omitted. Use explicitly requested speed and duration when given.",
            props(DEFAULT_DRIVE_DURATION_MS),
            [this](const PropertyList& p) -> ToolResult {
                int s = p["speed"].value<int>();
                return Drive(-s, -s, p["duration_ms"].value<int>());
            });
        mcp.AddTool("self.car.turn_left",
            "Turn the car left in place. Defaults to 80% speed for 500 ms if omitted. Use explicitly requested speed and duration when given.",
            props(DEFAULT_TURN_DURATION_MS),
            [this](const PropertyList& p) -> ToolResult {
                int s = p["speed"].value<int>();
                return Drive(-s, s, p["duration_ms"].value<int>());
            });
        mcp.AddTool("self.car.turn_right",
            "Turn the car right in place. Defaults to 80% speed for 500 ms if omitted. Use explicitly requested speed and duration when given.",
            props(DEFAULT_TURN_DURATION_MS),
            [this](const PropertyList& p) -> ToolResult {
                int s = p["speed"].value<int>();
                return Drive(s, -s, p["duration_ms"].value<int>());
            });
        mcp.AddTool("self.car.get_distance",
            "沿头部方向测距。正数为毫米，文字按原意回答。超量程或弱回波不代表功能不可用。"
            "每次询问都调用本工具，尤其在车身移动、转向或转头之后。不要引用上次测距，不要保证前方安全。",
            PropertyList(),
            [this](const PropertyList&) -> ToolResult {
                std::unique_lock lock(control_mutex_);
                if (cruise_ != Cruise::Off || scan_in_progress_ || recovering_ || checking_range_ || !servo_.AtTarget()) {
                    return std::unexpected("测距尚未就绪，请稍后重新测量，不要沿用旧距离。");
                }
                TofSensor::Reading reading;
                if (motor_.moving_forward() || line_following_) {
                    // 行驶中不清中断、不延时，近障仍立即停车。
                    reading = ReadDistance();
                    StopForRangeLocked(reading);
                } else {
                    if (motor_.moving()) {
                        return std::unexpected("车身仍在转向或后退，请停稳后重新测量，不要沿用旧距离。");
                    }
                    const auto epoch = motion_epoch_;
                    const int angle = servo_.angle();
                    lock.unlock();
                    {
                        std::lock_guard sensor_lock(tof_mutex_);
                        reading = tof_.ReadStationary();
                    }
                    lock.lock();
                    if (epoch != motion_epoch_ || !servo_.AtTarget() || angle != servo_.angle()) {
                        return std::unexpected("测量期间方向或状态改变，请重新测量。");
                    }
                }
                if (reading.error || reading.mm < 0) {
                    return ReturnValue(std::string(RangeMessage(reading)));
                }
                ESP_LOGI("Car", "Distance mm=%d raw_status=%d", reading.mm, reading.raw_status);
                return ReturnValue(reading.mm);
            });
        auto servo_speed = []() {
            return Property("speed_dps", kPropertyTypeInteger, Servo::DEFAULT_SPEED_DPS,
                            Servo::MIN_SPEED_DPS, Servo::MAX_SPEED_DPS);
        };
        mcp.AddTool("self.car.look",
            "Turn the head smoothly. angle: 0=right, 90=forward, 180=left (servo mounted reversed). "
            "speed_dps: degrees per second, default 60; slow 30, fast 120. Returns when movement starts.",
            PropertyList({Property("angle", kPropertyTypeInteger, 0, 180), servo_speed()}),
            [this](const PropertyList& p) -> ToolResult {
                std::lock_guard lock(control_mutex_);
                if (scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
                if (cruise_ != Cruise::Off) StopLocked();
                if ((checking_range_ || motor_.moving_forward() || line_following_) && p["angle"].value<int>() != 90) {
                    StopLocked();  // 头部转向前停车，避免失去正前方避障。
                }
                if (p["angle"].value<int>() != servo_.angle() && !checking_range_) ++motion_epoch_;
                servo_.MoveTo(p["angle"].value<int>(), p["speed_dps"].value<int>());
                return ReturnValue(true);
            });
        auto scan_tool = std::make_unique<McpTool>("self.car.scan",
            "Stop the car, smoothly scan left, center and right, then return to center. "
            "speed_dps: degrees per second, default 60. Returns distances in mm as JSON when finished; "
            "-1 时按对应方向的 status 说明回答，不读负数，不把超量程或弱回波说成设备故障。",
            PropertyList({servo_speed()}),
            [this](const PropertyList& p) -> ToolResult {
                return Scan(p["speed_dps"].value<int>());
            });
        scan_tool->set_run_in_background(true);
        mcp.AddTool(std::move(scan_tool));
        if constexpr (ENABLE_LINE_FOLLOW) {
            mcp.AddTool("self.car.line_follow",
                "Start or stop IR line following mode. The car follows a black line on the floor by itself.",
                PropertyList({Property("enable", kPropertyTypeBoolean)}),
                [this](const PropertyList& p) -> ToolResult {
                    std::unique_lock lock(control_mutex_);
                    bool enable = p["enable"].value<bool>();
                    if (enable && scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
                    if (enable && !remote_control_available_) return std::unexpected("Remote control connection is unavailable");
                    if (enable) {
                        auto check = CheckForward(lock);
                        if (!check) return std::unexpected(check.error());
                        line_following_ = true;
                    } else {
                        StopLocked();
                    }
                    return ReturnValue(true);
                });
        }
        mcp.AddTool("self.car.battery",
            "Get battery remaining percentage estimate and current draw in mA (INA219 coulomb counting). Call with reset=true after a full charge to recalibrate.",
            PropertyList({Property("reset", kPropertyTypeBoolean)}),
            [this](const PropertyList& p) -> ReturnValue {
                if (p["reset"].value<bool>()) battery_.Reset();
                char buf[128];
                snprintf(buf, sizeof(buf), "{\"percent\":%.0f,\"current_ma\":%.0f,\"consumed_mah\":%.0f}",
                         battery_.Percent(), battery_.current_ma(), battery_.consumed_mah());
                return std::string(buf);
            });
        mcp.AddTool("self.car.stop",
            "Stop the car immediately, including continuous driving. "
            "Use for 停下, 停车, 停止, 关闭巡航, 不要走了, or stop, even while scanning for a detour.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                std::lock_guard lock(control_mutex_);
                StopLocked();
                ESP_LOGI("Car", "Stopped by self.car.stop");
                return true;
            });
    }
};
