// car_controller.h —— 小车主控制器：组装各模块 + 注册 MCP 语音工具 + 协调逻辑
// 模块文件：motor_driver.h（电机） tof_sensor.h（激光） servo.h（舵机）
//           line_sensor.h（循迹） battery_monitor.h（电量） i2c_bus.h（共享I2C）
// 语音工具：前进/后退/左转/右转/停、测距、摇头、扫描、循迹开关、电量查询
#pragma once
#include <cstdio>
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
    CarController() {
        motor_.Init();
        tof_.Init();
        servo_.Init();
        line_.Init();
        battery_.Init();
        xTaskCreate(&CarController::LineTask, "line_follow", 3072, this, 5, nullptr);
        xTaskCreate(&CarController::ObstacleTask, "obstacle", 3072, this, 5, nullptr);
        RegisterTools();
        ESP_LOGI("Car", "all modules ready");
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

    static constexpr int DEFAULT_DRIVE_SPEED = 80;
    static constexpr int DEFAULT_DRIVE_DURATION_MS = 1000;
    static constexpr int DEFAULT_TURN_DURATION_MS = 500;

    // 手动行驶（会退出循迹模式）
    ToolResult Drive(int left, int right, int duration_ms) {
        std::lock_guard lock(control_mutex_);
        if (scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
        line_following_ = false;
        ESP_LOGI("Car", "Drive left=%d right=%d duration_ms=%d", left, right, duration_ms);
        motor_.Move(left, right, duration_ms);
        return ReturnValue(true);
    }

    int ReadDistance() {
        std::lock_guard lock(tof_mutex_);
        return tof_.ReadMm();
    }

    ToolResult Scan(int speed_dps) {
        {
            std::lock_guard lock(control_mutex_);
            if (scan_in_progress_) return std::unexpected("Car is already scanning");
            scan_in_progress_ = true;
            line_following_ = false;
            motor_.Stop();
        }
        int d[3] = {};
        const int angles[3] = {30, 90, 150};
        bool completed = true;
        for (int i = 0; i < 3; i++) {
            servo_.MoveTo(angles[i], speed_dps);
            if (!servo_.WaitForTarget()) {
                completed = false;
                break;
            }
            // 指令角度到达后等待机构稳定，再刷新并读取测距结果。
            vTaskDelay(pdMS_TO_TICKS(450));
            ReadDistance();
            vTaskDelay(pdMS_TO_TICKS(120));
            d[i] = ReadDistance();
        }
        servo_.MoveTo(90, speed_dps);
        if (!servo_.WaitForTarget()) completed = false;
        vTaskDelay(pdMS_TO_TICKS(450));
        {
            std::lock_guard lock(control_mutex_);
            scan_in_progress_ = false;
        }
        if (!completed) return std::unexpected("Servo scan timed out");
        char buf[96];
        snprintf(buf, sizeof(buf), "{\"left\":%d,\"center\":%d,\"right\":%d}", d[0], d[1], d[2]);
        return ReturnValue(std::string(buf));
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
    // 避障任务：前进时 100ms 轮询激光距离，15cm 内自动停车
    static void ObstacleTask(void* arg) {
        auto* self = static_cast<CarController*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(100));
            {
                std::lock_guard lock(self->control_mutex_);
                if (self->scan_in_progress_ || !self->motor_.moving_forward()) continue;
            }
            int mm = self->ReadDistance();
            if (mm > 0 && mm < 150) {
                std::lock_guard lock(self->control_mutex_);
                if (self->scan_in_progress_ || !self->motor_.moving_forward()) continue;
                ESP_LOGW("Car", "Obstacle at %d mm, stopping", mm);
                self->motor_.Stop();
            }
        }
    }
    // 注册全部 MCP 语音工具（小智大模型通过这些工具控制小车）
    void RegisterTools() {
        auto& mcp = McpServer::GetInstance();
        auto props = [](int default_duration_ms) {
            return PropertyList({
                Property("speed", kPropertyTypeInteger, DEFAULT_DRIVE_SPEED, 10, 100),
                Property("duration_ms", kPropertyTypeInteger, default_duration_ms, 100, 10000),
            });
        };
        mcp.AddTool("self.car.forward",
            "Drive the car forward, including simple requests like 往前走. Defaults to 80% speed for 1000 ms if omitted. Use explicitly requested speed and duration when given.",
            props(DEFAULT_DRIVE_DURATION_MS),
            [this](const PropertyList& p) -> ToolResult {
                int s = p["speed"].value<int>();
                return Drive(s, s, p["duration_ms"].value<int>());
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
            "Measure the distance to the obstacle in front of the car, in millimeters. Returns -1 if out of range.",
            PropertyList(),
            [this](const PropertyList&) -> ToolResult {
                std::lock_guard lock(control_mutex_);
                if (scan_in_progress_ || !servo_.AtTarget()) {
                    return std::unexpected("Laser is scanning or turning; wait until it is stable");
                }
                return ReturnValue(ReadDistance());
            });
        auto servo_speed = []() {
            return Property("speed_dps", kPropertyTypeInteger, Servo::DEFAULT_SPEED_DPS,
                            Servo::MIN_SPEED_DPS, Servo::MAX_SPEED_DPS);
        };
        mcp.AddTool("self.car.look",
            "Turn the head smoothly. angle: 20=left, 90=forward, 160=right. "
            "speed_dps: degrees per second, default 60; slow 30, fast 120. Returns when movement starts.",
            PropertyList({Property("angle", kPropertyTypeInteger, 0, 180), servo_speed()}),
            [this](const PropertyList& p) -> ToolResult {
                std::lock_guard lock(control_mutex_);
                if (scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
                servo_.MoveTo(p["angle"].value<int>(), p["speed_dps"].value<int>());
                return ReturnValue(true);
            });
        auto scan_tool = std::make_unique<McpTool>("self.car.scan",
            "Stop the car, smoothly scan left, center and right, then return to center. "
            "speed_dps: degrees per second, default 60. Returns distances in mm as JSON when finished; "
            "-1 means out of range or sensor unavailable.",
            PropertyList({servo_speed()}),
            [this](const PropertyList& p) -> ToolResult {
                return Scan(p["speed_dps"].value<int>());
            });
        scan_tool->set_run_in_background(true);
        mcp.AddTool(std::move(scan_tool));
        mcp.AddTool("self.car.line_follow",
            "Start or stop IR line following mode. The car follows a black line on the floor by itself.",
            PropertyList({Property("enable", kPropertyTypeBoolean)}),
            [this](const PropertyList& p) -> ToolResult {
                std::lock_guard lock(control_mutex_);
                bool enable = p["enable"].value<bool>();
                if (enable && scan_in_progress_) return std::unexpected("Car is scanning; wait until the scan completes");
                line_following_ = enable;
                if (!line_following_) motor_.Stop();
                return ReturnValue(true);
            });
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
            "Stop the car immediately.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                std::lock_guard lock(control_mutex_);
                line_following_ = false;
                motor_.Stop();
                return true;
            });
    }
};
