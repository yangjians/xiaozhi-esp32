// motor_controller.h —— 小智 AI 小车全部外设驱动 + MCP 语音工具
// 硬件：ESP32-S3 N16R8 开发板
// 模块与接线（与接线图一致）：
//   电机驱动 DRV8833：IN1=GPIO14 IN2=GPIO13（电机A），IN3=GPIO12 IN4=GPIO11（电机B），
//                     EEP 用模块 J2 跳线使能（不占 GPIO），VCC 接 5V，GND 共地
//   激光测距 VL53L0X：SDA=GPIO17，SCL=GPIO2，I2C 地址 0x29，装在舵机上
//   舵机 MG90S 180度：信号=GPIO10，电源 5V，带显示屏+激光一起转（限位 20~160 度防扯线）
//   红外循迹 TCRT5000 x2：左 DO=GPIO8，右 DO=GPIO9，装车底离地 1~2cm，AO 不接
//   电量检测 INA219：串联在电池 5V 正极线上，SDA=GPIO17 SCL=GPIO2（与激光共用 I2C），地址 0x40
//   电源：5V2A 5600mAh 电池包（带保护、Type-C 充电），全部模块共地
// 语音工具：前进/后退/左转/右转/停、测距、摇头、扫描、循迹开关、电量查询
#pragma once

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "mcp_server.h"

#define MOTOR_AIN1_GPIO GPIO_NUM_14  // IN1
#define MOTOR_AIN2_GPIO GPIO_NUM_13  // IN2
#define MOTOR_BIN1_GPIO GPIO_NUM_12  // IN3
#define MOTOR_BIN2_GPIO GPIO_NUM_11  // IN4


// ================= 激光测距 VL53L0X（I2C） =================
#define TOF_SDA_GPIO GPIO_NUM_17
#define TOF_SCL_GPIO GPIO_NUM_2
#define TOF_ADDR     0x29

// VL53L0X 最小驱动：连续测距模式，返回毫米
public:
    bool Init() {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = I2C_NUM_0;
        bus_cfg.sda_io_num = TOF_SDA_GPIO;
        bus_cfg.scl_io_num = TOF_SCL_GPIO;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&bus_cfg, &bus_) != ESP_OK) return false;
        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = TOF_ADDR;
        dev_cfg.scl_speed_hz = 400000;
        if (i2c_master_bus_add_device(bus_, &dev_cfg, &dev_) != ESP_OK) return false;

        uint8_t id = 0;
        if (!ReadReg(0xC0, &id, 1) || id != 0xEE) {
            ESP_LOGW("ToF", "VL53L0X not found (id=0x%02x)", id);
            return false;
        }
        // 最小初始化序列（连续测距）
        WriteReg(0x88, 0x00);
        WriteReg(0x80, 0x01); WriteReg(0xFF, 0x01); WriteReg(0x00, 0x00);
        ReadReg(0x91, &stop_variable_, 1);
        WriteReg(0x00, 0x01); WriteReg(0xFF, 0x00); WriteReg(0x80, 0x00);
        WriteReg(0x0A, 0x04);  // interrupt: new sample ready
        WriteReg(0x0B, 0x01);  // clear interrupt
        // 启动连续测距
        WriteReg(0x80, 0x01); WriteReg(0xFF, 0x01); WriteReg(0x00, 0x00);
        WriteReg(0x91, stop_variable_);
        WriteReg(0x00, 0x01); WriteReg(0xFF, 0x00); WriteReg(0x80, 0x00);
        WriteReg(0x00, 0x02);  // SYSRANGE_START: continuous
        ok_ = true;
        ESP_LOGI("ToF", "VL53L0X ready");
        return true;
    }

    // 读距离（毫米）；-1 表示超量程或模块未就绪
    i2c_master_bus_handle_t bus() const { return bus_; }  // 供 INA219 共用总线

    int ReadMm() {
        if (!ok_) return -1;
        uint8_t status = 0;
        if (!ReadReg(0x13, &status, 1) || (status & 0x07) == 0) return last_mm_;
        uint8_t buf[12];
        if (!ReadReg(0x14, buf, 12)) return -1;
        WriteReg(0x0B, 0x01);  // clear interrupt
        int mm = (buf[10] << 8) | buf[11];
        if (mm >= 8190) return -1;  // 8190 是超量程标志
        last_mm_ = mm;
        return mm;
    }

private:
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    uint8_t stop_variable_ = 0;
    int last_mm_ = -1;
    bool ok_ = false;

    bool WriteReg(uint8_t reg, uint8_t val) {
        uint8_t data[2] = {reg, val};
        return i2c_master_transmit(dev_, data, 2, 100) == ESP_OK;
    }
    bool ReadReg(uint8_t reg, uint8_t* out, size_t len) {
        return i2c_master_transmit_receive(dev_, &reg, 1, out, len, 100) == ESP_OK;
    }
};


// ================= 舵机 MG90S（摇头/扫描） =================
#define SERVO_GPIO GPIO_NUM_10

// ================= 红外循迹 TCRT5000 x2 =================
// 多数模块压黑线时 DO 输出高电平；若你的模块相反，把 LINE_BLACK_LEVEL 改成 0
#define LINE_LEFT_GPIO  GPIO_NUM_8
#define LINE_RIGHT_GPIO GPIO_NUM_9
#define LINE_BLACK_LEVEL 1


// 舵机驱动：50Hz PWM，脉宽 0.5~2.5ms 对应 0~180 度
public:
    void Init() {
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.timer_num = LEDC_TIMER_3;
        timer.duty_resolution = LEDC_TIMER_14_BIT;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));
        ledc_channel_config_t ch = {};
        ch.gpio_num = SERVO_GPIO;
        ch.speed_mode = LEDC_LOW_SPEED_MODE;
        ch.channel = LEDC_CHANNEL_0;
        ch.timer_sel = LEDC_TIMER_3;
        ch.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        SetAngle(90);
    }
    // 角度 0~180，90 度为正前方
    void SetAngle(int angle) {
        // 显示屏+激光装在舵机上，限位 20~160 度防止线缆被拧到极限
        if (angle < 20) angle = 20;
        if (angle > 160) angle = 160;
        angle_ = angle;
        uint32_t pulse_us = 500 + (uint32_t)angle * 2000 / 180;  // 0.5..2.5 ms
        uint32_t duty = pulse_us * 16384 / 20000;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    int angle() const { return angle_; }
private:
    int angle_ = 90;
};

// ================= 小车主控制器 =================
public:
    MotorController() {
        // DRV8833 的 EEP 已用模块 J2 跳线使能，不需要 GPIO

        // 电机 PWM：20kHz（超声频段，电机不啸叫），10 位分辨率
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.timer_num = LEDC_TIMER_2;
        timer.duty_resolution = LEDC_TIMER_10_BIT;
        timer.freq_hz = 20000;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));

        const gpio_num_t pins[4] = {MOTOR_AIN1_GPIO, MOTOR_AIN2_GPIO,
                                    MOTOR_BIN1_GPIO, MOTOR_BIN2_GPIO};
        for (int i = 0; i < 4; i++) {
            ledc_channel_config_t ch = {};
            ch.gpio_num = pins[i];
            ch.speed_mode = LEDC_LOW_SPEED_MODE;
            ch.channel = static_cast<ledc_channel_t>(LEDC_CHANNEL_4 + i);
            ch.timer_sel = LEDC_TIMER_2;
            ch.duty = 0;
            ch.hpoint = 0;
            ESP_ERROR_CHECK(ledc_channel_config(&ch));
        }

        // 自动停车定时器：到时自动停，防止失联后小车一直跑
        esp_timer_create_args_t timer_args = {};
        timer_args.callback = &MotorController::OnStopTimer;
        timer_args.arg = this;
        timer_args.name = "motor_stop";
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &stop_timer_));

        tof_.Init();      // 激光测距（同时建立 I2C 总线，INA219 共用）
        servo_.Init();    // 舵机回正到 90 度
        gpio_config_t line_conf = {};
        line_conf.pin_bit_mask = (1ULL << LINE_LEFT_GPIO) | (1ULL << LINE_RIGHT_GPIO);
        line_conf.mode = GPIO_MODE_INPUT;
        line_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&line_conf);
        xTaskCreate(&MotorController::LineTask, "line_follow", 3072, this, 5, nullptr);
        Ina219Init();
        xTaskCreate(&MotorController::CoulombTask, "coulomb", 3072, this, 4, nullptr);
        xTaskCreate(&MotorController::ObstacleTask, "obstacle", 3072, this, 5, nullptr);
        RegisterTools();
        ESP_LOGI("Motor", "DRV8833 ready");
    }

    // 左右电机速度：-100 全速后退 ~ 100 全速前进
    void SetMotors(int left, int right) {
        SetOne(LEDC_CHANNEL_4, LEDC_CHANNEL_5, left);
        SetOne(LEDC_CHANNEL_6, LEDC_CHANNEL_7, right);
    }

    void Stop() {
        moving_forward_ = false;
        esp_timer_stop(stop_timer_);
        SetMotors(0, 0);
    }

    // 差速行驶，duration_ms 毫秒后自动停车；手动控制会退出循迹模式
    void Move(int left, int right, int duration_ms) {
        line_following_ = false;
        moving_forward_ = (left > 0 && right > 0);
        SetMotors(left, right);
        esp_timer_stop(stop_timer_);
        if (duration_ms > 0) {
            ESP_ERROR_CHECK(esp_timer_start_once(stop_timer_,
                                                 (uint64_t)duration_ms * 1000));
        }
    }

private:
    esp_timer_handle_t stop_timer_ = nullptr;
    TofSensor tof_;
    Servo servo_;
    volatile bool moving_forward_ = false;
    volatile bool line_following_ = false;
    volatile float consumed_mah_ = 0;       // 自上次充满后累计消耗的电量（mAh）
    volatile float current_ma_ = 0;
    static constexpr float kCapacityMah = 5000.0f;  // 电池包可用容量估算（标称 5600mAh）

    // INA219 电量检测：与激光共用 I2C 总线，地址 0x40，R100(0.1欧)采样电阻串在 5V 线上
    i2c_master_dev_handle_t ina_dev_ = nullptr;
    bool Ina219Init() {
        if (!tof_.bus()) return false;
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = 0x40;
        cfg.scl_speed_hz = 400000;
        return i2c_master_bus_add_device(tof_.bus(), &cfg, &ina_dev_) == ESP_OK;
    }
    bool Ina219Read(uint8_t reg, uint16_t* out) {
        if (!ina_dev_) return false;
        uint8_t buf[2];
        if (i2c_master_transmit_receive(ina_dev_, &reg, 1, buf, 2, 100) != ESP_OK) return false;
        *out = (buf[0] << 8) | buf[1];
        return true;
    }
    // 库仑计任务：每秒读一次电流，累计消耗电量（mAh）
    static void CoulombTask(void* arg) {
        auto* self = static_cast<MotorController*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            uint16_t raw;
            if (self->Ina219Read(0x01, &raw)) {  // 分流电压寄存器：10uV/LSB，0.1欧采样
                float ma = (int16_t)raw * 0.1f;
                if (ma < 0) ma = 0;
                self->current_ma_ = ma;
                self->consumed_mah_ += ma / 3600.0f;
            }
        }
    }

    // 循迹任务：20ms 轮询左右传感器，差速修正方向
        auto* self = static_cast<MotorController*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(20));
            if (!self->line_following_) continue;
            bool left_black = gpio_get_level(LINE_LEFT_GPIO) == LINE_BLACK_LEVEL;
            bool right_black = gpio_get_level(LINE_RIGHT_GPIO) == LINE_BLACK_LEVEL;
            if (left_black && right_black) {
                self->SetMotors(0, 0);          // 双压线：十字路口/终点，停车
            } else if (left_black) {
                self->SetMotors(10, 55);        // 左压线说明车偏右，向左修正
            } else if (right_black) {
                self->SetMotors(55, 10);        // 右压线说明车偏左，向右修正
            } else {
                self->SetMotors(50, 50);        // 都没压线：直行
            }
        }
    }

    // 避障任务：前进时 100ms 轮询激光距离，过近自动停车
        auto* self = static_cast<MotorController*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (!self->moving_forward_) continue;
            int mm = self->tof_.ReadMm();
            if (mm > 0 && mm < 150) {  // 前方 15cm 内有障碍：自动停车
                ESP_LOGW("Motor", "Obstacle at %d mm, stopping", mm);
                self->Stop();
            }
        }
    }

    static void OnStopTimer(void* arg) {
        static_cast<MotorController*>(arg)->SetMotors(0, 0);
    }

    void SetOne(ledc_channel_t in1, ledc_channel_t in2, int speed) {
        if (speed > 100) speed = 100;
        if (speed < -100) speed = -100;
        uint32_t duty = (uint32_t)(abs(speed) * 1023 / 100);
        // DRV8833 逻辑：IN1=PWM、IN2=0 前进；IN1=0、IN2=PWM 后退
        ledc_set_duty(LEDC_LOW_SPEED_MODE, in1, speed >= 0 ? duty : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, in1);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, in2, speed < 0 ? duty : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, in2);
    }

    // 注册全部 MCP 语音工具（小智大模型通过这些工具控制小车）
        auto& mcp = McpServer::GetInstance();
        auto props = []() {
            return PropertyList({
                Property("speed", kPropertyTypeInteger, 10, 100),
                Property("duration_ms", kPropertyTypeInteger, 100, 10000),
            });
        };
        mcp.AddTool("self.car.forward",
            "Drive the car forward. speed: 10-100 percent, duration_ms: how long to move in milliseconds.",
            props(),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Move(s, s, p["duration_ms"].value<int>());
                return true;
            });
        mcp.AddTool("self.car.backward",
            "Drive the car backward. speed: 10-100 percent, duration_ms: how long to move in milliseconds.",
            props(),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Move(-s, -s, p["duration_ms"].value<int>());
                return true;
            });
        mcp.AddTool("self.car.turn_left",
            "Turn the car left in place. speed: 10-100 percent, duration_ms: how long to turn in milliseconds.",
            props(),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Move(-s, s, p["duration_ms"].value<int>());
                return true;
            });
        mcp.AddTool("self.car.turn_right",
            "Turn the car right in place. speed: 10-100 percent, duration_ms: how long to turn in milliseconds.",
            props(),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Move(s, -s, p["duration_ms"].value<int>());
                return true;
            });
        mcp.AddTool("self.car.get_distance",
            "Measure the distance to the obstacle in front of the car, in millimeters. Returns -1 if out of range.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                return tof_.ReadMm();
            });
        mcp.AddTool("self.car.look",
            "Turn the head (laser sensor) to an angle. angle: 0=full left, 90=forward, 180=full right.",
            PropertyList({Property("angle", kPropertyTypeInteger, 0, 180)}),
            [this](const PropertyList& p) -> ReturnValue {
                servo_.SetAngle(p["angle"].value<int>());
                return true;
            });
        mcp.AddTool("self.car.scan",
            "Scan left, center and right with the laser sensor and return distances in mm as JSON, e.g. {\"left\":800,\"center\":300,\"right\":1200}. -1 means out of range (clear).",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                int d[3];
                const int angles[3] = {30, 90, 150};
                for (int i = 0; i < 3; i++) {
                    servo_.SetAngle(angles[i]);
                    vTaskDelay(pdMS_TO_TICKS(450));
                    tof_.ReadMm();
                    vTaskDelay(pdMS_TO_TICKS(120));
                    d[i] = tof_.ReadMm();
                }
                servo_.SetAngle(90);
                char buf[96];
                snprintf(buf, sizeof(buf), "{\"left\":%d,\"center\":%d,\"right\":%d}", d[0], d[1], d[2]);
                return std::string(buf);
            });
        mcp.AddTool("self.car.line_follow",
            "Start or stop IR line following mode. The car follows a black line on the floor by itself.",
            PropertyList({Property("enable", kPropertyTypeBoolean)}),
            [this](const PropertyList& p) -> ReturnValue {
                line_following_ = p["enable"].value<bool>();
                if (!line_following_) Stop();
                return true;
            });
        mcp.AddTool("self.car.battery",
            "Get battery remaining percentage estimate and current draw in mA (INA219 coulomb counting). Call with reset=true after a full charge to recalibrate.",
            PropertyList({Property("reset", kPropertyTypeBoolean)}),
            [this](const PropertyList& p) -> ReturnValue {
                if (p["reset"].value<bool>()) consumed_mah_ = 0;
                float pct = 100.0f * (1.0f - consumed_mah_ / kCapacityMah);
                if (pct < 0) pct = 0; if (pct > 100) pct = 100;
                char buf[128];
                snprintf(buf, sizeof(buf), "{\"percent\":%.0f,\"current_ma\":%.0f,\"consumed_mah\":%.0f}", pct, current_ma_, consumed_mah_);
                return std::string(buf);
            });
        mcp.AddTool("self.car.stop",
            "Stop the car immediately.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                Stop();
                return true;
            });
    }
};
