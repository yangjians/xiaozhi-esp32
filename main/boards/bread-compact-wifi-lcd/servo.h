// servo.h —— MG90S 180度舵机（带显示屏+激光一起摇头/扫描）
// 接线：橙色信号=GPIO10，红色电源=5V，棕色地线=GND
#pragma once
#include <algorithm>
#include <mutex>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define SERVO_GPIO GPIO_NUM_10

class Servo {
public:
    static constexpr int DEFAULT_SPEED_DPS = 60;
    static constexpr int MIN_SPEED_DPS = 20;
    static constexpr int MAX_SPEED_DPS = 180;

    void Init() {
        // 50Hz PWM，14 位分辨率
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
        ch.channel = SERVO_CHANNEL;
        ch.timer_sel = LEDC_TIMER_3;
        ch.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        SetAngle(90);  // 开机回正，无实际位置反馈
        ESP_ERROR_CHECK(xTaskCreate(&Servo::MotionTask, "servo_motion", 3072,
                                    this, 4, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    }

    // 立即设置目标角度，供初始化和兼容旧调用使用。
    void SetAngle(int angle) {
        std::lock_guard lock(mutex_);
        target_mdeg_ = ClampAngle(angle) * MDEG_PER_DEG;
        current_mdeg_ = target_mdeg_;
        WriteAngle(current_mdeg_);
    }

    // 异步平滑转动。速度单位：度/秒，实际速度受舵机与负载限制。
    void MoveTo(int angle, int speed_dps = DEFAULT_SPEED_DPS) {
        std::lock_guard lock(mutex_);
        target_mdeg_ = ClampAngle(angle) * MDEG_PER_DEG;
        speed_dps_ = std::clamp(speed_dps, MIN_SPEED_DPS, MAX_SPEED_DPS);
        ESP_LOGI("Servo", "Move to %d deg at %d deg/s", target_mdeg_ / MDEG_PER_DEG,
                 speed_dps_);
    }

    int angle() const {
        std::lock_guard lock(mutex_);
        return current_mdeg_ / MDEG_PER_DEG;
    }

    bool AtTarget() const {
        std::lock_guard lock(mutex_);
        return current_mdeg_ == target_mdeg_;
    }

    // 仅在后台任务等待目标指令到达，实际机械稳定仍需留出时间。
    bool WaitForTarget(int timeout_ms = 8000) const {
        for (int elapsed_ms = 0; elapsed_ms < timeout_ms; elapsed_ms += UPDATE_INTERVAL_MS) {
            if (AtTarget()) return true;
            vTaskDelay(pdMS_TO_TICKS(UPDATE_INTERVAL_MS));
        }
        return AtTarget();
    }

private:
    // CH0 留给屏幕背光，CH4~7 用于左右电机。
    static constexpr ledc_channel_t SERVO_CHANNEL = LEDC_CHANNEL_1;
    // 放宽到 0~180 度全行程，巡航/手动扫描可看正左、正右。
    // 注意舵机安装方向与车身左右相反：0 度是车右，180 度是车左。
    // 注意：极端角度下屏幕和激光线缆余量需实车确认，避免拉紧或蹭底盘。
    static constexpr int MIN_ANGLE = 0;
    static constexpr int MAX_ANGLE = 180;
    static constexpr int MDEG_PER_DEG = 1000;
    static constexpr int UPDATE_INTERVAL_MS = 20;

    mutable std::mutex mutex_;
    int current_mdeg_ = 90 * MDEG_PER_DEG;
    int target_mdeg_ = 90 * MDEG_PER_DEG;
    int speed_dps_ = DEFAULT_SPEED_DPS;

    static int ClampAngle(int angle) {
        return std::clamp(angle, MIN_ANGLE, MAX_ANGLE);
    }

    static void MotionTask(void* arg) {
        auto* self = static_cast<Servo*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(UPDATE_INTERVAL_MS));
            self->Step();
        }
    }

    void Step() {
        std::lock_guard lock(mutex_);
        if (current_mdeg_ == target_mdeg_) return;
        const int step = speed_dps_ * UPDATE_INTERVAL_MS;
        current_mdeg_ += std::clamp(target_mdeg_ - current_mdeg_, -step, step);
        WriteAngle(current_mdeg_);
    }

    static void WriteAngle(int angle_mdeg) {
        uint32_t pulse_us = 500 + static_cast<uint32_t>(angle_mdeg) * 2000 / (180 * MDEG_PER_DEG);
        uint32_t duty = pulse_us * 16384 / 20000;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL);
    }
};
