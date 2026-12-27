// motor_driver.h —— DRV8833 双直流电机驱动
// 接线：IN1=GPIO14 IN2=GPIO13（电机A/左），IN3=GPIO12 IN4=GPIO11（电机B/右）
//       EEP 用模块 J2 跳线使能（不占 GPIO），VCC=5V，GND 共地
#pragma once
#include <cstdlib>
#include <mutex>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <esp_timer.h>

#define MOTOR_AIN1_GPIO GPIO_NUM_14
#define MOTOR_AIN2_GPIO GPIO_NUM_13
#define MOTOR_BIN1_GPIO GPIO_NUM_12
#define MOTOR_BIN2_GPIO GPIO_NUM_11

class MotorDriver {
public:
    void Init() {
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
        // 定时行驶到时停车；持续行驶由控制器执行安全停车。
        esp_timer_create_args_t args = {};
        args.callback = &MotorDriver::OnStopTimer;
        args.arg = this;
        args.name = "motor_stop";
        ESP_ERROR_CHECK(esp_timer_create(&args, &stop_timer_));
        ESP_LOGI("Motor", "DRV8833 ready");
    }
    // 左右电机速度：-100 全速后退 ~ 100 全速前进（循迹模式使用）。
    void SetMotors(int left, int right) {
        std::lock_guard lock(mutex_);
        SetMotorsLocked(left, right);
    }
    void Stop() {
        std::lock_guard lock(mutex_);
        StopLocked();
    }
    // duration_ms=0 表示持续行驶；正数表示到时自动停车。
    bool Move(int left, int right, int duration_ms) {
        std::lock_guard lock(mutex_);
        StopLocked();
        if (duration_ms > 0) {
            const int64_t duration_us = static_cast<int64_t>(duration_ms) * 1000;
            stop_deadline_us_ = esp_timer_get_time() + duration_us;
            if (esp_timer_start_once(stop_timer_, duration_us) != ESP_OK) {
                stop_deadline_us_ = 0;
                ESP_LOGW("Motor", "Failed to start stop timer");
                return false;
            }
        }
        SetMotorsLocked(left, right);
        return true;
    }
    bool moving_forward() const {
        std::lock_guard lock(mutex_);
        return moving_forward_;
    }
    bool moving() const {
        std::lock_guard lock(mutex_);
        return moving_;
    }
private:
    esp_timer_handle_t stop_timer_ = nullptr;
    mutable std::mutex mutex_;
    int64_t stop_deadline_us_ = 0;
    bool moving_forward_ = false;
    bool moving_ = false;

    void SetMotorsLocked(int left, int right) {
        SetOne(LEDC_CHANNEL_4, LEDC_CHANNEL_5, left);
        SetOne(LEDC_CHANNEL_6, LEDC_CHANNEL_7, right);
        moving_forward_ = left > 0 && right > 0;
        moving_ = left != 0 || right != 0;
    }
    void StopLocked() {
        stop_deadline_us_ = 0;
        esp_timer_stop(stop_timer_);
        SetMotorsLocked(0, 0);
    }
    static void OnStopTimer(void* arg) {
        auto* self = static_cast<MotorDriver*>(arg);
        std::lock_guard lock(self->mutex_);
        // 已取消的旧定时器回调可能仍在排队，不能停止新的行驶指令。
        if (self->stop_deadline_us_ != 0 &&
            esp_timer_get_time() >= self->stop_deadline_us_) {
            self->stop_deadline_us_ = 0;
            self->SetMotorsLocked(0, 0);
            ESP_LOGI("Motor", "Timed move completed");
        }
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
};
