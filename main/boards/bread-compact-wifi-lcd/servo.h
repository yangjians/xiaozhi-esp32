// servo.h —— MG90S 180度舵机（带显示屏+激光一起摇头/扫描）
// 接线：橙色信号=GPIO10，红色电源=5V，棕色地线=GND
#pragma once
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>

#define SERVO_GPIO GPIO_NUM_10

class Servo {
public:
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
        ch.channel = kServoChannel;
        ch.timer_sel = LEDC_TIMER_3;
        ch.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        SetAngle(90);  // 回正
    }
    // 角度 0~180，90 度为正前方；限位 20~160 度防止显示屏线缆被拧到极限
    void SetAngle(int angle) {
        if (angle < 20) angle = 20;
        if (angle > 160) angle = 160;
        angle_ = angle;
        uint32_t pulse_us = 500 + (uint32_t)angle * 2000 / 180;  // 0.5~2.5ms
        uint32_t duty = pulse_us * 16384 / 20000;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, kServoChannel, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, kServoChannel);
    }
    int angle() const { return angle_; }
private:
    // CH0 留给屏幕背光，CH4~7 用于左右电机。
    static constexpr ledc_channel_t kServoChannel = LEDC_CHANNEL_1;
    int angle_ = 90;
};
