// motor_controller.h
// DRV8833 dual DC motor driver + Xiaozhi MCP tools (voice-controlled car)
// Hardware: ESP32-S3 N16R8, DRV8833 module
// Wiring (per user's wiring diagram): IN1=GPIO14 IN2=GPIO13 (motor A, OUT1/OUT2),
//         IN3=GPIO12 IN4=GPIO11 (motor B, OUT3/OUT4), EEP enabled by J2 jumper on module,
//         VCC = motor power supply, GND common with ESP32.
#pragma once

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <esp_timer.h>
#include "mcp_server.h"

#define MOTOR_AIN1_GPIO GPIO_NUM_14  // IN1
#define MOTOR_AIN2_GPIO GPIO_NUM_13  // IN2
#define MOTOR_BIN1_GPIO GPIO_NUM_12  // IN3
#define MOTOR_BIN2_GPIO GPIO_NUM_11  // IN4

class MotorController {
public:
    MotorController() {
        // EEP is enabled by the J2 jumper on the DRV8833 module (no GPIO needed)

        // LEDC PWM: 20 kHz (above audible range), 10-bit resolution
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

        // Auto-stop timer so the car never runs away if the link drops
        esp_timer_create_args_t timer_args = {};
        timer_args.callback = &MotorController::OnStopTimer;
        timer_args.arg = this;
        timer_args.name = "motor_stop";
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &stop_timer_));

        RegisterTools();
        ESP_LOGI("Motor", "DRV8833 ready");
    }

    // speed: -100 (full reverse) .. 100 (full forward), per motor
    void SetMotors(int left, int right) {
        SetOne(LEDC_CHANNEL_4, LEDC_CHANNEL_5, left);
        SetOne(LEDC_CHANNEL_6, LEDC_CHANNEL_7, right);
    }

    void Stop() {
        esp_timer_stop(stop_timer_);
        SetMotors(0, 0);
    }

    // Move with differential drive, auto-stop after duration_ms
    void Move(int left, int right, int duration_ms) {
        SetMotors(left, right);
        esp_timer_stop(stop_timer_);
        if (duration_ms > 0) {
            ESP_ERROR_CHECK(esp_timer_start_once(stop_timer_,
                                                 (uint64_t)duration_ms * 1000));
        }
    }

private:
    esp_timer_handle_t stop_timer_ = nullptr;

    static void OnStopTimer(void* arg) {
        static_cast<MotorController*>(arg)->SetMotors(0, 0);
    }

    void SetOne(ledc_channel_t in1, ledc_channel_t in2, int speed) {
        if (speed > 100) speed = 100;
        if (speed < -100) speed = -100;
        uint32_t duty = (uint32_t)(abs(speed) * 1023 / 100);
        // DRV8833: IN1=PWM, IN2=0 -> forward; IN1=0, IN2=PWM -> reverse
        ledc_set_duty(LEDC_LOW_SPEED_MODE, in1, speed >= 0 ? duty : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, in1);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, in2, speed < 0 ? duty : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, in2);
    }

    void RegisterTools() {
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
        mcp.AddTool("self.car.stop",
            "Stop the car immediately.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                Stop();
                return true;
            });
    }
};
