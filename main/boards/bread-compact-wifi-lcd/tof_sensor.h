// tof_sensor.h —— VL53L0X 激光测距模块（装在舵机上）
// 接线：SDA=GPIO17，SCL=GPIO2，VIN=3.3V，I2C 地址 0x29
// Initialization adapted from https://github.com/pololu/vl53l0x-arduino
// Pololu and STMicroelectronics notices: VL53L0X_LICENSE.txt
#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <cstring>
#include <esp_timer.h>
#include "i2c_bus.h"

class TofSensor {
public:
    bool Init() {
        ok_ = false;
        last_sample_us_ = -1;
        if (!dev_) dev_ = I2cBus::AddDevice(0x29);
        if (!dev_) return false;
        uint8_t id = 0;
        if (!ReadReg(0xC0, &id, 1) || id != 0xEE) {
            ESP_LOGW("ToF", "VL53L0X not found (id=0x%02x)", id);
            return false;
        }
        if (!Prepare()) return InitFailed("data");
        if (!ConfigureSpads()) return InitFailed("SPAD");
        if (!Tune()) return InitFailed("tuning");
        if (!Calibrate(0x01, 0x41)) return InitFailed("VHV");
        if (!Calibrate(0x02, 0x01)) return InitFailed("phase");
        if (!WriteReg(0x01, SEQUENCE) || !WriteReg(0x80, 1) ||
            !WriteReg(0xFF, 1) || !WriteReg(0x00, 0) ||
            !WriteReg(0x91, stop_variable_) || !WriteReg(0x00, 1) ||
            !WriteReg(0xFF, 0) || !WriteReg(0x80, 0) ||
            !WriteReg(0x00, 0x02) || !WaitReady(0x13, 7)) {
            return InitFailed("continuous");
        }
        ok_ = true;
        ESP_LOGI("ToF", "VL53L0X ready: VHV + phase OK, budget=%d us", BUDGET_US);
        return true;
    }
    struct Reading {
        int mm = -1;
        int raw_status = -1;
        int raw_mm = -1;
        const char* error = nullptr;
        bool cached = false;

        const char* State() const {
            return error ? error : (mm < 0 ? "no_target" : "distance");
        }
    };

    // 仅静止时调用。丢弃旧方向锁存的结果和正在曝光的第一帧。
    // 清中断后再等一轮完整测量，不能用取出寄存器的时间代替采样时间。
    Reading ReadStationary() {
        if (!ok_) return Fail("not_initialized");
        last_sample_us_ = -1;
        last_ = {};
        vTaskDelay(pdMS_TO_TICKS(60));
        if (!WriteReg(0x0B, 1)) return Fail("i2c_clear");
        // 等到下一帧就绪后清掉它，确保最终接受的帧从头到尾都在新朝向。
        bool drained = false;
        for (int poll = 0; poll < 8; ++poll) {
            vTaskDelay(pdMS_TO_TICKS(10) + 1);
            uint8_t status = 0;
            if (!ReadReg(0x13, &status, 1)) return Fail("i2c_status");
            if ((status & 7) == 0) continue;
            if (!WriteReg(0x0B, 1)) return Fail("i2c_clear");
            drained = true;
            break;
        }
        if (!drained) return Fail("no_fresh_sample");
        vTaskDelay(pdMS_TO_TICKS(40));
        for (int attempt = 0; ; ++attempt) {
            auto sample = Read();
            if (!sample.cached && !sample.error) return sample;
            if (sample.error && !Retryable(sample)) return sample;
            if (attempt == 3) return Fail("preflight_timeout", sample.raw_status, sample.raw_mm);
            vTaskDelay(pdMS_TO_TICKS(40));
        }
    }

    Reading Read() {
        if (!ok_) return Fail("not_initialized");
        uint8_t status = 0;
        if (!ReadReg(0x13, &status, 1)) return Fail("i2c_status");
        if ((status & 0x07) == 0) {
            if (last_sample_us_ < 0 ||
                esp_timer_get_time() - last_sample_us_ > MAX_SAMPLE_AGE_US) {
                return Fail("no_fresh_sample");
            }
            auto cached = last_;
            cached.cached = true;
            return cached;
        }
        uint8_t buf[12];
        if (!ReadReg(0x14, buf, 12) || !WriteReg(0x0B, 0x01)) return Fail("i2c_result");

        // RESULT_RANGE_STATUS[6:3] 是设备原始状态，与 ST API 的 RangeStatus 编号不同。
        const int code = (buf[0] >> 3) & 0x0F;
        const int mm = (buf[10] << 8) | buf[11];
        // 只有已识别的超量程组合可返回 no_target；错误帧中的距离不参与放行。
        const bool out_of_range = mm == 8190 || mm == 8191;
        if (code != RANGE_COMPLETE && !(code == NO_TARGET && out_of_range)) {
            return Fail("invalid_status", code, mm);
        }
        if (mm == 0 || mm > 8191) return Fail("invalid_distance", code, mm);
        last_sample_us_ = esp_timer_get_time();
        last_ = {out_of_range ? -1 : mm, code, mm, nullptr};
        return last_;
    }

private:
    static bool Retryable(const Reading& sample) {
        // 仅在静止时重读暂时无更新或信号质量异常；硬件、通信、近距限幅不重试。
        if (sample.raw_status < 0) return sample.error && std::strcmp(sample.error, "no_fresh_sample") == 0;
        return sample.raw_status == 5 || sample.raw_status == 6 ||
               sample.raw_status == 7 || sample.raw_status == 9;
    }

    static constexpr uint8_t SEQUENCE = 0xE8;
    static constexpr int BUDGET_US = 33000;

    bool InitFailed(const char* stage) {
        ESP_LOGW("ToF", "VL53L0X init failed at %s", stage);
        // 尽量退出私有寄存器页，停止测量。失败后不允许使用测距结果。
        if (WriteReg(0xFF, 0)) {
            WriteReg(0x80, 0);
            WriteReg(0x00, 0);
            WriteReg(0x0B, 1);
        }
        return false;
    }

    bool UpdateBits(uint8_t reg, uint8_t clear, uint8_t set) {
        uint8_t value;
        return ReadReg(reg, &value, 1) && WriteReg(reg, (value & ~clear) | set);
    }

    bool WaitReady(uint8_t reg, uint8_t mask) {
        const int64_t deadline = esp_timer_get_time() + 250000;
        do {
            uint8_t value;
            if (!ReadReg(reg, &value, 1)) return false;
            if (value & mask) return true;
            vTaskDelay(1);
        } while (esp_timer_get_time() < deadline);
        ESP_LOGW("ToF", "Timeout polling register 0x%02x", reg);
        return false;
    }

    bool Prepare() {
        return UpdateBits(0x89, 0, 1) && WriteReg(0x88, 0) &&
               WriteReg(0x80, 1) && WriteReg(0xFF, 1) && WriteReg(0x00, 0) &&
               ReadReg(0x91, &stop_variable_, 1) && WriteReg(0x00, 1) &&
               WriteReg(0xFF, 0) && WriteReg(0x80, 0) &&
               UpdateBits(0x60, 0, 0x12) && WriteReg(0x01, 0xFF);
    }

    bool ConfigureSpads() {
        uint8_t info;
        if (!WriteReg(0x80, 1) || !WriteReg(0xFF, 1) || !WriteReg(0x00, 0) ||
            !WriteReg(0xFF, 6) || !UpdateBits(0x83, 0, 4) || !WriteReg(0xFF, 7) ||
            !WriteReg(0x81, 1) || !WriteReg(0x80, 1) || !WriteReg(0x94, 0x6B) ||
            !WriteReg(0x83, 0) || !WaitReady(0x83, 0xFF) || !WriteReg(0x83, 1) ||
            !ReadReg(0x92, &info, 1) || !WriteReg(0x81, 0) || !WriteReg(0xFF, 6) ||
            !UpdateBits(0x83, 4, 0) || !WriteReg(0xFF, 1) || !WriteReg(0x00, 1) ||
            !WriteReg(0xFF, 0) || !WriteReg(0x80, 0)) return false;

        // 根据出厂有效位图选择参考 SPAD，带光圈的器件从第 12 位开始。
        const int first = (info & 0x80) ? 12 : 0;
        const int count = info & 0x7F;
        uint8_t map[6];
        if (!count || !ReadReg(0xB0, map, sizeof(map))) return false;
        int enabled = 0;
        for (int i = 0; i < 48; ++i) {
            const uint8_t bit = 1u << (i % 8);
            if (i < first || enabled >= count) map[i / 8] &= ~bit;
            else if (map[i / 8] & bit) ++enabled;
        }
        if (enabled != count || !WriteReg(0xFF, 1) || !WriteReg(0x4F, 0) ||
            !WriteReg(0x4E, 0x2C) || !WriteReg(0xFF, 0) || !WriteReg(0xB6, 0xB4)) return false;
        for (int i = 0; i < 6; ++i) {
            if (!WriteReg(0xB0 + i, map[i])) return false;
        }
        ESP_LOGI("ToF", "Reference SPADs=%d first=%d", count, first);
        return true;
    }

    bool Tune() {
        // ST 默认调参表。页选择和重复写入均需保持顺序，信号阈值 0.25 MCPS。
        static constexpr uint8_t settings[][2] = {
            {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00},
            {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01},
            {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09},
            {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
            {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
            {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
            {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14},
            {0x49, 0xFF}, {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
            {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
            {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06}, {0x20, 0x1A},
            {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01},
            {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
            {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00},
            {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
            {0xFF, 0x01}, {0x0D, 0x01}, {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
            {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
        };
        for (const auto& pair : settings) {
            if (!WriteReg(pair[0], pair[1])) return false;
        }
        // 固定 0xE8 序列：DSS 两次、预量程、最终量程。周期取自上表。
        constexpr int pre_ns = (2304 * 14 * 1655 + 500) / 1000;
        constexpr int final_ns = (2304 * 10 * 1655 + 500) / 1000;
        constexpr int dss_us = (38 * pre_ns + 500) / 1000;
        constexpr int pre_us = (151 * pre_ns + 500) / 1000;
        constexpr int used_us = 1910 + 960 + 2 * (dss_us + 690) + pre_us + 660 + 550;
        static_assert(BUDGET_US > used_us);
        int mantissa = ((BUDGET_US - used_us) * 1000 + final_ns / 2) / final_ns + 151 - 1;
        uint8_t exponent = 0;
        while (mantissa > 255) {
            mantissa >>= 1;
            ++exponent;
        }
        return WriteReg(0x0A, 4) && UpdateBits(0x84, 0x10, 0) &&
               WriteReg(0x0B, 1) && WriteReg(0x01, SEQUENCE) &&
               WriteReg(0x71, exponent) && WriteReg(0x72, static_cast<uint8_t>(mantissa));
    }

    bool Calibrate(uint8_t sequence, uint8_t start) {
        return WriteReg(0x01, sequence) && WriteReg(0x00, start) &&
               WaitReady(0x13, 7) && WriteReg(0x0B, 1) && WriteReg(0x00, 0);
    }

    static constexpr int RANGE_COMPLETE = 11;
    static constexpr int NO_TARGET = 4;
    static constexpr int64_t MAX_SAMPLE_AGE_US = 120000;
    int64_t last_sample_us_ = -1;
    Reading last_;
    int64_t last_warning_us_ = -1000000;

    Reading Fail(const char* error, int code = -1, int mm = -1) {
        last_sample_us_ = -1;
        const auto now = esp_timer_get_time();
        if (now - last_warning_us_ >= 1000000) {
            ESP_LOGW("ToF", "%s raw_status=%d raw_mm=%d", error, code, mm);
            last_warning_us_ = now;
        }
        return {-1, code, mm, error};
    }

    i2c_master_dev_handle_t dev_ = nullptr;
    uint8_t stop_variable_ = 0;
    bool ok_ = false;
    bool WriteReg(uint8_t reg, uint8_t val) {
        uint8_t data[2] = {reg, val};
        return i2c_master_transmit(dev_, data, 2, 100) == ESP_OK;
    }
    bool ReadReg(uint8_t reg, uint8_t* out, size_t len) {
        return i2c_master_transmit_receive(dev_, &reg, 1, out, len, 100) == ESP_OK;
    }
};
