// tof_sensor.h —— VL53L0X 激光测距模块（装在舵机上）
// 接线：SDA=GPIO17，SCL=GPIO2，VIN=3.3V，I2C 地址 0x29
#pragma once
#include <esp_log.h>
#include <esp_timer.h>
#include "i2c_bus.h"

class TofSensor {
public:
    bool Init() {
        dev_ = I2cBus::AddDevice(0x29);
        if (!dev_) return false;
        uint8_t id = 0;
        if (!ReadReg(0xC0, &id, 1) || id != 0xEE) {
            ESP_LOGW("ToF", "VL53L0X not found (id=0x%02x)", id);
            return false;
        }
        // 最小初始化序列（连续测距）
        if (!WriteReg(0x88, 0x00) ||
            !WriteReg(0x80, 0x01) ||
            !WriteReg(0xFF, 0x01) ||
            !WriteReg(0x00, 0x00) ||
            !ReadReg(0x91, &stop_variable_, 1) ||
            !WriteReg(0x00, 0x01) ||
            !WriteReg(0xFF, 0x00) ||
            !WriteReg(0x80, 0x00) ||
            !WriteReg(0x0A, 0x04) ||
            !WriteReg(0x0B, 0x01) ||
            !WriteReg(0x80, 0x01) ||
            !WriteReg(0xFF, 0x01) ||
            !WriteReg(0x00, 0x00) ||
            !WriteReg(0x91, stop_variable_) ||
            !WriteReg(0x00, 0x01) ||
            !WriteReg(0xFF, 0x00) ||
            !WriteReg(0x80, 0x00) ||
            !WriteReg(0x00, 0x02)) {
            ESP_LOGW("ToF", "VL53L0X setup failed");
            return false;
        }
        ok_ = true;
        ESP_LOGI("ToF", "VL53L0X ready");
        return true;
    }
    struct Reading {
        int mm = -1;
        int raw_status = -1;
        int raw_mm = -1;
        const char* error = nullptr;
    };

    Reading Read() {
        if (!ok_) return Fail("not_initialized");
        uint8_t status = 0;
        if (!ReadReg(0x13, &status, 1)) return Fail("i2c_status");
        if ((status & 0x07) == 0) {
            if (last_sample_us_ < 0 ||
                esp_timer_get_time() - last_sample_us_ > MAX_SAMPLE_AGE_US) {
                return Fail("no_fresh_sample");
            }
            return last_;
        }
        uint8_t buf[12];
        if (!ReadReg(0x14, buf, 12) || !WriteReg(0x0B, 0x01)) return Fail("i2c_result");

        // RESULT_RANGE_STATUS[6:3] 是设备原始状态，与 ST API 的 RangeStatus 编号不同。
        const int code = (buf[0] >> 3) & 0x0F;
        const int mm = (buf[10] << 8) | buf[11];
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
    static constexpr int RANGE_COMPLETE = 11;
    static constexpr int NO_TARGET = 4;
    static constexpr int64_t MAX_SAMPLE_AGE_US = 500000;
    int64_t last_sample_us_ = -1;
    Reading last_;

    Reading Fail(const char* error, int code = -1, int mm = -1) {
        last_sample_us_ = -1;
        ESP_LOGW("ToF", "%s raw_status=%d raw_mm=%d", error, code, mm);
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
