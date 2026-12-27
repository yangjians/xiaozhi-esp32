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
        WriteReg(0x88, 0x00);
        WriteReg(0x80, 0x01); WriteReg(0xFF, 0x01); WriteReg(0x00, 0x00);
        ReadReg(0x91, &stop_variable_, 1);
        WriteReg(0x00, 0x01); WriteReg(0xFF, 0x00); WriteReg(0x80, 0x00);
        WriteReg(0x0A, 0x04);  // 中断：新数据就绪
        WriteReg(0x0B, 0x01);  // 清除中断
        // 启动连续测距
        WriteReg(0x80, 0x01); WriteReg(0xFF, 0x01); WriteReg(0x00, 0x00);
        WriteReg(0x91, stop_variable_);
        WriteReg(0x00, 0x01); WriteReg(0xFF, 0x00); WriteReg(0x80, 0x00);
        WriteReg(0x00, 0x02);  // SYSRANGE_START：连续模式
        ok_ = true;
        ESP_LOGI("ToF", "VL53L0X ready");
        return true;
    }
    // 读距离（毫米）；-1 表示超量程或模块未就绪
    int ReadMm() {
        if (!ok_) return -1;
        uint8_t status = 0;
        if (!ReadReg(0x13, &status, 1)) {
            last_sample_us_ = -1;
            return -1;
        }
        if ((status & 0x07) == 0) return HasFreshReading() ? last_mm_ : -1;
        uint8_t buf[12];
        if (!ReadReg(0x14, buf, 12) || !WriteReg(0x0B, 0x01)) {
            last_sample_us_ = -1;
            return -1;
        }
        int mm = (buf[10] << 8) | buf[11];
        if (mm == 0) {
            last_sample_us_ = -1;
            return -1;
        }
        // 超量程也是一次正常的测距通信；更新缓存以免沿用旧的近距离值。
        last_sample_us_ = esp_timer_get_time();
        last_mm_ = mm >= 8190 ? -1 : mm;
        return last_mm_;
    }
    // 区分正常超量程与传感器断开/长时间没有新数据。
    bool HasFreshReading() const {
        return ok_ && last_sample_us_ >= 0 &&
            esp_timer_get_time() - last_sample_us_ <= MAX_SAMPLE_AGE_US;
    }
private:
    static constexpr int64_t MAX_SAMPLE_AGE_US = 500000;
    int64_t last_sample_us_ = -1;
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
