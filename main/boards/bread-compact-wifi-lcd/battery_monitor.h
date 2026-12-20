// battery_monitor.h —— INA219 电量检测（库仑计）
// 接线：串联在电池 5V 正极线上（Vin+ 接电池，Vin- 接负载），
//       SDA=GPIO17，SCL=GPIO2（与激光共用 I2C），地址 0x40，R100 采样电阻
// 原理：电池包输出恒定 5V 测不了电压，改为每秒累计消耗的 mAh 推算剩余百分比。
//       每次充满后需语音校准清零；计数在内存中，断电重启会清零。
#pragma once
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "i2c_bus.h"

class BatteryMonitor {
public:
    void Init() {
        dev_ = I2cBus::AddDevice(0x40);
        xTaskCreate(&BatteryMonitor::Task, "coulomb", 3072, this, 4, nullptr);
    }
    // 剩余百分比估算 0~100
    float Percent() const {
        float pct = 100.0f * (1.0f - consumed_mah_ / kCapacityMah);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        return pct;
    }
    float current_ma() const { return current_ma_; }
    float consumed_mah() const { return consumed_mah_; }
    void Reset() { consumed_mah_ = 0; }  // 充满后校准
private:
    static constexpr float kCapacityMah = 5000.0f;  // 电池包可用容量估算（标称 5600mAh）
    i2c_master_dev_handle_t dev_ = nullptr;
    volatile float consumed_mah_ = 0;
    volatile float current_ma_ = 0;
    bool ReadReg(uint8_t reg, uint16_t* out) {
        if (!dev_) return false;
        uint8_t buf[2];
        if (i2c_master_transmit_receive(dev_, &reg, 1, buf, 2, 100) != ESP_OK) return false;
        *out = (buf[0] << 8) | buf[1];
        return true;
    }
    static void Task(void* arg) {
        auto* self = static_cast<BatteryMonitor*>(arg);
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            uint16_t raw;
            // 分流电压寄存器 0x01：10uV/LSB，0.1 欧采样电阻
            if (self->ReadReg(0x01, &raw)) {
                float ma = (int16_t)raw * 0.1f;
                if (ma < 0) ma = 0;
                self->current_ma_ = ma;
                self->consumed_mah_ += ma / 3600.0f;
            }
        }
    }
};
