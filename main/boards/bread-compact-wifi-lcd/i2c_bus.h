// i2c_bus.h —— 共享 I2C 总线（激光测距与 INA219 共用）
// 接线：SDA=GPIO17，SCL=GPIO2
#pragma once
#include <driver/i2c_master.h>
#include <esp_log.h>

#define CAR_I2C_SDA_GPIO GPIO_NUM_17
#define CAR_I2C_SCL_GPIO GPIO_NUM_2

class I2cBus {
public:
    // 初始化总线（只执行一次，重复调用直接返回已有句柄）
    static i2c_master_bus_handle_t Get() {
        static i2c_master_bus_handle_t bus = nullptr;
        if (bus) return bus;
        i2c_master_bus_config_t cfg = {};
        cfg.i2c_port = I2C_NUM_0;
        cfg.sda_io_num = CAR_I2C_SDA_GPIO;
        cfg.scl_io_num = CAR_I2C_SCL_GPIO;
        cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        cfg.glitch_ignore_cnt = 7;
        cfg.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&cfg, &bus) != ESP_OK) {
            ESP_LOGW("I2C", "bus init failed");
            bus = nullptr;
        }
        return bus;
    }
    // 向总线添加一个设备，返回设备句柄（失败返回 nullptr）
    static i2c_master_dev_handle_t AddDevice(uint8_t addr) {
        auto bus = Get();
        if (!bus) return nullptr;
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = addr;
        cfg.scl_speed_hz = 400000;
        i2c_master_dev_handle_t dev = nullptr;
        if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) return nullptr;
        return dev;
    }
};
