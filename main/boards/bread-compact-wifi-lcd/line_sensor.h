// line_sensor.h —— TCRT5000 红外循迹 x2（装车底，离地 1~2cm）
// 接线：左 DO=GPIO8，右 DO=GPIO9，VCC=3.3V，GND 共地，AO 不接
// 多数模块压黑线时 DO 输出高电平；若你的模块相反，把 LINE_BLACK_LEVEL 改成 0
#pragma once
#include <driver/gpio.h>

#define LINE_LEFT_GPIO  GPIO_NUM_8
#define LINE_RIGHT_GPIO GPIO_NUM_9
#define LINE_BLACK_LEVEL 1

class LineSensor {
public:
    void Init() {
        gpio_config_t conf = {};
        conf.pin_bit_mask = (1ULL << LINE_LEFT_GPIO) | (1ULL << LINE_RIGHT_GPIO);
        conf.mode = GPIO_MODE_INPUT;
        conf.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&conf);
    }
    bool LeftBlack() const { return gpio_get_level(LINE_LEFT_GPIO) == LINE_BLACK_LEVEL; }
    bool RightBlack() const { return gpio_get_level(LINE_RIGHT_GPIO) == LINE_BLACK_LEVEL; }
};
