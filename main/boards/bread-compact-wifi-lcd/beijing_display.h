#pragma once

#include <esp_timer.h>
#include <cJSON.h>
#include <atomic>
#include <cmath>
#include <ctime>
#include "application.h"
#include "board.h"
#include "display/lcd_display.h"

// Portrait idle screen. Keep all LVGL operations on the display thread or under its lock.
class BeijingDisplay final : public SpiLcdDisplay {
    enum Sky { Unknown, Clear, Cloudy, Fog, Rain, Snow, Storm };
    struct Weather {
        Sky sky = Unknown;
        int degrees = 0;
        bool day = true;
    };
    static Sky Decode(int code) {
        switch (code) {
            case 0:
            case 1:
                return Clear;
            case 2:
            case 3:
                return Cloudy;
            case 45:
            case 48:
                return Fog;
            case 51:
            case 53:
            case 55:
            case 56:
            case 57:
            case 61:
            case 63:
            case 65:
            case 66:
            case 67:
            case 80:
            case 81:
            case 82:
                return Rain;
            case 71:
            case 73:
            case 75:
            case 77:
            case 85:
            case 86:
                return Snow;
            case 95:
            case 96:
            case 97:
            case 99:
                return Storm;
            default:
                return Unknown;
        }
    }

    static Weather Fetch() {
        auto network = Board::GetInstance().GetNetwork();
        if (!network)
            return {};
        auto http = network->CreateHttp(0);
        if (!http)
            return {};
        http->SetTimeout(8000);
        if (!http->Open("GET",
                        "https://api.open-meteo.com/v1/forecast?latitude=39.9042&longitude=116.4074"
                        "&current=temperature_2m,weather_code,is_day"))
            return {};
        auto status = http->GetStatusCode();
        if (!status || *status != 200)
            return {};
        char body[1024] = {};
        size_t used = 0;
        while (used < sizeof(body) - 1) {
            auto n = http->Read(body + used, sizeof(body) - 1 - used);
            if (!n || *n < 0)
                return {};
            if (!*n)
                break;
            used += *n;
        }
        http->Close();
        auto root = cJSON_ParseWithOpts(body, nullptr, true);
        auto current = cJSON_GetObjectItemCaseSensitive(root, "current");
        double t =
            cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(current, "temperature_2m"));
        double code =
            cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(current, "weather_code"));
        double day = cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(current, "is_day"));
        cJSON_Delete(root);
        if (!(t >= -90 && t <= 65 && code >= 0 && code <= 99 && code == std::floor(code) &&
              (day == 0 || day == 1)))
            return {};
        return {Decode(static_cast<int>(code)), static_cast<int>(std::round(t)), day == 1};
    }

    // The worker never references the display. Publish one result at a time.
    enum State { Ready, Busy, Done };
    inline static std::atomic<State> state_{Ready};
    static Weather& Result() {
        static Weather result;
        return result;
    }
    int64_t next_fetch_ = 0;
    lv_obj_t *page_ = nullptr, *clock_ = nullptr, *date_ = nullptr, *summary_ = nullptr;
    lv_obj_t *scene_ = nullptr, *orb_ = nullptr, *cloud_ = nullptr, *drops_[9] = {};
    lv_timer_t* timer_ = nullptr;
    Sky sky_ = Unknown;
    int minute_ = -1;
    unsigned frame_ = 0;

    static lv_obj_t* Shape(lv_obj_t* parent, int x, int y, int w, int h, uint32_t color) {
        auto obj = lv_obj_create(parent);
        lv_obj_remove_style_all(obj);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_size(obj, w, h);
        lv_obj_set_pos(obj, x, y);
        lv_obj_set_style_radius(obj, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(obj, lv_color_hex(color), 0);
        lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
        return obj;
    }

    lv_obj_t* Label(int y, const char* text, uint32_t color) {
        auto label = lv_label_create(page_);
        lv_label_set_text(label, text);
        lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
        lv_obj_align(label, LV_ALIGN_CENTER, 0, y);
        return label;
    }

    void ShowWeather(Weather w) {
        sky_ = w.sky;
        lv_obj_clean(scene_);
        orb_ = cloud_ = nullptr;
        if (sky_ == Unknown) {
            lv_label_set_text(summary_, "北京  天气暂不可用");
            return;
        }
        static const char* names[] = {"", "晴", "多云", "雾", "雨", "雪", "雷雨"};
        lv_label_set_text_fmt(summary_, "北京  %s  %d°C", names[sky_], w.degrees);
        if (sky_ == Clear || sky_ == Cloudy) {
            orb_ = Shape(scene_, sky_ == Clear ? 51 : 30, 11, 48, 48, w.day ? 0xffc854 : 0xe1eeff);
            if (!w.day)
                Shape(orb_, 11, -5, 40, 40, 0x10233e);
        }
        if (sky_ != Clear) {
            cloud_ = Shape(scene_, 33, 5, 86, 48, 0xffffff);
            lv_obj_set_style_bg_opa(cloud_, LV_OPA_TRANSP, 0);
            if (sky_ == Fog) {
                for (int i = 0; i < 3; ++i)
                    Shape(cloud_, i % 2 * 14, 10 + i * 12, 70, 5, 0xbadbea);
            } else {
                Shape(cloud_, 0, 19, 86, 29, 0xdcefff);
                Shape(cloud_, 18, 1, 42, 42, 0xdcefff);
                Shape(cloud_, 48, 10, 30, 30, 0xdcefff);
            }
        }
        if (sky_ == Rain || sky_ == Snow || sky_ == Storm) {
            for (int i = 0; i < 9; ++i)
                drops_[i] = Shape(scene_, 39 + i * 9, 54, sky_ == Snow ? 4 : 2,
                                  sky_ == Snow ? 4 : 9, sky_ == Snow ? 0xffffff : 0x63cdff);
        }
    }

    void Tick() {
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
            lv_obj_add_flag(page_, LV_OBJ_FLAG_HIDDEN);
            return;
        }
        lv_obj_remove_flag(page_, LV_OBJ_FLAG_HIDDEN);
        time_t now = time(nullptr);
        struct tm local{};
        localtime_r(&now, &local);
        if (local.tm_year >= 125 && minute_ != now / 60) {
            minute_ = now / 60;
            char buf[32];
            strftime(buf, sizeof(buf), "%H:%M", &local);
            lv_label_set_text(clock_, buf);
            static const char* days[] = {"日", "一", "二", "三", "四", "五", "六"};
            lv_label_set_text_fmt(date_, "%d月%d日  星期%s", local.tm_mon + 1, local.tm_mday,
                                  days[local.tm_wday]);
        }
        auto us = esp_timer_get_time();
        if (state_.load() == Done) {
            ShowWeather(Result());
            next_fetch_ = us + (sky_ == Unknown ? 60LL : 900LL) * 1000000;
            state_ = Ready;
        }
        if (us >= next_fetch_ && state_.load() == Ready) {
            state_ = Busy;
            if (xTaskCreate(
                    [](void*) {
                        Result() = Fetch();
                        state_ = Done;
                        vTaskDelete(nullptr);
                    },
                    "beijing_weather", 8192, nullptr, 2, nullptr) != pdPASS) {
                state_ = Ready;
                next_fetch_ = us + 60000000;
            }
        }
        ++frame_;
        int drift = std::abs(static_cast<int>(frame_ % 40) - 20);
        if (orb_)
            lv_obj_set_y(orb_, 9 + drift / 3);
        if (cloud_)
            lv_obj_set_x(cloud_, 22 + drift);
        if (sky_ == Storm)
            lv_obj_set_style_bg_color(scene_, lv_color_hex(frame_ % 42 == 0 ? 0x566992 : 0x10233e),
                                      0);
        if (sky_ == Rain || sky_ == Storm || sky_ == Snow) {
            for (int i = 0; i < 9; ++i)
                lv_obj_set_pos(drops_[i], 28 + drift + i * 9,
                               54 + (frame_ * (sky_ == Snow ? 2 : 5) + i * 11) % 21);
        }
    }

public:
    using SpiLcdDisplay::SpiLcdDisplay;
    void SetupUI() override {
        SpiLcdDisplay::SetupUI();
        DisplayLockGuard lock(this);
        if (!content_ || page_)
            return;
        page_ = Shape(lv_obj_get_parent(container_), 0, 40, 240, 280, 0x10233e);
        lv_obj_set_style_radius(page_, 0, 0);
        lv_obj_add_flag(page_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(low_battery_popup_);
        date_ = Label(-112, "等待校时", 0x9cdcfb);
        clock_ = Label(-61, "--:--", 0xffffff);
        lv_obj_set_style_text_font(clock_, &lv_font_montserrat_14, 0);
        lv_obj_set_style_transform_pivot_x(clock_, LV_PCT(50), 0);
        lv_obj_set_style_transform_pivot_y(clock_, LV_PCT(50), 0);
        lv_obj_set_style_transform_scale(clock_, 900, 0);
        scene_ = Shape(page_, 45, 119, 150, 86, 0x10233e);
        summary_ = Label(84, "北京  获取天气中", 0xffffff);
        auto source = Label(119, "Open-Meteo", 0x93b6ce);
        lv_obj_set_style_text_font(source, &lv_font_montserrat_14, 0);
        timer_ = lv_timer_create(
            [](lv_timer_t* t) { static_cast<BeijingDisplay*>(lv_timer_get_user_data(t))->Tick(); },
            150, this);
    }
    ~BeijingDisplay() override {
        DisplayLockGuard lock(this);
        if (timer_)
            lv_timer_delete(timer_);
        if (page_)
            lv_obj_delete(page_);
    }
};
