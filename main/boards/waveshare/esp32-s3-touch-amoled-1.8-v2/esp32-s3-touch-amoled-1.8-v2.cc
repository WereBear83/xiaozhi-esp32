#include "wifi_board.h"
#include "display/lcd_display.h"
#include "esp_lcd_co5300.h"
#include "otto_emoji_display.h"
#include "assets/lang_config.h"
#include <esp_timer.h>
#include <ctime>
#include <cstdlib>
#include <cmath>
#include <vector>

#include "codecs/es8311_audio_codec.h"
#include "application.h"
#include "button.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "config.h"
#include "power_save_timer.h"
#include "axp2101.h"
#include "i2c_device.h"

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include "esp_io_expander_tca9554.h"
#include "settings.h"

#include <esp_lcd_touch_cst816s.h>
#include <esp_lvgl_port.h>
#include <lvgl.h>

#if __has_include("scarlett_wifi_secrets.h")
#include "scarlett_wifi_secrets.h"
#endif

#define TAG "WaveshareEsp32s3TouchAMOLED1inch8"

class Pmic : public Axp2101 {
public:
    Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : Axp2101(i2c_bus, addr) {
        WriteReg(0x22, 0b110); // PWRON > OFFLEVEL as POWEROFF Source enable
        WriteReg(0x27, 0x10);  // hold 4s to power off

        // Disable All DCs but DC1
        WriteReg(0x80, 0x01);
        // Disable All LDOs
        WriteReg(0x90, 0x00);
        WriteReg(0x91, 0x00);

        // Set DC1 to 3.3V
        WriteReg(0x82, (3300 - 1500) / 100);

        // Set ALDO1 to 3.3V
        WriteReg(0x92, (3300 - 500) / 100);

        // Enable ALDO1(MIC)
        WriteReg(0x90, 0x01);
    
        WriteReg(0x64, 0x02); // CV charger voltage setting to 4.1V
        
        WriteReg(0x61, 0x02); // set Main battery precharge current to 50mA
        WriteReg(0x62, 0x08); // set Main battery charger current to 400mA ( 0x08-200mA, 0x09-300mA, 0x0A-400mA )
        WriteReg(0x63, 0x01); // set Main battery term charge current to 25mA
    }

    void EnablePowerButtonShortPressIrq() {
        ClearIrqStatus();
        WriteReg(0x41, ReadReg(0x41) | 0x08); // Enable AXP2101 PWRON short press IRQ
    }

    bool ConsumePowerButtonShortPressIrq() {
        uint8_t status = ReadReg(0x49);
        if (status != 0) {
            WriteReg(0x49, status);
        }
        return (status & 0x08) != 0;
    }

    void ClearIrqStatus() {
        WriteReg(0x48, 0xff);
        WriteReg(0x49, 0xff);
        WriteReg(0x4a, 0xff);
    }
};

#define LCD_OPCODE_WRITE_CMD (0x02ULL)
#define LCD_OPCODE_READ_CMD (0x03ULL)
#define LCD_OPCODE_WRITE_COLOR (0x32ULL)

static const co5300_lcd_init_cmd_t vendor_specific_init[] = {
    {0x11, (uint8_t[]){0x00}, 0, 600}, // Sleep out

    {0xFE, (uint8_t[]){0x20}, 1, 0},
    {0x19, (uint8_t[]){0x10}, 1, 0},
    {0x1C, (uint8_t[]){0xA0}, 1, 0},

    {0xFE, (uint8_t[]){0x00}, 1, 0},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 0},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
    {0x63, (uint8_t[]){0xFF}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x00, 0x01, 0xDF}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x01, 0xDF}, 4, 0},
    {0x36, (uint8_t[]){0x00}, 1, 0},
    {0x29, (uint8_t[]){0x00}, 0, 600},
};

// 在waveshare_amoled_1_8类之前添加新的显示类
class CustomLcdDisplay : public OttoEmojiDisplay {
public:
    CustomLcdDisplay(esp_lcd_panel_io_handle_t io_handle,
                    esp_lcd_panel_handle_t panel_handle,
                    int width,
                    int height,
                    int offset_x,
                    int offset_y,
                    bool mirror_x,
                    bool mirror_y,
                    bool swap_xy)
        : OttoEmojiDisplay(io_handle, panel_handle,
                    width, height, offset_x, offset_y, mirror_x, mirror_y, swap_xy) {
        // Note: UI customization should be done in SetupUI(), not in constructor
        // to ensure lvgl objects are created before accessing them
    }

    virtual void SetupUI() override {
        // Call parent SetupUI() first to create all lvgl objects
        SpiLcdDisplay::SetupUI();

        DisplayLockGuard lock(this);
        lv_obj_set_style_pad_left(status_bar_, LV_HOR_RES * 0.1, 0);
        lv_obj_set_style_pad_right(status_bar_, LV_HOR_RES * 0.1, 0);
    }
};

class CustomBacklight : public Backlight {
public:
    CustomBacklight(esp_lcd_panel_io_handle_t panel_io) : Backlight(), panel_io_(panel_io) {}

protected:
    esp_lcd_panel_io_handle_t panel_io_;

    virtual void SetBrightnessImpl(uint8_t brightness) override {
        auto display = Board::GetInstance().GetDisplay();
        DisplayLockGuard lock(display);
        uint8_t data[1] = {((uint8_t)((255 * brightness) / 100))};
        int lcd_cmd = 0x51;
        lcd_cmd &= 0xff;
        lcd_cmd <<= 8;
        lcd_cmd |= LCD_OPCODE_WRITE_CMD << 24;
        esp_lcd_panel_io_tx_param(panel_io_, lcd_cmd, &data, sizeof(data));
    }
};

class WaveshareEsp32s3TouchAMOLED1inch8 : public WifiBoard {
private:
    i2c_master_bus_handle_t codec_i2c_bus_;
    Pmic* pmic_ = nullptr;
    Button boot_button_;
    CustomLcdDisplay* display_;
    CustomBacklight* backlight_;
    esp_io_expander_handle_t io_expander = NULL;
    PowerSaveTimer* power_save_timer_;
    TaskHandle_t power_button_task_handle_ = nullptr;
    bool returning_to_brookesia_ = false;

    static void PowerButtonTask(void* arg) {
        auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(arg);
        while (true) {
            if (self->pmic_ != nullptr && self->pmic_->ConsumePowerButtonShortPressIrq()) {
                self->ReturnToBrookesia();
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        self->power_button_task_handle_ = nullptr;
        vTaskDelete(nullptr);
    }

    void ReturnToBrookesia() {
        if (returning_to_brookesia_) {
            return;
        }
        returning_to_brookesia_ = true;

        const esp_partition_t *factory = esp_partition_find_first(
            ESP_PARTITION_TYPE_APP,
            ESP_PARTITION_SUBTYPE_APP_FACTORY,
            nullptr
        );
        if (factory == nullptr) {
            ESP_LOGE(TAG, "Factory partition not found");
            returning_to_brookesia_ = false;
            return;
        }

        esp_err_t err = esp_ota_set_boot_partition(factory);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Set boot partition failed: %s", esp_err_to_name(err));
            returning_to_brookesia_ = false;
            return;
        }

        ESP_LOGI(TAG, "PWR short press: return to Brookesia factory partition");
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    }

    void InitializePowerSaveTimer() {
        power_save_timer_ = new PowerSaveTimer(-1, 15, -1);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(10);
        });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness();
        });
        power_save_timer_->OnShutdownRequest([this]() {
            pmic_->PowerOff();
        });
        power_save_timer_->SetEnabled(true);
    }

    void InitializeCodecI2c() {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &codec_i2c_bus_));
    }

    void InitializeTca9554(void) {
        esp_err_t ret = esp_io_expander_new_i2c_tca9554(codec_i2c_bus_, I2C_ADDRESS, &io_expander);
        if(ret != ESP_OK)
            ESP_LOGE(TAG, "TCA9554 create returned error");
        ret = esp_io_expander_set_dir(io_expander, IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1 |IO_EXPANDER_PIN_NUM_2, IO_EXPANDER_OUTPUT);
        ret |= esp_io_expander_set_dir(io_expander, IO_EXPANDER_PIN_NUM_4, IO_EXPANDER_INPUT);
        ESP_ERROR_CHECK(ret);
        ret = esp_io_expander_set_level(io_expander, IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1|IO_EXPANDER_PIN_NUM_2, 1);
        ESP_ERROR_CHECK(ret);
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = esp_io_expander_set_level(io_expander, IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1|IO_EXPANDER_PIN_NUM_2, 0);
        ESP_ERROR_CHECK(ret);
        vTaskDelay(pdMS_TO_TICKS(300));
        ret = esp_io_expander_set_level(io_expander, IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1|IO_EXPANDER_PIN_NUM_2, 1);
        ESP_ERROR_CHECK(ret);
    }

    void InitializeAxp2101() {
        ESP_LOGI(TAG, "Init AXP2101");
        pmic_ = new Pmic(codec_i2c_bus_, 0x34);
        pmic_->EnablePowerButtonShortPressIrq();
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.sclk_io_num = GPIO_NUM_11;
        buscfg.data0_io_num = GPIO_NUM_4;
        buscfg.data1_io_num = GPIO_NUM_5;
        buscfg.data2_io_num = GPIO_NUM_6;
        buscfg.data3_io_num = GPIO_NUM_7;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        buscfg.flags = SPICOMMON_BUSFLAG_QUAD;
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        xTaskCreate(PowerButtonTask, "pwr_button", 4096, this, 5, &power_button_task_handle_);
    }

    void InitializeDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;

        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = EXAMPLE_PIN_NUM_LCD_CS;
        io_config.dc_gpio_num = GPIO_NUM_NC;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 32;
        io_config.lcd_param_bits = 8;
        io_config.flags.quad_mode = true;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        const co5300_vendor_config_t vendor_config = {
            .init_cmds = &vendor_specific_init[0],
            .init_cmds_size = sizeof(vendor_specific_init) / sizeof(co5300_lcd_init_cmd_t),
            .flags = {
                .use_qspi_interface = 1,
            }};

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        panel_config.vendor_config = (void* )&vendor_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_co5300(panel_io, &panel_config, &panel));
        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, false);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        esp_lcd_panel_disp_on_off(panel, true);
        display_ = new CustomLcdDisplay(panel_io, panel,
                                        DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
        backlight_ = new CustomBacklight(panel_io);
        backlight_->RestoreBrightness();
    }

    esp_timer_handle_t timer_handle_ = nullptr;
    esp_timer_handle_t alarm_handle_ = nullptr;
    esp_timer_handle_t ring_timer_ = nullptr;
    bool alarm_ringing_ = false;
    int saved_volume_ = -1;
    bool volume_overridden_ = false;
    std::string timer_label_;
    std::string alarm_label_;

    lv_obj_t* matrix_overlay_ = nullptr;
    std::vector<lv_obj_t*> matrix_cols_;
    std::vector<int> matrix_heads_;
    std::vector<int> matrix_speeds_;
    lv_timer_t* matrix_timer_ = nullptr;
    int64_t idle_since_us_ = 0;

    bool battery_init_ = false;
    bool prev_on_power_ = false;
    bool warned_10_ = false;
    bool warned_5_ = false;
    bool announced_full_ = false;

    void InitializeMatrixStandby() {
        if (!lvgl_port_lock(100)) return;

        lv_obj_t* parent = lv_layer_top();
        matrix_overlay_ = lv_obj_create(parent);
        lv_obj_remove_style_all(matrix_overlay_);
        lv_obj_set_size(matrix_overlay_, DISPLAY_WIDTH, DISPLAY_HEIGHT);
        lv_obj_set_style_bg_color(matrix_overlay_, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(matrix_overlay_, LV_OPA_COVER, 0);
        lv_obj_clear_flag(matrix_overlay_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(matrix_overlay_, LV_OBJ_FLAG_SCROLLABLE);

        const int cols = 12;
        const int col_w = DISPLAY_WIDTH / cols;
        matrix_cols_.clear();
        matrix_heads_.clear();
        matrix_speeds_.clear();

        for (int c = 0; c < cols; ++c) {
            lv_obj_t* lbl = lv_label_create(matrix_overlay_);
            lv_obj_set_pos(lbl, c * col_w + 4, 0);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0x3B82F6), 0);
            lv_obj_set_style_text_line_space(lbl, 6, 0);
            lv_label_set_text(lbl, "");
            matrix_cols_.push_back(lbl);
            matrix_heads_.push_back((c * 3) % 14);
            matrix_speeds_.push_back(1 + (c % 2));
        }

        matrix_timer_ = lv_timer_create([](lv_timer_t* t) {
            auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(lv_timer_get_user_data(t));
            if (!self || !self->matrix_overlay_) return;
            
            bool eligible = (Application::GetInstance().GetDeviceState() == kDeviceStateIdle)
                            && !self->alarm_ringing_
                            && self->prev_on_power_;
            if (!eligible) {
                self->idle_since_us_ = 0;
                lv_obj_add_flag(self->matrix_overlay_, LV_OBJ_FLAG_HIDDEN);
                return;
            }
            int64_t now_us = esp_timer_get_time();
            if (self->idle_since_us_ == 0) {
                self->idle_since_us_ = now_us;
            }
            if (now_us - self->idle_since_us_ < 30000000LL) {
                lv_obj_add_flag(self->matrix_overlay_, LV_OBJ_FLAG_HIDDEN);
                return;
            }
            lv_obj_clear_flag(self->matrix_overlay_, LV_OBJ_FLAG_HIDDEN);

            static const char kGlyphs[] = "0123456789ABCDEFZ*+:";
            const int rows = 21;
            for (size_t c = 0; c < self->matrix_cols_.size(); ++c) {
                self->matrix_heads_[c] = (self->matrix_heads_[c] + self->matrix_speeds_[c]) % (rows + 6);
                std::string text;
                text.reserve(rows * 2);
                for (int r = 0; r < rows; ++r) {
                    int dist = self->matrix_heads_[c] - r;
                    if (dist >= 0 && dist < 5) {
                        text.push_back(kGlyphs[(r * 7 + c * 13 + self->matrix_heads_[c]) % (sizeof(kGlyphs) - 1)]);
                    } else {
                        text.push_back(' ');
                    }
                    if (r + 1 < rows) text.push_back('\n');
                }
                lv_label_set_text(self->matrix_cols_[c], text.c_str());
            }
        }, 120, this);

        lvgl_port_unlock();
    }

    void AnnounceBatteryEvent(const std::string& display_text, const std::string&) {
        Application::GetInstance().Schedule([this, display_text]() {
            if (auto* disp = GetDisplay()) {
                disp->SetChatMessage("system", display_text.c_str());
            }
            PlayAlertBeep(1, true);
            if (lvgl_port_lock(100)) {
                lv_timer_t* redraw = lv_timer_create([](lv_timer_t*) {
                    lv_obj_invalidate(lv_screen_active());
                }, 600, nullptr);
                lv_timer_set_repeat_count(redraw, 1);

                lv_timer_t* clear = lv_timer_create([](lv_timer_t* t) {
                    auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(lv_timer_get_user_data(t));
                    if (!self) return;
                    if (auto* disp = self->GetDisplay()) {
                        disp->SetChatMessage("system", "");
                    }
                }, 5000, this);
                lv_timer_set_repeat_count(clear, 1);
                lvgl_port_unlock();
            }
        });
    }

    void EnsureAlarmTimers() {
        if (!timer_handle_) {
            esp_timer_create_args_t args = {};
            args.callback = [](void* arg) {
                auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(arg);
                Application::GetInstance().Schedule([self]() {
                    self->TriggerAlert(self->timer_label_);
                });
            };
            args.arg = this;
            args.name = "scarlett_timer";
            ESP_ERROR_CHECK(esp_timer_create(&args, &timer_handle_));
        }
        if (!alarm_handle_) {
            esp_timer_create_args_t args = {};
            args.callback = [](void* arg) {
                auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(arg);
                Application::GetInstance().Schedule([self]() {
                    self->TriggerAlert(self->alarm_label_);
                });
            };
            args.arg = this;
            args.name = "scarlett_alarm";
            ESP_ERROR_CHECK(esp_timer_create(&args, &alarm_handle_));
        }
        if (!ring_timer_) {
            esp_timer_create_args_t args = {};
            args.callback = [](void* arg) {
                auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(arg);
                Application::GetInstance().Schedule([self]() {
                    if (!self->alarm_ringing_) return;
                    self->PlayAlertBeep();
                });
            };
            args.arg = this;
            args.name = "scarlett_ring";
            ESP_ERROR_CHECK(esp_timer_create(&args, &ring_timer_));
        }
    }

    void StartSlotInSeconds(const std::string& kind, int seconds, const std::string& label) {
        EnsureAlarmTimers();
        uint64_t us = static_cast<uint64_t>(seconds) * 1000000ULL;
        if (kind == "alarm") {
            esp_timer_stop(alarm_handle_);
            alarm_label_ = label.empty() ? "Wecker" : label;
            ESP_ERROR_CHECK(esp_timer_start_once(alarm_handle_, us));
        } else {
            esp_timer_stop(timer_handle_);
            timer_label_ = label.empty() ? "Timer" : label;
            ESP_ERROR_CHECK(esp_timer_start_once(timer_handle_, us));
        }
    }

    void PlayAlertBeep(int count = 4, bool restore_volume = false) {
        if (power_save_timer_) {
            power_save_timer_->WakeUp();
        }
        if (!Application::GetInstance().GetAudioService().IsPlaybackIdle()) {
            return;
        }
        auto* codec = GetAudioCodec();
        if (!codec) return;

        int prev_vol = codec->output_volume();
        bool was_enabled = codec->output_enabled();
        codec->EnableOutput(true);
        if (!restore_volume && prev_vol != 95) {
            codec->SetOutputVolume(95);
        }
        if (!was_enabled) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        const int sr = codec->output_sample_rate();
        const int ch = codec->output_channels();
        auto play_casio = [&](int ms) {
            const int frames = (sr * ms) / 1000;
            const int fade = sr / 400;
            std::vector<int16_t> pcm(frames * ch);
            for (int i = 0; i < frames; ++i) {
                float env = 1.0f;
                if (i < fade) env = static_cast<float>(i) / fade;
                else if (frames - i < fade) env = static_cast<float>(frames - i) / fade;

                float t = static_cast<float>(i) / sr;
                float f = 4000.0f;
                float w = sinf(2.0f * 3.1415926f * f * t)
                        + 0.33f * sinf(2.0f * 3.1415926f * (f * 3.0f) * t)
                        + 0.20f * sinf(2.0f * 3.1415926f * (f * 5.0f) * t);
                w = tanhf(2.2f * w);
                int16_t s = static_cast<int16_t>(26000.0f * env * w);
                for (int c = 0; c < ch; ++c) {
                    pcm[i * ch + c] = s;
                }
            }
            codec->OutputData(pcm);
        };

        for (int k = 0; k < count; ++k) {
            play_casio(k + 1 == count && count == 4 ? 80 : 65);
            if (k + 1 < count) {
                vTaskDelay(pdMS_TO_TICKS(65));
            }
        }

        if (restore_volume && codec->output_volume() != prev_vol) {
            codec->SetOutputVolume(prev_vol);
        }
    }

    void TriggerAlert(const std::string& label) {
        alarm_ringing_ = true;
        if (auto* codec = GetAudioCodec()) {
            if (!volume_overridden_) {
                saved_volume_ = codec->output_volume();
                volume_overridden_ = true;
            }
            codec->SetOutputVolume(95);
        }
        if (auto* disp = GetDisplay()) {
            disp->ShowNotification(label.c_str(), 15000);
        }
        PlayAlertBeep();
        esp_timer_stop(ring_timer_);
        esp_timer_start_periodic(ring_timer_, 1000000ULL);
    }

    void StopRinging() {
        alarm_ringing_ = false;
        if (ring_timer_) esp_timer_stop(ring_timer_);
        if (auto* disp = GetDisplay()) {
            disp->ShowNotification("", 1);
        }
        if (volume_overridden_) {
            if (auto* codec = GetAudioCodec(); codec && saved_volume_ >= 0) {
                codec->SetOutputVolume(saved_volume_);
            }
            volume_overridden_ = false;
            saved_volume_ = -1;
        }
    }

    void CancelAlarm(std::string kind = "all") {
        if (kind == "wecker") kind = "alarm";
        if (kind == "countdown") kind = "timer";
        if (kind == "beides") kind = "all";

        if (alarm_ringing_) {
            StopRinging();
        }
        if (kind == "ringing") {
            return;
        }
        if (kind == "timer" || kind == "all") {
            if (timer_handle_) esp_timer_stop(timer_handle_);
        }
        if (kind == "alarm" || kind == "all") {
            if (alarm_handle_) esp_timer_stop(alarm_handle_);
        }
    }

     void InitializeAlarmTools() {
        auto& mcp = McpServer::GetInstance();
        mcp.AddTool(
            "self.time.now",
            "Gibt die aktuelle lokale Uhrzeit (Europe/Vienna) als YYYY-MM-DD HH:MM:SS zurueck.",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                time_t now = time(nullptr);
                if (now < 1700000000) {
                    return std::string("unsynced");
                }
                struct tm tm_now {};
                localtime_r(&now, &tm_now);
                char buf[32];
                strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_now);
                return std::string(buf);
            }
        );
        mcp.AddTool(
            "self.reminder.set",
            "Setzt einen Timer (kind='timer') oder Wecker (kind='alarm') in Sekunden ab jetzt. Fuer Uhrzeiten zuerst self.time.now aufrufen.",
            PropertyList({
                Property("kind", kPropertyTypeString),
                Property("seconds", kPropertyTypeInteger, 1, 604800),
                Property("label", kPropertyTypeString),
            }),
            [this](const PropertyList& props) -> ReturnValue {
                StartSlotInSeconds(
                    props["kind"].value<std::string>(),
                    props["seconds"].value<int>(),
                    props["label"].value<std::string>()
                );
                return true;
            }
        );
        mcp.AddTool(
            "self.reminder.cancel",
            "Stoppt 'timer', 'alarm', 'ringing' oder 'all'.",
            PropertyList({
                Property("kind", kPropertyTypeString),
            }),
            [this](const PropertyList& props) -> ReturnValue {
                CancelAlarm(props["kind"].value<std::string>());
                return true;
            }
        );
         mcp.AddTool(
            "self.battery.event",
            "Gibt den aktuellen Akkustand in Prozent und den Ladezustand zurueck (auf Nachfrage nach Akku oder Batterie aufrufen).",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (!pmic_) {
                    return std::string("unbekannt");
                }
                int level = pmic_->GetBatteryLevel();
                bool charging = pmic_->IsCharging();
                bool discharging = pmic_->IsDischarging();
                std::string state = !discharging ? (charging ? "laedt" : "am Kabel") : "Akkubetrieb";
                return std::to_string(level) + " Prozent (" + state + ")";
            }
        );
    }

    void InitializeTouch() {
        esp_lcd_touch_handle_t tp;
        esp_lcd_touch_config_t tp_cfg = {
            .x_max = DISPLAY_WIDTH - 1,
            .y_max = DISPLAY_HEIGHT - 1,
            .rst_gpio_num = GPIO_NUM_39,
            .int_gpio_num = GPIO_NUM_13,
            .levels = {
                .reset = 0,
                .interrupt = 0,
            },
            .flags = {
                .swap_xy = 0,
                .mirror_x = 0,
                .mirror_y = 0,
            },
        };
        esp_lcd_panel_io_handle_t tp_io_handle = NULL;
        esp_lcd_panel_io_i2c_config_t tp_io_config = {};
        tp_io_config.dev_addr = ESP_LCD_TOUCH_IO_I2C_CST816S_ADDRESS;
        tp_io_config.scl_speed_hz = 400 * 1000;
        tp_io_config.control_phase_bytes = 1;
        tp_io_config.dc_bit_offset = 0;
        tp_io_config.lcd_cmd_bits = 8;
        tp_io_config.lcd_param_bits = 0;
        tp_io_config.flags.disable_control_phase = 1;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(codec_i2c_bus_, &tp_io_config, &tp_io_handle));
        ESP_LOGI(TAG, "Initialize touch controller");
        ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));
        const lvgl_port_touch_cfg_t touch_cfg = {
            .disp = lv_display_get_default(),
            .handle = tp,
        };
        lv_indev_t* touch_indev = lvgl_port_add_touch(&touch_cfg);

        lvgl_port_lock(0);
        lv_indev_set_user_data(touch_indev, this);
        lv_indev_add_event_cb(touch_indev, [](lv_event_t* e) {
            if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
                auto* indev = static_cast<lv_indev_t*>(lv_event_get_target(e));
                auto* self = static_cast<WaveshareEsp32s3TouchAMOLED1inch8*>(lv_indev_get_user_data(indev));
                if (self && self->alarm_ringing_) {
                    self->StopRinging();
                    return;
                }
                Application::GetInstance().ToggleChatState();
            }
        }, LV_EVENT_CLICKED, nullptr);
        lvgl_port_unlock();

        ESP_LOGI(TAG, "Touch panel initialized successfully");
    }

    // 初始化工具
    void InitializeTools() {
        auto &mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.system.reconfigure_wifi",
            "End this conversation and enter WiFi configuration mode.\n"
            "**CAUTION** You must ask the user to confirm this action.",
            PropertyList(), [this](const PropertyList& properties) {
                EnterWifiConfigMode();
                return true;
            });
    }

public:
    WaveshareEsp32s3TouchAMOLED1inch8() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializePowerSaveTimer();
        InitializeCodecI2c();
        InitializeTca9554();
        InitializeAxp2101();
        InitializeSpi();
        InitializeDisplay();
        InitializeTouch();
        InitializeButtons();
        InitializeTools();
        {
            Settings audio_settings("audio", true);
            if (audio_settings.GetInt("output_volume", -1) < 0) {
                audio_settings.SetInt("output_volume", 80);
            }
        }
        #if defined(SCARLETT_WIFI_SSID) && defined(SCARLETT_WIFI_PASSWORD)
        {
            Settings wifi_settings("wifi", true);
            if (wifi_settings.GetString("ssid", "").empty()) {
                wifi_settings.SetString("ssid", SCARLETT_WIFI_SSID);
                wifi_settings.SetString("password", SCARLETT_WIFI_PASSWORD);
            }
        }
        #endif
        InitializeAlarmTools();
        InitializeMatrixStandby();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Es8311AudioCodec audio_codec(codec_i2c_bus_, I2C_NUM_0, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8311_ADDR);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        return backlight_;
    }

    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging) override {
        static bool last_discharging = false;
        charging = pmic_->IsCharging();
        discharging = pmic_->IsDischarging();
        if (discharging != last_discharging) {
            power_save_timer_->SetEnabled(discharging);
            last_discharging = discharging;
        }

        level = pmic_->GetBatteryLevel();

        bool on_power = !discharging;
        if (!battery_init_) {
            battery_init_ = true;
            prev_on_power_ = on_power;
            warned_10_ = (level <= 10);
            warned_5_ = (level <= 5);
            announced_full_ = (on_power && level >= 100);
        } else {
            if (on_power && !prev_on_power_) {
                AnnounceBatteryEvent("Akku wird geladen", "Akku wird geladen");
            } else if (!on_power && prev_on_power_) {
                AnnounceBatteryEvent("Akku: " + std::to_string(level) + "%",
                    "Ladegeraet entfernt, noch " + std::to_string(level) + " Prozent Akku");
            }
            prev_on_power_ = on_power;

            if (on_power) {
                if (level > 12) warned_10_ = false;
                if (level > 7) warned_5_ = false;
                if (level >= 100 && !announced_full_) {
                    announced_full_ = true;
                    AnnounceBatteryEvent("Akku 100%", "Akku voll geladen (100 Prozent)");
                } else if (level <= 95) {
                    announced_full_ = false;
                }
            } else {
                announced_full_ = false;
                if (level <= 5 && !warned_5_) {
                    warned_5_ = true;
                    warned_10_ = true;
                    AnnounceBatteryEvent("Akku 5%", "Akku bei 5 Prozent");
                } else if (level <= 10 && !warned_10_) {
                    warned_10_ = true;
                    AnnounceBatteryEvent("Akku 10%", "Akku bei 10 Prozent");
                }
            }
        }

        return true;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level != PowerSaveLevel::LOW_POWER) {
            power_save_timer_->WakeUp();
        }
        WifiBoard::SetPowerSaveLevel(level);
    }
};

DECLARE_BOARD(WaveshareEsp32s3TouchAMOLED1inch8);
