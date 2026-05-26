#include "wifi_board.h"
#include "codecs/es8311_audio_codec.h"
#include "display/lcd_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "i2c_device.h"
#include "assets/lang_config.h"
#include "bmi270_api.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_gc9a01.h>
#include <cstdlib>
#include <string>

#define TAG "AtomS3R+EchoBase"

#define PI4IOE_ADDR          0x43
#define PI4IOE_REG_CTRL      0x00
#define PI4IOE_REG_IO_PP     0x07
#define PI4IOE_REG_IO_DIR    0x03
#define PI4IOE_REG_IO_OUT    0x05
#define PI4IOE_REG_IO_PULLUP 0x0D

class Pi4ioe : public I2cDevice {
public:
    Pi4ioe(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : I2cDevice(i2c_bus, addr) {
        WriteReg(PI4IOE_REG_IO_PP, 0x00); // Set to high-impedance
        WriteReg(PI4IOE_REG_IO_PULLUP, 0xFF); // Enable pull-up
        WriteReg(PI4IOE_REG_IO_DIR, 0x6E); // Set input=0, output=1
        WriteReg(PI4IOE_REG_IO_OUT, 0xFF); // Set outputs to 1
    }

    void SetSpeakerMute(bool mute) {
        WriteReg(PI4IOE_REG_IO_OUT, mute ? 0x00 : 0xFF);
    }
};

class Lp5562 {
public:
    Lp5562(i2c_bus_handle_t i2c_bus, uint8_t addr) {
        i2c_device_ = i2c_bus_device_create(i2c_bus, addr, 100 * 1000);
        assert(i2c_device_ != nullptr);

        WriteReg(0x00, 0B01000000); // Set chip_en to 1
        WriteReg(0x08, 0B00000001); // Enable internal clock
        WriteReg(0x70, 0B00000000); // Configure all LED outputs to be controlled from I2C registers

        // PWM clock frequency 558 Hz
        auto data = ReadReg(0x08);
        data = data | 0B01000000;
        WriteReg(0x08, data);
    }

    void SetBrightness(uint8_t brightness) {
        // Map 0~100 to 0~255
        brightness = brightness * 255 / 100;
        TryWriteReg(0x0E, brightness);
    }

private:
    i2c_bus_device_handle_t i2c_device_ = nullptr;

    void WriteReg(uint8_t reg, uint8_t value) {
        ESP_ERROR_CHECK(i2c_bus_write_byte(i2c_device_, reg, value));
    }

    bool TryWriteReg(uint8_t reg, uint8_t value) {
        auto err = i2c_bus_write_byte(i2c_device_, reg, value);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "LP5562 write reg 0x%02x failed: %s", reg, esp_err_to_name(err));
            return false;
        }
        return true;
    }

    uint8_t ReadReg(uint8_t reg) {
        uint8_t value = 0;
        ESP_ERROR_CHECK(i2c_bus_read_byte(i2c_device_, reg, &value));
        return value;
    }
};

class CustomBacklight : public Backlight {
public:
    CustomBacklight(Lp5562* lp5562) : lp5562_(lp5562) {}

    void SetBrightnessImpl(uint8_t brightness) override {
        if (lp5562_) {
            lp5562_->SetBrightness(brightness);
        } else {
            ESP_LOGE(TAG, "LP5562 not available");
        }
    }

private:
    Lp5562* lp5562_ = nullptr;
};

static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb2, (uint8_t[]){0x2f}, 1, 0},
    {0xb3, (uint8_t[]){0x03}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x01}, 1, 0},
    {0xac, (uint8_t[]){0xcb}, 1, 0},
    {0xab, (uint8_t[]){0x0e}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x19}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xe8, (uint8_t[]){0x24}, 1, 0},
    {0xe9, (uint8_t[]){0x48}, 1, 0},
    {0xea, (uint8_t[]){0x22}, 1, 0},
    {0xc6, (uint8_t[]){0x30}, 1, 0},
    {0xc7, (uint8_t[]){0x18}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1f, 0x28, 0x04, 0x3e, 0x2a, 0x2e, 0x20, 0x00, 0x0c, 0x06,
                0x00, 0x1c, 0x1f, 0x0f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x00, 0x2d, 0x2f, 0x3c, 0x6f, 0x1c, 0x0b, 0x00, 0x00, 0x00,
                0x07, 0x0d, 0x11, 0x0f},
    14, 0},
};

class AtomS3rEchoBaseBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_;
    i2c_bus_handle_t internal_i2c_bus_ = nullptr;
    i2c_bus_handle_t imu_i2c_bus_ = nullptr;
    bmi270_handle_t bmi270_ = nullptr;
    TaskHandle_t imu_task_handle_ = nullptr;
    Pi4ioe* pi4ioe_ = nullptr;
    Lp5562* lp5562_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    bool is_echo_base_connected_ = false;
    bool suppress_next_button_click_ = false;

    void InitializeI2c() {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_1,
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
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
        
        const i2c_config_t internal_i2c_conf = {
            .mode = I2C_MODE_MASTER,
            .sda_io_num = GPIO_NUM_45,
            .scl_io_num = GPIO_NUM_0,
            .sda_pullup_en = true,
            .scl_pullup_en = true,
            .master = {
                .clk_speed = 100 * 1000,
            },
            .clk_flags = 0,
        };
        internal_i2c_bus_ = i2c_bus_create(static_cast<i2c_port_t>(I2C_NUM_SW_0), &internal_i2c_conf);
        if (internal_i2c_bus_ == nullptr) {
            ESP_LOGE(TAG, "Internal software I2C bus create failed");
        }
    }

    void I2cDetect() {
        is_echo_base_connected_ = false;
        uint8_t echo_base_connected_flag = 0x00;
        uint8_t address;
        printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\r\n");
        for (int i = 0; i < 128; i += 16) {
            printf("%02x: ", i);
            for (int j = 0; j < 16; j++) {
                fflush(stdout);
                address = i + j;
                esp_err_t ret = i2c_master_probe(i2c_bus_, address, pdMS_TO_TICKS(200));
                if (ret == ESP_OK) {
                    printf("%02x ", address);
                    if (address == 0x18) {
                        echo_base_connected_flag |= 0xF0;
                    } else if (address == 0x43) {
                        echo_base_connected_flag |= 0x0F;
                    }
                } else if (ret == ESP_ERR_TIMEOUT) {
                    printf("UU ");
                } else {
                    printf("-- ");
                }
            }
            printf("\r\n");
        }
        is_echo_base_connected_ = (echo_base_connected_flag == 0xFF);
    }

    void CheckEchoBaseConnection() {
        if (is_echo_base_connected_) {
            return;
        }
        
        // Pop error page
        InitializeLp5562();
        InitializeSpi();
        InitializeGc9107Display();
        InitializeButtons();
        GetBacklight()->SetBrightness(100);
        
        // Ensure UI is set up before displaying error
        display_->SetupUI();
        
        display_->SetStatus(Lang::Strings::ERROR);
        display_->SetEmotion("triangle_exclamation");
        display_->SetChatMessage("system", "Echo Base\n未連接");
        
        while (1) {
            ESP_LOGE(TAG, "Atomic Echo Base is disconnected");
            vTaskDelay(pdMS_TO_TICKS(1000));

            // Rerun detection
            I2cDetect();
            if (is_echo_base_connected_) {
                vTaskDelay(pdMS_TO_TICKS(500));
                I2cDetect();
                if (is_echo_base_connected_) {
                    ESP_LOGI(TAG, "Atomic Echo Base is reconnected");
                    vTaskDelay(pdMS_TO_TICKS(200));
                    esp_restart();
                }
            }
        }
    }

    void InitializePi4ioe() {
        ESP_LOGI(TAG, "Init PI4IOE");
        pi4ioe_ = new Pi4ioe(i2c_bus_, PI4IOE_ADDR);
        pi4ioe_->SetSpeakerMute(false);
    }

    void InitializeLp5562() {
        ESP_LOGI(TAG, "Init LP5562");
        lp5562_ = new Lp5562(internal_i2c_bus_, 0x30);
    }

    int8_t ConfigureBmi270AccelGyro() {
        struct bmi2_sens_config config[2] = {};
        config[BMI2_ACCEL].type = BMI2_ACCEL;
        config[BMI2_GYRO].type = BMI2_GYRO;

        int8_t rslt = bmi2_get_sensor_config(config, 2, bmi270_);
        if (rslt != BMI2_OK) {
            bmi2_error_codes_print_result(rslt);
            return rslt;
        }

        config[BMI2_ACCEL].cfg.acc.odr = BMI2_ACC_ODR_50HZ;
        config[BMI2_ACCEL].cfg.acc.range = BMI2_ACC_RANGE_2G;
        config[BMI2_ACCEL].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4;
        config[BMI2_ACCEL].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

        config[BMI2_GYRO].cfg.gyr.odr = BMI2_GYR_ODR_50HZ;
        config[BMI2_GYRO].cfg.gyr.range = BMI2_GYR_RANGE_2000;
        config[BMI2_GYRO].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
        config[BMI2_GYRO].cfg.gyr.noise_perf = BMI2_POWER_OPT_MODE;
        config[BMI2_GYRO].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

        rslt = bmi2_set_sensor_config(config, 2, bmi270_);
        if (rslt != BMI2_OK) {
            bmi2_error_codes_print_result(rslt);
            return rslt;
        }

        uint8_t sensor_list[2] = {BMI2_ACCEL, BMI2_GYRO};
        rslt = bmi2_sensor_enable(sensor_list, 2, bmi270_);
        bmi2_error_codes_print_result(rslt);
        return rslt;
    }

    void InitializeImu() {
        if (xTaskCreate([](void* arg) {
                auto* board = static_cast<AtomS3rEchoBaseBoard*>(arg);
                vTaskDelay(pdMS_TO_TICKS(10000));
                board->InitializeImuDriver();
                vTaskDelete(nullptr);
            }, "atom_imu_init", 4096, this, 2, nullptr) != pdPASS) {
            ESP_LOGW(TAG, "BMI270 init task create failed");
        }
    }

    void InitializeImuDriver() {
        ESP_LOGI(TAG, "Init BMI270 IMU");
        imu_i2c_bus_ = internal_i2c_bus_;
        if (imu_i2c_bus_ == nullptr) {
            ESP_LOGW(TAG, "BMI270 I2C bus not available");
            return;
        }

        esp_err_t ret = bmi270_sensor_create(imu_i2c_bus_, &bmi270_, bmi270_config_file,
                                             BMI2_GYRO_CROSS_SENS_ENABLE | BMI2_CRT_RTOSK_ENABLE);
        if (ret != ESP_OK || bmi270_ == nullptr) {
            ESP_LOGW(TAG, "BMI270 create failed: %s", esp_err_to_name(ret));
            bmi270_ = nullptr;
            return;
        }

        if (ConfigureBmi270AccelGyro() != BMI2_OK) {
            ESP_LOGW(TAG, "BMI270 accel/gyro config failed");
            bmi270_ = nullptr;
            return;
        }

        if (xTaskCreate([](void* arg) {
                static_cast<AtomS3rEchoBaseBoard*>(arg)->ImuTask();
            }, "atom_imu", 4096, this, 3, &imu_task_handle_) != pdPASS) {
            ESP_LOGW(TAG, "BMI270 task create failed");
            imu_task_handle_ = nullptr;
        }
    }

    void ImuTask() {
        struct bmi2_sens_data sensor_data = {};
        bool have_previous = false;
        int16_t prev_x = 0;
        int16_t prev_y = 0;
        int16_t prev_z = 0;
        int shake_hits = 0;
        int64_t special_face_until_us = 0;
        std::string last_emotion;
        int last_rotation = -1;
        int candidate_rotation = -1;
        int64_t candidate_rotation_since_us = 0;

        while (true) {
            sensor_data = {};
            const int8_t rslt = bmi2_get_sensor_data(&sensor_data, bmi270_);
            if (rslt == BMI2_OK && (sensor_data.status & BMI2_DRDY_ACC)) {
                const int32_t x = sensor_data.acc.x;
                const int32_t y = sensor_data.acc.y;
                const int32_t z = sensor_data.acc.z;

                if (have_previous) {
                    const int32_t motion =
                        std::abs(x - prev_x) + std::abs(y - prev_y) + std::abs(z - prev_z);
                    const int32_t total_g = std::abs(x) + std::abs(y) + std::abs(z);
                    if (motion > 26000 || std::abs(total_g - 16384) > 11000) {
                        shake_hits++;
                    } else if (shake_hits > 0) {
                        shake_hits--;
                    }

                    if (shake_hits >= 3) {
                        auto& app = Application::GetInstance();
                        if (app.IsDisplaySleeping()) {
                            app.Schedule([]() {
                                Application::GetInstance().WakeDisplayIfSleeping("shake");
                            });
                        }
                        special_face_until_us = esp_timer_get_time() + 6200000;
                        shake_hits = 0;
                    }
                }
                have_previous = true;
                prev_x = sensor_data.acc.x;
                prev_y = sensor_data.acc.y;
                prev_z = sensor_data.acc.z;

                const int64_t now = esp_timer_get_time();
                int rotation = last_rotation < 0 ? 0 : last_rotation;
                const int32_t abs_x = std::abs(x);
                const int32_t abs_y = std::abs(y);
                const int32_t rotation_threshold = 10500;
                if (abs_x > rotation_threshold || abs_y > rotation_threshold) {
                    if (abs_x > abs_y + 2600) {
                        rotation = x > 0 ? 180 : 0;
                    } else if (abs_y > abs_x + 2600) {
                        rotation = y > 0 ? 90 : 270;
                    }
                }

                if (rotation != last_rotation) {
                    if (last_rotation < 0) {
                        candidate_rotation = rotation;
                        candidate_rotation_since_us = now;
                    } else if (rotation != candidate_rotation) {
                        candidate_rotation = rotation;
                        candidate_rotation_since_us = now;
                    }

                    if (last_rotation < 0 || now - candidate_rotation_since_us >= 950000) {
                        last_rotation = rotation;
                        candidate_rotation = rotation;
                        candidate_rotation_since_us = now;
                        Application::GetInstance().Schedule([this, rotation]() {
                            if (display_ != nullptr) {
                                display_->SetRotation(rotation);
                            }
                        });
                    }
                }

                std::string emotion;
                if (now < special_face_until_us) {
                    emotion = (special_face_until_us - now > 3600000) ? "atom_dizzy" : "atom_rainbow";
                } else {
                    emotion = "neutral";
                }

                auto& app = Application::GetInstance();
                bool pending = false;
                std::string decision;
                std::string message;
                app.GetPermissionDecisionState(pending, decision, message);
                if (app.GetDeviceState() == kDeviceStateIdle && !app.IsYoloMode() && !pending) {
                    if (emotion != last_emotion) {
                        last_emotion = emotion;
                        app.Schedule([this, emotion]() {
                            if (display_ != nullptr) {
                                display_->SetEmotion(emotion.c_str());
                            }
                            if (emotion == "atom_rainbow") {
                                Application::GetInstance().GetAudioService().PlayRainbowPukeSound();
                            }
                        });
                    }
                } else {
                    last_emotion.clear();
                }
            }

            vTaskDelay(pdMS_TO_TICKS(120));
        }
    }

    void InitializeSpi() {
        ESP_LOGI(TAG, "Initialize SPI bus");
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = GPIO_NUM_21;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = GPIO_NUM_15;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeGc9107Display() {
        ESP_LOGI(TAG, "Init GC9107 display");

        ESP_LOGI(TAG, "Install panel IO");
        esp_lcd_panel_io_handle_t io_handle = NULL;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = GPIO_NUM_14;
        io_config.dc_gpio_num = GPIO_NUM_42;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &io_handle));
    
        ESP_LOGI(TAG, "Install GC9A01 panel driver");
        esp_lcd_panel_handle_t panel_handle = NULL;
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_48; // Set to -1 if not use
        panel_config.rgb_endian = LCD_RGB_ENDIAN_BGR;
        panel_config.bits_per_pixel = 16; // Implemented by LCD command `3Ah` (16/18)
        panel_config.vendor_config = &gc9107_vendor_config;

        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io_handle, &panel_config, &panel_handle));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true)); 

        display_ = new SpiLcdDisplay(io_handle, panel_handle,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnPressDown([this]() {
            auto& app = Application::GetInstance();
            if (app.WakeDisplayIfSleeping("button")) {
                suppress_next_button_click_ = true;
                return;
            }
            auto state = app.GetDeviceState();
            if (state == kDeviceStateListening || state == kDeviceStateSpeaking ||
                state == kDeviceStateConnecting || state == kDeviceStateThinking) {
                suppress_next_button_click_ = true;
                app.StopListening();
            }
        });

        boot_button_.OnClick([this]() {
            if (suppress_next_button_click_) {
                suppress_next_button_click_ = false;
                return;
            }
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

public:
    AtomS3rEchoBaseBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializeI2c();
        I2cDetect();
        CheckEchoBaseConnection();
        InitializePi4ioe();
        InitializeLp5562();
        InitializeSpi();
        InitializeGc9107Display();
        InitializeButtons();
        GetBacklight()->RestoreBrightness();
        InitializeImu();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Es8311AudioCodec audio_codec(
            i2c_bus_, 
            I2C_NUM_1, 
            AUDIO_INPUT_SAMPLE_RATE, 
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, 
            AUDIO_I2S_GPIO_BCLK, 
            AUDIO_I2S_GPIO_WS, 
            AUDIO_I2S_GPIO_DOUT, 
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_GPIO_PA, 
            AUDIO_CODEC_ES8311_ADDR, 
            false);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight *GetBacklight() override {
        static CustomBacklight backlight(lp5562_);
        return &backlight;
    }
};

DECLARE_BOARD(AtomS3rEchoBaseBoard);
