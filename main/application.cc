#include "application.h"
#include "board.h"
#include "display.h"
#include "system_info.h"
#include "audio_codec.h"
#include "mqtt_protocol.h"
#include "websocket_protocol.h"
#include "gemini_live_protocol.h"
#include "assets/lang_config.h"
#include "mcp_server.h"
#include "assets.h"
#include "settings.h"
#include "atom_control_server.h"
#include "atom_usb_control.h"

#include <cstring>
#include <initializer_list>
#include <esp_log.h>
#include <esp_app_desc.h>
#include <cJSON.h>
#include <driver/gpio.h>
#include <arpa/inet.h>
#include <font_awesome.h>

#define TAG "Application"

namespace {
constexpr int64_t kVadLocalAutoStopSilenceUs = 1200 * 1000;
constexpr int64_t kWakeWordMinListenWindowUs = 2500 * 1000;
constexpr int64_t kPermissionVoiceSilenceUs = 900 * 1000;
constexpr int64_t kPermissionVoiceStopGuardUs = 2500 * 1000;
constexpr int64_t kPermissionVoiceSuppressUs = 4000 * 1000;
constexpr int kMaxAudioPacketsPerMainLoop = 6;
constexpr int kIdleDisplaySleepSeconds = 60;
constexpr int kThinkingTimeoutSeconds = 25;

std::string ExtractJsonStringValue(const std::string& json, const char* key) {
    std::string needle = "\"";
    needle += key;
    needle += "\":\"";
    const auto start = json.find(needle);
    if (start == std::string::npos) {
        return "";
    }
    const auto value_start = start + needle.size();
    const auto value_end = json.find('"', value_start);
    if (value_end == std::string::npos) {
        return "";
    }
    return json.substr(value_start, value_end - value_start);
}

bool TextContainsAny(const std::string& text, std::initializer_list<const char*> needles) {
    auto ascii_lower = [](std::string value) {
        for (char& ch : value) {
            if (ch >= 'A' && ch <= 'Z') {
                ch = ch - 'A' + 'a';
            }
        }
        return value;
    };

    const std::string lower_text = ascii_lower(text);
    for (const char* needle : needles) {
        const std::string needle_text(needle);
        if (text.find(needle_text) != std::string::npos ||
            lower_text.find(ascii_lower(needle_text)) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool IsAfterNow(int64_t timestamp_us) {
    return timestamp_us > esp_timer_get_time();
}

std::string RemoveAsciiSpaces(std::string value) {
    std::string out;
    out.reserve(value.size());
    for (char ch : value) {
        if (ch != ' ' && ch != '\t' && ch != '\r' && ch != '\n') {
            out.push_back(ch);
        }
    }
    return out;
}

void ReplaceAll(std::string& value, const std::string& from, const std::string& to) {
    if (from.empty()) {
        return;
    }
    size_t start_pos = 0;
    while ((start_pos = value.find(from, start_pos)) != std::string::npos) {
        value.replace(start_pos, from.length(), to);
        start_pos += to.length();
    }
}

std::string CleanPermissionText(const std::string& text) {
    std::string value = RemoveAsciiSpaces(text);
    ReplaceAll(value, "<noise>", "");
    ReplaceAll(value, "<Noise>", "");
    ReplaceAll(value, "<NOISE>", "");
    ReplaceAll(value, "noise", "");
    ReplaceAll(value, "Noise", "");
    ReplaceAll(value, "NOISE", "");
    return value;
}
}


Application::Application() {
    event_group_ = xEventGroupCreate();

#if CONFIG_USE_DEVICE_AEC && CONFIG_USE_SERVER_AEC
#error "CONFIG_USE_DEVICE_AEC and CONFIG_USE_SERVER_AEC cannot be enabled at the same time"
#elif CONFIG_USE_DEVICE_AEC
    aec_mode_ = kAecOnDeviceSide;
#elif CONFIG_USE_SERVER_AEC
    aec_mode_ = kAecOnServerSide;
#else
    aec_mode_ = kAecOff;
#endif

    esp_timer_create_args_t clock_timer_args = {
        .callback = [](void* arg) {
            Application* app = (Application*)arg;
            xEventGroupSetBits(app->event_group_, MAIN_EVENT_CLOCK_TICK);
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "clock_timer",
        .skip_unhandled_events = true
    };
    esp_timer_create(&clock_timer_args, &clock_timer_handle_);

    esp_timer_create_args_t vad_silence_timer_args = {
        .callback = [](void* arg) {
            Application* app = (Application*)arg;
            xEventGroupSetBits(app->event_group_, MAIN_EVENT_VAD_SILENCE_TIMEOUT);
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "vad_silence_timer",
        .skip_unhandled_events = true
    };
    esp_timer_create(&vad_silence_timer_args, &vad_silence_timer_handle_);
}

Application::~Application() {
    if (clock_timer_handle_ != nullptr) {
        esp_timer_stop(clock_timer_handle_);
        esp_timer_delete(clock_timer_handle_);
    }
    if (vad_silence_timer_handle_ != nullptr) {
        esp_timer_stop(vad_silence_timer_handle_);
        esp_timer_delete(vad_silence_timer_handle_);
    }
    vEventGroupDelete(event_group_);
}

bool Application::SetDeviceState(DeviceState state) {
    return state_machine_.TransitionTo(state);
}

void Application::Initialize() {
    auto& board = Board::GetInstance();
    SetDeviceState(kDeviceStateStarting);

    // Setup the display
    auto display = board.GetDisplay();
    display->SetupUI();
    // Print board name/version info
    display->SetChatMessage("system", SystemInfo::GetUserAgent().c_str());

    // Setup the audio service
    auto codec = board.GetAudioCodec();
    audio_service_.Initialize(codec);
    audio_service_.Start();

    AudioServiceCallbacks callbacks;
    callbacks.on_send_queue_available = [this]() {
        xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
    };
    callbacks.on_wake_word_detected = [this](const std::string& wake_word) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_WAKE_WORD_DETECTED);
    };
    callbacks.on_vad_change = [this](bool speaking) {
        Schedule([this, speaking]() {
            HandleVadChangeEvent(speaking);
        });
    };
    audio_service_.SetCallbacks(callbacks);

    // Add state change listeners
    state_machine_.AddStateChangeListener([this](DeviceState old_state, DeviceState new_state) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_STATE_CHANGED);
    });

    // Start the clock timer to update the status bar
    esp_timer_start_periodic(clock_timer_handle_, 1000000);

    // Add MCP common tools (only once during initialization)
    auto& mcp_server = McpServer::GetInstance();
    mcp_server.AddCommonTools();
    mcp_server.AddUserOnlyTools();

    // Set network event callback for UI updates and network state handling
    board.SetNetworkEventCallback([this](NetworkEvent event, const std::string& data) {
        auto display = Board::GetInstance().GetDisplay();
        
        switch (event) {
            case NetworkEvent::Scanning:
                display->ShowNotification(Lang::Strings::SCANNING_WIFI, 30000);
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::Connecting: {
                if (data.empty()) {
                    // Cellular network - registering without carrier info yet
                    display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                } else {
                    // WiFi or cellular with carrier info
                    std::string msg = Lang::Strings::CONNECT_TO;
                    msg += data;
                    msg += "...";
                    display->ShowNotification(msg.c_str(), 30000);
                }
                break;
            }
            case NetworkEvent::Connected: {
                std::string msg = Lang::Strings::CONNECTED_TO;
                msg += data;
                display->ShowNotification(msg.c_str(), 30000);
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_CONNECTED);
                break;
            }
            case NetworkEvent::Disconnected:
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::WifiConfigModeEnter:
                // WiFi config mode enter is handled by WifiBoard internally
                break;
            case NetworkEvent::WifiConfigModeExit:
                // WiFi config mode exit is handled by WifiBoard internally
                break;
            // Cellular modem specific events
            case NetworkEvent::ModemDetecting:
                display->SetStatus(Lang::Strings::DETECTING_MODULE);
                break;
            case NetworkEvent::ModemErrorNoSim:
                Alert(Lang::Strings::ERROR, Lang::Strings::PIN_ERROR, "triangle_exclamation", Lang::Sounds::OGG_ERR_PIN);
                break;
            case NetworkEvent::ModemErrorRegDenied:
                Alert(Lang::Strings::ERROR, Lang::Strings::REG_ERROR, "triangle_exclamation", Lang::Sounds::OGG_ERR_REG);
                break;
            case NetworkEvent::ModemErrorInitFailed:
                Alert(Lang::Strings::ERROR, Lang::Strings::MODEM_INIT_ERROR, "triangle_exclamation", Lang::Sounds::OGG_EXCLAMATION);
                break;
            case NetworkEvent::ModemErrorTimeout:
                display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                break;
        }
    });

    // Start network asynchronously
    board.StartNetwork();

    // Update the status bar immediately to show the network state
    display->UpdateStatusBar(true);
}

void Application::Run() {
    // Set the priority of the main task to 10
    vTaskPrioritySet(nullptr, 10);

    const EventBits_t ALL_EVENTS = 
        MAIN_EVENT_SCHEDULE |
        MAIN_EVENT_SEND_AUDIO |
        MAIN_EVENT_WAKE_WORD_DETECTED |
        MAIN_EVENT_VAD_CHANGE |
        MAIN_EVENT_CLOCK_TICK |
        MAIN_EVENT_ERROR |
        MAIN_EVENT_NETWORK_CONNECTED |
        MAIN_EVENT_NETWORK_DISCONNECTED |
        MAIN_EVENT_TOGGLE_CHAT |
        MAIN_EVENT_START_LISTENING |
        MAIN_EVENT_STOP_LISTENING |
        MAIN_EVENT_ACTIVATION_DONE |
        MAIN_EVENT_STATE_CHANGED |
        MAIN_EVENT_VAD_SILENCE_TIMEOUT;

    while (true) {
        auto bits = xEventGroupWaitBits(event_group_, ALL_EVENTS, pdTRUE, pdFALSE, portMAX_DELAY);

        if (bits & MAIN_EVENT_ERROR) {
            SetDeviceState(kDeviceStateIdle);
            Alert(Lang::Strings::ERROR, last_error_message_.c_str(), "circle_xmark", Lang::Sounds::OGG_EXCLAMATION);
        }

        if (bits & MAIN_EVENT_NETWORK_CONNECTED) {
            HandleNetworkConnectedEvent();
        }

        if (bits & MAIN_EVENT_NETWORK_DISCONNECTED) {
            HandleNetworkDisconnectedEvent();
        }

        if (bits & MAIN_EVENT_ACTIVATION_DONE) {
            HandleActivationDoneEvent();
        }

        if (bits & MAIN_EVENT_STATE_CHANGED) {
            HandleStateChangedEvent();
        }

        if (bits & MAIN_EVENT_TOGGLE_CHAT) {
            HandleToggleChatEvent();
        }

        if (bits & MAIN_EVENT_START_LISTENING) {
            HandleStartListeningEvent();
        }

        if (bits & MAIN_EVENT_STOP_LISTENING) {
            HandleStopListeningEvent();
        }

        if (bits & MAIN_EVENT_SEND_AUDIO) {
            int packets_sent_this_round = 0;
            while (auto packet = audio_service_.PopPacketFromSendQueue()) {
                if (protocol_ && !protocol_->SendAudio(std::move(packet))) {
                    break;
                }
                if (++packets_sent_this_round >= kMaxAudioPacketsPerMainLoop) {
                    xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
                    break;
                }
            }
        }

        if (bits & MAIN_EVENT_WAKE_WORD_DETECTED) {
            HandleWakeWordDetectedEvent();
        }

        if (bits & MAIN_EVENT_VAD_CHANGE) {
            HandleVadChangeEvent(audio_service_.IsVoiceDetected());
        }

        if (bits & MAIN_EVENT_VAD_SILENCE_TIMEOUT) {
            HandleVadSilenceTimeoutEvent();
        }

        if (bits & MAIN_EVENT_SCHEDULE) {
            std::unique_lock<std::mutex> lock(mutex_);
            auto tasks = std::move(main_tasks_);
            lock.unlock();
            for (auto& task : tasks) {
                task();
            }
        }

        if (bits & MAIN_EVENT_CLOCK_TICK) {
            clock_ticks_++;
            auto display = Board::GetInstance().GetDisplay();
            display->UpdateStatusBar();
            UpdateIdleDisplaySleep();

            if (GetDeviceState() == kDeviceStateThinking && clock_ticks_ >= kThinkingTimeoutSeconds) {
                ESP_LOGW(TAG, "Thinking timed out; returning to idle");
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
                audio_service_.EndStreamingPlayback();
#endif
                SetDeviceState(kDeviceStateIdle);
            }
        
            // Print debug info every 10 seconds
            if (clock_ticks_ % 10 == 0) {
                SystemInfo::PrintHeapStats();
            }
        }
    }
}

void Application::HandleNetworkConnectedEvent() {
    ESP_LOGI(TAG, "Network connected");
    auto state = GetDeviceState();

    if (state == kDeviceStateStarting || state == kDeviceStateWifiConfiguring) {
        // Network is ready, start activation
        SetDeviceState(kDeviceStateActivating);
        if (activation_task_handle_ != nullptr) {
            ESP_LOGW(TAG, "Activation task already running");
            return;
        }

        xTaskCreate([](void* arg) {
            Application* app = static_cast<Application*>(arg);
            app->ActivationTask();
            app->activation_task_handle_ = nullptr;
            vTaskDelete(NULL);
        }, "activation", 4096 * 2, this, 2, &activation_task_handle_);
    }

    // Update the status bar immediately to show the network state
    auto display = Board::GetInstance().GetDisplay();
    display->UpdateStatusBar(true);
}

void Application::HandleNetworkDisconnectedEvent() {
    // Close current conversation when network disconnected
    auto state = GetDeviceState();
    if (state == kDeviceStateConnecting || state == kDeviceStateListening ||
        state == kDeviceStateThinking || state == kDeviceStateSpeaking) {
        ESP_LOGI(TAG, "Closing audio channel due to network disconnection");
        protocol_->CloseAudioChannel();
    }

    // Update the status bar immediately to show the network state
    auto display = Board::GetInstance().GetDisplay();
    display->UpdateStatusBar(true);
}

void Application::HandleActivationDoneEvent() {
    ESP_LOGI(TAG, "Activation done");

    SystemInfo::PrintHeapStats();
    SetDeviceState(kDeviceStateIdle);

    std::string current_version;
    if (ota_ != nullptr) {
        has_server_time_ = ota_->HasServerTime();
        current_version = ota_->GetCurrentVersion();
    } else {
        has_server_time_ = false;
        current_version = esp_app_get_description()->version;
    }

    auto display = Board::GetInstance().GetDisplay();
    std::string message = std::string(Lang::Strings::VERSION) + current_version;
    display->ShowNotification(message.c_str());
    display->SetChatMessage("system", "");

    // Release OTA object after activation is complete
    ota_.reset();
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);

    if (control_server_ == nullptr) {
        control_server_ = std::make_unique<AtomControlServer>();
        if (control_server_->Start()) {
            ESP_LOGI(TAG, "Atom control server ready");
            const auto ip = ExtractJsonStringValue(board.GetBoardJson(), "ip");
            auto display = board.GetDisplay();
            if (!ip.empty()) {
                const std::string url = "IP " + ip + ":8788";
                display->SetStatus("HTTP READY");
                display->ShowNotification(("HTTP " + ip + ":8788").c_str(), 20000);
            } else {
                display->SetStatus("HTTP READY");
                display->ShowNotification("HTTP port 8788", 20000);
            }
            display->SetChatMessage("system", "");
        }
    }

    if (usb_control_ == nullptr) {
        usb_control_ = std::make_unique<AtomUsbControl>();
        if (usb_control_->Start()) {
            ESP_LOGI(TAG, "Atom USB control ready");
        }
    }

    Schedule([this]() {
        // Play the success sound to indicate the device is ready
        audio_service_.PlaySound(Lang::Sounds::OGG_SUCCESS);
    });
}

void Application::ActivationTask() {
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
    ESP_LOGI(TAG, "Gemini Live protocol enabled, skipping XiaoZhi OTA and activation");
    CheckAssetsVersion();
    InitializeProtocol();
    xEventGroupSetBits(event_group_, MAIN_EVENT_ACTIVATION_DONE);
    return;
#endif

    // Create OTA object for activation process
    ota_ = std::make_unique<Ota>();

    // Check for new assets version
    CheckAssetsVersion();

    // Check for new firmware version
    CheckNewVersion();

    // Initialize the protocol
    InitializeProtocol();

    // Signal completion to main loop
    xEventGroupSetBits(event_group_, MAIN_EVENT_ACTIVATION_DONE);
}

void Application::CheckAssetsVersion() {
    // Only allow CheckAssetsVersion to be called once
    if (assets_version_checked_) {
        return;
    }
    assets_version_checked_ = true;

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto& assets = Assets::GetInstance();

    if (!assets.partition_valid()) {
        ESP_LOGW(TAG, "Assets partition is disabled for board %s", BOARD_NAME);
        return;
    }
    
    Settings settings("assets", true);
    // Check if there is a new assets need to be downloaded
    std::string download_url = settings.GetString("download_url");

    if (!download_url.empty()) {
        settings.EraseKey("download_url");

        char message[256];
        snprintf(message, sizeof(message), Lang::Strings::FOUND_NEW_ASSETS, download_url.c_str());
        Alert(Lang::Strings::LOADING_ASSETS, message, "cloud_arrow_down", Lang::Sounds::OGG_UPGRADE);
        
        // Wait for the audio service to be idle for 3 seconds
        vTaskDelay(pdMS_TO_TICKS(3000));
        SetDeviceState(kDeviceStateUpgrading);
        board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        display->SetChatMessage("system", Lang::Strings::PLEASE_WAIT);

        bool success = assets.Download(download_url, [this, display](int progress, size_t speed) -> void {
            char buffer[32];
            snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
            Schedule([display, message = std::string(buffer)]() {
                display->SetChatMessage("system", message.c_str());
            });
        });

        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        vTaskDelay(pdMS_TO_TICKS(1000));

        if (!success) {
            Alert(Lang::Strings::ERROR, Lang::Strings::DOWNLOAD_ASSETS_FAILED, "circle_xmark", Lang::Sounds::OGG_EXCLAMATION);
            vTaskDelay(pdMS_TO_TICKS(2000));
            SetDeviceState(kDeviceStateActivating);
            return;
        }
    }

    // Apply assets
    assets.Apply();
    display->SetChatMessage("system", "");
    display->SetEmotion("microchip_ai");
}

void Application::CheckNewVersion() {
    const int MAX_RETRY = 10;
    int retry_count = 0;
    int retry_delay = 10; // Initial retry delay in seconds

    auto& board = Board::GetInstance();
    while (true) {
        auto display = board.GetDisplay();
        display->SetStatus(Lang::Strings::CHECKING_NEW_VERSION);

        esp_err_t err = ota_->CheckVersion();
        if (err != ESP_OK) {
            retry_count++;
            if (retry_count >= MAX_RETRY) {
                ESP_LOGE(TAG, "Too many retries, exit version check");
                return;
            }

            char error_message[128];
            snprintf(error_message, sizeof(error_message), "code=%d, url=%s", err, ota_->GetCheckVersionUrl().c_str());
            char buffer[256];
            snprintf(buffer, sizeof(buffer), Lang::Strings::CHECK_NEW_VERSION_FAILED, retry_delay, error_message);
            Alert(Lang::Strings::ERROR, buffer, "cloud_slash", Lang::Sounds::OGG_EXCLAMATION);

            ESP_LOGW(TAG, "Check new version failed, retry in %d seconds (%d/%d)", retry_delay, retry_count, MAX_RETRY);
            for (int i = 0; i < retry_delay; i++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (GetDeviceState() == kDeviceStateIdle) {
                    break;
                }
            }
            retry_delay *= 2; // Double the retry delay
            continue;
        }
        retry_count = 0;
        retry_delay = 10; // Reset retry delay

        if (ota_->HasNewVersion()) {
            if (UpgradeFirmware(ota_->GetFirmwareUrl(), ota_->GetFirmwareVersion())) {
                return; // This line will never be reached after reboot
            }
            // If upgrade failed, continue to normal operation
        }

        // No new version, mark the current version as valid
        ota_->MarkCurrentVersionValid();
        if (!ota_->HasActivationCode() && !ota_->HasActivationChallenge()) {
            // Exit the loop if done checking new version
            break;
        }

        display->SetStatus(Lang::Strings::ACTIVATION);
        // Activation code is shown to the user and waiting for the user to input
        if (ota_->HasActivationCode()) {
            ShowActivationCode(ota_->GetActivationCode(), ota_->GetActivationMessage());
        }

        // This will block the loop until the activation is done or timeout
        for (int i = 0; i < 10; ++i) {
            ESP_LOGI(TAG, "Activating... %d/%d", i + 1, 10);
            esp_err_t err = ota_->Activate();
            if (err == ESP_OK) {
                break;
            } else if (err == ESP_ERR_TIMEOUT) {
                vTaskDelay(pdMS_TO_TICKS(3000));
            } else {
                vTaskDelay(pdMS_TO_TICKS(10000));
            }
            if (GetDeviceState() == kDeviceStateIdle) {
                break;
            }
        }
    }
}

void Application::InitializeProtocol() {
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto codec = board.GetAudioCodec();

    display->SetStatus(Lang::Strings::LOADING_PROTOCOL);

#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
    protocol_ = std::make_unique<GeminiLiveProtocol>();
#else
    if (ota_->HasMqttConfig()) {
        protocol_ = std::make_unique<MqttProtocol>();
    } else if (ota_->HasWebsocketConfig()) {
        protocol_ = std::make_unique<WebsocketProtocol>();
    } else {
        ESP_LOGW(TAG, "No protocol specified in the OTA config, using MQTT");
        protocol_ = std::make_unique<MqttProtocol>();
    }
#endif

    protocol_->OnConnected([this]() {
        DismissAlert();
    });

    protocol_->OnNetworkError([this](const std::string& message) {
        last_error_message_ = message;
        xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
    });
    
    protocol_->OnIncomingAudio([this](std::unique_ptr<AudioStreamPacket> packet) {
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
        if (permission_voice_only_.load() || IsAfterNow(permission_voice_suppress_until_us_.load())) {
            return;
        }
        audio_service_.PushPacketToDecodeQueue(std::move(packet), true);
#else
        if (GetDeviceState() == kDeviceStateSpeaking) {
            audio_service_.PushPacketToDecodeQueue(std::move(packet));
        }
#endif
    });
    
    protocol_->OnAudioChannelOpened([this, codec, &board]() {
        board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        if (protocol_->server_sample_rate() != codec->output_sample_rate()) {
            ESP_LOGW(TAG, "Server sample rate %d does not match device output sample rate %d, resampling may cause distortion",
                protocol_->server_sample_rate(), codec->output_sample_rate());
        }
    });
    
    protocol_->OnAudioChannelClosed([this, &board]() {
        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        Schedule([this]() {
#if !CONFIG_USE_GEMINI_LIVE_PROTOCOL
            auto display = Board::GetInstance().GetDisplay();
            display->SetChatMessage("system", "");
#else
            if (permission_voice_only_.load()) {
                bool pending = false;
                {
                    std::lock_guard<std::mutex> lock(permission_mutex_);
                    pending = permission_pending_;
                }
                if (pending && permission_voice_reopen_count_.fetch_add(1) < 1) {
                    auto display = Board::GetInstance().GetDisplay();
                    display->SetStatus("權限語音");
                    display->SetEmotion("atom_confirm");
                    display->SetChatMessage("system", "正在準備聆聽");
                    SetDeviceState(kDeviceStateConnecting);
                    Schedule([this]() {
                        ContinueOpenAudioChannel(kListeningModeManualStop);
                    });
                    return;
                }
            }
#endif
            SetDeviceState(kDeviceStateIdle);
        });
    });
    
    protocol_->OnIncomingJson([this, display](const cJSON* root) {
        // Parse JSON data
        auto type = cJSON_GetObjectItem(root, "type");
        if (IsAfterNow(permission_voice_suppress_until_us_.load()) && cJSON_IsString(type)) {
            return;
        }
        if (permission_voice_only_.load() && cJSON_IsString(type) && strcmp(type->valuestring, "stt") != 0) {
            return;
        }
        if (strcmp(type->valuestring, "tts") == 0) {
            auto state = cJSON_GetObjectItem(root, "state");
            if (strcmp(state->valuestring, "start") == 0) {
                Schedule([this]() {
                    aborted_ = false;
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
                    audio_service_.BeginStreamingPlayback();
#endif
                    SetDeviceState(kDeviceStateSpeaking);
                });
            } else if (strcmp(state->valuestring, "stop") == 0) {
                Schedule([this]() {
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
                    audio_service_.WaitForPlaybackQueueEmpty();
                    audio_service_.EndStreamingPlayback();
#endif
                    if (GetDeviceState() == kDeviceStateSpeaking) {
                        if (listening_mode_ == kListeningModeManualStop) {
                            SetDeviceState(kDeviceStateIdle);
                        } else {
                            SetDeviceState(kDeviceStateListening);
                        }
                    }
                });
            } else if (strcmp(state->valuestring, "sentence_start") == 0) {
                auto text = cJSON_GetObjectItem(root, "text");
                if (cJSON_IsString(text)) {
                    ESP_LOGI(TAG, "<< %s", text->valuestring);
                    Schedule([display, message = std::string(text->valuestring)]() {
                        display->SetChatMessage("assistant", message.c_str());
                    });
                }
            }
        } else if (strcmp(type->valuestring, "stt") == 0) {
            auto text = cJSON_GetObjectItem(root, "text");
            if (cJSON_IsString(text)) {
                ESP_LOGI(TAG, ">> %s", text->valuestring);
                if (permission_voice_only_.load() && strcmp(text->valuestring, "Gemini Live connected") == 0) {
                    return;
                }
                if (!HandlePermissionVoiceCommand(text->valuestring)) {
                    Schedule([display, message = std::string(text->valuestring)]() {
                        display->SetChatMessage("user", message.c_str());
                    });
                }
            }
        } else if (strcmp(type->valuestring, "llm") == 0) {
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(emotion)) {
                Schedule([display, emotion_str = std::string(emotion->valuestring)]() {
                    display->SetEmotion(emotion_str.c_str());
                });
            }
        } else if (strcmp(type->valuestring, "mcp") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            if (cJSON_IsObject(payload)) {
                McpServer::GetInstance().ParseMessage(payload);
            }
        } else if (strcmp(type->valuestring, "system") == 0) {
            auto command = cJSON_GetObjectItem(root, "command");
            if (cJSON_IsString(command)) {
                ESP_LOGI(TAG, "System command: %s", command->valuestring);
                if (strcmp(command->valuestring, "reboot") == 0) {
                    // Do a reboot if user requests a OTA update
                    Schedule([this]() {
                        Reboot();
                    });
                } else {
                    ESP_LOGW(TAG, "Unknown system command: %s", command->valuestring);
                }
            }
        } else if (strcmp(type->valuestring, "alert") == 0) {
            auto status = cJSON_GetObjectItem(root, "status");
            auto message = cJSON_GetObjectItem(root, "message");
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(status) && cJSON_IsString(message) && cJSON_IsString(emotion)) {
                Alert(status->valuestring, message->valuestring, emotion->valuestring, Lang::Sounds::OGG_VIBRATION);
            } else {
                ESP_LOGW(TAG, "Alert command requires status, message and emotion");
            }
#if CONFIG_RECEIVE_CUSTOM_MESSAGE
        } else if (strcmp(type->valuestring, "custom") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            ESP_LOGI(TAG, "Received custom message: %s", cJSON_PrintUnformatted(root));
            if (cJSON_IsObject(payload)) {
                Schedule([this, display, payload_str = std::string(cJSON_PrintUnformatted(payload))]() {
                    display->SetChatMessage("system", payload_str.c_str());
                });
            } else {
                ESP_LOGW(TAG, "Invalid custom message format: missing payload");
            }
#endif
        } else {
            ESP_LOGW(TAG, "Unknown message type: %s", type->valuestring);
        }
    });
    
    protocol_->Start();
}

void Application::ShowActivationCode(const std::string& code, const std::string& message) {
    struct digit_sound {
        char digit;
        const std::string_view& sound;
    };
    static const std::array<digit_sound, 10> digit_sounds{{
        digit_sound{'0', Lang::Sounds::OGG_0},
        digit_sound{'1', Lang::Sounds::OGG_1}, 
        digit_sound{'2', Lang::Sounds::OGG_2},
        digit_sound{'3', Lang::Sounds::OGG_3},
        digit_sound{'4', Lang::Sounds::OGG_4},
        digit_sound{'5', Lang::Sounds::OGG_5},
        digit_sound{'6', Lang::Sounds::OGG_6},
        digit_sound{'7', Lang::Sounds::OGG_7},
        digit_sound{'8', Lang::Sounds::OGG_8},
        digit_sound{'9', Lang::Sounds::OGG_9}
    }};

    // This sentence uses 9KB of SRAM, so we need to wait for it to finish
    Alert(Lang::Strings::ACTIVATION, message.c_str(), "link", Lang::Sounds::OGG_ACTIVATION);

    for (const auto& digit : code) {
        auto it = std::find_if(digit_sounds.begin(), digit_sounds.end(),
            [digit](const digit_sound& ds) { return ds.digit == digit; });
        if (it != digit_sounds.end()) {
            audio_service_.PlaySound(it->sound);
        }
    }
}

void Application::Alert(const char* status, const char* message, const char* emotion, const std::string_view& sound) {
    ESP_LOGW(TAG, "Alert [%s] %s: %s", emotion, status, message);
    auto display = Board::GetInstance().GetDisplay();
    display->SetStatus(status);
    display->SetEmotion(emotion);
    display->SetChatMessage("system", message);
    if (!sound.empty()) {
        audio_service_.PlaySound(sound);
    }
}

void Application::DismissAlert() {
    if (GetDeviceState() == kDeviceStateIdle) {
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(Lang::Strings::STANDBY);
        display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
        display->SetChatMessage("system", "");
    }
}

void Application::ToggleChatState() {
    xEventGroupSetBits(event_group_, MAIN_EVENT_TOGGLE_CHAT);
}

void Application::StartListening() {
    xEventGroupSetBits(event_group_, MAIN_EVENT_START_LISTENING);
}

void Application::StopListening() {
    xEventGroupSetBits(event_group_, MAIN_EVENT_STOP_LISTENING);
}

void Application::HandleToggleChatEvent() {
    auto state = GetDeviceState();
    
    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    } else if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (state == kDeviceStateIdle) {
        bool permission_pending = false;
        {
            std::lock_guard<std::mutex> lock(permission_mutex_);
            permission_pending = permission_pending_;
        }
        permission_voice_only_.store(permission_pending);
        ListeningMode mode = permission_pending ? kListeningModeManualStop : GetDefaultListeningMode();
        if (permission_pending) {
            permission_voice_started_at_us_.store(esp_timer_get_time());
            permission_voice_reopen_count_.store(0);
            permission_voice_audio_ended_.store(false);
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus("權限語音");
            display->SetEmotion("atom_confirm");
            display->SetChatMessage("system", "請說 同意 / 拒絕");
        } else {
            permission_voice_suppress_until_us_.store(0);
        }
        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this, mode]() {
                ContinueOpenAudioChannel(mode);
            });
            return;
        }
        SetListeningMode(mode);
    } else if (state == kDeviceStateSpeaking || state == kDeviceStateListening ||
               state == kDeviceStateConnecting || state == kDeviceStateThinking) {
        CancelVadSilenceTimer();
        heard_voice_in_current_turn_ = false;
        permission_voice_only_.store(false);
        permission_voice_audio_ended_.store(false);
        if (state == kDeviceStateSpeaking) {
            AbortSpeaking(kAbortReasonNone);
        }
        audio_service_.EnableVoiceProcessing(false);
        audio_service_.ResetDecoder();
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel(false);
        }
        SetDeviceState(kDeviceStateIdle);
        auto display = Board::GetInstance().GetDisplay();
        display->SetChatMessage("system", "");
    }
}

void Application::ContinueOpenAudioChannel(ListeningMode mode) {
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    if (!protocol_->IsAudioChannelOpened()) {
        if (!protocol_->OpenAudioChannel()) {
            return;
        }
    }

    SetListeningMode(mode);
}

void Application::HandleStartListeningEvent() {
    auto state = GetDeviceState();
    
    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }
    
    if (state == kDeviceStateIdle) {
        bool permission_pending = false;
        {
            std::lock_guard<std::mutex> lock(permission_mutex_);
            permission_pending = permission_pending_;
        }
        permission_voice_only_.store(permission_pending);
        if (permission_pending) {
            permission_voice_started_at_us_.store(esp_timer_get_time());
            permission_voice_reopen_count_.store(0);
            permission_voice_audio_ended_.store(false);
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus("權限語音");
            display->SetEmotion("atom_confirm");
            display->SetChatMessage("system", "請說 同意 / 拒絕");
        } else {
            permission_voice_suppress_until_us_.store(0);
        }
        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this]() {
                ContinueOpenAudioChannel(kListeningModeManualStop);
            });
            return;
        }
        SetListeningMode(kListeningModeManualStop);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
        SetListeningMode(kListeningModeManualStop);
    }
}

void Application::HandleStopListeningEvent() {
    auto state = GetDeviceState();
    CancelVadSilenceTimer();
    heard_voice_in_current_turn_ = false;
    
    if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    } else if (state == kDeviceStateConnecting || state == kDeviceStateThinking) {
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel(false);
        }
        permission_voice_only_.store(false);
        audio_service_.EnableVoiceProcessing(false);
        audio_service_.ResetDecoder();
        SetDeviceState(kDeviceStateIdle);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel(false);
        }
        SetDeviceState(kDeviceStateIdle);
    } else if (state == kDeviceStateListening) {
        if (protocol_) {
            if (permission_voice_only_.load()) {
                const int64_t started_at = permission_voice_started_at_us_.load();
                const int64_t elapsed = esp_timer_get_time() - started_at;
                if (started_at > 0 && elapsed >= 0 && elapsed < kPermissionVoiceStopGuardUs) {
                    auto display = Board::GetInstance().GetDisplay();
                    display->SetStatus("權限語音");
                    display->SetEmotion("atom_confirm");
                    display->SetChatMessage("system", "請說 同意 / 拒絕");
                    return;
                }
            }
            if (permission_voice_only_.exchange(false)) {
                protocol_->CloseAudioChannel(false);
                SetDeviceState(kDeviceStateIdle);
                return;
            }
            protocol_->SendStopListening();
        }
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
        SetDeviceState(kDeviceStateThinking);
        if (!permission_voice_only_.load()) {
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus("思考中...");
            display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
            display->SetChatMessage("system", "");
        }
        return;
#else
        SetDeviceState(kDeviceStateIdle);
#endif
    }
}

void Application::HandleVadChangeEvent(bool speaking) {
    if (GetDeviceState() == kDeviceStateListening) {
        auto led = Board::GetInstance().GetLed();
        led->OnStateChanged();
    } else {
        CancelVadSilenceTimer();
        return;
    }

    if (permission_voice_only_.load()) {
        if (speaking) {
            heard_voice_in_current_turn_ = true;
            permission_voice_audio_ended_.store(false);
            CancelVadSilenceTimer();
            return;
        }
        if (heard_voice_in_current_turn_ && !permission_voice_audio_ended_.load()) {
            ArmVadSilenceTimer();
        }
        return;
    }

    if (listening_mode_ != kListeningModeAutoStop) {
        CancelVadSilenceTimer();
        return;
    }

    if (speaking) {
        heard_voice_in_current_turn_ = true;
        CancelVadSilenceTimer();
        return;
    }

    if (heard_voice_in_current_turn_) {
        ArmVadSilenceTimer();
    }
}

void Application::HandleVadSilenceTimeoutEvent() {
    if (permission_voice_only_.load()) {
        if (GetDeviceState() != kDeviceStateListening ||
            !heard_voice_in_current_turn_ ||
            audio_service_.IsVoiceDetected() ||
            permission_voice_audio_ended_.exchange(true)) {
            return;
        }

        ESP_LOGI(TAG, "Permission voice silence timeout; finalizing Gemini input");
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->SendStopListening();
        }
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus("權限語音");
        display->SetEmotion("atom_confirm");
        display->SetChatMessage("system", "正在識別");
        return;
    }

    if (GetDeviceState() != kDeviceStateListening ||
        listening_mode_ != kListeningModeAutoStop ||
        !heard_voice_in_current_turn_ ||
        audio_service_.IsVoiceDetected()) {
        return;
    }

    ESP_LOGI(TAG, "Local VAD silence timeout; stopping listening");
    HandleStopListeningEvent();
}

void Application::HandleWakeWordDetectedEvent() {
    if (!protocol_) {
        return;
    }

    WakeDisplayIfSleeping("wake_word");
    auto state = GetDeviceState();
    auto wake_word = audio_service_.GetLastWakeWord();
    ESP_LOGI(TAG, "Wake word detected: %s (state: %d)", wake_word.c_str(), (int)state);

    if (state == kDeviceStateIdle) {
        audio_service_.EncodeWakeWord();
        auto wake_word = audio_service_.GetLastWakeWord();

        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update),
            // then continue with OpenAudioChannel which may block for ~1 second
            Schedule([this, wake_word]() {
                ContinueWakeWordInvoke(wake_word);
            });
            return;
        }
        // Gemini Live stays connected in our build, so the wake path still
        // needs the connecting state before ContinueWakeWordInvoke().
        SetDeviceState(kDeviceStateConnecting);
        Schedule([this, wake_word]() {
            ContinueWakeWordInvoke(wake_word);
        });
    } else if (state == kDeviceStateSpeaking || state == kDeviceStateListening) {
        AbortSpeaking(kAbortReasonWakeWordDetected);
        // Clear send queue to avoid sending residues to server
        while (audio_service_.PopPacketFromSendQueue());

        if (state == kDeviceStateListening) {
            protocol_->SendStartListening(GetDefaultListeningMode());
            audio_service_.ResetDecoder();
            audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
            // Re-enable wake word detection as it was stopped by the detection itself
            audio_service_.EnableWakeWordDetection(true);
        } else {
            // Play popup sound and start listening again
            play_popup_on_listening_ = true;
            SetListeningMode(GetDefaultListeningMode());
        }
    } else if (state == kDeviceStateActivating) {
        // Restart the activation check if the wake word is detected during activation
        SetDeviceState(kDeviceStateIdle);
    }
}

void Application::ContinueWakeWordInvoke(const std::string& wake_word) {
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    if (!protocol_->IsAudioChannelOpened()) {
        if (!protocol_->OpenAudioChannel()) {
            audio_service_.EnableWakeWordDetection(true);
            return;
        }
    }

    ESP_LOGI(TAG, "Wake word detected: %s", wake_word.c_str());
#if CONFIG_SEND_WAKE_WORD_DATA
    // Encode and send the wake word data to the server
    while (auto packet = audio_service_.PopWakeWordPacket()) {
        protocol_->SendAudio(std::move(packet));
    }
    // Set the chat state to wake word detected
    protocol_->SendWakeWordDetected(wake_word);
    SetListeningMode(GetDefaultListeningMode());
#else
    // Do not play the popup after opening the microphone: on AtomS3R the speaker can
    // feed back into VAD and prematurely end the user's wake-word turn.
    play_popup_on_listening_ = false;
    auto_stop_min_listen_until_us_.store(esp_timer_get_time() + kWakeWordMinListenWindowUs);
    SetListeningMode(GetDefaultListeningMode());
#endif
}

void Application::HandleStateChangedEvent() {
    DeviceState new_state = state_machine_.GetState();
    clock_ticks_ = 0;
    idle_display_sleep_ticks_ = 0;
    if (new_state != kDeviceStateIdle) {
        WakeDisplayIfSleeping("state");
    }

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto led = board.GetLed();
    led->OnStateChanged();
    
    switch (new_state) {
        case kDeviceStateUnknown:
        case kDeviceStateIdle:
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
            board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
#endif
            display->SetStatus(Lang::Strings::STANDBY);
#if !CONFIG_USE_GEMINI_LIVE_PROTOCOL
            display->ClearChatMessages();  // Clear messages first
#else
            display->SetChatMessage("system", "");
#endif
            display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral"); // Then set emotion (wechat mode checks child count)
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(true);
            break;
        case kDeviceStateConnecting:
            if (permission_voice_only_.load()) {
                display->SetStatus("權限語音");
                display->SetEmotion("atom_confirm");
                display->SetChatMessage("system", "正在準備聆聽");
            } else {
                display->SetStatus(Lang::Strings::CONNECTING);
                display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
                display->SetChatMessage("system", "");
            }
            break;
        case kDeviceStateListening:
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
            board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
#endif
            if (permission_voice_only_.load()) {
                display->SetStatus("權限語音");
                display->SetEmotion("atom_confirm");
                display->SetChatMessage("system", "請說 同意 / 拒絕");
            } else {
                display->SetStatus(Lang::Strings::LISTENING);
                display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
            }

            // Make sure the audio processor is running
            if (play_popup_on_listening_ || !audio_service_.IsAudioProcessorRunning()) {
                // For auto mode, wait for playback queue to be empty before enabling voice processing
                // This prevents audio truncation when STOP arrives late due to network jitter
                if (listening_mode_ == kListeningModeAutoStop) {
                    audio_service_.WaitForPlaybackQueueEmpty();
                }
                
                // Send the start listening command
                protocol_->SendStartListening(listening_mode_);
                audio_service_.EnableVoiceProcessing(true);
            }

#ifdef CONFIG_WAKE_WORD_DETECTION_IN_LISTENING
            // Enable wake word detection in listening mode (configured via Kconfig)
            audio_service_.EnableWakeWordDetection(audio_service_.IsAfeWakeWord());
#else
            // Disable wake word detection in listening mode
            audio_service_.EnableWakeWordDetection(false);
#endif
            
            // Play popup sound after ResetDecoder (in EnableVoiceProcessing) has been called
            if (play_popup_on_listening_) {
                play_popup_on_listening_ = false;
                audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
            }
            break;
        case kDeviceStateThinking:
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
            board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
#endif
            display->SetStatus("思考中...");
            display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
            display->SetChatMessage("system", "");
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(true);
            break;
        case kDeviceStateSpeaking:
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
            board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
#endif
            display->SetStatus(Lang::Strings::SPEAKING);
            display->SetEmotion(yolo_mode_.load() ? "atom_yolo_talking" : "atom_talking");

            if (listening_mode_ != kListeningModeRealtime) {
                audio_service_.EnableVoiceProcessing(false);
                // Only AFE wake word can be detected in speaking mode
                audio_service_.EnableWakeWordDetection(audio_service_.IsAfeWakeWord());
            }
#if !CONFIG_USE_GEMINI_LIVE_PROTOCOL
            audio_service_.ResetDecoder();
#endif
            break;
        case kDeviceStateWifiConfiguring:
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(false);
            break;
        default:
            // Do nothing
            break;
    }
}

bool Application::WakeDisplayIfSleeping(const char* reason) {
    if (!display_sleeping_.load()) {
        return false;
    }

    idle_display_sleep_ticks_ = 0;
    display_sleeping_.store(false);
    last_display_wake_reason_.store(reason);
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetPowerSaveMode(false);
    }
    auto backlight = Board::GetInstance().GetBacklight();
    if (backlight != nullptr) {
        backlight->RestoreBrightnessImmediate();
    }
    ESP_LOGI(TAG, "Display woke from idle sleep: %s", reason);
    return true;
}

void Application::PutDisplayToSleep() {
    if (display_sleeping_.load()) {
        return;
    }

    display_sleeping_.store(true);
    auto backlight = Board::GetInstance().GetBacklight();
    if (backlight != nullptr) {
        backlight->SetBrightnessImmediate(0);
    }
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        display->SetPowerSaveMode(true);
    }
    ESP_LOGI(TAG, "Display entered idle sleep");
}

void Application::UpdateIdleDisplaySleep() {
    bool permission_pending = false;
    {
        std::lock_guard<std::mutex> lock(permission_mutex_);
        permission_pending = permission_pending_;
    }

    if (GetDeviceState() != kDeviceStateIdle || permission_pending) {
        idle_display_sleep_ticks_ = 0;
        WakeDisplayIfSleeping("non_idle");
        return;
    }

    if (display_sleeping_.load()) {
        return;
    }

    if (++idle_display_sleep_ticks_ >= kIdleDisplaySleepSeconds) {
        PutDisplayToSleep();
    }
}

void Application::Schedule(std::function<void()>&& callback) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        main_tasks_.push_back(std::move(callback));
    }
    xEventGroupSetBits(event_group_, MAIN_EVENT_SCHEDULE);
}

void Application::AbortSpeaking(AbortReason reason) {
    ESP_LOGI(TAG, "Abort speaking");
    aborted_ = true;
#if CONFIG_USE_GEMINI_LIVE_PROTOCOL
    audio_service_.EndStreamingPlayback();
#endif
    if (protocol_) {
        protocol_->SendAbortSpeaking(reason);
    }
}

void Application::SetListeningMode(ListeningMode mode) {
    CancelVadSilenceTimer();
    heard_voice_in_current_turn_ = false;
    listening_mode_ = mode;
    SetDeviceState(kDeviceStateListening);
}

ListeningMode Application::GetDefaultListeningMode() const {
    return aec_mode_ == kAecOff ? kListeningModeAutoStop : kListeningModeRealtime;
}

void Application::ArmVadSilenceTimer() {
    if (vad_silence_timer_handle_ == nullptr) {
        return;
    }

    esp_timer_stop(vad_silence_timer_handle_);
    int64_t timeout_us = permission_voice_only_.load() ? kPermissionVoiceSilenceUs : kVadLocalAutoStopSilenceUs;
    if (!permission_voice_only_.load()) {
        const int64_t min_listen_until = auto_stop_min_listen_until_us_.load();
        const int64_t now = esp_timer_get_time();
        if (min_listen_until > now) {
            timeout_us += min_listen_until - now;
        }
    }
    esp_timer_start_once(vad_silence_timer_handle_, timeout_us);
}

void Application::CancelVadSilenceTimer() {
    if (vad_silence_timer_handle_ == nullptr) {
        return;
    }

    esp_timer_stop(vad_silence_timer_handle_);
}

void Application::Reboot() {
    ESP_LOGI(TAG, "Rebooting...");
    // Disconnect the audio channel
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        protocol_->CloseAudioChannel();
    }
    protocol_.reset();
    audio_service_.Stop();

    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

bool Application::UpgradeFirmware(const std::string& url, const std::string& version) {
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();

    std::string upgrade_url = url;
    std::string version_info = version.empty() ? "(Manual upgrade)" : version;

    // Close audio channel if it's open
    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        ESP_LOGI(TAG, "Closing audio channel before firmware upgrade");
        protocol_->CloseAudioChannel();
    }
    ESP_LOGI(TAG, "Starting firmware upgrade from URL: %s", upgrade_url.c_str());

    Alert(Lang::Strings::OTA_UPGRADE, Lang::Strings::UPGRADING, "download", Lang::Sounds::OGG_UPGRADE);
    vTaskDelay(pdMS_TO_TICKS(3000));

    SetDeviceState(kDeviceStateUpgrading);

    std::string message = std::string(Lang::Strings::NEW_VERSION) + version_info;
    display->SetChatMessage("system", message.c_str());

    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    audio_service_.Stop();
    vTaskDelay(pdMS_TO_TICKS(1000));

    bool upgrade_success = Ota::Upgrade(upgrade_url, [this, display](int progress, size_t speed) {
        char buffer[32];
        snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
        Schedule([display, message = std::string(buffer)]() {
            display->SetChatMessage("system", message.c_str());
        });
    });

    if (!upgrade_success) {
        // Upgrade failed, restart audio service and continue running
        ESP_LOGE(TAG, "Firmware upgrade failed, restarting audio service and continuing operation...");
        audio_service_.Start(); // Restart audio service
        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER); // Restore power save level
        Alert(Lang::Strings::ERROR, Lang::Strings::UPGRADE_FAILED, "circle_xmark", Lang::Sounds::OGG_EXCLAMATION);
        vTaskDelay(pdMS_TO_TICKS(3000));
        return false;
    } else {
        // Upgrade success, reboot immediately
        ESP_LOGI(TAG, "Firmware upgrade successful, rebooting...");
        display->SetChatMessage("system", "升級成功，正在重啟...");
        vTaskDelay(pdMS_TO_TICKS(1000)); // Brief pause to show message
        Reboot();
        return true;
    }
}

void Application::WakeWordInvoke(const std::string& wake_word) {
    if (!protocol_) {
        return;
    }

    auto state = GetDeviceState();
    
    if (state == kDeviceStateIdle) {
        audio_service_.EncodeWakeWord();

        if (!protocol_->IsAudioChannelOpened()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this, wake_word]() {
                ContinueWakeWordInvoke(wake_word);
            });
            return;
        }
        SetDeviceState(kDeviceStateConnecting);
        Schedule([this, wake_word]() {
            ContinueWakeWordInvoke(wake_word);
        });
    } else if (state == kDeviceStateSpeaking) {
        Schedule([this]() {
            AbortSpeaking(kAbortReasonNone);
        });
    } else if (state == kDeviceStateListening) {   
        Schedule([this]() {
            if (protocol_) {
                protocol_->CloseAudioChannel();
            }
        });
    }
}

bool Application::CanEnterSleepMode() {
    if (GetDeviceState() != kDeviceStateIdle) {
        return false;
    }

    if (protocol_ && protocol_->IsAudioChannelOpened()) {
        return false;
    }

    if (!audio_service_.IsIdle()) {
        return false;
    }

    // Now it is safe to enter sleep mode
    return true;
}

void Application::RegisterMcpBroadcastCallback(std::function<void(const std::string&)> callback) {
    mcp_broadcast_callback_ = std::move(callback);
}

void Application::SendMcpMessage(const std::string& payload) {
    // Always schedule to run in main task for thread safety
    Schedule([this, payload](){ 
        if (protocol_) {
            protocol_->SendMcpMessage(payload);
        }
        if (mcp_broadcast_callback_) {
            mcp_broadcast_callback_(payload);
        }
    });
}

void Application::SetAecMode(AecMode mode) {
    aec_mode_ = mode;
    Schedule([this]() {
        auto& board = Board::GetInstance();
        auto display = board.GetDisplay();
        switch (aec_mode_) {
        case kAecOff:
            audio_service_.EnableDeviceAec(false);
            display->ShowNotification(Lang::Strings::RTC_MODE_OFF);
            break;
        case kAecOnServerSide:
            audio_service_.EnableDeviceAec(false);
            display->ShowNotification(Lang::Strings::RTC_MODE_ON);
            break;
        case kAecOnDeviceSide:
            audio_service_.EnableDeviceAec(true);
            display->ShowNotification(Lang::Strings::RTC_MODE_ON);
            break;
        }

        // If the AEC mode is changed, close the audio channel
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel();
        }
    });
}

void Application::PlaySound(const std::string_view& sound) {
    audio_service_.PlaySound(sound);
}

void Application::SetYoloMode(bool enabled) {
    yolo_mode_.store(enabled);
    Schedule([this, enabled]() {
        WakeDisplayIfSleeping("yolo");
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(enabled ? "" : Lang::Strings::STANDBY);
        display->SetEmotion(enabled ? "atom_yolo" : "neutral");
        display->SetChatMessage("system", "");
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
    });
}

void Application::NotifyPermissionRequired(const std::string& message) {
    {
        std::lock_guard<std::mutex> lock(permission_mutex_);
        permission_pending_ = true;
        permission_decision_.clear();
        permission_message_ = message;
    }

    Schedule([this, message]() {
        WakeDisplayIfSleeping("permission");
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus("Claude");
        display->SetEmotion("atom_confirm");
        display->SetChatMessage("system", message.c_str());
        audio_service_.PlayPermissionMelody();
    });
}

void Application::GetPermissionDecisionState(bool& pending, std::string& decision, std::string& message) {
    std::lock_guard<std::mutex> lock(permission_mutex_);
    pending = permission_pending_;
    decision = permission_decision_;
    message = permission_message_;
}

void Application::ClearPermissionDecision() {
    std::lock_guard<std::mutex> lock(permission_mutex_);
    permission_pending_ = false;
    permission_decision_.clear();
    permission_message_.clear();
}

void Application::SetPermissionDecision(const std::string& decision, const char* status, const char* message, const char* emotion) {
    {
        std::lock_guard<std::mutex> lock(permission_mutex_);
        if (!permission_pending_ && permission_decision_.empty()) {
            return;
        }
        permission_pending_ = false;
        permission_decision_ = decision;
    }

    if (decision == "auto_allow") {
        yolo_mode_.store(true);
    }

    permission_voice_suppress_until_us_.store(esp_timer_get_time() + kPermissionVoiceSuppressUs);
    const bool should_close_permission_voice = permission_voice_only_.exchange(false);
    permission_voice_audio_ended_.store(false);
    Schedule([this, status_text = std::string(status), message_text = std::string(message), emotion_text = std::string(emotion),
              should_close_permission_voice]() {
        if (should_close_permission_voice) {
            CancelVadSilenceTimer();
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.ResetDecoder();
            if (protocol_ && protocol_->IsAudioChannelOpened()) {
                protocol_->CloseAudioChannel(false);
            }
            SetDeviceState(kDeviceStateIdle);
        }
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(status_text.c_str());
        display->SetEmotion(emotion_text.c_str());
        display->SetChatMessage("system", message_text.c_str());
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
    });
}

bool Application::HandlePermissionVoiceCommand(const std::string& text) {
    bool pending = false;
    {
        std::lock_guard<std::mutex> lock(permission_mutex_);
        pending = permission_pending_;
    }
    const bool permission_context = pending || permission_voice_only_.load();
    const std::string compact_text = CleanPermissionText(text);

    const bool yolo_off = TextContainsAny(compact_text, {
        "手动确认", "手動確認", "手动处理", "手動處理",
        "手动模式", "手動模式", "回到手动", "回到手動", "切回手动", "切回手動",
        "进入手动", "進入手動", "改成手动", "改成手動", "普通模式", "一般模式",
        "关闭自动同意", "關閉自動同意", "取消自动同意", "取消自動同意",
        "不要自动同意", "不要自動同意", "退出自动同意", "退出自動同意",
        "关闭YOLO", "关闭yolo", "退出YOLO", "退出yolo",
        "手動モード", "手動確認", "手動で確認", "通常モード",
        "手動に戻して", "手動に戻す", "自動をやめて", "自動承認をやめて",
        "自動許可をやめて", "オートをやめて", "オートオフ", "YOLOオフ",
        "マニュアルモード", "マニュアルにして", "アナログモード", "アナログにして",
        "人手確認", "人工確認", "返手動", "切返手動", "轉返手動",
        "關自動", "關閉自動", "取消自動", "唔好自動", "正常模式",
        "關YOLO", "關yolo", "熄YOLO", "熄yolo",
        "manual", "manualconfirm", "yolooff"
    });
    const bool explicit_yolo_on = TextContainsAny(compact_text, {
        "自动同意", "开启自动同意", "打开自动同意", "进入自动同意",
        "启用自动同意", "自動同意", "開啟自動同意", "打開自動同意",
        "自动允许", "自動允許", "自动批准", "自动通过", "自動通過",
        "自动模式", "自動模式", "开启自动模式", "開啟自動模式",
        "打开自动模式", "打開自動模式", "进入自动模式", "進入自動模式",
        "切到自动模式", "切到自動模式",
        "进入YOLO", "进入yolo", "开启YOLO", "开启yolo", "打开YOLO", "打开yolo",
        "自動モード", "自動承認", "自動許可", "自動で許可", "自動で承認",
        "全部許可", "全部承認", "オートモード", "オート", "オートにして",
        "オートで", "オート許可", "オート承認", "YOLOモード",
        "開自動", "開啟自動", "開自動模式", "開自動同意", "開自動允許",
        "全部同意", "全部允許", "自動批准", "自動通過", "唔使問",
        "不用確認", "唔使確認", "幫我自動同意", "開YOLO", "開yolo",
        "YOLO模式", "yolo模式", "autoallow", "autoapprove", "automaticallow"
    });
    const bool yolo_on = explicit_yolo_on || (permission_context && TextContainsAny(compact_text, {
        "自动", "自動", "AUTO", "auto", "yolo", "YOLO"
    }));

    if (yolo_off) {
        yolo_mode_.store(false);
        if (pending) {
            SetPermissionDecision("manual", "手動確認", "已交給電腦手動處理", "neutral");
        } else {
            SetYoloMode(false);
        }
        return true;
    }

    if (yolo_on) {
        yolo_mode_.store(true);
        if (pending) {
            SetPermissionDecision("auto_allow", "自動同意", "已傳送到電腦", "atom_yolo");
        } else {
            SetYoloMode(true);
        }
        return true;
    }

    if (!permission_context && TextContainsAny(compact_text, {
        "退下", "退下吧", "退下啦", "停止聊天", "停止聆聽", "不用了", "夠了",
        "拜拜", "掰掰", "再見", "回待命",
        "バイバイ", "ばいばい", "さようなら", "もういい", "終了", "待機して",
        "返去待命", "唔使啦", "夠喇", "拜拜啦",
        "byebye", "bye", "goodbye", "standby", "stoplistening"
    })) {
        Schedule([this]() {
            CancelVadSilenceTimer();
            permission_voice_only_.store(false);
            permission_voice_audio_ended_.store(false);
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.ResetDecoder();
            if (protocol_ && protocol_->IsAudioChannelOpened()) {
                protocol_->CloseAudioChannel(false);
            }
            SetDeviceState(kDeviceStateIdle);
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus(Lang::Strings::STANDBY);
            display->SetEmotion(yolo_mode_.load() ? "atom_yolo" : "neutral");
            display->SetChatMessage("system", "");
            audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
        });
        return true;
    }

    if (!pending) {
        return false;
    }

    const bool explicit_deny = TextContainsAny(compact_text, {
        "拒绝", "拒絕", "拒否", "驳回", "駁回", "取消",
        "ダメ", "だめ", "駄目", "やめて", "やめる", "許可しない",
        "承認しない", "実行しない", "キャンセル", "中止", "却下",
        "唔得", "唔好", "唔准", "唔可以", "唔允許", "取消", "咪做",
        "唔好做", "停", "停低",
        "deny", "denied"
    });
    const bool ambiguous_negative = TextContainsAny(compact_text, {
        "不同意", "不允许", "不允許", "不可以", "不行", "不要",
        "不批准", "不通过", "不通過",
        "許可しない", "承認しない", "実行しない",
        "唔得", "唔好", "唔准", "唔可以", "唔允許",
        "donotallow", "don'tallow", "dontallow"
    });

    if (explicit_deny) {
        SetPermissionDecision("deny", "已拒絕", "已傳送到電腦", "neutral");
        return true;
    }

    if (TextContainsAny(text, {
        "始终允许", "始終允許", "总是允许", "總是允許",
        "一直允许", "一直允許", "永久允许", "永久允許",
        "常に許可", "常に承認", "いつも許可", "いつも承認",
        "次次都允許", "次次都同意", "以後都同意", "以後都允許",
        "always allow", "always approve"
    })) {
        SetPermissionDecision("allow_always", "始終允許", "已傳送到電腦", "neutral");
        return true;
    }

    if (!ambiguous_negative && TextContainsAny(compact_text, {
        "同意", "同一", "同义", "同義", "统一", "統一", "通义", "通義", "通意",
        "可以执行", "可以執行", "允许执行", "允許執行", "可以运行", "可以運行",
        "允许运行", "允許運行", "继续执行", "繼續執行",
        "允许", "允許", "确认", "確認", "可以", "好的", "好", "行",
        "批准", "准", "通过", "通過", "放行", "执行", "執行", "继续", "繼續",
        "許可", "許可する", "承認", "承認する", "はい", "いいよ", "大丈夫",
        "実行して", "実行していい", "許可して", "承認して", "オッケー",
        "得", "得喇", "得啦", "好呀", "好啊", "准", "畀佢做", "畀佢執行",
        "做啦", "照做", "去馬", "allow", "approve", "approved", "yes", "ok", "okay"
    })) {
        SetPermissionDecision("allow_once", "已同意", "已傳送到電腦", "neutral");
        return true;
    }

    if (permission_voice_only_.load()) {
        Schedule([recognized_text = text]() {
            auto display = Board::GetInstance().GetDisplay();
            display->SetStatus("權限語音");
            display->SetEmotion("atom_confirm");
            std::string message = "沒聽清: ";
            message += recognized_text;
            display->SetChatMessage("system", message.c_str());
        });
        return true;
    }

    return false;
}

void Application::ShowControlMessage(const std::string& title, const std::string& message, const std::string& emotion, bool play_sound) {
    Schedule([this, title, message, emotion, play_sound]() {
        WakeDisplayIfSleeping("control");
        auto display = Board::GetInstance().GetDisplay();
        if (!title.empty()) {
            display->SetStatus(title.c_str());
        }
        if (!emotion.empty()) {
            display->SetEmotion(emotion.c_str());
        }
        if (!message.empty()) {
            display->SetChatMessage("system", message.c_str());
        }
        if (play_sound) {
            audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
        }
    });
}

void Application::ResetProtocol() {
    Schedule([this]() {
        // Close audio channel if opened
        if (protocol_ && protocol_->IsAudioChannelOpened()) {
            protocol_->CloseAudioChannel();
        }
        // Reset protocol
        protocol_.reset();
    });
}

