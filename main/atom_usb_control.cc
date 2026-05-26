#include "atom_usb_control.h"

#include "application.h"

#include <driver/usb_serial_jtag.h>
#include <esp_log.h>
#include <sdkconfig.h>

#include <cstring>
#include <string>

namespace {
constexpr const char* TAG = "AtomUsbControl";
constexpr TickType_t kReadWaitTicks = pdMS_TO_TICKS(100);
constexpr TickType_t kDecisionPollTicks = pdMS_TO_TICKS(100);
constexpr TickType_t kPermissionTimeoutTicks = pdMS_TO_TICKS(120000);

bool StartsWith(const std::string& text, const char* prefix) {
    return text.rfind(prefix, 0) == 0;
}

std::string Trim(std::string value) {
    while (!value.empty() && (value.back() == '\r' || value.back() == '\n' ||
                             value.back() == ' ' || value.back() == '\t')) {
        value.pop_back();
    }
    size_t start = 0;
    while (start < value.size() && (value[start] == ' ' || value[start] == '\t')) {
        ++start;
    }
    if (start > 0) {
        value.erase(0, start);
    }
    return value;
}

std::string TakeToken(std::string& value) {
    value = Trim(value);
    const auto split = value.find(' ');
    if (split == std::string::npos) {
        std::string token = value;
        value.clear();
        return token;
    }
    std::string token = value.substr(0, split);
    value.erase(0, split + 1);
    value = Trim(value);
    return token;
}
}  // namespace

AtomUsbControl::AtomUsbControl() = default;

AtomUsbControl::~AtomUsbControl() {
    Stop();
}

bool AtomUsbControl::Start() {
    if (running_.load()) {
        return true;
    }

    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        config.rx_buffer_size = 1024;
        config.tx_buffer_size = 1024;
        esp_err_t err = usb_serial_jtag_driver_install(&config);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Failed to install USB Serial/JTAG driver: %s", esp_err_to_name(err));
            return false;
        }
    }

    running_.store(true);
    if (xTaskCreate(TaskEntry, "atom_usb_ctl", 4096, this, 4, &task_handle_) != pdPASS) {
        running_.store(false);
        task_handle_ = nullptr;
        ESP_LOGW(TAG, "Failed to create USB control task");
        return false;
    }

    ESP_LOGI(TAG, "USB control channel started");
    return true;
}

void AtomUsbControl::Stop() {
    running_.store(false);
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
        task_handle_ = nullptr;
    }
}

void AtomUsbControl::TaskEntry(void* arg) {
    static_cast<AtomUsbControl*>(arg)->TaskLoop();
}

void AtomUsbControl::TaskLoop() {
    WriteLine("ATOMUSB READY atoms3r");

    uint8_t buffer[96];
    while (running_.load()) {
        const int read = usb_serial_jtag_read_bytes(buffer, sizeof(buffer), kReadWaitTicks);
        if (read <= 0) {
            continue;
        }

        for (int i = 0; i < read; ++i) {
            const char ch = static_cast<char>(buffer[i]);
            if (ch == '\n' || ch == '\r') {
                const std::string line = Trim(line_buffer_);
                line_buffer_.clear();
                if (!line.empty()) {
                    HandleLine(line);
                }
                continue;
            }

            if (line_buffer_.size() < 512) {
                line_buffer_.push_back(ch);
            } else {
                line_buffer_.clear();
            }
        }
    }
}

void AtomUsbControl::HandleLine(const std::string& raw_line) {
    if (!StartsWith(raw_line, "ATOMUSB ")) {
        return;
    }

    std::string rest = raw_line.substr(strlen("ATOMUSB "));
    const std::string command = TakeToken(rest);
    const std::string nonce = TakeToken(rest);
    auto& app = Application::GetInstance();

    if (command == "PING") {
        WriteLine("ATOMUSB PONG " + nonce + " atoms3r-echo-base");
        return;
    }

    if (command == "STATE") {
        bool pending = false;
        std::string decision;
        std::string message;
        app.GetPermissionDecisionState(pending, decision, message);
        std::string line = "ATOMUSB STATE " + nonce;
        line += app.IsYoloMode() ? " yolo=1" : " yolo=0";
        line += app.IsDisplaySleeping() ? " display_sleeping=1" : " display_sleeping=0";
        line += " device_state=" + std::to_string(static_cast<int>(app.GetDeviceState()));
        line += " idle_ticks=" + std::to_string(app.GetIdleDisplaySleepTicks());
        line += " wake_reason=";
        line += app.GetLastDisplayWakeReason();
        line += pending ? " pending=1" : " pending=0";
        line += " decision=" + decision;
        WriteLine(line);
        return;
    }

    if (command == "MODE") {
        const bool yolo = rest.find("yolo=1") != std::string::npos ||
                          rest.find("yolo=true") != std::string::npos ||
                          rest.find("auto") != std::string::npos;
        app.SetYoloMode(yolo);
        WriteLine(std::string("ATOMUSB OK ") + nonce + (yolo ? " yolo=1" : " yolo=0"));
        return;
    }

    if (command == "CLEAR") {
        app.ClearPermissionDecision();
        WriteLine("ATOMUSB OK " + nonce + " cleared=1");
        return;
    }

    if (command == "PERMISSION") {
        HandlePermission(nonce, rest.empty() ? "請確認權限" : rest);
        return;
    }

    WriteLine("ATOMUSB ERROR " + nonce + " unknown_command");
}

void AtomUsbControl::HandlePermission(const std::string& nonce, const std::string& message) {
    auto& app = Application::GetInstance();

    if (app.IsYoloMode()) {
        WriteLine("ATOMUSB DECISION " + nonce + " auto_allow");
        return;
    }

    app.ClearPermissionDecision();
    app.NotifyPermissionRequired(message);

    const TickType_t started = xTaskGetTickCount();
    while (running_.load() && (xTaskGetTickCount() - started) < kPermissionTimeoutTicks) {
        bool pending = false;
        std::string decision;
        std::string pending_message;
        app.GetPermissionDecisionState(pending, decision, pending_message);
        if (!decision.empty()) {
            WriteLine("ATOMUSB DECISION " + nonce + " " + decision);
            app.ClearPermissionDecision();
            app.ShowControlMessage("電腦已接收", "權限結果已套用",
                                   app.IsYoloMode() ? "atom_yolo" : "neutral", false);
            return;
        }
        vTaskDelay(kDecisionPollTicks);
    }

    app.ClearPermissionDecision();
    WriteLine("ATOMUSB TIMEOUT " + nonce);
}

void AtomUsbControl::WriteLine(const std::string& line) {
    const std::string payload = line + "\n";
    usb_serial_jtag_write_bytes(payload.data(), payload.size(), pdMS_TO_TICKS(100));
}
