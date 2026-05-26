#include "atom_control_server.h"

#include "application.h"
#include "assets/lang_config.h"
#include "board.h"

#include <esp_log.h>

#include <cstring>
#include <string>

namespace {
constexpr const char* TAG = "AtomControl";
constexpr size_t kQueryBufferSize = 384;
constexpr size_t kValueBufferSize = 256;

std::string JsonEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 8);
    for (char ch : text) {
        switch (ch) {
            case '\\':
                out += "\\\\";
                break;
            case '"':
                out += "\\\"";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                out += ch;
                break;
        }
    }
    return out;
}

int HexToInt(char ch) {
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return ch - 'a' + 10;
    }
    if (ch >= 'A' && ch <= 'F') {
        return ch - 'A' + 10;
    }
    return -1;
}

std::string UrlDecode(const char* value) {
    std::string out;
    for (size_t i = 0; value[i] != '\0'; ++i) {
        if (value[i] == '+') {
            out.push_back(' ');
            continue;
        }
        if (value[i] == '%' && value[i + 1] != '\0' && value[i + 2] != '\0') {
            const int hi = HexToInt(value[i + 1]);
            const int lo = HexToInt(value[i + 2]);
            if (hi >= 0 && lo >= 0) {
                out.push_back(static_cast<char>((hi << 4) | lo));
                i += 2;
                continue;
            }
        }
        out.push_back(value[i]);
    }
    return out;
}

std::string GetQueryValue(httpd_req_t* req, const char* key, const char* fallback = "") {
    char query[kQueryBufferSize] = {};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        return fallback;
    }

    char value[kValueBufferSize] = {};
    if (httpd_query_key_value(query, key, value, sizeof(value)) != ESP_OK) {
        return fallback;
    }
    return UrlDecode(value);
}

bool IsTruthy(const std::string& value) {
    return value == "1" || value == "true" || value == "on" || value == "yolo" || value == "auto";
}

void SendJson(httpd_req_t* req, const std::string& json) {
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, json.c_str(), json.size());
}

void SendOk(httpd_req_t* req, const std::string& extra = "") {
    std::string json = "{\"ok\":true";
    if (!extra.empty()) {
        json += ",";
        json += extra;
    }
    json += "}";
    SendJson(req, json);
}

}  // namespace

AtomControlServer* AtomControlServer::instance_ = nullptr;

AtomControlServer::AtomControlServer() {
    instance_ = this;
}

AtomControlServer::~AtomControlServer() {
    Stop();
    if (instance_ == this) {
        instance_ = nullptr;
    }
}

bool AtomControlServer::Start(int port) {
    if (server_handle_ != nullptr) {
        return true;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = port;
    config.ctrl_port = 32770;
    config.max_uri_handlers = 9;
    config.lru_purge_enable = true;

    if (httpd_start(&server_handle_, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP control server on port %d", port);
        return false;
    }

    httpd_uri_t state_uri = {
        .uri = "/state",
        .method = HTTP_GET,
        .handler = StateHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &state_uri);

    httpd_uri_t mode_uri = {
        .uri = "/mode",
        .method = HTTP_GET,
        .handler = ModeHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &mode_uri);

    httpd_uri_t notify_uri = {
        .uri = "/notify",
        .method = HTTP_GET,
        .handler = NotifyHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &notify_uri);

    httpd_uri_t permission_uri = {
        .uri = "/permission",
        .method = HTTP_GET,
        .handler = PermissionHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &permission_uri);

    httpd_uri_t say_uri = {
        .uri = "/say",
        .method = HTTP_GET,
        .handler = SayHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &say_uri);

    httpd_uri_t face_uri = {
        .uri = "/face",
        .method = HTTP_GET,
        .handler = FaceHandler,
        .user_ctx = nullptr,
    };
    httpd_register_uri_handler(server_handle_, &face_uri);

    ESP_LOGI(TAG, "HTTP control server started on port %d", port);
    return true;
}

void AtomControlServer::Stop() {
    if (server_handle_ != nullptr) {
        httpd_stop(server_handle_);
        server_handle_ = nullptr;
    }
}

esp_err_t AtomControlServer::StateHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    std::string json = "{\"ok\":true,\"yolo\":";
    json += app.IsYoloMode() ? "true" : "false";
    json += ",\"display_sleeping\":";
    json += app.IsDisplaySleeping() ? "true" : "false";
    json += ",\"device_state\":";
    json += std::to_string(static_cast<int>(app.GetDeviceState()));
    json += ",\"idle_display_sleep_ticks\":";
    json += std::to_string(app.GetIdleDisplaySleepTicks());
    json += ",\"last_display_wake_reason\":\"";
    json += JsonEscape(app.GetLastDisplayWakeReason());
    json += "\"";
    bool permission_pending = false;
    std::string permission_decision;
    std::string permission_message;
    app.GetPermissionDecisionState(permission_pending, permission_decision, permission_message);
    json += ",\"permission_pending\":";
    json += permission_pending ? "true" : "false";
    json += ",\"permission_decision\":\"";
    json += JsonEscape(permission_decision);
    json += "\"";
    json += ",\"board\":";
    json += Board::GetInstance().GetBoardJson();
    json += "}";
    SendJson(req, json);
    return ESP_OK;
}

esp_err_t AtomControlServer::ModeHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    const std::string yolo = GetQueryValue(req, "yolo");
    const std::string mode = GetQueryValue(req, "mode");
    const bool enabled = IsTruthy(yolo.empty() ? mode : yolo);

    app.SetYoloMode(enabled);

    std::string extra = "\"yolo\":";
    extra += enabled ? "true" : "false";
    SendOk(req, extra);
    return ESP_OK;
}

esp_err_t AtomControlServer::NotifyHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    const std::string type = GetQueryValue(req, "type", "confirm");
    std::string message = GetQueryValue(req, "message");
    if (message.empty()) {
        message = type == "confirm" ? "請確認權限" : "Atom 通知";
    }

    if (type == "confirm") {
        app.NotifyPermissionRequired(message);
    } else {
        app.ShowControlMessage("通知", message, "neutral", true);
    }

    SendOk(req, "\"type\":\"" + JsonEscape(type) + "\",\"message\":\"" + JsonEscape(message) + "\"");
    return ESP_OK;
}

esp_err_t AtomControlServer::PermissionHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    const std::string action = GetQueryValue(req, "action");
    bool previous_pending = false;
    std::string previous_decision;
    std::string previous_message;
    app.GetPermissionDecisionState(previous_pending, previous_decision, previous_message);

    if (action == "clear" || action == "cancel") {
        app.ClearPermissionDecision();
        if (action == "clear" && !previous_decision.empty()) {
            app.ShowControlMessage("電腦已接收", "權限結果已套用", app.IsYoloMode() ? "atom_yolo" : "neutral", false);
        }
    }

    bool pending = false;
    std::string decision;
    std::string message;
    app.GetPermissionDecisionState(pending, decision, message);

    std::string json = "{\"ok\":true,\"pending\":";
    json += pending ? "true" : "false";
    json += ",\"decision\":\"";
    json += JsonEscape(decision);
    json += "\",\"message\":\"";
    json += JsonEscape(message);
    json += "\",\"yolo\":";
    json += app.IsYoloMode() ? "true" : "false";
    json += "}";
    SendJson(req, json);
    return ESP_OK;
}

esp_err_t AtomControlServer::SayHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    std::string text = GetQueryValue(req, "text");
    if (text.empty()) {
        text = "請確認權限";
    }

    app.ShowControlMessage("Atom", text, "neutral", true);
    SendOk(req, "\"text\":\"" + JsonEscape(text) + "\"");
    return ESP_OK;
}

esp_err_t AtomControlServer::FaceHandler(httpd_req_t* req) {
    auto& app = Application::GetInstance();
    std::string emotion = GetQueryValue(req, "emotion", "neutral");
    std::string text = GetQueryValue(req, "text");

    app.ShowControlMessage("Atom", text, emotion, false);
    SendOk(req, "\"emotion\":\"" + JsonEscape(emotion) + "\"");
    return ESP_OK;
}
