#include "gemini_live_protocol.h"
#include "board.h"

#include <cJSON.h>
#include <esp_log.h>
#include <mbedtls/base64.h>
#include <cstring>
#include <string>

#include "assets/lang_config.h"

#define TAG "GeminiLive"

#ifndef CONFIG_GEMINI_LIVE_ENDPOINT
#define CONFIG_GEMINI_LIVE_ENDPOINT "wss://generativelanguage.googleapis.com/ws/google.ai.generativelanguage.v1beta.GenerativeService.BidiGenerateContent"
#endif

#ifndef CONFIG_GEMINI_LIVE_API_KEY
#define CONFIG_GEMINI_LIVE_API_KEY ""
#endif

#ifndef CONFIG_GEMINI_LIVE_MODEL
#define CONFIG_GEMINI_LIVE_MODEL "models/gemini-2.5-flash-native-audio-preview-12-2025"
#endif

#ifndef CONFIG_GEMINI_LIVE_VOICE
#define CONFIG_GEMINI_LIVE_VOICE "Leda"
#endif

#ifndef CONFIG_GEMINI_LIVE_SYSTEM_PROMPT
#define CONFIG_GEMINI_LIVE_SYSTEM_PROMPT "You are a tiny desktop robot assistant. Speak concise, friendly Chinese unless the user asks for another language."
#endif

#ifndef CONFIG_GEMINI_LIVE_CONNECT_ON_START
#define CONFIG_GEMINI_LIVE_CONNECT_ON_START 0
#endif

namespace {

constexpr int kGeminiOutputSampleRate = 24000;
constexpr size_t kGeminiOutputChunkMs = 120;
constexpr size_t kGeminiStrongBreakFlushMs = 1400;
constexpr size_t kGeminiSoftBreakFlushMs = 2200;
constexpr size_t kGeminiFallbackFlushMs = 3600;
constexpr size_t kGeminiStartupStrongBreakFlushMs = 650;
constexpr size_t kGeminiStartupSoftBreakFlushMs = 1150;
constexpr size_t kGeminiStartupFallbackFlushMs = 1800;
constexpr size_t kGeminiRefillFlushMs = 480;
constexpr size_t kGeminiOutputChunkBytes = kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiOutputChunkMs / 1000;
constexpr size_t kGeminiStrongBreakFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiStrongBreakFlushMs / 1000;
constexpr size_t kGeminiSoftBreakFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiSoftBreakFlushMs / 1000;
constexpr size_t kGeminiFallbackFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiFallbackFlushMs / 1000;
constexpr size_t kGeminiStartupStrongBreakFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiStartupStrongBreakFlushMs / 1000;
constexpr size_t kGeminiStartupSoftBreakFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiStartupSoftBreakFlushMs / 1000;
constexpr size_t kGeminiStartupFallbackFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiStartupFallbackFlushMs / 1000;
constexpr size_t kGeminiRefillFlushBytes =
    kGeminiOutputSampleRate * sizeof(int16_t) * kGeminiRefillFlushMs / 1000;
constexpr size_t kTranscriptTailCodepoints = 14;
constexpr size_t kSubtitlePageDisplayUnits = 12;
constexpr size_t kSubtitleMinDisplayUnits = 10;
constexpr uint32_t kSubtitleInitialDelayMs = 250;
constexpr uint32_t kSubtitleMinIntervalMs = 520;
constexpr uint32_t kSubtitleMaxIntervalMs = 1500;
constexpr auto kTranscriptMinUpdateInterval = std::chrono::milliseconds(650);

std::string HexPreview(const char* data, size_t len) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    const size_t preview_len = len < 64 ? len : 64;
    std::string out;
    out.reserve(preview_len * 3 + 16);

    for (size_t i = 0; i < preview_len; ++i) {
        if (i != 0) {
            out.push_back(' ');
        }
        const unsigned char byte = static_cast<unsigned char>(data[i]);
        out.push_back(kHex[byte >> 4]);
        out.push_back(kHex[byte & 0x0f]);
    }
    if (len > preview_len) {
        out += " ...";
    }
    return out;
}

std::string TextPreview(const char* data, size_t len) {
    const size_t preview_len = len < 320 ? len : 320;
    std::string out(data, data + preview_len);
    if (len > preview_len) {
        out += "...";
    }
    return out;
}

bool LooksLikeJson(const char* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (data[i] == ' ' || data[i] == '\r' || data[i] == '\n' || data[i] == '\t') {
            continue;
        }
        return data[i] == '{' || data[i] == '[';
    }
    return false;
}

bool ContainsAny(const std::string& text, size_t offset, const char* const* needles, size_t needle_count) {
    if (offset >= text.size()) {
        return false;
    }

    for (size_t i = 0; i < needle_count; ++i) {
        if (text.find(needles[i], offset) != std::string::npos) {
            return true;
        }
    }
    return false;
}

size_t Utf8CharLenAt(const std::string& text, size_t index) {
    unsigned char c = static_cast<unsigned char>(text[index]);
    size_t char_len = 1;
    if ((c & 0xe0) == 0xc0) {
        char_len = 2;
    } else if ((c & 0xf0) == 0xe0) {
        char_len = 3;
    } else if ((c & 0xf8) == 0xf0) {
        char_len = 4;
    }
    if (index + char_len > text.size()) {
        return 0;
    }
    return char_len;
}

size_t Utf8DisplayUnits(const std::string& text) {
    size_t units = 0;
    for (size_t i = 0; i < text.size();) {
        size_t char_len = Utf8CharLenAt(text, i);
        if (char_len == 0) {
            break;
        }
        units += char_len == 1 ? 1 : 2;
        i += char_len;
    }
    return units;
}

bool HasStrongBreakSince(const std::string& text, size_t offset) {
    static const char* const kStrongBreaks[] = {
        ".", "!", "?", ";", "\n",
        "\xE3\x80\x82",  // Chinese period
        "\xEF\xBC\x81",  // full-width exclamation mark
        "\xEF\xBC\x9F",  // full-width question mark
        "\xEF\xBC\x9B",  // full-width semicolon
    };
    return ContainsAny(text, offset, kStrongBreaks, sizeof(kStrongBreaks) / sizeof(kStrongBreaks[0]));
}

bool HasSoftBreakSince(const std::string& text, size_t offset) {
    static const char* const kSoftBreaks[] = {
        ",", ":",
        "\xEF\xBC\x8C",  // full-width comma
        "\xE3\x80\x81",  // ideographic comma
        "\xEF\xBC\x9A",  // full-width colon
    };
    return ContainsAny(text, offset, kSoftBreaks, sizeof(kSoftBreaks) / sizeof(kSoftBreaks[0]));
}

std::string Utf8Tail(const std::string& text, size_t max_codepoints) {
    size_t pos = text.size();
    size_t count = 0;
    while (pos > 0 && count < max_codepoints) {
        do {
            --pos;
        } while (pos > 0 && (static_cast<unsigned char>(text[pos]) & 0xc0) == 0x80);
        ++count;
    }
    if (pos == 0) {
        return text;
    }
    return text.substr(pos);
}

std::vector<std::string> SplitUtf8PagesByDisplayUnits(const std::string& text, size_t max_units) {
    std::vector<std::string> pages;
    std::string page;
    size_t units = 0;

    for (size_t i = 0; i < text.size();) {
        size_t char_len = Utf8CharLenAt(text, i);
        if (char_len == 0) {
            break;
        }
        const size_t char_units = char_len == 1 ? 1 : 2;

        if (units + char_units > max_units && !page.empty()) {
            pages.push_back(page);
            page.clear();
            units = 0;
        }
        page.append(text, i, char_len);
        i += char_len;
        units += char_units;
    }

    if (!page.empty()) {
        pages.push_back(page);
    }
    return pages;
}

uint32_t ClampSubtitleInterval(uint32_t audio_duration_ms, size_t page_count) {
    if (page_count == 0) {
        return 900;
    }
    uint32_t interval = audio_duration_ms / page_count;
    if (interval < kSubtitleMinIntervalMs) {
        interval = kSubtitleMinIntervalMs;
    } else if (interval > kSubtitleMaxIntervalMs) {
        interval = kSubtitleMaxIntervalMs;
    }
    return interval;
}

std::string Base64Encode(const uint8_t* data, size_t len) {
    size_t encoded_len = 0;
    mbedtls_base64_encode(nullptr, 0, &encoded_len, data, len);
    std::string encoded(encoded_len, '\0');
    size_t written = 0;
    int ret = mbedtls_base64_encode(reinterpret_cast<unsigned char*>(encoded.data()), encoded.size(), &written, data, len);
    if (ret != 0) {
        ESP_LOGE(TAG, "Failed to encode PCM as base64, ret=%d", ret);
        return "";
    }
    encoded.resize(written);
    return encoded;
}

bool Base64Decode(const char* data, std::vector<uint8_t>& decoded) {
    const size_t input_len = std::strlen(data);
    size_t decoded_len = 0;
    int ret = mbedtls_base64_decode(nullptr, 0, &decoded_len,
                                    reinterpret_cast<const unsigned char*>(data), input_len);
    if (ret != 0 && ret != MBEDTLS_ERR_BASE64_BUFFER_TOO_SMALL) {
        ESP_LOGE(TAG, "Failed to measure base64 data, ret=%d", ret);
        return false;
    }

    decoded.resize(decoded_len);
    ret = mbedtls_base64_decode(decoded.data(), decoded.size(), &decoded_len,
                                reinterpret_cast<const unsigned char*>(data), input_len);
    if (ret != 0) {
        ESP_LOGE(TAG, "Failed to decode base64 data, ret=%d", ret);
        decoded.clear();
        return false;
    }
    decoded.resize(decoded_len);
    return true;
}

}  // namespace

GeminiLiveProtocol::GeminiLiveProtocol() {
    event_group_handle_ = xEventGroupCreate();
    server_sample_rate_ = 24000;
    server_frame_duration_ = 60;

    esp_timer_create_args_t subtitle_timer_args = {
        .callback = [](void* arg) {
            static_cast<GeminiLiveProtocol*>(arg)->EmitSubtitlePage();
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "gemini_subtitle",
        .skip_unhandled_events = true,
    };
    esp_timer_create(&subtitle_timer_args, &subtitle_timer_);

    esp_timer_create_args_t tts_stop_timer_args = {
        .callback = [](void* arg) {
            static_cast<GeminiLiveProtocol*>(arg)->EmitXiaozhiJson("{\"type\":\"tts\",\"state\":\"stop\"}");
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "gemini_tts_stop",
        .skip_unhandled_events = true,
    };
    esp_timer_create(&tts_stop_timer_args, &tts_stop_timer_);

}

GeminiLiveProtocol::~GeminiLiveProtocol() {
    StopPlaybackTimers();
    if (subtitle_timer_ != nullptr) {
        esp_timer_delete(subtitle_timer_);
    }
    if (tts_stop_timer_ != nullptr) {
        esp_timer_delete(tts_stop_timer_);
    }
    websocket_.reset();
    if (event_group_handle_ != nullptr) {
        vEventGroupDelete(event_group_handle_);
    }
}

bool GeminiLiveProtocol::Start() {
#if CONFIG_GEMINI_LIVE_CONNECT_ON_START
    ESP_LOGI(TAG, "Opening Gemini Live channel on start");
    return OpenAudioChannel();
#else
    return true;
#endif
}

bool GeminiLiveProtocol::SendAudio(std::unique_ptr<AudioStreamPacket> packet) {
    if (websocket_ == nullptr || !websocket_->IsConnected()) {
        return false;
    }
    if (!packet->raw_pcm) {
        ESP_LOGW(TAG, "Dropping non-PCM audio packet for Gemini Live");
        return true;
    }

    const std::string encoded = Base64Encode(packet->payload.data(), packet->payload.size());
    if (encoded.empty()) {
        return false;
    }

    std::string message;
    message.reserve(encoded.size() + 96);
    message += "{\"realtimeInput\":{\"audio\":{\"data\":\"";
    message += encoded;
    message += "\",\"mimeType\":\"audio/pcm;rate=";
    message += std::to_string(packet->sample_rate);
    message += "\"}}}";
    const bool ok = SendText(message);
    if (ok) {
        ++sent_audio_packets_;
        if (sent_audio_packets_ == 1 || sent_audio_packets_ % 25 == 0) {
            ESP_LOGI(TAG, "Sent Gemini PCM audio packets: %lu", sent_audio_packets_);
        }
    }
    return ok;
}

bool GeminiLiveProtocol::SendText(const std::string& text) {
    if (websocket_ == nullptr || !websocket_->IsConnected()) {
        return false;
    }

    if (!websocket_->Send(text)) {
        ESP_LOGE(TAG, "Failed to send text");
        SetError(Lang::Strings::SERVER_ERROR);
        return false;
    }
    return true;
}

bool GeminiLiveProtocol::OpenAudioChannel() {
    if (IsAudioChannelOpened()) {
        return true;
    }

    const std::string api_key = CONFIG_GEMINI_LIVE_API_KEY;
    if (api_key.empty()) {
        ESP_LOGE(TAG, "Gemini API key is not configured");
        SetError("Gemini API key is not configured");
        return false;
    }

    error_occurred_ = false;
    xEventGroupClearBits(event_group_handle_, GEMINI_LIVE_SETUP_COMPLETE_EVENT);

    auto network = Board::GetInstance().GetNetwork();
    websocket_ = network->CreateWebSocket(1);
    if (websocket_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create websocket");
        return false;
    }

    websocket_->SetHeader("x-goog-api-key", api_key.c_str());
    websocket_->OnData([this](const char* data, size_t len, bool binary) {
        if (binary) {
            if (LooksLikeJson(data, len)) {
                const std::string text = TextPreview(data, len);
                ESP_LOGI(TAG, "Gemini binary JSON frame: %s", text.c_str());
                HandleIncomingText(data, len);
                last_incoming_time_ = std::chrono::steady_clock::now();
                return;
            }
            const std::string hex = HexPreview(data, len);
            ESP_LOGW(TAG, "Unexpected binary frame from Gemini Live: %u bytes, hex=%s", (unsigned)len, hex.c_str());
            return;
        }
        const std::string text = TextPreview(data, len);
        ESP_LOGI(TAG, "Gemini text frame: %s", text.c_str());
        HandleIncomingText(data, len);
        last_incoming_time_ = std::chrono::steady_clock::now();
    });

    websocket_->OnDisconnected([this]() {
        ESP_LOGI(TAG, "Gemini Live websocket disconnected");
        if (on_disconnected_ != nullptr) {
            on_disconnected_();
        }
        if (on_audio_channel_closed_ != nullptr) {
            on_audio_channel_closed_();
        }
    });

    websocket_->OnError([this](int error) {
        ESP_LOGE(TAG, "Gemini Live websocket error: %d", error);
        SetError(Lang::Strings::SERVER_ERROR);
    });

    ESP_LOGI(TAG, "Connecting to Gemini Live endpoint: %s", CONFIG_GEMINI_LIVE_ENDPOINT);
    if (!websocket_->Connect(CONFIG_GEMINI_LIVE_ENDPOINT)) {
        ESP_LOGE(TAG, "Failed to connect to Gemini Live, code=%d", websocket_->GetLastError());
        SetError(Lang::Strings::SERVER_NOT_CONNECTED);
        return false;
    }

    if (on_connected_ != nullptr) {
        on_connected_();
    }

    if (!SendText(BuildSetupMessage())) {
        return false;
    }

    EventBits_t bits = xEventGroupWaitBits(
        event_group_handle_,
        GEMINI_LIVE_SETUP_COMPLETE_EVENT,
        pdTRUE,
        pdFALSE,
        pdMS_TO_TICKS(10000)
    );
    if (!(bits & GEMINI_LIVE_SETUP_COMPLETE_EVENT)) {
        ESP_LOGE(TAG, "Timed out waiting for Gemini setupComplete");
        SetError(Lang::Strings::SERVER_TIMEOUT);
        return false;
    }

    if (on_audio_channel_opened_ != nullptr) {
        on_audio_channel_opened_();
    }
    EmitXiaozhiJson("{\"type\":\"stt\",\"text\":\"Gemini Live connected\"}");
    return true;
}

void GeminiLiveProtocol::CloseAudioChannel(bool send_goodbye) {
    (void)send_goodbye;
    StopPlaybackTimers();
    websocket_.reset();
    if (on_audio_channel_closed_ != nullptr) {
        on_audio_channel_closed_();
    }
}

bool GeminiLiveProtocol::IsAudioChannelOpened() const {
    return websocket_ != nullptr && websocket_->IsConnected() && !error_occurred_ && !IsTimeout();
}

void GeminiLiveProtocol::SendStartListening(ListeningMode mode) {
    (void)mode;
    StopPlaybackTimers();
    input_transcript_.clear();
    output_transcript_.clear();
    output_pcm_buffer_.clear();
    subtitle_pages_.clear();
    subtitle_page_index_ = 0;
    subtitle_source_offset_ = 0;
    emitted_audio_ms_ = 0;
    first_audio_emit_ms_ = 0;
    tts_started_ = false;
    output_audio_started_ = false;
    ESP_LOGI(TAG, "Listening started; Gemini PCM uplink active");
}

void GeminiLiveProtocol::SendStopListening() {
    ESP_LOGI(TAG, "Listening stopped");
    SendText("{\"realtimeInput\":{\"audioStreamEnd\":true}}");
}

void GeminiLiveProtocol::SendAbortSpeaking(AbortReason reason) {
    (void)reason;
    ESP_LOGI(TAG, "Abort speaking requested");
    output_pcm_buffer_.clear();
}

std::string GeminiLiveProtocol::BuildSetupMessage() const {
    cJSON* root = cJSON_CreateObject();
    cJSON* setup = cJSON_CreateObject();
    cJSON_AddStringToObject(setup, "model", CONFIG_GEMINI_LIVE_MODEL);

    cJSON* generation_config = cJSON_CreateObject();
    cJSON* response_modalities = cJSON_CreateArray();
    cJSON_AddItemToArray(response_modalities, cJSON_CreateString("AUDIO"));
    cJSON_AddItemToObject(generation_config, "responseModalities", response_modalities);

    cJSON* speech_config = cJSON_CreateObject();
    cJSON* voice_config = cJSON_CreateObject();
    cJSON* prebuilt_voice_config = cJSON_CreateObject();
    cJSON_AddStringToObject(prebuilt_voice_config, "voiceName", CONFIG_GEMINI_LIVE_VOICE);
    cJSON_AddItemToObject(voice_config, "prebuiltVoiceConfig", prebuilt_voice_config);
    cJSON_AddItemToObject(speech_config, "voiceConfig", voice_config);
    cJSON_AddItemToObject(generation_config, "speechConfig", speech_config);
    cJSON_AddItemToObject(setup, "generationConfig", generation_config);

    cJSON* system_instruction = cJSON_CreateObject();
    cJSON* parts = cJSON_CreateArray();
    cJSON* part = cJSON_CreateObject();
    cJSON_AddStringToObject(part, "text", CONFIG_GEMINI_LIVE_SYSTEM_PROMPT);
    cJSON_AddItemToArray(parts, part);
    cJSON_AddItemToObject(system_instruction, "parts", parts);
    cJSON_AddItemToObject(setup, "systemInstruction", system_instruction);
    cJSON_AddItemToObject(setup, "inputAudioTranscription", cJSON_CreateObject());
    cJSON_AddItemToObject(setup, "outputAudioTranscription", cJSON_CreateObject());

    cJSON_AddItemToObject(root, "setup", setup);

    char* json = cJSON_PrintUnformatted(root);
    std::string message(json);
    cJSON_free(json);
    cJSON_Delete(root);
    return message;
}

void GeminiLiveProtocol::HandleIncomingText(const char* data, size_t len) {
    cJSON* root = cJSON_ParseWithLength(data, len);
    if (root == nullptr) {
        ESP_LOGE(TAG, "Failed to parse Gemini message: %.*s", (int)len, data);
        return;
    }

    if (cJSON_GetObjectItem(root, "setupComplete") != nullptr) {
        ESP_LOGI(TAG, "Gemini Live setup complete");
        xEventGroupSetBits(event_group_handle_, GEMINI_LIVE_SETUP_COMPLETE_EVENT);
        cJSON_Delete(root);
        return;
    }

    cJSON* server_content = cJSON_GetObjectItem(root, "serverContent");
    if (cJSON_IsObject(server_content)) {
        cJSON* input_transcription = cJSON_GetObjectItem(server_content, "inputTranscription");
        cJSON* input_text = input_transcription ? cJSON_GetObjectItem(input_transcription, "text") : nullptr;
        if (cJSON_IsString(input_text)) {
            input_transcript_ += input_text->valuestring;
            ESP_LOGI(TAG, "Input transcript fragment: %s", input_text->valuestring);
            EmitInputTranscript();
        }

        cJSON* output_transcription = cJSON_GetObjectItem(server_content, "outputTranscription");
        cJSON* output_text = output_transcription ? cJSON_GetObjectItem(output_transcription, "text") : nullptr;
        if (cJSON_IsString(output_text)) {
            EnsureTtsStarted();
            output_transcript_ += output_text->valuestring;
        }

        cJSON* model_turn = cJSON_GetObjectItem(server_content, "modelTurn");
        cJSON* parts = model_turn ? cJSON_GetObjectItem(model_turn, "parts") : nullptr;
        if (cJSON_IsArray(parts)) {
            cJSON* part = nullptr;
            cJSON_ArrayForEach(part, parts) {
                cJSON* inline_data = cJSON_GetObjectItem(part, "inlineData");
                cJSON* data = inline_data ? cJSON_GetObjectItem(inline_data, "data") : nullptr;
                if (!cJSON_IsString(data)) {
                    continue;
                }

                std::vector<uint8_t> pcm;
                if (!Base64Decode(data->valuestring, pcm) || pcm.empty()) {
                    continue;
                }

                EnsureTtsStarted();
                QueueOutputPcm(std::move(pcm));
                FlushOutputPcm(false);
            }
        }

        if (cJSON_IsTrue(cJSON_GetObjectItem(server_content, "turnComplete")) ||
            cJSON_IsTrue(cJSON_GetObjectItem(server_content, "interrupted"))) {
            FlushOutputPcm(true);
            uint32_t remaining_audio_ms = emitted_audio_ms_;
            if (first_audio_emit_ms_ > 0) {
                int64_t elapsed_ms = esp_timer_get_time() / 1000 - first_audio_emit_ms_;
                remaining_audio_ms = elapsed_ms >= static_cast<int64_t>(emitted_audio_ms_)
                    ? 0
                    : emitted_audio_ms_ - static_cast<uint32_t>(elapsed_ms);
            }
            QueueSubtitlePages(remaining_audio_ms > 0 ? remaining_audio_ms : emitted_audio_ms_, true);
            uint32_t subtitle_duration_ms = PendingSubtitleDurationMs();
            uint32_t stop_delay_ms = remaining_audio_ms > subtitle_duration_ms
                ? remaining_audio_ms
                : subtitle_duration_ms;
            ScheduleTtsStop(stop_delay_ms + 200);
            tts_started_ = false;
        }
    }

    cJSON_Delete(root);
}

void GeminiLiveProtocol::EnsureTtsStarted() {
    if (tts_started_) {
        return;
    }
    tts_started_ = true;
    output_audio_started_ = false;
    output_transcript_.clear();
    output_pcm_buffer_.clear();
    subtitle_pages_.clear();
    subtitle_page_index_ = 0;
    subtitle_source_offset_ = 0;
    emitted_audio_ms_ = 0;
    first_audio_emit_ms_ = 0;
    last_transcript_emit_time_ = std::chrono::steady_clock::now() - kTranscriptMinUpdateInterval;
}

void GeminiLiveProtocol::QueueOutputPcm(std::vector<uint8_t>&& pcm) {
    output_pcm_buffer_.insert(output_pcm_buffer_.end(), pcm.begin(), pcm.end());
}

void GeminiLiveProtocol::FlushOutputPcm(bool force) {
    if (!force) {
        if (output_audio_started_) {
            if (output_pcm_buffer_.size() < kGeminiRefillFlushBytes) {
                return;
            }
        } else {
            const size_t strong_break_bytes = kGeminiStartupStrongBreakFlushBytes;
            const size_t soft_break_bytes = kGeminiStartupSoftBreakFlushBytes;
            const size_t fallback_bytes = kGeminiStartupFallbackFlushBytes;

            if (output_pcm_buffer_.size() < strong_break_bytes) {
                return;
            }

            bool has_strong_break = HasStrongBreakSince(output_transcript_, subtitle_source_offset_);
            bool has_soft_break = HasSoftBreakSince(output_transcript_, subtitle_source_offset_);
            if (!has_strong_break &&
                !(has_soft_break && output_pcm_buffer_.size() >= soft_break_bytes) &&
                output_pcm_buffer_.size() < fallback_bytes) {
                return;
            }
        }
    }

    if (output_pcm_buffer_.empty()) {
        return;
    }

    if (!output_audio_started_) {
        output_audio_started_ = true;
        first_audio_emit_ms_ = esp_timer_get_time() / 1000;
        ESP_LOGI(TAG, "Gemini output playback starts with %u buffered bytes", (unsigned)output_pcm_buffer_.size());
        EmitXiaozhiJson("{\"type\":\"tts\",\"state\":\"start\"}");
    }

    size_t bytes_to_flush = output_pcm_buffer_.size();
    bytes_to_flush &= ~(sizeof(int16_t) - 1);
    uint32_t segment_audio_ms = 0;

    while (bytes_to_flush >= sizeof(int16_t) && output_pcm_buffer_.size() >= sizeof(int16_t)) {
        size_t chunk_size = output_pcm_buffer_.size() >= kGeminiOutputChunkBytes
            ? kGeminiOutputChunkBytes
            : output_pcm_buffer_.size();
        if (chunk_size > bytes_to_flush) {
            chunk_size = bytes_to_flush;
        }
        chunk_size &= ~(sizeof(int16_t) - 1);
        if (chunk_size == 0) {
            break;
        }

        if (on_incoming_audio_ != nullptr) {
            auto packet = std::make_unique<AudioStreamPacket>();
            packet->sample_rate = kGeminiOutputSampleRate;
            packet->frame_duration = kGeminiOutputChunkMs;
            packet->timestamp = 0;
            packet->raw_pcm = true;
            packet->payload.assign(output_pcm_buffer_.begin(), output_pcm_buffer_.begin() + chunk_size);
            on_incoming_audio_(std::move(packet));
            ++received_audio_packets_;
            if (received_audio_packets_ == 1 || received_audio_packets_ % 25 == 0) {
                ESP_LOGI(TAG, "Received Gemini PCM audio packets: %lu", received_audio_packets_);
            }
        }
        output_pcm_buffer_.erase(output_pcm_buffer_.begin(), output_pcm_buffer_.begin() + chunk_size);
        bytes_to_flush -= chunk_size;
        uint32_t chunk_ms = static_cast<uint32_t>(
            chunk_size * 1000 / (kGeminiOutputSampleRate * sizeof(int16_t)));
        emitted_audio_ms_ += chunk_ms;
        segment_audio_ms += chunk_ms;
    }

    if (segment_audio_ms > 0) {
        QueueSubtitlePages(segment_audio_ms, force);
    }
}

void GeminiLiveProtocol::EmitAssistantTranscript(bool force) {
    if (output_transcript_.empty()) {
        return;
    }

    auto now = std::chrono::steady_clock::now();
    if (!force && now - last_transcript_emit_time_ < kTranscriptMinUpdateInterval) {
        return;
    }
    last_transcript_emit_time_ = now;

    std::string display_text = Utf8Tail(output_transcript_, kTranscriptTailCodepoints);

    cJSON* xz = cJSON_CreateObject();
    cJSON_AddStringToObject(xz, "type", "tts");
    cJSON_AddStringToObject(xz, "state", "sentence_start");
    cJSON_AddStringToObject(xz, "text", display_text.c_str());
    char* json = cJSON_PrintUnformatted(xz);
    EmitXiaozhiJson(json);
    cJSON_free(json);
    cJSON_Delete(xz);
}

void GeminiLiveProtocol::StopPlaybackTimers() {
    if (subtitle_timer_ != nullptr) {
        esp_timer_stop(subtitle_timer_);
    }
    if (tts_stop_timer_ != nullptr) {
        esp_timer_stop(tts_stop_timer_);
    }
}

void GeminiLiveProtocol::QueueSubtitlePages(uint32_t audio_duration_ms, bool force) {
    if (subtitle_source_offset_ >= output_transcript_.size()) {
        return;
    }

    std::string new_text = output_transcript_.substr(subtitle_source_offset_);
    if (!force &&
        Utf8DisplayUnits(new_text) < kSubtitleMinDisplayUnits &&
        !HasStrongBreakSince(output_transcript_, subtitle_source_offset_)) {
        return;
    }

    auto new_pages = SplitUtf8PagesByDisplayUnits(new_text, kSubtitlePageDisplayUnits);
    if (new_pages.empty()) {
        return;
    }

    bool was_empty = subtitle_page_index_ >= subtitle_pages_.size();
    subtitle_pages_.insert(subtitle_pages_.end(), new_pages.begin(), new_pages.end());
    subtitle_source_offset_ += new_text.size();
    subtitle_interval_ms_ = ClampSubtitleInterval(audio_duration_ms, new_pages.size());

    ESP_LOGI(TAG, "Queued Gemini subtitle pages: +%u, total=%u, interval=%lu ms",
             (unsigned)new_pages.size(), (unsigned)subtitle_pages_.size(), subtitle_interval_ms_);

    if (was_empty) {
        if (subtitle_timer_ != nullptr && !esp_timer_is_active(subtitle_timer_)) {
            esp_timer_start_once(subtitle_timer_, kSubtitleInitialDelayMs * 1000ULL);
        } else {
            EmitSubtitlePage();
        }
    } else if (subtitle_page_index_ < subtitle_pages_.size() && subtitle_timer_ != nullptr &&
               !esp_timer_is_active(subtitle_timer_)) {
        esp_timer_start_once(subtitle_timer_, subtitle_interval_ms_ * 1000ULL);
    }
}

void GeminiLiveProtocol::EmitSubtitlePage() {
    if (subtitle_page_index_ >= subtitle_pages_.size()) {
        if (subtitle_timer_ != nullptr) {
            esp_timer_stop(subtitle_timer_);
        }
        return;
    }

    const std::string& page = subtitle_pages_[subtitle_page_index_++];
    cJSON* xz = cJSON_CreateObject();
    cJSON_AddStringToObject(xz, "type", "tts");
    cJSON_AddStringToObject(xz, "state", "sentence_start");
    cJSON_AddStringToObject(xz, "text", page.c_str());
    char* json = cJSON_PrintUnformatted(xz);
    EmitXiaozhiJson(json);
    cJSON_free(json);
    cJSON_Delete(xz);

    if (subtitle_page_index_ < subtitle_pages_.size() && subtitle_timer_ != nullptr &&
        !esp_timer_is_active(subtitle_timer_)) {
        esp_timer_start_once(subtitle_timer_, subtitle_interval_ms_ * 1000ULL);
    }
}

uint32_t GeminiLiveProtocol::PendingSubtitleDurationMs() const {
    if (subtitle_page_index_ >= subtitle_pages_.size()) {
        return subtitle_pages_.empty() ? 0 : subtitle_interval_ms_;
    }
    return subtitle_interval_ms_ * static_cast<uint32_t>(subtitle_pages_.size() - subtitle_page_index_ + 1);
}

void GeminiLiveProtocol::ScheduleTtsStop(uint32_t delay_ms) {
    if (tts_stop_timer_ == nullptr) {
        EmitXiaozhiJson("{\"type\":\"tts\",\"state\":\"stop\"}");
        return;
    }

    esp_timer_stop(tts_stop_timer_);
    if (delay_ms < 100) {
        delay_ms = 100;
    }
    esp_timer_start_once(tts_stop_timer_, delay_ms * 1000ULL);
}

void GeminiLiveProtocol::EmitXiaozhiJson(const char* json) {
    if (on_incoming_json_ == nullptr) {
        return;
    }
    cJSON* root = cJSON_Parse(json);
    if (root == nullptr) {
        ESP_LOGE(TAG, "Failed to parse local XiaoZhi JSON: %s", json);
        return;
    }
    on_incoming_json_(root);
    cJSON_Delete(root);
}

void GeminiLiveProtocol::EmitInputTranscript() {
    if (input_transcript_.empty()) {
        return;
    }

    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "type", "stt");
    cJSON_AddStringToObject(root, "text", input_transcript_.c_str());
    char* json = cJSON_PrintUnformatted(root);
    if (json != nullptr) {
        EmitXiaozhiJson(json);
        cJSON_free(json);
    }
    cJSON_Delete(root);
}
