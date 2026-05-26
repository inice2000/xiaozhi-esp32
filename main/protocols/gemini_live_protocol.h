#ifndef _GEMINI_LIVE_PROTOCOL_H_
#define _GEMINI_LIVE_PROTOCOL_H_

#include "protocol.h"

#include <web_socket.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <esp_timer.h>

#define GEMINI_LIVE_SETUP_COMPLETE_EVENT (1 << 0)

class GeminiLiveProtocol : public Protocol {
public:
    GeminiLiveProtocol();
    ~GeminiLiveProtocol();

    bool Start() override;
    bool SendAudio(std::unique_ptr<AudioStreamPacket> packet) override;
    bool OpenAudioChannel() override;
    void CloseAudioChannel(bool send_goodbye = true) override;
    bool IsAudioChannelOpened() const override;

    void SendStartListening(ListeningMode mode) override;
    void SendStopListening() override;
    void SendAbortSpeaking(AbortReason reason) override;

private:
    EventGroupHandle_t event_group_handle_;
    std::unique_ptr<WebSocket> websocket_;
    uint32_t sent_audio_packets_ = 0;
    uint32_t received_audio_packets_ = 0;
    std::vector<uint8_t> output_pcm_buffer_;
    std::string input_transcript_;
    std::string output_transcript_;
    std::vector<std::string> subtitle_pages_;
    size_t subtitle_page_index_ = 0;
    size_t subtitle_source_offset_ = 0;
    uint32_t subtitle_interval_ms_ = 900;
    uint32_t emitted_audio_ms_ = 0;
    int64_t first_audio_emit_ms_ = 0;
    bool tts_started_ = false;
    bool output_audio_started_ = false;
    std::chrono::steady_clock::time_point last_transcript_emit_time_;
    esp_timer_handle_t subtitle_timer_ = nullptr;
    esp_timer_handle_t tts_stop_timer_ = nullptr;

    bool SendText(const std::string& text) override;
    std::string BuildSetupMessage() const;
    void HandleIncomingText(const char* data, size_t len);
    void EmitXiaozhiJson(const char* json);
    void EmitInputTranscript();
    void EnsureTtsStarted();
    void QueueOutputPcm(std::vector<uint8_t>&& pcm);
    void FlushOutputPcm(bool force);
    void EmitAssistantTranscript(bool force);
    void StopPlaybackTimers();
    void QueueSubtitlePages(uint32_t audio_duration_ms, bool force);
    void EmitSubtitlePage();
    uint32_t PendingSubtitleDurationMs() const;
    void ScheduleTtsStop(uint32_t delay_ms);
};

#endif
