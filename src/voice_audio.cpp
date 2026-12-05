#include "voice_audio.h"
#include "bridge_config.h"
#include "mp3_stream.h"
#include "network.h"
#include "system_monitor.h"
#include "tls_roots.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <new>
#include <utility>
#include <HTTPClient.h>
#include <M5Cardputer.h>
#include <WiFiClientSecure.h>

namespace {

constexpr uint32_t ReadTimeoutMs = 5000;
constexpr size_t ChunkSamples = 1536;
constexpr size_t LiveVoiceChunkSamples = 3072;
constexpr size_t MeterSteps = 3;
constexpr uint8_t Channel = 0;
std::atomic<ReplyAudioState> state{ReplyAudioState::Idle};
std::atomic<bool> cancelled{false};
std::atomic<uint8_t> level{0};
char requestedId[17];
std::unique_ptr<uint8_t[]> liveRecording;
size_t liveRecordingSize = 0;
std::atomic<int> liveLastResult{-1};
std::atomic<uint32_t> liveLastGapCount{0};
std::atomic<uint32_t> liveLastMaxGap{0};
std::atomic<bool> liveLastFullyBuffered{false};
TaskHandle_t audioTask = nullptr;
bool readExact(WiFiClient& stream, uint8_t* bytes, size_t count) {
    uint32_t lastRead = millis();
    while (count && !cancelled.load()) {
        const int available = stream.available();
        const int got = available > 0 ? stream.read(bytes, std::min(count, size_t(available))) : 0;
        if (got > 0) {
            bytes += got;
            count -= got;
            lastRead = millis();
        } else if (!stream.connected() || millis() - lastRead >= ReadTimeoutMs) {
            return false;
        } else {
            delay(1);
        }
    }
    return count == 0;
}

uint32_t little32(const uint8_t* bytes) {
    return uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8)
        | (uint32_t(bytes[2]) << 16) | (uint32_t(bytes[3]) << 24);
}

struct PcmFormat {
    uint32_t rate = 0;
    uint32_t bytes = 0;
};

bool readWavHeader(WiFiClient& stream, PcmFormat& pcm, int contentLength) {
    uint8_t header[12];
    if (!readExact(stream, header, sizeof(header)) || memcmp(header, "RIFF", 4)
        || memcmp(header + 8, "WAVE", 4)) {
        return false;
    }
    const uint32_t riffSize = little32(header + 4);
    if (riffSize < 36 || (contentLength >= 0 && uint64_t(riffSize) + 8 > uint32_t(contentLength))) {
        return false;
    }
    uint32_t remaining = riffSize - 4;
    while (remaining >= 8 && readExact(stream, header, 8)) {
        remaining -= 8;
        const uint32_t size = little32(header + 4);
        if (uint64_t(size) + (size & 1) > remaining) {
            return false;
        }
        if (!memcmp(header, "data", 4)) {
            pcm.bytes = size;
            return pcm.rate != 0 && size != 0 && !(size & 1);
        }

        uint32_t skip = size + (size & 1);
        remaining -= skip;
        if (!memcmp(header, "fmt ", 4)) {
            uint8_t format[16];
            if (size < sizeof(format) || !readExact(stream, format, sizeof(format))
                || format[0] != 1 || format[1] != 0 || format[2] != 1 || format[3] != 0
                || format[12] != 2 || format[13] != 0 || format[14] != 16 || format[15] != 0) {
                return false;
            }
            pcm.rate = little32(format + 4);
            if (pcm.rate < 8000 || pcm.rate > 48000) {
                return false;
            }
            skip -= sizeof(format);
        }
        uint8_t scratch[128];
        while (skip) {
            const size_t amount = std::min<size_t>(skip, sizeof(scratch));
            if (!readExact(stream, scratch, amount)) {
                return false;
            }
            skip -= amount;
        }
    }
    return false;
}

int readPcm(WiFiClient& stream, uint8_t* buffer, size_t size) {
    const int available = stream.available();
    if (available > 0) {
        const int read = stream.read(buffer, std::min(size, size_t(available)));
        if (read > 0) {
            return read;
        }
    }
    return stream.connected() ? 0 : -1;
}

int readPcm(Mp3Stream& stream, uint8_t* buffer, size_t size) {
    return stream.read(buffer, size);
}

template <class AudioInput>
uint32_t inputProgress(const AudioInput&) {
    return 0;
}

uint32_t inputProgress(const Mp3Stream& input) {
    return input.receivedBytes();
}

class ReplyMp3Source : public Mp3Source {
public:
    bool begin(WiFiClient& response, int length) {
        if (length <= 0) {
            return false;
        }
        constexpr size_t FullReplyLimit = 48 * 1024;
        constexpr size_t StreamingPrefill = 24 * 1024;
        constexpr size_t MinimumPrefill = 8 * 1024;
        constexpr size_t PlaybackReserve = 32 * 1024;
        const size_t bytes = length;
        const size_t freeHeap = ESP.getFreeHeap();
        capacity = bytes <= FullReplyLimit && freeHeap >= bytes + PlaybackReserve
            ? bytes : std::min(bytes, StreamingPrefill);
        buffer.reset(new (std::nothrow) uint8_t[capacity]);
        const size_t fallback = std::min(bytes, MinimumPrefill);
        if (!buffer && fallback < capacity) {
            capacity = fallback;
            buffer.reset(new (std::nothrow) uint8_t[capacity]);
        }
        if (!buffer || !readExact(response, buffer.get(), capacity)) {
            return false;
        }
        stream = &response;
        buffered = capacity;
        remaining = bytes - capacity;
        return true;
    }

    bool fullyBuffered() const { return stream && remaining == 0; }

    void pump() {
        if (!remaining || buffered == capacity) {
            return;
        }
        const int available = stream->available();
        if (available <= 0) {
            return;
        }
        const size_t end = (position + buffered) % capacity;
        const size_t room = std::min(capacity - end, capacity - buffered);
        const int count = stream->read(buffer.get() + end, std::min({room, remaining, size_t(available)}));
        if (count > 0) {
            buffered += count;
            remaining -= count;
        }
    }

    int read(uint8_t* dest, size_t size) override {
        if (!buffered) {
            pump();
            if (!buffered) {
                return !remaining ? -1 : (stream->connected() ? 0 : -2);
            }
        }
        const size_t count = std::min({size, buffered, capacity - position});
        memcpy(dest, buffer.get() + position, count);
        position = (position + count) % capacity;
        buffered -= count;
        return count;
    }

private:
    std::unique_ptr<uint8_t[]> buffer;
    WiFiClient* stream = nullptr;
    size_t capacity = 0;
    size_t buffered = 0;
    size_t position = 0;
    size_t remaining = 0;
};

struct VoicePlaybackStats {
    explicit VoicePlaybackStats(ReplyMp3Source& source) : source(source) {}
    ReplyMp3Source& source;
    uint32_t gaps = 0;
    uint32_t longestGapMs = 0;
};

template <bool Streamed = false, class AudioInput>
bool streamPcm(AudioInput& stream, PcmFormat pcm, VoicePlaybackStats* voiceStats = nullptr) {
    auto& speaker = M5Cardputer.Speaker;
    const size_t blockSamples = voiceStats ? LiveVoiceChunkSamples : ChunkSamples;
    std::unique_ptr<int16_t[]> voiceBuffers(new (std::nothrow) int16_t[2 * blockSamples]);
    if (!voiceBuffers) {
        return false;
    }
    if (cancelled.load() || !speaker.begin()) {
        return false;
    }
    int16_t* pcmBuffers = voiceBuffers.get();
    uint8_t envelopes[2][MeterSteps]{};
    size_t sampleCounts[2]{};
    uint32_t queued = 0;
    uint32_t playing = UINT32_MAX;
    uint32_t playingSince = 0;
    uint32_t gapStarted = 0;
    uint32_t lastProgress = millis();
    uint32_t downloaded = inputProgress(stream);
    size_t filled = 0;
    bool ok = true;
    bool more = Streamed;
    while (!cancelled.load()) {
        if (voiceStats) {
            voiceStats->source.pump();
        }
        const size_t pending = speaker.isPlaying(Channel);
        if (pending && pending <= queued) {
            const uint32_t active = queued - pending;
            if (active != playing) {
                playing = active;
                playingSince = millis();
            }
            const size_t index = active % 2;
            const size_t elapsed = std::min<size_t>(sampleCounts[index], (millis() - playingSince) * pcm.rate / 1000);
            if (sampleCounts[index]) {
                const size_t step = std::min(MeterSteps - 1, elapsed * MeterSteps / sampleCounts[index]);
                level.store(envelopes[index][step]);
            }
        } else {
            if (voiceStats && queued && more && !gapStarted) {
                gapStarted = millis();
            }
            level.store(0);
            playing = UINT32_MAX;
            if (!pcm.bytes && !more) {
                break;
            }
        }

        if ((pcm.bytes || more) && pending < 2) {
            const size_t index = queued % 2;
            int16_t* const buffer = pcmBuffers + index * blockSamples;
            const size_t blockBytes = blockSamples * sizeof(int16_t);
            size_t want = Streamed ? blockBytes : std::min<size_t>(blockBytes, pcm.bytes);
            const uint32_t readStart = millis();
            const int got = readPcm(stream, reinterpret_cast<uint8_t*>(buffer) + filled, want - filled);
            const uint32_t received = inputProgress(stream);
            // A blocking network read accounts for its own timeout.
            if (millis() - readStart >= 500) {
                lastProgress = millis();
            }
            if (received != downloaded) {
                downloaded = received;
                lastProgress = millis();
            }
            if (got > 0) {
                filled += got;
                lastProgress = millis();
            } else if (Streamed && got == -1) {
                more = false;
                want = filled;
                lastProgress = millis();
            } else if (got < 0) {
                ok = false;
                break;
            }
            if (filled && filled == want) {
                const size_t count = filled / sizeof(int16_t);
                sampleCounts[index] = count;
                for (size_t step = 0; step < MeterSteps; ++step) {
                    const size_t first = step * count / MeterSteps;
                    const size_t end = (step + 1) * count / MeterSteps;
                    envelopes[index][step] = pcmLevel(buffer + first, end - first, 9000);
                }
                if (!speaker.playRaw(buffer, count, pcm.rate, false, 1, Channel)) {
                    ok = false;
                    break;
                }
                state.store(ReplyAudioState::Playing);
                if (gapStarted) {
                    const uint32_t gap = millis() - gapStarted;
                    if (gap >= 12) {
                        ++voiceStats->gaps;
                        voiceStats->longestGapMs = std::max(voiceStats->longestGapMs, gap);
                    }
                    gapStarted = 0;
                }
                ++queued;
                if (!Streamed) {
                    pcm.bytes -= filled;
                }
                filled = 0;
            }
            if (voiceStats && got > 0) {
                continue;
            }
        }
        if (millis() - lastProgress >= ReadTimeoutMs) {
            ok = false;
            break;
        }
        delay(2);
    }
    if (ok && !cancelled.load()) {
        // The last samples can still be in the I2S DMA queue after the slot is released.
        const auto config = speaker.config();
        const auto drainMs = config.dma_buf_count * config.dma_buf_len * 1000 / config.sample_rate + 1;
        const uint32_t start = millis();
        while (!cancelled.load() && millis() - start < drainMs) {
            delay(2);
        }
    }
    speaker.end();
    return ok && pcm.bytes == 0 && !cancelled.load();
}

bool playMp3(Mp3Stream& stream, VoicePlaybackStats& voiceStats) {
    uint8_t unused = 0;
    uint32_t lastProgress = millis();
    uint32_t bytes = 0;
    while (!stream.rate() && !cancelled.load() && millis() - lastProgress < ReadTimeoutMs) {
        const uint32_t readStart = millis();
        if (stream.read(&unused, 0) < 0) {
            return false;
        }
        if (millis() - readStart >= 500) {
            lastProgress = millis();
        }
        if (stream.receivedBytes() != bytes) {
            lastProgress = millis();
            bytes = stream.receivedBytes();
        }
        delay(2);
    }
    if (!stream.rate() || cancelled.load()) {
        return false;
    }
    PcmFormat format;
    format.rate = stream.rate();
    return streamPcm<true>(stream, format, &voiceStats);
}

bool playVoice(const String& token) {
    if (token.isEmpty() || WiFi.status() != WL_CONNECTED || cancelled.load()) {
        return false;
    }
    WiFiClientSecure client;
    client.setCACert(HermesTrustRoots);
    client.setHandshakeTimeout(5);
    HTTPClient http;
    http.useHTTP10(true);
    http.setConnectTimeout(5000);
    http.setTimeout(60000);
    if (!http.begin(client, String(HermesBridgeUrl) + "/cardputer/v1/tts/" + requestedId)) {
        return false;
    }
    http.addHeader("Authorization", "Bearer " + token);
    const int status = http.GET();
    PcmFormat format;
    const bool ok = status == 200 && !cancelled.load()
        && readWavHeader(http.getStream(), format, http.getSize()) && streamPcm(http.getStream(), format);
    if (!ok && !cancelled.load()) {
        Serial.printf("Reply audio failed (HTTP %d), free heap: %u\n", status, ESP.getFreeHeap());
    }
    return ok;
}

class LiveVoiceClient : public WiFiClientSecure {
public:
    int available() override {
        if (cancelled.load()) {
            if (!closed) {
                stop();
                closed = true;
            }
            return 0;
        }
        return WiFiClientSecure::available();
    }

private:
    bool closed = false;
};

class LiveVoiceUpload final : public Stream {
public:
    LiveVoiceUpload(std::unique_ptr<uint8_t[]> data, size_t size)
        : buffer(std::move(data)), remaining(size) {}

    int available() override { return remaining; }
    int peek() override { return remaining ? buffer[offset] : -1; }
    int read() override {
        char byte;
        return readBytes(&byte, 1) == 1 ? uint8_t(byte) : -1;
    }
    size_t readBytes(char* dest, size_t size) override {
        const size_t count = std::min(size, remaining);
        if (count) {
            memcpy(dest, buffer.get() + offset, count);
            offset += count;
            remaining -= count;
            if (!remaining) {
                buffer.reset();
            }
        }
        return count;
    }
    size_t write(uint8_t) override { return 0; }

private:
    std::unique_ptr<uint8_t[]> buffer;
    size_t offset = 0;
    size_t remaining;
};

bool playLiveVoice(const String& token, std::unique_ptr<uint8_t[]> recording, size_t size) {
    if (token.isEmpty() || WiFi.status() != WL_CONNECTED || cancelled.load()) {
        return false;
    }
    LiveVoiceClient client;
    client.setCACert(HermesTrustRoots);
    client.setHandshakeTimeout(5);
    HTTPClient http;
    http.useHTTP10(true);
    http.setConnectTimeout(5000);
    http.setTimeout(50000);
    if (!http.begin(client, String(HermesBridgeUrl) + "/cardputer/v1/voice")) {
        return false;
    }
    http.addHeader("Authorization", "Bearer " + token);
    http.addHeader("Content-Type", "audio/wav");
    http.addHeader("Accept", "audio/mpeg");
    const char* headers[] = {"Content-Type"};
    http.collectHeaders(headers, 1);
    int status;
    {
        LiveVoiceUpload upload(std::move(recording), size);
        status = http.sendRequest("POST", &upload, size);
    }
    if (status != 200 || cancelled.load() || !http.header("Content-Type").startsWith("audio/mpeg")) {
        if (!cancelled.load()) {
            Serial.printf("Live voice HTTP %d\n", status);
            liveLastResult.store(0);
        }
        return false;
    }
    ReplyMp3Source source;
    Mp3Stream decoder(source, 0);
    const bool ready = decoder.ready() && source.begin(http.getStream(), http.getSize());
    const bool fullyBuffered = ready && source.fullyBuffered();
    if (fullyBuffered) {
        http.end();
    }
    VoicePlaybackStats stats(source);
    const bool ok = ready && playMp3(decoder, stats);
    if (!cancelled.load()) {
        liveLastGapCount.store(stats.gaps);
        liveLastMaxGap.store(stats.longestGapMs);
        liveLastFullyBuffered.store(fullyBuffered);
        liveLastResult.store(ok ? 1 : 0);
        Serial.printf("Live voice playback %s, full buffer %u, gaps %lu, longest %lu ms, stack %u\n",
                      ok ? "ok" : "failed", unsigned(fullyBuffered), static_cast<unsigned long>(stats.gaps),
                      static_cast<unsigned long>(stats.longestGapMs), unsigned(uxTaskGetStackHighWaterMark(nullptr)));
    }
    return ok;
}

class AudioBridgeLock {
public:
    AudioBridgeLock() { acquire(); }
    ~AudioBridgeLock() { release(); }
    explicit operator bool() const { return locked; }
    void acquire() {
        while (!locked && !cancelled.load()) {
            locked = takeBridgeIo(150);
        }
    }
    void release() {
        if (locked) {
            locked = false;
            releaseBridgeIo();
        }
    }
private:
    bool locked = false;
};

bool runAudioJob() {
    if (liveRecording) {
        auto recording = std::move(liveRecording);
        AudioBridgeLock bridge;
        return bridge && playLiveVoice(deviceToken(), std::move(recording), liveRecordingSize);
    }
    AudioBridgeLock bridge;
    if (!bridge || cancelled.load()) {
        return false;
    }
    return playVoice(deviceToken());
}

}  // namespace

uint8_t pcmLevel(const int16_t* pcm, size_t count, uint16_t reference) {
    if (!count) {
        return 0;
    }
    uint64_t squares = 0;
    int32_t sum = 0;
    for (size_t i = 0; i < count; ++i) {
        const int32_t value = pcm[i];
        sum += value;
        squares += value * value;
    }
    const float mean = float(sum) / count;
    const float rms = sqrtf(std::max(0.0f, float(squares) / count - mean * mean));
    return static_cast<uint8_t>(std::min(28.0f, rms * 28 / reference));
}

static bool audioRequestBusy() {
    const auto current = state.load();
    return current == ReplyAudioState::Loading || current == ReplyAudioState::Playing;
}

static void startAudioRequest() {
    cancelled.store(false);
    level.store(0);
    state.store(ReplyAudioState::Loading);
    if (audioTask) {
        xTaskNotifyGive(audioTask);
    }
}

bool requestReplyAudio(const String& id) {
    if (audioRequestBusy() || id.isEmpty() || id.length() >= sizeof(requestedId)) {
        return false;
    }
    id.toCharArray(requestedId, sizeof(requestedId));
    startAudioRequest();
    return true;
}

bool requestLiveVoice(std::unique_ptr<uint8_t[]>&& recording, size_t size) {
    if (audioRequestBusy() || !audioTask || !recording || !size) {
        return false;
    }
    liveRecording = std::move(recording);
    liveRecordingSize = size;
    liveLastGapCount.store(0);
    liveLastMaxGap.store(0);
    liveLastFullyBuffered.store(false);
    liveLastResult.store(-1);
    startAudioRequest();
    return true;
}

void printLiveVoicePlaybackStatus() {
    const int result = liveLastResult.load();
    if (result >= 0) {
        Serial.printf("Live voice last result %s, full buffer %u, gaps %lu, longest %lu ms\n",
                      result ? "ok" : "failed", unsigned(liveLastFullyBuffered.load()),
                      static_cast<unsigned long>(liveLastGapCount.load()),
                      static_cast<unsigned long>(liveLastMaxGap.load()));
    }
}

void cancelReplyAudio() {
    cancelled.store(true);
}

ReplyAudioState replyAudioState() {
    return state.load();
}

uint8_t replyAudioLevel() {
    return level.load();
}

void beginAudio() {
    constexpr uint32_t AudioStackBytes = 24576;
    xTaskCreate([](void*) {
        trackTaskStack(AudioStackBytes);
        for (;;) {
            if (state.load() == ReplyAudioState::Loading) {
                const bool ok = runAudioJob();
                level.store(0);
                state.store(cancelled.load() ? ReplyAudioState::Cancelled
                                             : (ok ? ReplyAudioState::Finished : ReplyAudioState::Failed));
            }
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
    }, "hermes-audio", AudioStackBytes, nullptr, 1, &audioTask);
}
