#include <algorithm>
#include <cstring>
#include <memory>
#include <new>
#include <utility>
#include <vector>

#include <ArduinoJson.h>
#include <M5Cardputer.h>
#include <lgfx/utility/lgfx_qrcode.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <sys/time.h>
#include <time.h>

#include "diag_log.h"
#include "ima_adpcm.h"
#include "network.h"
#include "system_monitor.h"
#include "voice_audio.h"
#include "ui_text.h"
#include "wireless_disk.h"

std::atomic<bool> uiEnglish{false};

namespace {

constexpr uint32_t SampleRate = 16000;
constexpr uint32_t MaxSamples = SampleRate * 60;
constexpr uint32_t CodecWarmupMs = 1000;
// M5GFX 0.3.0 uses rotation zero for the Cardputer's 240 × 135 landscape display.
constexpr uint8_t DisplayRotation = 0;
constexpr size_t BlockSamples = 512;
constexpr char Recordings[] = "/hermes";
constexpr int SdClock = 40;
constexpr int SdMiso = 39;
constexpr int SdMosi = 14;
constexpr size_t MeterBars = 15;

struct Theme {
    UiText name;
    uint32_t background;
    uint32_t panel;
    uint32_t heading;
    uint32_t text;
    uint32_t accent;
    uint32_t signal;
};

constexpr Theme Themes[] = {
    {{"Ледник", "Glacier"}, 0xDCEBFF, 0xF9FCFF, 0x0D316A, 0x355478, 0x1257DF, 0xBF2449},
    {{"Полночь", "Midnight"}, 0x101C2C, 0x1C2D41, 0xF1F6FC, 0xCEE0F1, 0x68E4C4, 0xFF956C},
    {{"Закат", "Sunset"}, 0x2D1829, 0x49243D, 0xFFF1DB, 0xFFD8C4, 0xFFB870, 0xFF82A6},
};
constexpr size_t ThemeCount = sizeof(Themes) / sizeof(Themes[0]);

struct WavHeader {
    char riff[4] = {'R', 'I', 'F', 'F'};
    uint32_t riffBytes;
    char wave[4] = {'W', 'A', 'V', 'E'};
    char format[4] = {'f', 'm', 't', ' '};
    uint32_t formatBytes = 16;
    uint16_t encoding = 1;
    uint16_t channels = 1;
    uint32_t sampleRate = SampleRate;
    uint32_t bytesPerSecond = SampleRate * sizeof(int16_t);
    uint16_t bytesPerSample = sizeof(int16_t);
    uint16_t bitsPerSample = 16;
    char data[4] = {'d', 'a', 't', 'a'};
    uint32_t dataBytes;
};

static_assert(sizeof(WavHeader) == 44, "WAV header must be 44 bytes");

File recording;
char temporaryPath[40];
char savedPath[40];
int16_t samples[ImaAdpcmBlockSamples];
uint8_t voiceAdpcmStep = 0;
std::unique_ptr<uint8_t[]> voiceRecording;
uint32_t savedSamples = 0;
bool capturing = false;
bool keyWasDown = false;
bool draining = false;
uint32_t lastCaptureAt = 0;
uint32_t micStartedAt = 0;
bool warmingUp = false;
bool micReady = false;
enum class Page { Home, History, Notifications, Settings, Themes, Wifi, NetworkName, Password, Reply, TextInput, Phrases, Help, Shade, Voice, Monitor, WirelessDisk };
Page page = Page::Home;
DiskState shownDiskState = DiskState::Closed;
Page wifiBackPage = Page::Home;
constexpr int ScreenCount = 4;
int screenIndex = 0;
int replyBackScreen = 0;
std::vector<String> historyIds;
std::vector<String> historyPreviews;
int historySelection = 0;
bool historyLoaded = false;
bool historyDirty = true;
std::vector<String> eventTexts;
std::vector<uint32_t> eventIds;
std::vector<bool> eventRead;
int notificationSelection = 0;
int unreadEvents = 0;
const char* homeNotice = "";
WifiScan nearbyWifi{};
String savedWifi[MaxKnownNetworks];
size_t savedWifiCount = 0;
size_t wifiSelection = 0;
bool listSavedWifi = false;
bool scanningWifi = false;
String currentWifi;
String pendingWifi;
String failedWifi;
const char* wifiMessage = "";
uint32_t nextWifiDisplay = 0;
uint32_t wifiAttemptedAt = 0;
String wifiName;
String wifiInput;
String messageInput;
int phraseSelection = 0;
String latestReply;
String latestTranscript;
String latestNoteId;
String currentSessionId;
int replyOffset = 0;
size_t replyZoomAnchor = SIZE_MAX;
struct ReplyFontSize {
    const lgfx::IFont* font;
    uint8_t pixels;
};

constexpr ReplyFontSize ReplyFonts[] = {
    {&fonts::efontJA_10, 10},
    {&fonts::efontJA_12, 12},
    {&fonts::efontJA_14, 14},
};
constexpr int ReplyFontCount = sizeof(ReplyFonts) / sizeof(ReplyFonts[0]);
int replyFont = 1;
ConnectionState connection = ConnectionState::Offline;
String serialLine;
uint8_t themeIndex = 0;
int shadeSelection = 0;
uint8_t brightnessPct = 80;
uint8_t volumeLevel = 8;
bool silentMode = false;
uint8_t meter[MeterBars]{};
uint32_t lastMeterDraw = 0;
int settingsSelection = 0;
int themeSelection = 0;
int batteryLevel = -1;
uint32_t lastBatteryCheck = 0;
Preferences preferences;
LovyanGFX* drawTarget = nullptr;
uint32_t spaceDownAt = 0;
uint32_t lastSpaceTap = 0;
bool spaceHoldStarted = false;
bool recordMicRequested = false;
int recordHoldProgress = 0;
int spaceTapCount = 0;
uint32_t doubleTapDeadline = 0;
const char* voiceNotice = "";
bool voicePlayingReply = false;
bool replyingFromText = false;
bool textFollowUp = false;
uint8_t voiceMicLevel = 0;
uint32_t lastVoiceDraw = 0;
constexpr int VoiceOrbSize = 68;
int voiceRadius = -1;
uint32_t voiceColor = 0;
bool voiceFilled = false;
const char* voiceStatus = nullptr;
int voiceVolume = -1;
int voiceVolumeDirection = 0;
uint32_t nextVoiceVolumeStep = 0;
bool volumeDirty = false;
uint32_t volumeChangedAt = 0;
bool brightnessDirty = false;
uint32_t brightnessChangedAt = 0;
enum class LevelOverlay { None, Brightness, Volume };
LevelOverlay levelOverlay = LevelOverlay::None;
LevelOverlay shownLevelOverlay = LevelOverlay::None;
int shownLevelValue = 0;
uint32_t levelOverlayUntil = 0;
int levelRepeat = 0;
bool levelArrowLatched = false;
uint32_t nextLevelRepeat = 0;
int lastClockMinute = -1;
int lastSavedHour = -1;
constexpr uint32_t RecordHoldMs = 1000;
constexpr uint32_t VoiceHoldMs = 80;
constexpr uint32_t MinRecordSamples = SampleRate * 3 / 2;
constexpr uint32_t MinVoiceSamples = ImaAdpcmBlockSamples * 5;
constexpr uint32_t MaxVoiceSamples = SampleRate * 8 / ImaAdpcmBlockSamples * ImaAdpcmBlockSamples;
constexpr size_t VoiceRecordingBytes = sizeof(ImaAdpcmWavHeader)
    + MaxVoiceSamples / ImaAdpcmBlockSamples * ImaAdpcmBlockBytes;
constexpr size_t MaxHistoryNotes = 20;
uint32_t lastHomeStatsCheck = 0;
bool homeQueueDirty = false;
bool homeWidgetsVisible = false;
bool awaitingReply = false;
bool replyReady = false;
int convStage = 0;

int drawReplySegment(const String& text, int y, int& row, uint32_t color, int maxRows = 1000000);
void showReply();
String clockText();
String sanitizeEmoji(const String& text);
void drawVoice();
void applyVolume();
bool prepareMic();
void stopMic();
bool audioBusy();
String newSessionId();
void writeSessionFile(const String& notePath, const String& session);

void resetReplyScroll() {
    replyOffset = 0;
    replyZoomAnchor = SIZE_MAX;
}

constexpr uint32_t RecordDot = 0xE6444E;
constexpr uint32_t RecordOrb = 0xE52D46;
constexpr uint32_t ReplyOrb = 0x2278F6;
// On the indexed frame, drawing colors are palette slots. The palette stores
// the same RGB colors as the LCD, including the theme swatches.
constexpr Theme FrameColors{{nullptr, nullptr}, 0, 1, 2, 3, 4, 5};
constexpr uint32_t FirstSwatch = 6;
constexpr uint32_t LevelTrackGray = 0x686868;
constexpr uint32_t SwitchGreen = 0x4CD964;
constexpr uint32_t RecordDotIndex = FirstSwatch + ThemeCount;
constexpr uint32_t RecordOrbIndex = RecordDotIndex + 1;
constexpr uint32_t ReplyOrbIndex = RecordOrbIndex + 1;
constexpr uint32_t QrWhiteIndex = ReplyOrbIndex + 1;
constexpr uint32_t QrBlackIndex = QrWhiteIndex + 1;
static_assert(QrBlackIndex < 16, "UI palette must fit in four bits");

LGFX_Sprite* frameBuffer = nullptr;
uint32_t framesPresented = 0;
struct ScreenRegion {
    int left;
    int top;
    int right;
    int bottom;
};
ScreenRegion dirtyRegion{};

const Theme& activeTheme() {
    return Themes[themeIndex];
}

const Theme& themeColors() {
    return frameBuffer ? FrameColors : activeTheme();
}

uint32_t uiColor(uint32_t index, uint32_t rgb) {
    return frameBuffer ? index : rgb;
}

void updateFramePalette(bool dimmed = false) {
    if (!frameBuffer) {
        return;
    }
    const auto& theme = activeTheme();
    const auto setColor = [dimmed](size_t index, uint32_t color) {
        if (dimmed) {
            color = (color & 0xfefefe) >> 1;
        }
        frameBuffer->setPaletteColor(index, color);
    };
    const uint32_t colors[] = {theme.background, theme.panel, theme.heading,
                               theme.text, theme.accent, theme.signal};
    for (size_t i = 0; i < sizeof(colors) / sizeof(colors[0]); ++i) {
        setColor(i, colors[i]);
    }
    for (size_t i = 0; i < ThemeCount; ++i) {
        setColor(FirstSwatch + i, Themes[i].accent);
    }
    if (page == Page::Shade || page == Page::Voice) {
        setColor(FirstSwatch, LevelTrackGray);
    }
    if (page == Page::Shade) {
        setColor(FirstSwatch + 1, SwitchGreen);
    }
    setColor(RecordDotIndex, RecordDot);
    setColor(RecordOrbIndex, RecordOrb);
    setColor(ReplyOrbIndex, ReplyOrb);
    setColor(QrWhiteIndex, 0xFFFFFF);
    setColor(QrBlackIndex, 0x000000);
}

void invalidate(int x, int y, int width, int height) {
    if (!frameBuffer) {
        return;
    }
    const int right = std::min(x + width, static_cast<int>(frameBuffer->width()));
    const int bottom = std::min(y + height, static_cast<int>(frameBuffer->height()));
    if (dirtyRegion.right == dirtyRegion.left) {
        dirtyRegion = {x, y, right, bottom};
    } else {
        dirtyRegion.left = std::min(dirtyRegion.left, x);
        dirtyRegion.top = std::min(dirtyRegion.top, y);
        dirtyRegion.right = std::max(dirtyRegion.right, right);
        dirtyRegion.bottom = std::max(dirtyRegion.bottom, bottom);
    }
}

constexpr int LevelBarWidth = 7;
constexpr int LevelBarHeight = 50;
constexpr int LevelBarRight = 14;

void drawLevelBar(LovyanGFX& display, int x, int y, int width, int height, int percent, bool vertical = false) {
    const uint32_t track = display.hasPalette() ? FirstSwatch : LevelTrackGray;
    const uint32_t accent = display.hasPalette() ? FrameColors.accent : activeTheme().accent;
    display.fillRoundRect(x, y, width, height, 3, track);
    const int length = (vertical ? height : width) * percent / 100;
    if (length > 0) {
        display.fillRoundRect(x, vertical ? y + height - length : y,
                              vertical ? width : length, vertical ? length : height,
                              std::min(3, length / 2), accent);
    }
}

void paintLevelOverlay(bool icon, bool meter, int percent) {
    auto& display = M5Cardputer.Display;
    const auto& theme = activeTheme();
    const int x = display.width() / 2;
    const int y = display.height() / 2;
    const uint32_t accent = theme.accent;
    display.startWrite();
    if (icon) {
        display.fillCircle(x, y, 24, theme.panel);
    }
    if (icon && levelOverlay == LevelOverlay::Brightness) {
        display.drawCircle(x, y - 5, 8, accent);
        display.drawLine(x - 5, y + 1, x - 3, y + 9, accent);
        display.drawLine(x + 5, y + 1, x + 3, y + 9, accent);
        display.drawFastHLine(x - 3, y + 9, 7, accent);
        display.drawFastHLine(x - 2, y + 12, 5, accent);
        display.drawFastVLine(x, y - 19, 3, accent);
        display.drawFastHLine(x - 15, y - 5, 3, accent);
        display.drawFastHLine(x + 13, y - 5, 3, accent);
        display.drawLine(x - 11, y - 15, x - 9, y - 13, accent);
        display.drawLine(x + 11, y - 15, x + 9, y - 13, accent);
    } else if (icon) {
        display.fillRect(x - 14, y - 5, 8, 11, accent);
        display.fillTriangle(x - 8, y - 5, x + 1, y - 12, x + 1, y + 12, accent);
        display.fillTriangle(x - 8, y - 5, x + 1, y + 12, x - 8, y + 5, accent);
        display.drawLine(x + 5, y - 5, x + 8, y - 2, accent);
        display.drawFastVLine(x + 8, y - 2, 5, accent);
        display.drawLine(x + 8, y + 2, x + 5, y + 5, accent);
        display.drawLine(x + 9, y - 10, x + 13, y - 5, accent);
        display.drawFastVLine(x + 13, y - 5, 11, accent);
        display.drawLine(x + 13, y + 5, x + 9, y + 10, accent);
    }
    if (meter) {
        drawLevelBar(display, display.width() - LevelBarRight, y + 31 - LevelBarHeight,
                     LevelBarWidth, LevelBarHeight, percent, true);
    }
    display.endWrite();
}

void presentFrame() {
    if (!frameBuffer) {
        return;
    }
    auto& display = M5Cardputer.Display;
    const bool overlay = levelOverlay != LevelOverlay::None;
    const bool wasOverlay = shownLevelOverlay != LevelOverlay::None;
    const bool modeChanged = levelOverlay != shownLevelOverlay;
    const int value = levelOverlay == LevelOverlay::Brightness ? brightnessPct : volumeLevel * 10;
    if (overlay != wasOverlay) {
        dirtyRegion = {0, 0, display.width(), display.height()};
    }
    const bool background = dirtyRegion.right > dirtyRegion.left;
    const auto overlaps = [background](int left, int top, int right, int bottom) {
        return background && dirtyRegion.left < right && dirtyRegion.right > left
            && dirtyRegion.top < bottom && dirtyRegion.bottom > top;
    };
    const int centerX = display.width() / 2;
    const int centerY = display.height() / 2;
    const bool icon = modeChanged || overlaps(centerX - 24, centerY - 24, centerX + 25, centerY + 25);
    const int meterX = display.width() - LevelBarRight;
    const bool meter = modeChanged || shownLevelValue != value
        || overlaps(meterX, centerY + 31 - LevelBarHeight, meterX + LevelBarWidth, centerY + 31);
    const bool hud = overlay && (icon || meter);
    if (!background && !hud) {
        return;
    }
    display.waitDisplay();
    if (background) {
        if (overlay) {
            updateFramePalette(true);
        }
        display.setClipRect(dirtyRegion.left, dirtyRegion.top, dirtyRegion.right - dirtyRegion.left,
                            dirtyRegion.bottom - dirtyRegion.top);
        frameBuffer->pushSprite(0, 0);
        display.waitDMA();
        display.clearClipRect();
        if (overlay) {
            updateFramePalette();
        }
    }
    if (hud) {
        paintLevelOverlay(icon, meter, value);
    }
    shownLevelOverlay = levelOverlay;
    shownLevelValue = value;
    dirtyRegion = {};
    ++framesPresented;
}

bool hasUnicode(const char* value) {
    return std::any_of(value, value + std::strlen(value), [](unsigned char ch) { return ch >= 0x80; });
}

void drawText(const char* value, int x, int y, int width, float maxSize, uint32_t color) {
    auto& display = *drawTarget;
    const bool useUnicodeFont = display.getFont() == &fonts::Font0 && hasUnicode(value);
    if (useUnicodeFont) {
        display.setFont(&fonts::efontJA_12);
        y -= 2;
    }
    display.setTextSize(1);
    display.setTextColor(color);
    if (maxSize >= 2 && display.textWidth(value) * 2 <= width) {
        display.setTextSize(2);
    }
    if (display.textWidth(value) <= width) {
        display.drawString(value, x, y);
    } else {
        String label(value);
        do {
            size_t end = label.length() - 1;
            while (end > 0 && (static_cast<uint8_t>(label[end]) & 0xC0) == 0x80) {
                --end;
            }
            label.remove(end);
        } while (!label.isEmpty() && display.textWidth(label + "...") > width);
        label += "...";
        display.drawString(label, x, y);
    }
    if (useUnicodeFont) {
        display.setFont(&fonts::Font0);
    }
}

void drawBattery() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int x = display.width() - 42;
    display.fillRect(x - 2, 3, 46, 11, theme.background);
    display.drawRect(x, 5, 12, 7, theme.text);
    display.fillRect(x + 12, 7, 2, 3, theme.text);
    invalidate(x - 2, 3, 46, 11);
    if (batteryLevel >= 0) {
        const int fill = std::max(0, std::min(10, batteryLevel / 10));
        if (fill > 0) {
            display.fillRect(x + 1, 6, fill, 5, batteryLevel <= 20 ? theme.signal : theme.accent);
        }
        char label[8];
        snprintf(label, sizeof(label), "%d", batteryLevel);
        drawText(label, x + 16, 5, 26, 1, theme.text);
    } else {
        drawText("--", x + 16, 5, 26, 1, theme.text);
    }
}

void drawStatusBar() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    display.fillRect(0, 0, display.width(), 16, theme.background);
    const bool online = !currentWifi.isEmpty();
    const bool sharing = page == Page::WirelessDisk && wirelessDiskState() == DiskState::Ready;
    for (int i = 0; i < 3; ++i) {
        const int height = 4 + i * 3;
        display.fillRect(7 + i * 4, 13 - height, 3, height, (online || sharing) ? theme.accent : theme.text);
    }
    String status;
    if (sharing) {
        status = tr("Обмен файлами", "File sharing");
    } else if (page != Page::Voice && connection == ConnectionState::Sending) {
        status = tr("Отправляю…", "Sending…");
    } else if (page != Page::Voice && connection == ConnectionState::Waiting) {
        status = tr("Думаю…", "Thinking…");
    } else {
        status = online ? (bridgePaired() ? currentWifi : tr("Нет ключа", "Bridge not paired")) : tr("Нет сети", "Offline");
    }
    drawText(status.c_str(), 24, 5, display.width() - 120, 1, online ? theme.heading : theme.text);
    drawText(clockText().c_str(), display.width() - 94, 5, 30, 1, online ? theme.heading : theme.text);
    if (unreadEvents > 0) {
        const int bellX = display.width() - 60;
        const uint32_t red = uiColor(RecordDotIndex, RecordDot);
        display.fillRoundRect(bellX - 2, 4, 5, 6, 2, red);
        display.drawFastHLine(bellX - 3, 10, 7, red);
        display.drawPixel(bellX, 12, red);
    }
    const int dotX = display.width() - 50;
    if (capturing) {
        display.fillCircle(dotX, 8, 4, uiColor(RecordDotIndex, RecordDot));
    } else {
        display.drawCircle(dotX, 8, 4, uiColor(RecordDotIndex, RecordDot));
    }
    drawBattery();
    display.endWrite();
    invalidate(0, 0, display.width(), 16);
}

void pageFrame(const char* title) {
    homeWidgetsVisible = false;
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    updateFramePalette();
    display.fillScreen(theme.background);
    invalidate(0, 0, display.width(), display.height());
    display.fillRoundRect(3, 19, display.width() - 6, display.height() - 22, 6, theme.panel);
    display.setTextDatum(textdatum_t::top_left);
    display.setFont(&fonts::Font0);
    drawStatusBar();
    if (title && *title) {
        drawText(title, 8, 24, display.width() - 16, 1, theme.heading);
    }
    display.endWrite();
}

void screen(const char* title, const char* message, bool highlight = false, int titleY = 45) {
    homeWidgetsVisible = false;
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    updateFramePalette();
    display.fillScreen(theme.background);
    invalidate(0, 0, display.width(), display.height());
    display.fillRoundRect(3, 19, display.width() - 6, display.height() - 22, 6, theme.panel);
    display.setTextDatum(textdatum_t::top_left);
    display.setFont(&fonts::Font0);
    drawStatusBar();
    drawText(title, 8, titleY, display.width() - 16, 2, highlight ? theme.signal : theme.heading);
    if (message && *message) {
        drawText(message, 8, titleY + 24, display.width() - 16, 1, theme.text);
    }
    display.endWrite();
    Serial.printf("%s | %s\n", title, message ? message : "");
}

void drawMeter() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int width = display.width() - 16;
    const int stride = width / MeterBars;
    const int y = (display.height() + 52) / 2;
    constexpr int height = 33;
    display.fillRect(8, y - 16, width, height, theme.panel);
    for (size_t i = 0; i < MeterBars; ++i) {
        const int barHeight = 3 + meter[i];
        display.fillRoundRect(8 + i * stride, y - barHeight / 2, stride - 2, barHeight, 2, theme.accent);
    }
    invalidate(8, y - 16, width, height);
}

void updateMeter() {
    if (page == Page::Voice) {
        voiceMicLevel = std::max<int>(pcmLevel(samples, ImaAdpcmBlockSamples, 3500), voiceMicLevel * 3 / 4);
        return;
    }
    for (size_t bar = 0; bar < MeterBars; ++bar) {
        int peak = 0;
        for (size_t i = bar * BlockSamples / MeterBars; i < (bar + 1) * BlockSamples / MeterBars; ++i) {
            const int sample = samples[i];
            peak = std::max(peak, sample < 0 ? -sample : sample);
        }
        meter[bar] = std::max(std::min(28, peak / 240), meter[bar] * 3 / 4);
    }
    if (millis() - lastMeterDraw >= 65) {
        lastMeterDraw = millis();
        drawMeter();
    }
}

void drawScreenDots() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int startX = display.width() / 2 - ScreenCount * 4 + 4;
    for (int i = 0; i < ScreenCount; ++i) {
        const int x = startX + i * 8;
        display.fillCircle(x, 128, 2, theme.panel);
        display.fillCircle(x, 128, i == screenIndex ? 2 : 1, i == screenIndex ? theme.accent : theme.text);
    }
}

struct HomeStats {
    unsigned pending = 0;
    uint64_t totalBytes = 0;
    uint64_t freeBytes = UINT64_MAX;
};

HomeStats homeStatsCache;
bool homeStatsLoaded = false;

HomeStats gatherHomeStats() {
    HomeStats stats;
    if (!takeCard()) {
        return stats;
    }
    if (mountCard()) {
        File directory = SD.open(Recordings);
        if (directory && directory.isDirectory()) {
            for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
                const String name = entry.name();
                if (!entry.isDirectory() && name.endsWith(VoiceWavSuffix)) {
                    if (!name.endsWith(SentVoiceWavSuffix)) {
                        ++stats.pending;
                    }
                } else if (!entry.isDirectory() && name.endsWith(".wav")) {
                    const String id = name.substring(0, name.length() - 4);
                    if (!SD.exists(String(Recordings) + "/" + id + ".txt")) {
                        ++stats.pending;
                    }
                } else if (!entry.isDirectory() && name.endsWith(".msg")) {
                    const String id = name.substring(0, name.length() - 4);
                    if (!SD.exists(String(Recordings) + "/" + id + ".txt")) {
                        ++stats.pending;
                    }
                }
                entry.close();
            }
        }
        directory.close();
        stats.totalBytes = SD.totalBytes();
        stats.freeBytes = stats.totalBytes - std::min(stats.totalBytes, SD.usedBytes());
        unmountCard();
    }
    releaseCard();
    return stats;
}

bool refreshHomeStats() {
    const HomeStats fresh = gatherHomeStats();
    if (fresh.freeBytes == UINT64_MAX) {
        return false;
    }
    homeStatsCache = fresh;
    homeStatsLoaded = true;
    homeQueueDirty = false;
    return true;
}

String formatBytes(uint64_t bytes) {
    if (bytes >= 1073741824ULL) {
        return String(static_cast<double>(bytes) / 1073741824.0, 1) + tr(" ГБ", " GB");
    }
    return String(static_cast<unsigned long>(bytes / 1048576)) + tr(" МБ", " MB");
}

String clockText() {
    const time_t now = time(nullptr);
    if (now < 1700000000) {
        return "--:--";
    }
    tm parts{};
    localtime_r(&now, &parts);
    char label[6];
    snprintf(label, sizeof(label), "%02d:%02d", parts.tm_hour, parts.tm_min);
    return String(label);
}

void drawWidget(int x, int y, int w, int h, const char* label, const String& value, int fill = 0) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.fillRoundRect(x, y, w, h, 4, theme.background);
    drawText(label, x + 6, y + 3, w - 12, 1, theme.text);
    drawText(value.c_str(), x + 6, y + 14, w - 12, 2, theme.heading);
    if (fill > 0) {
        display.setClipRect(x, y, fill, h);
        display.fillRoundRect(x, y, w, h, 4, theme.accent);
        drawText(label, x + 6, y + 3, w - 12, 1, theme.panel);
        drawText(value.c_str(), x + 6, y + 14, w - 12, 2, theme.panel);
        display.clearClipRect();
    }
}

constexpr int RecordProgressSteps = 20;

void drawRecordWidget() {
    auto& display = *drawTarget;
    constexpr int x = 82;
    constexpr int y = 24;
    constexpr int height = 32;
    const int width = display.width() - x - 8;
    display.startWrite();
    drawWidget(x, y, width, height, tr("Запись", "Record"), "SPACE", width * recordHoldProgress / RecordProgressSteps);
    display.endWrite();
    invalidate(x, y, width, height);
}

void drawQueueWidget() {
    drawWidget(8, 24, 70, 32, tr("В очереди", "Queued"), String(homeStatsCache.pending));
    invalidate(8, 24, 70, 32);
}

void drawHomeNotice() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    invalidate(8, 108, display.width() - 16, 16);
    display.fillRect(8, 108, display.width() - 16, 16, theme.panel);
    drawText("2", 8, 112, 7, 1, theme.text);
    display.drawRoundRect(18, 108, 16, 16, 3, theme.accent);
    display.drawRect(23, 114, 6, 7, theme.accent);
    display.drawRect(24, 111, 4, 4, theme.accent);
    const bool hasNotice = homeNotice && *homeNotice;
    drawText(hasNotice ? homeNotice : tr("Беспроводной диск", "Wireless disk"),
             40, 112, display.width() - 48, 1, hasNotice ? theme.accent : theme.text);
}

void drawDiskQr(const char* payload, int x, int y) {
    constexpr int Version = 4;
    constexpr int Scale = 2;
    constexpr int Quiet = 4;
    uint8_t bits[((Version * 4 + 17) * (Version * 4 + 17) + 7) / 8];
    QRCode qr{};
    if (lgfx_qrcode_initText(&qr, bits, Version, 0, payload) != 0) {
        return;
    }
    auto& display = *drawTarget;
    const int width = (qr.size + 2 * Quiet) * Scale;
    display.fillRect(x, y, width, width, uiColor(QrWhiteIndex, 0xFFFFFF));
    const auto black = uiColor(QrBlackIndex, 0x000000);
    display.startWrite();
    for (int row = 0; row < qr.size; ++row) {
        for (int column = 0; column < qr.size; ++column) {
            if (lgfx_qrcode_getModule(&qr, column, row)) {
                display.fillRect(x + (column + Quiet) * Scale, y + (row + Quiet) * Scale,
                                 Scale, Scale, black);
            }
        }
    }
    display.endWrite();
}

void showWirelessDisk() {
    shownDiskState = wirelessDiskState();
    if (shownDiskState != DiskState::Ready) {
        const char* message = tr("Запускаю Wi-Fi…", "Starting Wi-Fi…");
        if (shownDiskState == DiskState::NoCard) {
            message = tr("Проверь microSD", "Check the microSD card");
        } else if (shownDiskState == DiskState::Failed) {
            message = tr("Ошибка запуска Wi-Fi", "Could not start Wi-Fi");
        } else if (shownDiskState == DiskState::Stopping) {
            message = tr("Выключаю Wi-Fi…", "Stopping Wi-Fi…");
        }
        screen(tr("Беспроводной диск", "Wireless disk"), message);
        return;
    }
    pageFrame(nullptr);
    const auto& theme = themeColors();
    drawText(tr("1  Сеть Wi-Fi", "1  Wi-Fi network"), 19, 19, 103, 1, theme.heading);
    drawText(tr("2  Файлы", "2  Files"), 139, 19, 103, 1, theme.heading);
    char payload[64];
    snprintf(payload, sizeof(payload), "WIFI:T:WPA;S:%s;P:%s;;", wirelessDiskName(), wirelessDiskPassword());
    drawDiskQr(payload, 19, 29);
    drawDiskQr(DiskUrl, 139, 29);
    drawText(wirelessDiskName(), 9, 111, 125, 1, theme.text);
    drawText(wirelessDiskPassword(), 9, 121, 125, 1, theme.text);
    drawText(DiskHost, 139, 111, 96, 1, theme.text);
    drawText(tr("U / Esc  Выход", "U / Esc  Exit"), 139, 121, 96, 1, theme.text);
}

void enterWirelessDisk() {
    cancelReplyAudio();
    page = Page::WirelessDisk;
    openWirelessDisk();
    showWirelessDisk();
}

void showHome() {
    pageFrame(nullptr);
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int width = display.width();
    if (!homeStatsLoaded || homeQueueDirty) {
        refreshHomeStats();
    }
    display.startWrite();
    drawQueueWidget();
    drawRecordWidget();
    display.fillRoundRect(8, 60, width - 16, 46, 4, theme.background);
    if (replyReady) {
        display.fillCircle(18, 67, 3, theme.accent);
        drawText(tr("Новый ответ · нажми вниз", "New reply · press Down"), 26, 64, width - 40, 1, theme.accent);
    } else if (!latestReply.isEmpty()) {
        drawText(tr("Последний ответ", "Latest reply"), 14, 64, width - 28, 1, theme.text);
    }
    if (!latestReply.isEmpty()) {
        display.setFont(&fonts::efontJA_12);
        display.setTextSize(1);
        int row = 0;
        const int savedOffset = replyOffset;
        replyOffset = 0;
        drawReplySegment(sanitizeEmoji(latestReply), 78, row, theme.heading, 2);
        replyOffset = savedOffset;
        display.setFont(&fonts::Font0);
    } else {
        drawText(tr("SPACE: держи 1 с для записи", "Hold SPACE 1 sec to record"), 14, 74, width - 28, 1, theme.heading);
        drawText(tr("2 раза — текст, 3 — голос", "2 taps: text · 3 taps: voice"), 14, 88, width - 28, 1, theme.text);
    }
    display.endWrite();
    drawHomeNotice();
    drawScreenDots();
    homeWidgetsVisible = true;
    Serial.printf("%s | %s\n", currentWifi.isEmpty() ? "Offline recorder" : "Voice notes", homeNotice);
}

constexpr UiText SettingsLabels[] = {
    {"Сети Wi-Fi", "Wi-Fi networks"},
    {"Цветовая тема", "Color theme"},
    {"Монитор системы", "System monitor"},
    {"Справка", "Help"},
    {"Язык / Language", "Language"},
};
constexpr int LanguageRow = 4;
constexpr int SettingsItems = sizeof(SettingsLabels) / sizeof(SettingsLabels[0]);

constexpr UiText QuickPhrases[] = {
    {"Что у меня сегодня по задачам?", "What are my tasks today?"},
    {"Какие расходы за этот месяц?", "What did I spend this month?"},
    {"Сколько денег на счетах?", "What are my account balances?"},
    {"Какая сейчас погода?", "What is the weather now?"},
    {"Добавь задачу: купить молоко", "Add a task: buy milk"},
};
constexpr int QuickPhraseCount = sizeof(QuickPhrases) / sizeof(QuickPhrases[0]);

void drawSettingsRow(int i) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + i * 18;
    const bool selected = i == settingsSelection;
    invalidate(6, y - 2, display.width() - 12, 17);
    display.fillRect(6, y - 2, display.width() - 12, 17, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 16, 4, theme.background);
    }
    const int labelWidth = i == LanguageRow ? 140 : display.width() - 28;
    drawText(SettingsLabels[i].get(), 14, y, labelWidth, 1, selected ? theme.accent : theme.heading);
    if (i == LanguageRow) {
        drawText(tr("Русский", "English"), 166, y, 65, 1, theme.text);
    }
}

void showSettings(bool resetSelection = true) {
    if (resetSelection) {
        settingsSelection = 0;
    }
    pageFrame(tr("Настройки", "Settings"));
    for (int i = 0; i < SettingsItems; ++i) {
        drawSettingsRow(i);
    }
    drawScreenDots();
    Serial.println("Settings");
}

struct MonitorHistory {
    static constexpr int Capacity = 48;
    uint8_t values[Capacity]{};
    int next = 0;
    int count = 0;

    void push(uint8_t value) {
        values[next] = value;
        next = (next + 1) % Capacity;
        count = std::min(count + 1, int(Capacity));
    }

    uint8_t at(int i) const {
        return values[(next - count + i + Capacity) % Capacity];
    }
};

enum class MonitorTab { CPU, RAM, Storage };
constexpr int MonitorBodyTop = 42;
constexpr int MonitorDetailTop = 139;
constexpr int MonitorLineHeight = 12;
MonitorTab monitorTab = MonitorTab::CPU;
bool monitorRunning = false;
MonitorHistory cpuHistory;
MonitorHistory heapHistory;
CpuSample cpuSample;
RamDetails ramDetails;
FlashLayout flashLayout;
bool monitorFlashLoaded = false;
int monitorTaskOffset = 0;
int monitorRamScroll = 0;
int monitorStorageScroll = 0;
int monitorScrollDirection = 0;
uint32_t monitorHeap = 0;
uint32_t monitorHeapFree = 0;
uint32_t monitorHeapMin = 0;
uint32_t monitorHeapLargest = 0;
uint32_t nextMonitorSample = 0;
uint32_t nextMonitorScroll = 0;
uint32_t nextRamDetailsSample = 0;
uint32_t nextStorageSample = 0;
size_t monitorLogBytes = 0;
size_t monitorOldLogBytes = 0;

void drawMonitorGraph(const MonitorHistory& history, int y, int height) {
    if (y + height <= MonitorBodyTop) {
        return;
    }
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int x = 10;
    const int width = display.width() - 20;
    display.fillRoundRect(x, y, width, height, 3, theme.background);
    for (int line = 1; line < 4; ++line) {
        display.drawFastHLine(x + 2, y + line * (height - 1) / 4, width - 4, theme.panel);
    }
    int previousX = 0;
    int previousY = 0;
    for (int i = 0; i < history.count; ++i) {
        const int pointX = x + 2 + (MonitorHistory::Capacity - history.count + i) * (width - 5)
            / (MonitorHistory::Capacity - 1);
        const int pointY = y + height - 3 - history.at(i) * (height - 5) / 100;
        if (i) {
            display.drawLine(previousX, previousY, pointX, pointY, theme.accent);
        }
        display.drawPixel(pointX, pointY, theme.accent);
        previousX = pointX;
        previousY = pointY;
    }
}

void drawMonitorCpu() {
    const auto& theme = themeColors();
    const int width = drawTarget->width();
    char summary[42];
    if (cpuSample.available) {
        snprintf(summary, sizeof(summary), tr("ЦП %u%%   0: %u%%  1: %u%%", "CPU %u%%   0: %u%%  1: %u%%"),
                 cpuSample.load, cpuSample.core[0], cpuSample.core[1]);
    } else {
        snprintf(summary, sizeof(summary), tr("Замер нагрузки…", "Measuring CPU load…"));
    }
    drawText(summary, 11, 43, width - 22, 1, theme.heading);
    drawMonitorGraph(cpuHistory, 55, 33);
    constexpr int Rows = 3;
    for (int row = 0; row < Rows && size_t(monitorTaskOffset + row) < cpuSample.taskCount; ++row) {
        const auto& task = cpuSample.tasks[monitorTaskOffset + row];
        const int y = 95 + row * 11;
        char percent[8];
        snprintf(percent, sizeof(percent), "%u%%", task.load);
        drawText(task.name, 12, y, width - 60, 1, theme.text);
        drawText(percent, width - 42, y, 30, 1, theme.accent);
    }
}

String heapKiB(uint32_t bytes) {
    return String(bytes / 1024) + tr(" КиБ", " KiB");
}

String monitorBytes(uint32_t bytes) {
    if (bytes < 1024) {
        return String(bytes) + " B";
    }
    return String(bytes / 1024.0f, 1) + tr(" КиБ", " KiB");
}

int monitorBodyBottom() {
    return drawTarget->height() - 6;
}

int monitorScrollLimit(int detailRows) {
    return std::max(0, MonitorDetailTop + detailRows * MonitorLineHeight - monitorBodyBottom());
}

int ramDetailRows() {
    return 5 + ramDetails.stackCount;
}

int storageDetailRows() {
    return 3 + flashLayout.count * 2 + (monitorLogBytes || monitorOldLogBytes)
        + (monitorLogBytes > 0) + (monitorOldLogBytes > 0);
}

bool monitorDetailVisible(int row, int scroll) {
    const int y = MonitorDetailTop + row * MonitorLineHeight - scroll;
    return y + MonitorLineHeight > MonitorBodyTop && y < monitorBodyBottom();
}

void drawMonitorDetail(int row, int scroll, const char* label, const String& value, bool heading = false) {
    if (!monitorDetailVisible(row, scroll)) {
        return;
    }
    const int y = MonitorDetailTop + row * MonitorLineHeight - scroll;
    const auto& theme = themeColors();
    const int right = drawTarget->width() - 16;
    drawTarget->setTextSize(1);
    const bool unicode = hasUnicode(value.c_str());
    if (unicode) {
        drawTarget->setFont(&fonts::efontJA_12);
    }
    const int valueWidth = drawTarget->textWidth(value);
    if (unicode) {
        drawTarget->setFont(&fonts::Font0);
    }
    drawText(label, 11, y, right - 11 - (valueWidth ? valueWidth + 6 : 0), 1,
             heading ? theme.heading : theme.text);
    if (valueWidth) {
        drawText(value.c_str(), right - valueWidth, y, valueWidth, 1, theme.accent);
    }
}

void drawMonitorScrollbar(int scroll, int limit) {
    if (!limit) {
        return;
    }
    const auto& theme = themeColors();
    const int x = drawTarget->width() - 8;
    const int height = monitorBodyBottom() - MonitorBodyTop;
    const int thumb = std::max(8, height * height / (height + limit));
    drawTarget->drawFastVLine(x, MonitorBodyTop, height, theme.background);
    drawTarget->drawFastVLine(x, MonitorBodyTop + scroll * (height - thumb) / limit, thumb, theme.accent);
}

void drawMonitorRam() {
    const auto& theme = themeColors();
    const int width = drawTarget->width();
    const int scroll = monitorRamScroll;
    if (scroll < MonitorDetailTop - MonitorBodyTop) {
        const String used = tr("В куче ", "Heap ") + heapKiB(monitorHeap - monitorHeapFree) + " / " + heapKiB(monitorHeap);
        drawText(used.c_str(), 11, 43 - scroll, width - 22, 1, theme.heading);
        drawMonitorGraph(heapHistory, 55 - scroll, 45);
        const String low = tr("Свободно ", "Free ") + heapKiB(monitorHeapFree) + tr("  Мин. ", "  Low ") + heapKiB(monitorHeapMin);
        const String block = tr("Крупнейший блок ", "Largest block ") + heapKiB(monitorHeapLargest);
        drawText(low.c_str(), 11, 107 - scroll, width - 22, 1, theme.text);
        drawText(block.c_str(), 11, 119 - scroll, width - 22, 1, theme.text);
    }
    if (scroll) {
        drawMonitorDetail(0, scroll, tr("Статическая DRAM", "Static DRAM"), monitorBytes(ramDetails.staticData));
        drawMonitorDetail(1, scroll, tr("PSRAM занято / всего", "PSRAM used / total"), ramDetails.psramTotal
            ? heapKiB(ramDetails.psramUsed) + " / " + heapKiB(ramDetails.psramTotal) : String(tr("Нет", "None")));
        drawMonitorDetail(2, scroll, tr("Буфер экрана", "Display buffer"), frameBuffer
            ? monitorBytes((width + 1) / 2 * drawTarget->height()) : String(tr("Напрямую", "Direct")));
        drawMonitorDetail(3, scroll, tr("Показано задач", "Tasks shown"),
                          String(ramDetails.stackCount) + " / " + String(ramDetails.totalTasks));
        drawMonitorDetail(4, scroll, tr("Стеки задач", "Task stacks"), tr("Пик / резерв", "Peak / reserve"), true);
        for (size_t i = 0; i < ramDetails.stackCount; ++i) {
            if (monitorDetailVisible(5 + i, scroll)) {
                const auto& task = ramDetails.stacks[i];
                drawMonitorDetail(5 + i, scroll, task.name,
                                  monitorBytes(task.peak) + " / " + monitorBytes(task.reserved));
            }
        }
    }
    drawMonitorScrollbar(scroll, monitorScrollLimit(ramDetailRows()));
}

void drawMonitorStorage() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int x = 10;
    const int width = display.width() - 20;
    const int scroll = monitorStorageScroll;
    const uint32_t unassigned = flashLayout.total - std::min(flashLayout.total, flashLayout.assigned);
    if (scroll < MonitorDetailTop - MonitorBodyTop) {
        const String flash = tr("Флеш ", "Flash ") + String(flashLayout.total / 1048576) + tr(" МБ / ", " MB / ")
            + String(double(unassigned) / 1048576, 2) + tr(" МБ свободно", " MB free");
        drawText(flash.c_str(), x, 44 - scroll, width, 1, theme.heading);
        display.fillRoundRect(x, 56 - scroll, width, 10, 2, theme.background);
        if (flashLayout.total) {
            const int prefix = uint64_t(flashLayout.bootArea) * width / flashLayout.total;
            display.fillRect(x, 56 - scroll, prefix, 10, theme.text);
            for (size_t i = 0; i < flashLayout.count; ++i) {
                const auto& segment = flashLayout.segments[i];
                const int left = uint64_t(segment.offset) * width / flashLayout.total;
                const int right = uint64_t(segment.offset + segment.size) * width / flashLayout.total;
                const uint32_t color = segment.runningApp ? theme.accent
                    : (segment.kind == FlashKind::App ? theme.heading : theme.text);
                display.fillRect(x + left, 56 - scroll, std::max(1, right - left - 1), 10, color);
            }
        }
        const String app = tr("Прошивка Гермеса ", "Hermes firmware ") + heapKiB(flashLayout.appImage);
        drawText(app.c_str(), x, 72 - scroll, width, 1, theme.text);

        const uint64_t sdTotal = homeStatsCache.totalBytes;
        if (sdTotal && homeStatsCache.freeBytes != UINT64_MAX) {
            const uint64_t sdUsed = sdTotal - std::min(sdTotal, homeStatsCache.freeBytes);
            const String sd = "microSD " + formatBytes(sdUsed) + " / " + formatBytes(sdTotal);
            drawText(sd.c_str(), x, 94 - scroll, width, 1, theme.heading);
            display.fillRoundRect(x, 108 - scroll, width, 10, 2, theme.background);
            const int occupied = sdUsed * width / sdTotal;
            if (occupied) {
                display.fillRoundRect(x, 108 - scroll, occupied, 10, 2, theme.accent);
            }
        } else {
            drawText(tr("Нет данных microSD", "microSD unavailable"), x, 96 - scroll, width, 1, theme.text);
        }
    }

    if (!scroll) {
        drawMonitorScrollbar(0, monitorScrollLimit(storageDetailRows()));
        return;
    }
    int row = 0;
    drawMonitorDetail(row++, scroll, tr("Встроенная память", "Onboard storage"), tr("Резерв", "Reserved"), true);
    drawMonitorDetail(row++, scroll, tr("Загрузчик и разметка", "Bootloader and layout"), heapKiB(flashLayout.bootArea));
    for (size_t i = 0; i < flashLayout.count; ++i) {
        const auto& segment = flashLayout.segments[i];
        if (monitorDetailVisible(row, scroll)) {
            char title[38];
            snprintf(title, sizeof(title), "%s%s", segment.label, segment.runningApp ? tr(" (активен)", " (active)") : "");
            drawMonitorDetail(row, scroll, title, heapKiB(segment.size), true);
        }
        if (!monitorDetailVisible(++row, scroll)) {
            ++row;
            continue;
        }
        const char* description = tr("Раздел данных", "Data partition");
        String usage;
        switch (segment.kind) {
        case FlashKind::App:
            description = segment.usageKnown ? tr("  Образ прошивки", "  Firmware image")
                : (segment.hasImageHeader ? tr("  Размер неизвестен", "  Size unknown") : tr("  Нет заголовка образа", "  Image header missing"));
            if (segment.usageKnown) {
                usage = monitorBytes(segment.used);
            }
            break;
        case FlashKind::Nvs:
            description = segment.usageKnown ? tr("  Занято записей NVS", "  NVS entries in use") : tr("  Настройки (NVS)", "  Settings (NVS)");
            if (segment.usageKnown) {
                usage = String(segment.used) + " / " + String(segment.capacity);
            }
            break;
        case FlashKind::Ota: description = tr("  Выбор раздела загрузки", "  Boot partition selection"); break;
        case FlashKind::Spiffs:
            description = segment.usageKnown ? tr("  Занято / всего", "  Used / total") : tr("  Файловая система недоступна", "  File system unavailable");
            if (segment.usageKnown) {
                usage = heapKiB(segment.used) + " / " + heapKiB(segment.capacity);
            }
            break;
        case FlashKind::CoreDump:
            description = segment.usageKnown ? tr("  Дамп сбоя", "  Crash dump") : tr("  Дамп сбоя недоступен", "  Crash dump unavailable");
            if (segment.usageKnown) {
                usage = monitorBytes(segment.used);
            }
            break;
        case FlashKind::Other: break;
        }
        drawMonitorDetail(row++, scroll, description, usage);
    }
    drawMonitorDetail(row++, scroll, tr("Вне разделов", "Unpartitioned"), heapKiB(unassigned));
    if (monitorLogBytes || monitorOldLogBytes) {
        drawMonitorDetail(row++, scroll, tr("Диагностические файлы", "Diagnostic files"), "", true);
    }
    if (monitorLogBytes) {
        drawMonitorDetail(row++, scroll, "  hermes.log", monitorBytes(monitorLogBytes));
    }
    if (monitorOldLogBytes) {
        drawMonitorDetail(row++, scroll, "  hermes.old", monitorBytes(monitorOldLogBytes));
    }
    drawMonitorScrollbar(scroll, monitorScrollLimit(storageDetailRows()));
}

void drawMonitorBody() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int width = display.width() - 12;
    const int height = monitorBodyBottom() - MonitorBodyTop;
    display.startWrite();
    display.setClipRect(6, MonitorBodyTop, width, height);
    display.fillRect(6, MonitorBodyTop, width, height, theme.panel);
    display.setTextDatum(textdatum_t::top_left);
    display.setFont(&fonts::Font0);
    switch (monitorTab) {
    case MonitorTab::CPU: drawMonitorCpu(); break;
    case MonitorTab::RAM: drawMonitorRam(); break;
    case MonitorTab::Storage: drawMonitorStorage(); break;
    }
    display.clearClipRect();
    display.endWrite();
    invalidate(6, MonitorBodyTop, width, height);
}

void drawMonitorTabs() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    constexpr UiText labels[] = {{"ЦП", "CPU"}, {"ОЗУ", "RAM"}, {"Память", "Storage"}};
    const int cell = (display.width() - 14) / 3;
    display.startWrite();
    display.fillRect(7, 22, 3 * cell, 15, theme.panel);
    for (int i = 0; i < 3; ++i) {
        const int x = 7 + i * cell;
        const bool selected = i == int(monitorTab);
        if (selected) {
            display.fillRoundRect(x, 22, cell - 2, 15, 3, theme.background);
            display.drawFastHLine(x + 4, 36, cell - 10, theme.accent);
        }
        drawText(labels[i].get(), x + 8, 26, cell - 14, 1, selected ? theme.accent : theme.text);
    }
    display.endWrite();
    invalidate(7, 22, 3 * cell, 15);
}

void sampleMonitorRam() {
    multi_heap_info_t heap{};
    heap_caps_get_info(&heap, MALLOC_CAP_INTERNAL);
    monitorHeap = heap.total_allocated_bytes + heap.total_free_bytes;
    monitorHeapFree = heap.total_free_bytes;
    monitorHeapMin = heap.minimum_free_bytes;
    monitorHeapLargest = heap.largest_free_block;
    if (monitorHeap) {
        heapHistory.push((monitorHeap - monitorHeapFree) * 100 / monitorHeap);
    }
}

void sampleMonitorRamDetails() {
    collectRamDetails(ramDetails);
    monitorRamScroll = std::min(monitorRamScroll, monitorScrollLimit(ramDetailRows()));
}

bool sampleMonitorFlashUsage() {
    const bool changed = updateFlashUsage(flashLayout);
    size_t logBytes, oldLogBytes;
    diagLogFileSizes(logBytes, oldLogBytes);
    const bool logsChanged = logBytes != monitorLogBytes || oldLogBytes != monitorOldLogBytes;
    monitorLogBytes = logBytes;
    monitorOldLogBytes = oldLogBytes;
    monitorStorageScroll = std::min(monitorStorageScroll, monitorScrollLimit(storageDetailRows()));
    return changed || logsChanged;
}

void switchMonitorTab(int step) {
    if (monitorTab == MonitorTab::CPU) {
        endCpuMonitor();
    }
    monitorTab = static_cast<MonitorTab>((int(monitorTab) + step + 3) % 3);
    const uint32_t now = millis();
    nextMonitorSample = now + 1000;
    switch (monitorTab) {
    case MonitorTab::CPU:
        beginCpuMonitor();
        break;
    case MonitorTab::RAM:
        sampleMonitorRam();
        sampleMonitorRamDetails();
        nextRamDetailsSample = now + 2000;
        break;
    case MonitorTab::Storage:
        if (!monitorFlashLoaded) {
            flashLayout = readFlashLayout();
            monitorFlashLoaded = true;
        }
        sampleMonitorFlashUsage();
        nextStorageSample = now + 3000;
        break;
    }
    drawMonitorTabs();
    drawMonitorBody();
}

void openMonitor() {
    monitorTab = MonitorTab::CPU;
    monitorTaskOffset = 0;
    monitorRamScroll = 0;
    monitorStorageScroll = 0;
    cpuHistory = {};
    heapHistory = {};
    cpuSample = {};
    monitorScrollDirection = 0;
    beginCpuMonitor();
    monitorRunning = true;
    nextMonitorSample = millis() + 1000;
    page = Page::Monitor;
    pageFrame(nullptr);
    drawMonitorTabs();
    drawMonitorBody();
}

void updateMonitorScroll() {
    auto& keyboard = M5Cardputer.Keyboard;
    const int direction = keyboard.isKeyPressed(';') ? -1 : (keyboard.isKeyPressed('.') ? 1 : 0);
    if (!direction) {
        monitorScrollDirection = 0;
        return;
    }
    const uint32_t now = millis();
    const bool newPress = direction != monitorScrollDirection;
    if (!newPress && static_cast<int32_t>(now - nextMonitorScroll) < 0) {
        return;
    }
    monitorScrollDirection = direction;
    nextMonitorScroll = now + (newPress ? 280 : 100);
    int* offset = &monitorTaskOffset;
    int maximum = std::max(0, int(cpuSample.taskCount) - 3);
    int step = direction;
    if (monitorTab == MonitorTab::RAM) {
        offset = &monitorRamScroll;
        maximum = monitorScrollLimit(ramDetailRows());
        step *= MonitorLineHeight;
    } else if (monitorTab == MonitorTab::Storage) {
        offset = &monitorStorageScroll;
        maximum = monitorScrollLimit(storageDetailRows());
        step *= MonitorLineHeight;
    }
    const int next = std::max(0, std::min(maximum, *offset + step));
    if (next != *offset) {
        *offset = next;
        drawMonitorBody();
    }
}

void updateMonitor() {
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextMonitorSample) < 0) {
        return;
    }
    nextMonitorSample = now + 1000;
    if (monitorTab == MonitorTab::CPU) {
        collectCpuSample(cpuSample);
        if (cpuSample.available) {
            cpuHistory.push(cpuSample.load);
        }
        monitorTaskOffset = std::min(monitorTaskOffset, std::max(0, int(cpuSample.taskCount) - 3));
        drawMonitorBody();
    } else if (monitorTab == MonitorTab::RAM) {
        sampleMonitorRam();
        const bool summaryVisible = monitorRamScroll < MonitorDetailTop - MonitorBodyTop;
        if (monitorRamScroll && static_cast<int32_t>(now - nextRamDetailsSample) >= 0) {
            nextRamDetailsSample = now + 2000;
            sampleMonitorRamDetails();
            drawMonitorBody();
        } else if (summaryVisible) {
            drawMonitorBody();
        }
    } else if (static_cast<int32_t>(now - nextStorageSample) >= 0) {
        nextStorageSample = now + 3000;
        if (sampleMonitorFlashUsage() && monitorStorageScroll) {
            drawMonitorBody();
        }
    }
}

String truncateUtf8(const String& text, size_t maxBytes) {
    if (text.length() <= maxBytes) {
        return text;
    }
    size_t end = maxBytes;
    while (end > 0 && (static_cast<uint8_t>(text[end]) & 0xC0) == 0x80) {
        --end;
    }
    return text.substring(0, end);
}

bool loadHistory() {
    if (!takeCard()) {
        return false;
    }
    bool ok = false;
    if (mountCard()) {
        std::vector<std::pair<String, String>> notes;
        File directory = SD.open(Recordings);
        if (directory && directory.isDirectory()) {
            for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
                const String name = entry.name();
                if (!entry.isDirectory() && name.endsWith(".txt")) {
                    const String id = name.substring(0, name.length() - 4);
                    if (id.length() == 16) {
                        File file = SD.open(entry.path(), FILE_READ);
                        String preview;
                        if (file && file.size() < 24000) {
                            const String content = file.readString();
                            JsonDocument document;
                            if (!deserializeJson(document, content) && document["a"].is<const char*>()) {
                                preview = document["q"] | "";
                                if (preview.isEmpty()) {
                                    preview = document["a"] | "";
                                }
                            } else {
                                preview = content;
                            }
                        }
                        if (file) {
                            file.close();
                        }
                        preview.replace('\n', ' ');
                        notes.emplace_back(id, truncateUtf8(preview, 60));
                    }
                }
                entry.close();
            }
        }
        directory.close();
        std::sort(notes.begin(), notes.end(),
                  [](const std::pair<String, String>& left, const std::pair<String, String>& right) {
                      return left.first > right.first;
                  });
        while (notes.size() > MaxHistoryNotes) {
            const String id = notes.back().first;
            SD.remove(String(Recordings) + "/" + id + ".txt");
            SD.remove(String(Recordings) + "/" + id + ".wav");
            SD.remove(String(Recordings) + "/" + id + ".msg");
            SD.remove(String(Recordings) + "/" + id + ".ses");
            notes.pop_back();
        }
        unmountCard();
        historyIds.clear();
        historyPreviews.clear();
        for (const auto& note : notes) {
            historyIds.push_back(note.first);
            historyPreviews.push_back(note.second);
        }
        ok = true;
    }
    releaseCard();
    return ok;
}

constexpr size_t HistoryVisibleRows = 5;

void drawHistoryRow(size_t i, size_t first) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + static_cast<int>(i - first) * 16;
    const bool selected = i == static_cast<size_t>(historySelection);
    invalidate(6, y - 2, display.width() - 12, 15);
    display.fillRect(6, y - 2, display.width() - 12, 15, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 14, 3, theme.background);
    }
    const unsigned long number = strtoul(historyIds[i].substring(0, 8).c_str(), nullptr, 16);
    const String label = String(number) + ". " + historyPreviews[i];
    display.setFont(&fonts::efontJA_12);
    display.setTextSize(1);
    drawText(label.c_str(), 14, y, display.width() - 28, 1, selected ? theme.accent : theme.heading);
    display.setFont(&fonts::Font0);
}

void drawHistoryRows() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    invalidate(6, 38, display.width() - 12, HistoryVisibleRows * 16 + 2);
    display.fillRect(6, 38, display.width() - 12, HistoryVisibleRows * 16 + 2, theme.panel);
    const size_t count = historyIds.size();
    const size_t first = historySelection / HistoryVisibleRows * HistoryVisibleRows;
    for (size_t i = first; i < std::min(count, first + HistoryVisibleRows); ++i) {
        drawHistoryRow(i, first);
    }
    display.endWrite();
}

void moveHistorySelection(int delta) {
    const size_t count = historyIds.size();
    if (!count) {
        return;
    }
    const size_t previous = historySelection;
    const size_t previousFirst = previous / HistoryVisibleRows * HistoryVisibleRows;
    historySelection = (historySelection + delta + count) % count;
    const size_t first = historySelection / HistoryVisibleRows * HistoryVisibleRows;
    if (first == previousFirst) {
        auto& display = *drawTarget;
        display.startWrite();
        drawHistoryRow(previous, first);
        drawHistoryRow(historySelection, first);
        display.endWrite();
    } else {
        drawHistoryRows();
    }
}

void showHistory() {
    if (historyDirty || !historyLoaded) {
        if (loadHistory()) {
            historyLoaded = true;
            historyDirty = false;
        }
    }
    historySelection = 0;
    pageFrame(tr("История", "History"));
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    if (historyIds.empty()) {
        drawText(tr("Сохранённых заметок пока нет", "No saved notes"), 8, 50, display.width() - 16, 1, theme.text);
    } else {
        drawHistoryRows();
    }
    drawScreenDots();
    Serial.println("History");
}

bool loadNoteFields(const String& id, String& transcript, String& reply, String& session) {
    bool loaded = false;
    if (takeCard()) {
        if (mountCard()) {
            File file = SD.open(String(Recordings) + "/" + id + ".txt", FILE_READ);
            if (file && file.size() < 24000) {
                const String content = file.readString();
                JsonDocument document;
                if (!deserializeJson(document, content) && document["a"].is<const char*>()) {
                    transcript = document["q"] | "";
                    reply = document["a"] | "";
                    session = document["s"] | "";
                } else {
                    transcript = "";
                    reply = content;
                    session = "";
                }
                loaded = true;
            }
            if (file) {
                file.close();
            }
            unmountCard();
        }
        releaseCard();
    }
    return loaded;
}

void openHistoryNote() {
    if (historyIds.empty()) {
        return;
    }
    const String id = historyIds[historySelection];
    latestNoteId = id;
    String transcript;
    String reply;
    String session;
    if (loadNoteFields(id, transcript, reply, session)) {
        latestTranscript = transcript;
        latestReply = reply;
        currentSessionId = session;
    }
    resetReplyScroll();
    replyBackScreen = 1;
    page = Page::Reply;
    showReply();
}

void loadEvents() {
    eventTexts.clear();
    eventIds.clear();
    eventRead.clear();
    unreadEvents = 0;
    if (!takeCard()) {
        return;
    }
    if (mountCard()) {
        File file = SD.open("/hermes/events.json", FILE_READ);
        if (file) {
            JsonDocument document;
            if (!deserializeJson(document, file.readString())) {
                JsonArrayConst arr = document.as<JsonArrayConst>();
                for (int i = static_cast<int>(arr.size()) - 1; i >= 0; --i) {
                    JsonObjectConst entry = arr[i];
                    const char* text = entry["text"] | "";
                    if (isBridgeTestNotification(text)) {
                        continue;
                    }
                    eventIds.push_back(entry["id"] | uint32_t{0});
                    eventTexts.push_back(truncateUtf8(String(text), 60));
                    const bool read = entry["read"] | false;
                    eventRead.push_back(read);
                    if (!read) {
                        ++unreadEvents;
                    }
                }
            }
            file.close();
        }
        unmountCard();
    }
    releaseCard();
}

constexpr size_t NotificationVisibleRows = 5;

void drawNotificationRow(size_t i, size_t first) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + static_cast<int>(i - first) * 16;
    const bool selected = i == static_cast<size_t>(notificationSelection);
    invalidate(6, y - 2, display.width() - 12, 15);
    display.fillRect(6, y - 2, display.width() - 12, 15, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 14, 3, theme.background);
    }
    if (!eventRead[i]) {
        display.fillCircle(11, y + 4, 2, theme.signal);
    }
    display.setFont(&fonts::efontJA_12);
    display.setTextSize(1);
    drawText(eventTexts[i].c_str(), 18, y, display.width() - 34, 1, selected ? theme.accent : theme.heading);
    display.setFont(&fonts::Font0);
}

void drawNotificationRows() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    invalidate(6, 38, display.width() - 12, NotificationVisibleRows * 16 + 2);
    display.fillRect(6, 38, display.width() - 12, NotificationVisibleRows * 16 + 2, theme.panel);
    const size_t count = eventTexts.size();
    const size_t first = notificationSelection / NotificationVisibleRows * NotificationVisibleRows;
    for (size_t i = first; i < std::min(count, first + NotificationVisibleRows); ++i) {
        drawNotificationRow(i, first);
    }
    display.endWrite();
}

void moveNotificationSelection(int delta) {
    const size_t count = eventTexts.size();
    if (!count) {
        return;
    }
    const size_t previous = notificationSelection;
    const size_t previousFirst = previous / NotificationVisibleRows * NotificationVisibleRows;
    notificationSelection = (notificationSelection + delta + count) % count;
    const size_t first = notificationSelection / NotificationVisibleRows * NotificationVisibleRows;
    auto& display = *drawTarget;
    display.startWrite();
    if (first == previousFirst) {
        drawNotificationRow(previous, first);
        drawNotificationRow(notificationSelection, first);
    } else {
        display.endWrite();
        drawNotificationRows();
        return;
    }
    display.endWrite();
}

void openNotification() {
    if (eventTexts.empty()) {
        return;
    }
    const size_t index = notificationSelection;
    if (takeCard()) {
        if (mountCard()) {
            JsonDocument document;
            File file = SD.open("/hermes/events.json", FILE_READ);
            if (file) {
                deserializeJson(document, file.readString());
                file.close();
            }
            JsonArray arr = document.as<JsonArray>();
            for (JsonObject entry : arr) {
                if ((entry["id"] | uint32_t{0}) != eventIds[index]) {
                    continue;
                }
                entry["read"] = true;
                File out = SD.open("/hermes/events.json", FILE_WRITE);
                if (out) {
                    serializeJson(document, out);
                    out.close();
                }
                break;
            }
            unmountCard();
        }
        releaseCard();
    }
    if (!eventRead[index]) {
        eventRead[index] = true;
        --unreadEvents;
    }
    latestReply = eventTexts[index];
    latestTranscript = "";
    latestNoteId = "";
    currentSessionId = "";
    resetReplyScroll();
    replyBackScreen = 2;
    page = Page::Reply;
    showReply();
    drawStatusBar();
}

void showNotifications() {
    loadEvents();
    notificationSelection = 0;
    pageFrame(tr("Уведомления", "Notifications"));
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    if (eventTexts.empty()) {
        drawText(tr("Уведомлений пока нет", "No notifications"), 8, 50, display.width() - 16, 1, theme.text);
    } else {
        drawNotificationRows();
    }
    drawScreenDots();
    Serial.println("Notifications");
}


void showScreen(int index) {
    screenIndex = ((index % ScreenCount) + ScreenCount) % ScreenCount;
    switch (screenIndex) {
    case 0:
        page = Page::Home;
        showHome();
        break;
    case 1:
        page = Page::History;
        showHistory();
        break;
    case 2:
        page = Page::Notifications;
        showNotifications();
        break;
    default:
        page = Page::Settings;
        showSettings();
        break;
    }
}


void findBeep() {
    if (silentMode || audioBusy()) {
        return;
    }
    stopMic();
    auto& speaker = M5Cardputer.Speaker;
    applyVolume();
    speaker.tone(2093, 110);
    delay(150);
    speaker.tone(2637, 110);
    delay(150);
    speaker.tone(2093, 220);
    delay(240);
    speaker.end();
}

void drawThemeRow(size_t i) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + static_cast<int>(i) * 18;
    const bool selected = static_cast<int>(i) == themeSelection;
    invalidate(6, y - 2, display.width() - 12, 17);
    display.fillRect(6, y - 2, display.width() - 12, 17, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 16, 4, theme.background);
    }
    display.fillRoundRect(14, y, 14, 9, 2, uiColor(FirstSwatch + i, Themes[i].accent));
    drawText(Themes[i].name.get(), 36, y, display.width() - 70, 1, selected ? theme.accent : theme.heading);
    if (i == themeIndex) {
        display.fillCircle(display.width() - 18, y + 4, 3, theme.accent);
    }
}

void showThemes() {
    pageFrame(tr("Цветовая тема", "Color theme"));
    for (size_t i = 0; i < ThemeCount; ++i) {
        drawThemeRow(i);
    }
    Serial.println("Color theme");
}

size_t wifiListCount() {
    return listSavedWifi ? savedWifiCount : nearbyWifi.count;
}

String wifiListName(size_t index) {
    return listSavedWifi ? savedWifi[index] : String(nearbyWifi.entries[index].name);
}

constexpr size_t WifiVisibleRows = 5;

void drawWifiRow(size_t i, size_t first) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 48 + static_cast<int>(i - first) * 14;
    const bool selected = i == wifiSelection;
    invalidate(6, y - 2, display.width() - 12, 13);
    display.fillRect(6, y - 2, display.width() - 12, 13, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 12, 3, theme.background);
    }
    const String name = wifiListName(i);
    drawText(name.c_str(), 14, y, display.width() - 56, 1, selected ? theme.accent : theme.heading);
    if (name == currentWifi) {
        drawText(tr("Вкл.", "On"), display.width() - 36, y, 24, 1, theme.accent);
    }
}

void drawWifiRows() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    invalidate(6, 46, display.width() - 12, WifiVisibleRows * 14 + 2);
    display.fillRect(6, 46, display.width() - 12, WifiVisibleRows * 14 + 2, theme.panel);
    const size_t count = wifiListCount();
    const size_t first = wifiSelection / WifiVisibleRows * WifiVisibleRows;
    for (size_t i = first; i < std::min(count, first + WifiVisibleRows); ++i) {
        drawWifiRow(i, first);
    }
}

void moveWifiSelection(int delta) {
    const size_t count = wifiListCount();
    const size_t previous = wifiSelection;
    const size_t previousFirst = previous / WifiVisibleRows * WifiVisibleRows;
    wifiSelection = (wifiSelection + delta + count) % count;
    const size_t first = wifiSelection / WifiVisibleRows * WifiVisibleRows;
    if (first == previousFirst) {
        drawWifiRow(previous, first);
        drawWifiRow(wifiSelection, first);
    } else {
        drawWifiRows();
    }
}

void showWifi() {
    const char* title = listSavedWifi ? tr("Сохранённые сети", "Saved networks") : tr("Сети поблизости", "Nearby networks");
    pageFrame(title);
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const size_t count = wifiListCount();
    wifiSelection = count ? std::min(wifiSelection, count - 1) : 0;
    const bool overrideList = !pendingWifi.isEmpty();
    const String status = overrideList ? tr("Подключаюсь…", "Connecting…") : String(wifiMessage);
    const char* message = !status.isEmpty() ? status.c_str()
                          : scanningWifi    ? tr("Ищу сети…", "Looking for networks…")
                          : count == 0      ? tr("Сетей нет", "No networks found")
                                            : "";
    display.fillRect(8, 36, display.width() - 16, 10, theme.panel);
    if (*message) {
        drawText(message, 8, 36, display.width() - 16, 1, theme.accent);
    }
    drawWifiRows();
    Serial.printf("%s | %s\n", title, message);
}

void openWifi() {
    wifiBackPage = page;
    page = Page::Wifi;
    listSavedWifi = false;
    wifiSelection = 0;
    wifiMessage = "";
    scanningWifi = true;
    savedWifiCount = savedWifiNames(savedWifi);
    requestWifiScan();
    showWifi();
}

void drawWifiInput() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int capacity = std::max(3L, (display.width() - 16L) / 6L);
    const int start = std::max(0, static_cast<int>(wifiInput.length()) - capacity);
    invalidate(8, 62, display.width() - 16, 14);
    display.fillRect(8, 62, display.width() - 16, 14, theme.panel);
    String visible = wifiInput.substring(start);
    visible += '|';
    drawText(visible.c_str(), 8, 64, display.width() - 16, 1, theme.accent);
}

void showWifiEntry() {
    const bool password = page == Page::Password;
    pageFrame(password ? tr("Пароль Wi-Fi", "Wi-Fi password") : tr("Имя сети", "Network name"));
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    if (password) {
        drawText(wifiName.c_str(), 8, 42, display.width() - 16, 1, theme.text);
    }
    drawWifiInput();
    Serial.println(password ? "Wi-Fi password" : "Network name");
}

void connectSelectedWifi(const String& name) {
    if (connectSavedWifi(name)) {
        pendingWifi = name;
        wifiAttemptedAt = millis();
        wifiMessage = "";
    } else {
        wifiMessage = tr("Ошибка подключения", "Could not connect");
    }
    showWifi();
}

void storeWifi(const String& name, const String& password) {
    page = Page::Wifi;
    failedWifi = "";
    if (!saveKnownNetwork(name, password)) {
        wifiMessage = tr("Не сохранено · K — список сетей", "Save failed · K: networks");
        showWifi();
        return;
    }
    savedWifiCount = savedWifiNames(savedWifi);
    connectSelectedWifi(name);
}

void editWifi() {
    const auto keys = M5Cardputer.Keyboard.keysState();
    if (keys.enter) {
        if (page == Page::NetworkName && !wifiInput.isEmpty()) {
            wifiName = wifiInput;
            wifiInput = "";
            page = Page::Password;
            showWifiEntry();
            return;
        } else if (page == Page::Password) {
            storeWifi(wifiName, wifiInput);
            wifiInput = "";
            return;
        }
    } else if (keys.del && !wifiInput.isEmpty()) {
        wifiInput.remove(wifiInput.length() - 1);
    } else {
        const unsigned limit = page == Page::Password ? 64 : 32;
        for (char ch : keys.word) {
            if (ch >= 32 && ch <= 126 && wifiInput.length() < limit) {
                wifiInput += ch;
            }
        }
    }
    drawWifiInput();
}

size_t wrapReplyLine(const String& text, size_t start, size_t& end) {
    auto& display = *drawTarget;
    const int maxWidth = display.width() - 16;
    end = start;
    size_t lastSpace = start;
    while (end < text.length() && text[end] != '\n') {
        size_t next = end + 1;
        while (next < text.length() && (static_cast<uint8_t>(text[next]) & 0xC0) == 0x80) {
            ++next;
        }
        if (end > start && display.textWidth(text.substring(start, next)) > maxWidth) {
            if (lastSpace > start) {
                end = lastSpace;
            }
            break;
        }
        if (text[end] == ' ') {
            lastSpace = end;
        }
        end = next;
    }
    size_t next = end;
    while (next < text.length() && (text[next] == ' ' || text[next] == '\n')) {
        ++next;
    }
    return next;
}

int replyLineHeight() {
    return drawTarget->fontHeight() - 1;
}

int drawReplySegment(const String& text, int y, int& row, uint32_t color, int maxRows) {
    auto& display = *drawTarget;
    display.setTextColor(color);
    const bool preview = page != Page::Reply;
    const int glyphHeight = display.fontHeight();
    const int lineHeight = preview ? glyphHeight + 2 : replyLineHeight();
    size_t start = 0;
    while (start < text.length() && y + glyphHeight <= display.height() - 6 && row < maxRows) {
        size_t end;
        const size_t next = wrapReplyLine(text, start, end);
        if (row++ >= replyOffset) {
            display.drawString(text.substring(start, end), 8, y);
            y += lineHeight;
        }
        start = next;
    }
    return y;
}

String sanitizeEmoji(const String& text) {
    String out;
    out.reserve(text.length());
    size_t i = 0;
    while (i < text.length()) {
        const uint8_t b0 = static_cast<uint8_t>(text[i]);
        uint32_t cp = b0;
        size_t len = 1;
        if (b0 >= 0xF0) { cp = b0 & 0x07; len = 4; }
        else if (b0 >= 0xE0) { cp = b0 & 0x0F; len = 3; }
        else if (b0 >= 0xC0) { cp = b0 & 0x1F; len = 2; }
        for (size_t k = 1; k < len && i + k < text.length(); ++k) {
            cp = (cp << 6) | (static_cast<uint8_t>(text[i + k]) & 0x3F);
        }
        const char* repl = nullptr;
        switch (cp) {
            case 0x1F60A: case 0x1F642: case 0x1F600: case 0x1F603: case 0x1F604: repl = ":)"; break;
            case 0x1F602: case 0x1F923: repl = ":D"; break;
            case 0x1F609: repl = ";)"; break;
            case 0x1F60D: case 0x1F970: case 0x2764: repl = "<3"; break;
            case 0x1F60E: repl = "8)"; break;
            case 0x1F914: repl = ":?"; break;
            case 0x1F605: repl = ":')"; break;
            case 0x1F62D: repl = ":''("; break;
            case 0x1F622: case 0x1F641: case 0x2639: repl = ":("; break;
            case 0x1F621: case 0x1F620: repl = ">:("; break;
            case 0x1F44D: repl = "(y)"; break;
            case 0x1F44E: repl = "(n)"; break;
            case 0x1F44C: repl = tr("(ок)", "(OK)"); break;
            case 0x1F64F: repl = tr("(спасибо)", "(thanks)"); break;
            case 0x1F389: case 0x1F38A: repl = "(!)"; break;
            case 0x2705: case 0x2714: repl = "(v)"; break;
            case 0x274C: case 0x2716: repl = "(x)"; break;
            case 0x2B50: case 0x2728: repl = "(*)"; break;
            case 0x1F525: repl = tr("(огонь)", "(fire)"); break;
            case 0x1F4A1: repl = tr("(идея)", "(idea)"); break;
            case 0x26A0: case 0x2757: repl = "!"; break;
            case 0x2753: repl = "?"; break;
            case 0x1F680: repl = tr("(ракета)", "(rocket)"); break;
            default: break;
        }
        if (repl) {
            out += repl;
        } else if (cp >= 0x1F000 || (cp >= 0x2600 && cp <= 0x27BF) || (cp >= 0x2B00 && cp <= 0x2BFF)
                   || (cp >= 0x2190 && cp <= 0x21FF) || cp == 0xFE0F || cp == 0x200D || cp == 0x20E3) {
            // неизвестный эмодзи или модификатор — пропускаем, чтобы не было квадратов
        } else {
            out += text.substring(i, i + len);
        }
        i += len;
    }
    return out;
}

String replyTranscript() {
    const String text = sanitizeEmoji(latestTranscript);
    return text.isEmpty() ? text : tr("Вы: ", "You: ") + text;
}

void setReplyFont() {
    drawTarget->setFont(ReplyFonts[replyFont].font);
    drawTarget->setTextSize(1);
}

// Convert between wrapped rows and byte positions so zoom preserves the reading position.
struct ReplyLayoutPosition {
    int row = 0;
    size_t byte = 0;
};

ReplyLayoutPosition findReplyPosition(const String& transcript, const String& reply, int targetRow,
                                      size_t targetByte = SIZE_MAX) {
    ReplyLayoutPosition position;
    size_t base = 0;
    const String* sections[] = {&transcript, &reply};
    for (const String* text : sections) {
        size_t start = 0;
        while (start < text->length()) {
            size_t end;
            const size_t next = wrapReplyLine(*text, start, end);
            if (position.row == targetRow || base + next > targetByte) {
                position.byte = base + start;
                return position;
            }
            ++position.row;
            start = next;
        }
        base += text->length();
    }
    position.byte = base;
    return position;
}

constexpr int ReplyBodyTop = 38;
constexpr int ReplySectionGap = 3;

int replyMaxOffset(const String& transcript, const String& reply) {
    const int total = findReplyPosition(transcript, reply, -1).row;
    const int pixels = drawTarget->height() - 6 - ReplyBodyTop;
    const int gap = transcript.isEmpty() || reply.isEmpty() ? 0 : ReplySectionGap;
    const int visible = 1 + (pixels - gap - drawTarget->fontHeight()) / replyLineHeight();
    return std::max(0, total - visible);
}

void moveReply(int delta) {
    auto& display = *drawTarget;
    setReplyFont();
    const String transcript = replyTranscript();
    const String reply = sanitizeEmoji(latestReply);
    replyOffset = std::max(0, std::min(replyOffset + delta, replyMaxOffset(transcript, reply)));
    replyZoomAnchor = SIZE_MAX;
    display.setFont(&fonts::Font0);
    display.setTextSize(1);
}

void drawReplyBody(int yStart) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    setReplyFont();
    int row = 0;
    int y = yStart;
    const String transcript = replyTranscript();
    const String reply = sanitizeEmoji(latestReply);
    if (!transcript.isEmpty()) {
        y = drawReplySegment(transcript, y, row, theme.text);
        if (y != yStart) {
            y += ReplySectionGap;
        }
    }
    drawReplySegment(reply, y, row, theme.heading);
    display.setFont(&fonts::Font0);
    display.setTextSize(1);
}

void drawReplyText() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int zoomX = display.width() - 85;
    display.fillRect(zoomX, 22, 77, 12, theme.panel);
    drawText("Ctrl +/-", zoomX, 24, 48, 1, theme.text);
    for (int i = 0; i < ReplyFontCount; ++i) {
        const int x = zoomX + 55 + i * 8;
        if (i == replyFont) {
            display.fillCircle(x, 27, 2, theme.accent);
        } else {
            display.drawCircle(x, 27, 2, theme.text);
        }
    }
    invalidate(zoomX, 22, 77, 12);
    invalidate(8, 36, display.width() - 16, display.height() - 42);
    display.fillRect(8, 36, display.width() - 16, display.height() - 42, theme.panel);
    if (latestReply.isEmpty() && latestTranscript.isEmpty()) {
        if (awaitingReply) {
            display.setFont(&fonts::efontJA_12);
            display.setTextSize(1);
            display.setTextColor(theme.text);
            const char* status = tr("Заметка сохранена", "Note saved");
            if (bridgePaired() && connection != ConnectionState::Offline
                && connection != ConnectionState::Online) {
                status = convStage == 0 ? tr("Распознаю речь", "Transcribing") : tr("Думаю", "Thinking");
            }
            display.drawString(status, (display.width() - display.textWidth(status)) / 2, 66);
            display.setFont(&fonts::Font0);
        } else {
            drawText(tr("Ответов пока нет", "No replies yet"), 8, 48, display.width() - 16, 1, theme.text);
        }
        return;
    }
    drawReplyBody(ReplyBodyTop);
}

void zoomReply(int delta) {
    const int nextFont = std::max(0, std::min(ReplyFontCount - 1, replyFont + delta));
    if (nextFont == replyFont) {
        return;
    }
    const String transcript = replyTranscript();
    const String reply = sanitizeEmoji(latestReply);
    if (replyZoomAnchor == SIZE_MAX) {
        setReplyFont();
        replyZoomAnchor = findReplyPosition(transcript, reply, replyOffset).byte;
    }
    replyFont = nextFont;
    setReplyFont();
    replyOffset = std::min(findReplyPosition(transcript, reply, -1, replyZoomAnchor).row,
                           replyMaxOffset(transcript, reply));
    drawTarget->setFont(&fonts::Font0);
    drawTarget->setTextSize(1);
    preferences.putUChar("chatFontPx", ReplyFonts[replyFont].pixels);
    drawReplyText();
}

void showReply() {
    pageFrame(tr("Гермес", "Hermes"));
    drawReplyText();
    Serial.println("Hermes reply");
}

bool loadSavedReply() {
    if (!takeCard()) {
        return false;
    }
    String newestId;
    if (mountCard()) {
        File directory = SD.open(Recordings);
        if (directory && directory.isDirectory()) {
            for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
                if (!entry.isDirectory()) {
                    const String path = entry.path();
                    if (path.endsWith(".txt")) {
                        const int slash = path.lastIndexOf('/');
                        const String name = slash >= 0 ? path.substring(slash + 1) : path;
                        if (name.length() == 20) {
                            const String id = name.substring(0, 16);
                            if (id > newestId) {
                                newestId = id;
                            }
                        }
                    }
                }
                entry.close();
            }
        }
        directory.close();
        unmountCard();
    }
    releaseCard();
    if (newestId.isEmpty()) {
        return false;
    }
    String transcript;
    String reply;
    String session;
    if (!loadNoteFields(newestId, transcript, reply, session)) {
        return false;
    }
    latestTranscript = transcript;
    latestReply = reply;
    latestNoteId = newestId;
    currentSessionId = session;
    return !latestReply.isEmpty();
}


void queueTextNote(const String& text) {
    const bool continueSession = textFollowUp && !currentSessionId.isEmpty();
    textFollowUp = false;
    if (!continueSession) {
        currentSessionId = newSessionId();
    }
    if (!takeCard()) {
        return;
    }
    bool saved = false;
    if (mountCard()) {
        if (!SD.exists(Recordings)) {
            SD.mkdir(Recordings);
        }
        const uint32_t sequence = preferences.getUInt("sequence", 0) + 1;
        preferences.putUInt("sequence", sequence);
        char path[48];
        snprintf(path, sizeof(path), "%s/%08lx%08lx.msg", Recordings,
                 static_cast<unsigned long>(sequence), static_cast<unsigned long>(esp_random()));
        File file = SD.open(path, FILE_WRITE);
        if (file) {
            saved = file.print(text) == text.length();
            file.close();
            writeSessionFile(String(path), currentSessionId);
        }
        unmountCard();
    }
    releaseCard();
    if (saved) {
        homeQueueDirty = true;
        wakeNetwork();
    }
}

void drawMessageInput() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    invalidate(8, 44, display.width() - 16, 40);
    display.fillRect(8, 44, display.width() - 16, 40, theme.panel);
    display.setFont(&fonts::efontJA_12);
    display.setTextSize(1);
    const size_t capacity = 28;
    size_t start = messageInput.length() > capacity ? messageInput.length() - capacity : 0;
    while (start < messageInput.length() && (static_cast<uint8_t>(messageInput[start]) & 0xC0) == 0x80) {
        ++start;
    }
    const String visible = messageInput.substring(start) + "|";
    drawText(visible.c_str(), 12, 56, display.width() - 24, 1, theme.accent);
    display.setFont(&fonts::Font0);
}

void showTextInput() {
    pageFrame(tr("Сообщение", "Message"));
    drawMessageInput();
    Serial.println("Message");
}

void editMessage() {
    const auto keys = M5Cardputer.Keyboard.keysState();
    if (keys.enter) {
        if (!messageInput.isEmpty()) {
            queueTextNote(messageInput);
            messageInput = "";
            homeNotice = tr("В очереди", "Queued");
            showScreen(0);
        }
        return;
    }
    if (keys.del) {
        size_t end = messageInput.length();
        if (end > 0) {
            --end;
            while (end > 0 && (static_cast<uint8_t>(messageInput[end]) & 0xC0) == 0x80) {
                --end;
            }
            messageInput.remove(end);
        }
    } else {
        for (char ch : keys.word) {
            if (ch >= 32 && ch <= 126 && messageInput.length() < 200) {
                messageInput += ch;
            }
        }
    }
    drawMessageInput();
}

void drawPhraseRow(int i) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + i * 18;
    const bool selected = i == phraseSelection;
    invalidate(6, y - 2, display.width() - 12, 17);
    display.fillRect(6, y - 2, display.width() - 12, 17, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 16, 4, theme.background);
    }
    display.setFont(&fonts::efontJA_12);
    display.setTextSize(1);
    drawText(QuickPhrases[i].get(), 14, y, display.width() - 28, 1, selected ? theme.accent : theme.heading);
    display.setFont(&fonts::Font0);
}

void showPhrases() {
    phraseSelection = 0;
    pageFrame(tr("Быстрые фразы", "Quick phrases"));
    for (int i = 0; i < QuickPhraseCount; ++i) {
        drawPhraseRow(i);
    }
    Serial.println("Quick phrases");
}

void movePhraseSelection(int delta) {
    const int previous = phraseSelection;
    phraseSelection = (phraseSelection + delta + QuickPhraseCount) % QuickPhraseCount;
    auto& display = *drawTarget;
    display.startWrite();
    drawPhraseRow(previous);
    drawPhraseRow(phraseSelection);
    display.endWrite();
}

constexpr UiText HelpLines[] = {
    {"SPACE зажать - запись голоса", "Hold SPACE to record"},
    {"SPACE 2 раза - ввод текста", "2x SPACE: type a message"},
    {"T - набрать сообщение", "T: type a message"},
    {"P - быстрые фразы", "P: quick phrases"},
    {"B - писк (найти устройство)", "B: beep to find device"},
    {"W - настройки Wi-Fi", "W: Wi-Fi settings"},
    {"2 / U — беспроводной диск", "2 / U: wireless disk"},
    {", / - листать экраны", ", /: switch screens"},
    {". (вниз) - ответ Гермеса", ". (Down): Hermes reply"},
    {"; (вверх) - быстрые настройки", "; (Up): quick settings"},
    {"ENTER - открыть ответ", "ENTER: open reply"},
    {"V - озвучить ответ", "V: read reply aloud"},
    {"T в ответе - продолжить диалог", "T in reply: continue chat"},
    {"Ctrl +/- в чате - размер текста", "Ctrl +/- in chat: text size"},
    {"3x SPACE - голосовой режим", "3x SPACE: voice mode"},
    {"В голосе: ; громче . тише", "Voice: ; louder, . quieter"},
    {"Ctrl + вверх/вниз - яркость", "Ctrl + Up/Down: brightness"},
    {"Opt + вверх/вниз - громкость", "Opt + Up/Down: volume"},
    {"Esc - назад / шторка (главная)", "Esc: back / quick settings"},
};
constexpr int HelpLineCount = sizeof(HelpLines) / sizeof(HelpLines[0]);
constexpr size_t HelpVisibleRows = 5;
int helpSelection = 0;

void drawHelpRow(size_t i, size_t first) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 40 + static_cast<int>(i - first) * 16;
    const bool selected = i == static_cast<size_t>(helpSelection);
    invalidate(6, y - 2, display.width() - 12, 15);
    display.fillRect(6, y - 2, display.width() - 12, 15, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 14, 3, theme.background);
    }
    display.setFont(&fonts::efontJA_12);
    display.setTextSize(1);
    drawText(HelpLines[i].get(), 14, y, display.width() - 28, 1, selected ? theme.accent : theme.heading);
    display.setFont(&fonts::Font0);
}

void drawHelpRows() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    display.startWrite();
    invalidate(6, 38, display.width() - 12, HelpVisibleRows * 16 + 2);
    display.fillRect(6, 38, display.width() - 12, HelpVisibleRows * 16 + 2, theme.panel);
    const size_t count = HelpLineCount;
    const size_t first = helpSelection / HelpVisibleRows * HelpVisibleRows;
    for (size_t i = first; i < std::min(count, first + HelpVisibleRows); ++i) {
        drawHelpRow(i, first);
    }
    display.endWrite();
}

void moveHelpSelection(int delta) {
    const size_t previous = helpSelection;
    const size_t previousFirst = previous / HelpVisibleRows * HelpVisibleRows;
    helpSelection = (helpSelection + delta + HelpLineCount) % HelpLineCount;
    const size_t first = helpSelection / HelpVisibleRows * HelpVisibleRows;
    auto& display = *drawTarget;
    display.startWrite();
    if (first == previousFirst) {
        drawHelpRow(previous, first);
        drawHelpRow(helpSelection, first);
    } else {
        display.endWrite();
        drawHelpRows();
        return;
    }
    display.endWrite();
}

void showHelp() {
    helpSelection = 0;
    pageFrame(tr("Клавиши", "Keys"));
    drawHelpRows();
    Serial.println("Help");
}

constexpr UiText ShadeLabels[] = {{"Яркость", "Brightness"}, {"Громкость", "Volume"}, {"Wi-Fi", "Wi-Fi"}, {"Без звука", "Silent mode"}, {"Тема", "Theme"}};
constexpr int ShadeItems = sizeof(ShadeLabels) / sizeof(ShadeLabels[0].get());

void applyBrightness() {
    M5Cardputer.Display.setBrightness(static_cast<uint8_t>(brightnessPct * 255 / 100));
}

void applyVolume() {
    M5Cardputer.Speaker.setVolume(static_cast<uint8_t>(volumeLevel * 255 / 10));
}

void setVolumeLevel(int level) {
    level = std::max(0, std::min(10, level));
    if (level == volumeLevel) {
        return;
    }
    volumeLevel = level;
    applyVolume();
    volumeChangedAt = millis();
    volumeDirty = true;
}

void updateVoiceVolume() {
    auto& keyboard = M5Cardputer.Keyboard;
    bool quieter = false;
    bool louder = false;
    for (const auto& key : keyboard.keyList()) {
        const char base = keyboard.getKeyValue(key).value_first;
        quieter |= base == '.' || base == ',';
        louder |= base == ';' || base == '/';
    }
    const int direction = static_cast<int>(louder) - static_cast<int>(quieter);
    const uint32_t now = millis();
    if (direction && (direction != voiceVolumeDirection
                      || static_cast<int32_t>(now - nextVoiceVolumeStep) >= 0)) {
        setVolumeLevel(volumeLevel + direction);
        nextVoiceVolumeStep = now + (direction != voiceVolumeDirection ? 320 : 90);
    }
    voiceVolumeDirection = direction;
}

void drawShadeSwitch(int x, int y, bool enabled) {
    auto& display = *drawTarget;
    const auto gray = uiColor(FirstSwatch, LevelTrackGray);
    if (enabled) {
        display.fillRoundRect(x, y, 33, 14, 7, uiColor(FirstSwatch + 1, SwitchGreen));
    } else {
        display.drawRoundRect(x, y, 33, 14, 7, gray);
    }
    const int thumb = x + (enabled ? 25 : 7);
    display.fillCircle(thumb, y + 7, 5, uiColor(QrWhiteIndex, 0xFFFFFF));
    if (!enabled) {
        display.drawCircle(thumb, y + 7, 5, gray);
    }
}

void drawShadeRow(int i) {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int y = 38 + i * 18;
    const bool selected = i == shadeSelection;
    invalidate(6, y - 2, display.width() - 12, 18);
    display.fillRect(6, y - 2, display.width() - 12, 18, theme.panel);
    if (selected) {
        display.fillRoundRect(6, y - 2, display.width() - 12, 17, 4, theme.background);
    }
    drawText(ShadeLabels[i].get(), 14, y, 110, 1, selected ? theme.accent : theme.heading);
    if (i == 0 || i == 1) {
        const int percent = i == 0 ? brightnessPct : volumeLevel * 10;
        const int width = display.width() - 152;
        drawLevelBar(display, 130, y + 2, width, LevelBarWidth, percent);
    } else if (i == 2 || i == 3) {
        drawShadeSwitch(display.width() - 55, y - 1, i == 2 ? wifiEnabled() : silentMode);
    } else {
        drawText(Themes[themeIndex].name.get(), 130, y, display.width() - 144, 1, selected ? theme.accent : theme.text);
    }
}

bool handleLevelShortcuts() {
    const uint32_t now = millis();
    if (levelOverlay != LevelOverlay::None && static_cast<int32_t>(now - levelOverlayUntil) >= 0) {
        levelOverlay = LevelOverlay::None;
    }
    auto& keyboard = M5Cardputer.Keyboard;
    const auto& keys = keyboard.keysState();
    const bool modifier = keys.ctrl || keys.opt;
    if (!modifier && !levelArrowLatched) {
        levelRepeat = 0;
        return false;
    }
    bool up = false;
    bool down = false;
    for (const auto& key : keyboard.keyList()) {
        const char base = keyboard.getKeyValue(key).value_first;
        up |= base == ';';
        down |= base == '.';
    }
    levelArrowLatched = up || down;
    if (!modifier) {
        levelRepeat = 0;
        return levelArrowLatched;
    }
    const int direction = int(up) - int(down);
    const int command = keys.ctrl ? direction : direction * 2;
    if (command && (command != levelRepeat || static_cast<int32_t>(now - nextLevelRepeat) >= 0)) {
        const bool brightness = keys.ctrl;
        if (brightness) {
            const uint8_t value = std::max(10, std::min(100, brightnessPct + direction * 10));
            if (value != brightnessPct) {
                brightnessPct = value;
                applyBrightness();
                brightnessDirty = true;
                brightnessChangedAt = now;
            }
        } else {
            setVolumeLevel(volumeLevel + direction);
        }
        if (page == Page::Shade) {
            drawShadeRow(brightness ? 0 : 1);

        }
        levelOverlay = brightness ? LevelOverlay::Brightness : LevelOverlay::Volume;
        levelOverlayUntil = now + 1250;
        nextLevelRepeat = now + (command == levelRepeat ? 130 : 475);
    }
    levelRepeat = command;
    return levelArrowLatched;
}

void redrawShade() {
    pageFrame(tr("Быстрые настройки", "Quick settings"));
    for (int i = 0; i < ShadeItems; ++i) {
        drawShadeRow(i);
    }
}

void showShade() {
    shadeSelection = 0;
    redrawShade();
    Serial.println("Shade");
}

bool audioBusy() {
    const auto state = replyAudioState();
    return state == ReplyAudioState::Loading || state == ReplyAudioState::Playing;
}

void drawVoice() {
    auto& display = *drawTarget;
    const auto& theme = themeColors();
    const int width = display.width();
    const int height = display.height();
    constexpr int orbSize = VoiceOrbSize;
    const int x = (width - orbSize) / 2;
    const int y = (height - orbSize) / 2;
    constexpr int center = orbSize / 2;
    const auto audio = replyAudioState();

    const char* status = tr("Зажми пробел и говори", "Hold SPACE to speak");
    int radius = 22;
    uint32_t color = theme.accent;
    bool filled = false;

    if (capturing && !warmingUp) {
        color = uiColor(RecordOrbIndex, RecordOrb);
        filled = true;
        radius = 16 + voiceMicLevel * 16 / 28;
        status = tr("Слушаю", "Listening");
    } else if (voicePlayingReply && audio == ReplyAudioState::Playing) {
        color = uiColor(ReplyOrbIndex, ReplyOrb);
        filled = true;
        radius = 16 + replyAudioLevel() * 16 / 28;
        status = tr("Гермес говорит", "Hermes is speaking");
    } else if (voicePlayingReply && audio == ReplyAudioState::Loading) {
        status = tr("Готовлю озвучку", "Preparing audio");
    } else if (*voiceNotice) {
        status = voiceNotice;
    }

    if (voiceRadius != radius || voiceColor != color || voiceFilled != filled) {
        display.fillRect(x, y, orbSize, orbSize, theme.panel);
        if (filled) {
            display.fillCircle(x + center, y + center, radius, color);
        } else {
            display.drawCircle(x + center, y + center, radius, color);
        }
        invalidate(x, y, orbSize, orbSize);
        voiceRadius = radius;
        voiceColor = color;
        voiceFilled = filled;
    }
    if (voiceStatus != status) {
        const int statusY = height - 24;
        const int captionWidth = width - 12;
        display.fillRect(6, statusY, captionWidth, 14, theme.panel);
        display.setFont(&fonts::efontJA_12);
        drawText(status, std::max(6, (width - display.textWidth(status)) / 2),
                 statusY, captionWidth, 1, theme.text);
        display.setFont(&fonts::Font0);
        invalidate(6, statusY, captionWidth, 14);
        voiceStatus = status;
    }
    if (voiceVolume != volumeLevel) {
        const int barX = width - LevelBarRight;
        const int barY = y + 62 - LevelBarHeight;
        drawLevelBar(display, barX, barY, LevelBarWidth, LevelBarHeight, volumeLevel * 10, true);
        invalidate(barX, barY, LevelBarWidth, LevelBarHeight);
        voiceVolume = volumeLevel;
    }
    lastVoiceDraw = millis();
}

void enterVoiceMode() {
    voiceNotice = "";
    voicePlayingReply = false;
    if (!audioBusy()) {
        prepareMic();
    }
    page = Page::Voice;
    voiceRadius = -1;
    voiceStatus = nullptr;
    voiceVolume = -1;
    voiceVolumeDirection = 0;
    pageFrame(tr("Голосовой режим", "Voice mode"));
    drawVoice();
    Serial.printf("Voice mode | free RAM: %u, largest block: %u\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap());
}

void exitVoiceMode() {
    if (voicePlayingReply) {
        cancelReplyAudio();
    }
    voicePlayingReply = false;
    stopMic();
    showScreen(0);
}

bool playReplyAudio(const String& id) {
    if (silentMode || volumeLevel == 0 || audioBusy() || id.isEmpty()) {
        return false;
    }
    stopMic();
    applyVolume();
    return requestReplyAudio(id);
}

void updateReplyAudio() {
    if ((!voicePlayingReply && !replyingFromText) || audioBusy()) {
        return;
    }
    const bool failed = replyAudioState() == ReplyAudioState::Failed;
    if (voicePlayingReply) {
        voicePlayingReply = false;
        voiceNotice = failed ? tr("Не удалось получить ответ", "Could not get a reply") : "";
        if (page == Page::Voice) {
            prepareMic();
            drawVoice();
        }
    }
    if (replyingFromText) {
        replyingFromText = false;
        if (failed && page == Page::Reply) {
            Serial.println("Reply audio unavailable");
        }
    }
}

void rebootToLauncher() {
    const esp_partition_t* launcher = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, "app0");
    if (launcher != nullptr) {
        const esp_err_t err = esp_ota_set_boot_partition(launcher);
        Serial.printf("Launcher boot set: %s (sub=%u addr=%#lx)\n",
                      esp_err_to_name(err), launcher->subtype,
                      static_cast<unsigned long>(launcher->address));
    } else {
        Serial.println("Launcher partition not found");
    }
    delay(300);
    esp_restart();
}


void goBack() {
    switch (page) {
    case Page::WirelessDisk:
        closeWirelessDisk();
        if (wirelessDiskState() == DiskState::Closed) {
            showScreen(0);
        } else {
            showWirelessDisk();
        }
        break;
    case Page::TextInput:
    case Page::Phrases: {
        const bool backToReply = textFollowUp;
        textFollowUp = false;
        messageInput = "";
        if (backToReply) {
            page = Page::Reply;
            showReply();
        } else {
            showScreen(0);
        }
        break;
    }
    case Page::NetworkName:
    case Page::Password:
        wifiInput = "";
        page = Page::Wifi;
        showWifi();
        break;
    case Page::Wifi:
        showScreen(wifiBackPage == Page::Settings ? 3 : 0);
        break;
    case Page::Themes:
        showScreen(3);
        break;
    case Page::Help:
        showScreen(3);
        break;
    case Page::Monitor:
        endCpuMonitor();
        monitorRunning = false;
        showScreen(3);
        break;
    case Page::Shade:
        showScreen(0);
        break;
    case Page::Reply:
        showScreen(0);
        break;
    default:
        showScreen(0);
        break;
    }
}

bool isSavedWifi(const String& name) {
    return std::find(savedWifi, savedWifi + savedWifiCount, name) != savedWifi + savedWifiCount;
}

void beginPassword(const String& name) {
    wifiName = name;
    wifiInput = "";
    page = Page::Password;
    showWifiEntry();
}

void handleWifiKeys() {
    auto& keyboard = M5Cardputer.Keyboard;
    const auto pressed = [&keyboard](char key) {
        return keyboard.isKeyPressed(key);
    };
    const size_t count = wifiListCount();
    if (pressed('k')) {
        listSavedWifi = !listSavedWifi;
        wifiSelection = 0;
        wifiMessage = "";
    } else if (pressed('s')) {
        listSavedWifi = false;
        scanningWifi = true;
        wifiMessage = "";
        requestWifiScan();
    } else if (pressed('a')) {
        wifiInput = "";
        page = Page::NetworkName;
        showWifiEntry();
        return;
    } else if (count && pressed(';')) {
        moveWifiSelection(-1);
        return;
    } else if (count && pressed('.')) {
        moveWifiSelection(1);
        return;
    } else if (count && listSavedWifi && pressed('e')) {
        beginPassword(wifiListName(wifiSelection));
        return;
    } else if (count && listSavedWifi && pressed('f')) {
        wifiMessage = forgetKnownNetwork(wifiListName(wifiSelection)) ? tr("Сеть удалена", "Network removed") : tr("Не удалось удалить сеть", "Could not remove network");
        savedWifiCount = savedWifiNames(savedWifi);
    } else if (count && keyboard.keysState().enter) {
        const String name = wifiListName(wifiSelection);
        if (isSavedWifi(name)) {
            if (name == failedWifi) {
                beginPassword(name);
            } else {
                connectSelectedWifi(name);
            }
        } else if (nearbyWifi.entries[wifiSelection].secured) {
            beginPassword(name);
        } else {
            storeWifi(name, "");
        }
        return;
    } else {
        return;
    }
    showWifi();
}

void handleUiKeys(bool backButton) {
    auto& keyboard = M5Cardputer.Keyboard;
    const bool editing = page == Page::NetworkName || page == Page::Password || page == Page::TextInput;
    const auto& keys = keyboard.keysState();
    const bool backtick = keyboard.isKeyPressed('`');
    if (backButton || backtick || (!editing && keys.del)) {
        if (page == Page::Voice) {
            exitVoiceMode();
        } else if (page == Page::Home && (backButton || backtick)) {
            page = Page::Shade;
            showShade();
        } else {
            goBack();
        }
        return;
    }
    const bool topLevel = page == Page::Home || page == Page::History
        || page == Page::Notifications || page == Page::Settings;
    if (topLevel && keyboard.isKeyPressed(',')) {
        showScreen(screenIndex - 1);
        return;
    }
    if (topLevel && keyboard.isKeyPressed('/')) {
        showScreen(screenIndex + 1);
        return;
    }
    switch (page) {
    case Page::Home:
        if ((keys.enter || keyboard.isKeyPressed('.')) && !latestReply.isEmpty()) {
            replyBackScreen = 0;
            resetReplyScroll();
            replyReady = false;
            page = Page::Reply;
            showReply();
        } else if (keyboard.isKeyPressed('2') || keyboard.isKeyPressed('u')) {
            enterWirelessDisk();
        } else if (keyboard.isKeyPressed('w')) {
            openWifi();
        } else if (keyboard.isKeyPressed('t')) {
            messageInput = "";
            textFollowUp = false;
            page = Page::TextInput;
            showTextInput();
        } else if (keyboard.isKeyPressed('p')) {
            page = Page::Phrases;
            showPhrases();
        } else if (keyboard.isKeyPressed('b')) {
            findBeep();
        } else if (keyboard.isKeyPressed(';')) {
            page = Page::Shade;
            showShade();
        }
        break;
    case Page::WirelessDisk:
        if (keyboard.isKeyPressed('u')) {
            goBack();
        }
        break;
    case Page::TextInput:
        editMessage();
        break;
    case Page::Phrases:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            movePhraseSelection(keyboard.isKeyPressed(';') ? -1 : 1);
        } else if (keys.enter) {
            queueTextNote(QuickPhrases[phraseSelection].get());
            homeNotice = tr("В очереди", "Queued");
            showScreen(0);
        }
        break;
    case Page::History:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            moveHistorySelection(keyboard.isKeyPressed(';') ? -1 : 1);
        } else if (keys.enter) {
            openHistoryNote();
        }
        break;
    case Page::Notifications:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            moveNotificationSelection(keyboard.isKeyPressed(';') ? -1 : 1);
        } else if (keys.enter) {
            openNotification();
        }
        break;
    case Page::Settings:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            const int direction = keyboard.isKeyPressed(';') ? -1 : 1;
            const int previous = settingsSelection;
            settingsSelection = (settingsSelection + direction + SettingsItems) % SettingsItems;
            drawSettingsRow(previous);
            drawSettingsRow(settingsSelection);
        } else if (keys.enter) {
            if (settingsSelection == 0) {
                openWifi();
            } else if (settingsSelection == 1) {
                themeSelection = themeIndex;
                page = Page::Themes;
                showThemes();
            } else if (settingsSelection == 2) {
                openMonitor();
            } else if (settingsSelection == LanguageRow) {
                const bool next = !uiEnglish.load();
                if (preferences.putBool("english", next) == sizeof(bool)) {
                    uiEnglish.store(next);
                    homeNotice = "";
                    wifiMessage = "";
                    voiceNotice = "";
                    voiceStatus = nullptr;
                    showSettings(false);
                }
            } else {
                page = Page::Help;
                showHelp();
            }
        }
        break;
    case Page::Monitor:
        if (keys.tab || keyboard.isKeyPressed(',') || keyboard.isKeyPressed('/')) {
            switchMonitorTab(keyboard.isKeyPressed(',') ? -1 : 1);
        }
        break;
    case Page::Themes:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            const int direction = keyboard.isKeyPressed(';') ? -1 : 1;
            const int previous = themeSelection;
            themeSelection = (themeSelection + direction + ThemeCount) % ThemeCount;
            drawThemeRow(previous);
            drawThemeRow(themeSelection);
        } else if (keys.enter) {
            themeIndex = themeSelection;
            preferences.putUChar("theme", themeIndex);
            showThemes();
        } else {
            for (size_t i = 0; i < ThemeCount; ++i) {
                if (keyboard.isKeyPressed('1' + i)) {
                    themeIndex = i;
                    themeSelection = i;
                    preferences.putUChar("theme", themeIndex);
                    showThemes();
                    break;
                }
            }
        }
        break;
    case Page::Wifi:
        handleWifiKeys();
        break;
    case Page::NetworkName:
    case Page::Password:
        editWifi();
        break;
    case Page::Shade:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            const int previous = shadeSelection;
            shadeSelection = (shadeSelection + (keyboard.isKeyPressed(';') ? -1 : 1) + ShadeItems) % ShadeItems;
            drawShadeRow(previous);
            drawShadeRow(shadeSelection);
        } else if (shadeSelection == 0 && (keyboard.isKeyPressed(',') || keyboard.isKeyPressed('/'))) {
            brightnessPct = std::max(10, std::min(100, brightnessPct + (keyboard.isKeyPressed(',') ? -10 : 10)));
            applyBrightness();
            preferences.putUChar("bright", brightnessPct);
            drawShadeRow(0);
        } else if (shadeSelection == 1 && (keyboard.isKeyPressed(',') || keyboard.isKeyPressed('/'))) {
            setVolumeLevel(volumeLevel + (keyboard.isKeyPressed(',') ? -1 : 1));
            drawShadeRow(1);
        } else if (shadeSelection == 4 && (keyboard.isKeyPressed(',') || keyboard.isKeyPressed('/'))) {
            themeIndex = (themeIndex + (keyboard.isKeyPressed(',') ? -1 : 1) + ThemeCount) % ThemeCount;
            preferences.putUChar("theme", themeIndex);
            redrawShade();
        } else if (keys.enter) {
            if (shadeSelection == 0) {
                brightnessPct = brightnessPct >= 100 ? 10 : std::min(100, brightnessPct + 20);
                applyBrightness();
                preferences.putUChar("bright", brightnessPct);
                drawShadeRow(0);
            } else if (shadeSelection == 1) {
                setVolumeLevel((volumeLevel + 1) % 11);
                drawShadeRow(1);
            } else if (shadeSelection == 2) {
                setWifiEnabled(!wifiEnabled());
                drawShadeRow(2);
            } else if (shadeSelection == 3) {
                silentMode = !silentMode;
                preferences.putUChar("silent", silentMode ? 1 : 0);
                drawShadeRow(3);
            } else if (shadeSelection == 4) {
                themeIndex = (themeIndex + 1) % ThemeCount;
                preferences.putUChar("theme", themeIndex);
                redrawShade();
            }
        }
        break;
    case Page::Help:
        if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            moveHelpSelection(keyboard.isKeyPressed(';') ? -1 : 1);
        }
        break;
    case Page::Voice:
        if (keys.enter && voicePlayingReply) {
            cancelReplyAudio();
            voicePlayingReply = false;
            voiceNotice = tr("Озвучка прервана", "Playback stopped");
            drawVoice();
        }
        break;
    case Page::Reply:
        if (keys.ctrl && (keyboard.isKeyPressed('+') || keyboard.isKeyPressed('_')
                         || keyboard.isKeyPressed('=') || keyboard.isKeyPressed('-'))) {
            zoomReply(keyboard.isKeyPressed('+') || keyboard.isKeyPressed('=') ? 1 : -1);
        } else if (keyboard.isKeyPressed(';') || keyboard.isKeyPressed('.')) {
            const int delta = keyboard.isKeyPressed(';') ? -1 : 1;
            moveReply(delta);
            drawReplyText();
        } else if (keyboard.isKeyPressed('v')) {
            replyingFromText = playReplyAudio(latestNoteId) || replyingFromText;
        } else if (keys.enter && replyingFromText) {
            cancelReplyAudio();
        } else if (keyboard.isKeyPressed('t')) {
            messageInput = "";
            textFollowUp = true;
            page = Page::TextInput;
            showTextInput();
        } else if (keyboard.isKeyPressed('r')) {
            goBack();
        }
        break;
    }
}

void updateWifiDisplay() {
    const bool scanComplete = getWifiScan(nearbyWifi);
    if (scanComplete) {
        scanningWifi = false;
    }
    if (static_cast<int32_t>(millis() - nextWifiDisplay) < 0 && !scanComplete) {
        return;
    }
    nextWifiDisplay = millis() + 500;
    const String connected = connectedWifiName();
    const bool changed = connected != currentWifi;
    currentWifi = connected;
    if (changed) {
        drawStatusBar();
    }
    bool attemptFinished = false;
    if (!pendingWifi.isEmpty() && (currentWifi == pendingWifi || millis() - wifiAttemptedAt > 22000)) {
        const bool ok = currentWifi == pendingWifi;
        wifiMessage = ok ? tr("Подключено", "Connected") : tr("Ошибка · Enter — ввести пароль", "Failed · Enter: password");
        failedWifi = ok ? "" : pendingWifi;
        pendingWifi = "";
        attemptFinished = true;
    }
    if (!failedWifi.isEmpty() && currentWifi == failedWifi) {
        failedWifi = "";
    }
    if (page == Page::Wifi && (changed || scanComplete || attemptFinished)) {
        showWifi();
    }
}

String newSessionId() {
    char buf[17];
    snprintf(buf, sizeof(buf), "%08lx%08lx",
             static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
    return String(buf);
}

void writeSessionFile(const String& notePath, const String& session) {
    const String sesPath = notePath.substring(0, notePath.length() - 4) + ".ses";
    File file = SD.open(sesPath, FILE_WRITE);
    if (file) {
        file.print(session);
        file.close();
    }
}

bool writeHeader(uint32_t sampleCount) {
    const uint32_t sampleBytes = sampleCount * sizeof(int16_t);
    WavHeader header;
    header.riffBytes = sampleBytes + sizeof(WavHeader) - 8;
    header.dataBytes = sampleBytes;
    return recording.seek(0)
        && recording.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header)) == sizeof(header);
}

bool prepareMic() {
    if (!micReady) {
        auto config = M5Cardputer.Mic.config();
        config.sample_rate = SampleRate;
        M5Cardputer.Mic.config(config);
        micReady = M5Cardputer.Mic.begin();
        micStartedAt = millis();
    }
    return micReady;
}

bool micWarmingUp() {
    return M5.getBoard() == m5::board_t::board_M5CardputerADV
        && millis() - micStartedAt < CodecWarmupMs;
}

void stopMic() {
    recordMicRequested = false;
    if (micReady) {
        M5Cardputer.Mic.end();
        micReady = false;
    }
}

void recordingError(const char* message, const char* title, const char* detail) {
    if (page == Page::Voice) {
        voiceNotice = message;
        Serial.printf("Voice recording: %s\n", title);
        drawVoice();
    } else {
        screen(title, detail, true);
    }
}

void finishRecording(bool usable) {
    const bool voice = page == Page::Voice;
    stopMic();
    capturing = false;
    draining = false;
    warmingUp = false;
    if (voice) {
        if (usable && savedSamples >= MinVoiceSamples) {
            ImaAdpcmWavHeader header;
            header.sampleRate = SampleRate;
            header.bytesPerSecond = SampleRate * ImaAdpcmBlockBytes / ImaAdpcmBlockSamples;
            header.sampleCount = savedSamples;
            header.dataBytes = savedSamples / ImaAdpcmBlockSamples * ImaAdpcmBlockBytes;
            header.riffBytes = header.dataBytes + sizeof(header) - 8;
            memcpy(voiceRecording.get(), &header, sizeof(header));
            const size_t size = sizeof(header) + header.dataBytes;
            if (VoiceRecordingBytes - size >= 4096) {
                std::unique_ptr<uint8_t[]> compact(new (std::nothrow) uint8_t[size]);
                if (compact) {
                    memcpy(compact.get(), voiceRecording.get(), size);
                    voiceRecording.swap(compact);
                }
            }
            voicePlayingReply = requestLiveVoice(std::move(voiceRecording), size);
            voiceNotice = voicePlayingReply ? "" : tr("Аудио занято", "Audio is busy");
        } else {
            voiceNotice = usable ? tr("Слишком короткая запись", "Recording too short") : tr("Не удалось записать", "Could not record");
        }
        voiceRecording.reset();
        if (!voicePlayingReply) {
            prepareMic();
        }
        drawStatusBar();
        drawVoice();
        return;
    }
    const bool longEnough = savedSamples >= MinRecordSamples;
    const bool written = usable && longEnough && writeHeader(savedSamples);
    recording.close();
    bool savedOk = false;
    if (written && !SD.exists(savedPath) && SD.rename(temporaryPath, savedPath)) {
        savedOk = true;
        writeSessionFile(savedPath, currentSessionId);
        Serial.printf("Saved to microSD | %s\n", savedPath);
    } else if (usable && !longEnough) {
        SD.remove(temporaryPath);
        homeNotice = tr("Меньше 1,5 с", "Under 1.5 seconds");
    } else {
        SD.remove(temporaryPath);
        homeNotice = tr("Ошибка записи microSD", "microSD write failed");
    }
    unmountCard();
    releaseCard();
    drawStatusBar();
    if (savedOk) {
        homeQueueDirty = true;
        latestReply = "";
        latestTranscript = "";
        resetReplyScroll();
        convStage = 0;
        awaitingReply = true;
        replyReady = false;
        page = Page::Reply;
        showReply();
        wakeNetwork();
    } else {
        showHome();
    }
}

bool startRecording() {
    const bool voice = page == Page::Voice;
    if (voice) {
        if (WiFi.status() != WL_CONNECTED || !bridgePaired()) {
            voiceNotice = tr("Нет связи с Гермесом", "Hermes unavailable");
        } else if (silentMode || volumeLevel == 0) {
            voiceNotice = tr("Включи звук", "Turn on sound");
        } else if (!prepareMic()) {
            voiceNotice = tr("Микрофон недоступен", "Microphone unavailable");
        } else {
            voiceRecording.reset(new (std::nothrow) uint8_t[VoiceRecordingBytes]);
            if (voiceRecording) {
                savedSamples = 0;
                voiceAdpcmStep = 0;
                voiceMicLevel = 0;
                voiceNotice = "";
                warmingUp = micWarmingUp();
                capturing = true;
                drawStatusBar();
            } else {
                voiceNotice = tr("Мало памяти для записи", "Not enough memory to record");
            }
        }
        drawVoice();
        return true;
    }
    if (!takeCard()) {
        recordingError(tr("microSD занята · подержи пробел", "microSD busy · hold SPACE"), tr("microSD занята", "microSD is busy"), tr("Отпусти SPACE и попробуй ещё раз", "Release SPACE and try again"));
        return true;
    }
    if (!mountCard()) {
        releaseCard();
        recordingError(tr("Вставь microSD", "Insert a microSD card"), tr("Вставь microSD", "Insert a microSD card"), tr("Затем снова зажми SPACE", "Then hold SPACE again"));
        return true;
    }
    if (!SD.exists(Recordings) && !SD.mkdir(Recordings)) {
        unmountCard();
        releaseCard();
        recordingError(tr("Ошибка microSD", "microSD error"), tr("Ошибка записи microSD", "microSD write failed"), tr("Проверь карту памяти", "Check the memory card"));
        return true;
    }

    if (!(page == Page::Reply && !currentSessionId.isEmpty())) {
        currentSessionId = newSessionId();
    }
    uint32_t sequence = preferences.getUInt("sequence", 0) + 1;
    preferences.putUInt("sequence", sequence);
    do {
        const auto id = static_cast<unsigned long>(esp_random());
        snprintf(temporaryPath, sizeof(temporaryPath), "%s/%08lx%08lx.part", Recordings,
                 static_cast<unsigned long>(sequence), id);
        snprintf(savedPath, sizeof(savedPath), "%s/%08lx%08lx.wav", Recordings,
                 static_cast<unsigned long>(sequence), id);
    } while (SD.exists(temporaryPath) || SD.exists(savedPath));

    recording = SD.open(temporaryPath, FILE_WRITE);
    savedSamples = 0;
    if (!recording || !writeHeader(0)) {
        recording.close();
        SD.remove(temporaryPath);
        unmountCard();
        releaseCard();
        recordingError(tr("Ошибка microSD", "microSD error"), tr("Ошибка записи microSD", "microSD write failed"), tr("Проверь карту памяти", "Check the memory card"));
        return true;
    }
    if (!prepareMic()) {
        recording.close();
        SD.remove(temporaryPath);
        unmountCard();
        releaseCard();
        recordingError(tr("Микрофон недоступен", "Microphone unavailable"), tr("Ошибка микрофона", "Microphone error"), tr("Снова зажми SPACE", "Hold SPACE again"));
        return true;
    }

    capturing = true;
    homeNotice = "";
    std::fill_n(meter, MeterBars, 0);
    warmingUp = micWarmingUp();
    return true;
}

void captureBlock(bool keyDown) {
    const bool voice = page == Page::Voice;
    const size_t blockSamples = voice ? ImaAdpcmBlockSamples : BlockSamples;
    if (warmingUp) {
        if (!keyDown) {
            finishRecording(true);
            return;
        }
        if (micWarmingUp()) {
            return;
        }
        warmingUp = false;
        if (page == Page::Voice) {
            drawVoice();
        }
    }
    if (draining) {
        if (M5Cardputer.Mic.isRecording()) {
            if (millis() - lastCaptureAt > 1000) {
                finishRecording(false);
            }
            return;
        }
        if (voice) {
            const size_t offset = sizeof(ImaAdpcmWavHeader)
                + savedSamples / ImaAdpcmBlockSamples * ImaAdpcmBlockBytes;
            encodeImaAdpcmBlock(samples, voiceRecording.get() + offset, voiceAdpcmStep);
        } else if (recording.write(reinterpret_cast<const uint8_t*>(samples), blockSamples * sizeof(int16_t))
                   != blockSamples * sizeof(int16_t)) {
            finishRecording(false);
            return;
        }
        savedSamples += blockSamples;
        draining = false;
        updateMeter();
    }

    if (!keyDown || savedSamples + blockSamples > (voice ? MaxVoiceSamples : MaxSamples)) {
        finishRecording(true);
    } else if (M5Cardputer.Mic.record(samples, blockSamples, SampleRate)) {
        lastCaptureAt = millis();
        draining = true;
        if (savedSamples == 0 && page != Page::Voice) {
            screen(tr("Запись", "Record"), tr("Отпусти SPACE для сохранения", "Release SPACE to save"), true);
        }
    } else {
        finishRecording(false);
    }
}

void reportStatus() {
    Serial.printf("Boot reset reason: %d\n", int(esp_reset_reason()));
    Serial.printf("RAM: %u bytes free, %u largest block, %u minimum free; PSRAM: %u bytes\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap(), ESP.getMinFreeHeap(), ESP.getPsramSize());
    const esp_partition_t* app = esp_ota_get_running_partition();
    Serial.printf("Flash: %u bytes chip; %u bytes Hermes image; %lu bytes app partition\n",
                  ESP.getFlashChipSize(), ESP.getSketchSize(),
                  static_cast<unsigned long>(app ? app->size : 0));
    Serial.printf("Display: %s, %lu frame updates; volume %u/10\n",
                  frameBuffer ? "4-bit framebuffer" : "direct",
                  static_cast<unsigned long>(framesPresented), volumeLevel);
    Serial.printf("WiFi: %d dBm, channel %d, tx %d\n", WiFi.RSSI(), WiFi.channel(), WiFi.getTxPower());
    Serial.printf("Audio: state %u busy %d silent %d\n",
                  static_cast<unsigned>(replyAudioState()), audioBusy(), silentMode);
    printLiveVoicePlaybackStatus();
    Serial.printf("Cardputer AUX: %s\n",
                  M5.getBoard() == m5::board_t::board_M5CardputerADV ? "3.5mm" : "unavailable");
    if (!takeCard()) {
        Serial.println("Hermes recorder: microSD busy");
        return;
    }
    if (!mountCard()) {
        releaseCard();
        Serial.println("Hermes recorder: microSD unavailable");
        return;
    }
    unsigned recordings = 0;
    File directory = SD.open(Recordings);
    if (directory && directory.isDirectory()) {
        for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
            if (!entry.isDirectory() && String(entry.name()).endsWith(".wav")) {
                ++recordings;
            }
            entry.close();
        }
    }
    directory.close();
    unmountCard();
    releaseCard();
    Serial.printf("Hermes recorder: microSD ready, WAV files: %u, screen: %dx%d\n",
                  recordings, M5Cardputer.Display.width(), M5Cardputer.Display.height());
}

void walkCard(const char* path, int depth) {
    File directory = SD.open(path);
    if (!directory || !directory.isDirectory()) {
        return;
    }
    for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
        String full(path);
        if (!full.endsWith("/")) {
            full += "/";
        }
        full += entry.name();
        if (entry.isDirectory()) {
            Serial.printf("DIR   %s/\n", full.c_str());
            if (depth < 4) {
                walkCard(full.c_str(), depth + 1);
            }
        } else {
            Serial.printf("FILE  %10lu  %s\n", static_cast<unsigned long>(entry.size()), full.c_str());
        }
        entry.close();
    }
    directory.close();
}

void listCard() {
    if (!takeCard()) {
        Serial.println("DIR: card busy");
        return;
    }
    if (!mountCard()) {
        releaseCard();
        Serial.println("DIR: no card");
        return;
    }
    walkCard("/", 0);
    Serial.printf("CARD  total=%llu used=%llu\n",
                  static_cast<unsigned long long>(SD.totalBytes()),
                  static_cast<unsigned long long>(SD.usedBytes()));
    unmountCard();
    releaseCard();
}

bool removeCardPath(const String& path) {
    File entry = SD.open(path);
    if (!entry) {
        return false;
    }
    const bool directory = entry.isDirectory();
    entry.close();
    if (!directory) {
        return SD.remove(path);
    }
    std::vector<String> children;
    File dir = SD.open(path);
    for (File child = dir.openNextFile(); child; child = dir.openNextFile()) {
        String full(path);
        if (!full.endsWith("/")) {
            full += "/";
        }
        full += child.name();
        children.push_back(full);
        child.close();
    }
    dir.close();
    for (const String& child : children) {
        if (!removeCardPath(child)) {
            return false;
        }
    }
    return SD.rmdir(path);
}

void cleanJunk() {
    if (!takeCard()) {
        Serial.println("CLEAN: card busy");
        return;
    }
    unsigned removed = 0;
    if (mountCard()) {
        std::vector<String> targets;
        File directory = SD.open(Recordings);
        if (directory && directory.isDirectory()) {
            for (File entry = directory.openNextFile(); entry; entry = directory.openNextFile()) {
                const String name = entry.name();
                if (!entry.isDirectory()) {
                    const bool part = name.endsWith(".part");
                    const bool tinyWav = name.endsWith(".wav") && !name.endsWith(VoiceWavSuffix)
                        && entry.size() < 5000;
                    if (part || tinyWav) {
                        targets.push_back(String(Recordings) + "/" + name);
                        if (tinyWav) {
                            const String id = name.substring(0, name.length() - 4);
                            targets.push_back(String(Recordings) + "/" + id + ".txt");
                            targets.push_back(String(Recordings) + "/" + id + ".msg");
                        }
                    }
                }
                entry.close();
            }
        }
        directory.close();
        for (const String& path : targets) {
            if (SD.exists(path) && SD.remove(path)) {
                ++removed;
            }
        }
        unmountCard();
    }
    releaseCard();
    Serial.printf("CLEAN: removed %u junk files\n", removed);
}

void checkSerial() {
    while (Serial.available()) {
        const char ch = Serial.read();
        if (serialLine.isEmpty() && ch == '?') {
            reportStatus();
        } else if (ch == '\n') {
            serialLine.trim();
            if (serialLine.startsWith("TOKEN ")) {
                Serial.println(saveBridgeToken(serialLine.substring(6)) ? "Token stored" : "Token invalid");
            } else if (serialLine == "DIR") {
                listCard();
            } else if (serialLine.startsWith("DEL ")) {
                const String path = serialLine.substring(4);
                if (path.startsWith("/hermes")) {
                    Serial.println("Recordings are protected");
                } else if (!takeCard()) {
                    Serial.println("Delete failed");
                } else {
                    bool removed = false;
                    if (mountCard()) {
                        removed = removeCardPath(path);
                        unmountCard();
                    }
                    releaseCard();
                    Serial.println(removed ? "Deleted" : "Delete failed");
                }
            } else if (serialLine == "LAUNCHER") {
                Serial.println("Rebooting to launcher");
                rebootToLauncher();
            } else if (serialLine == "BOOTREC") {
                const esp_partition_t* rec = esp_partition_find_first(
                    ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, "hermes");
                Serial.println(rec ? esp_err_to_name(esp_ota_set_boot_partition(rec)) : "hermes not found");
            } else if (serialLine == "CLEAN") {
                cleanJunk();
            } else if (serialLine == "LOG") {
                diagLogDump();
            } else if (serialLine == "LOGS") {
                diagLogStatus();
            } else if (serialLine == "LOGC") {
                diagLogClear();
            }
            serialLine = "";
        } else if (serialLine.length() < 80) {
            serialLine += ch;
        }
    }
}

void handleConnectionEvents() {
    static NetworkEvent event;
    if (capturing || !getNetworkEvent(event)) {
        return;
    }
    connection = event.state;
    drawStatusBar();
    if (connection == ConnectionState::VoiceReady || connection == ConnectionState::VoiceError) {
        homeQueueDirty = true;
    } else if (connection == ConnectionState::Reply || connection == ConnectionState::ReplyError) {
        homeQueueDirty = true;
        if (page == Page::Voice) {
            return;
        }
        String transcript;
        String reply;
        String session;
        if (loadNoteFields(event.id, transcript, reply, session)) {
            latestTranscript = transcript;
            latestReply = reply;
            currentSessionId = session;
        } else {
            latestReply = event.text;
            latestTranscript = event.transcript;
            currentSessionId = event.session;
        }
        latestNoteId = event.id;
        resetReplyScroll();
        convStage = 2;
        awaitingReply = false;
        replyReady = true;
        homeNotice = "";
        if (page == Page::Reply) {
            drawReplyText();
        } else if (page == Page::Home) {
            showHome();
        }
    } else if (connection == ConnectionState::Transcript) {
        latestTranscript = event.transcript;
        convStage = 1;
        if (page == Page::Reply && awaitingReply) {
            drawReplyText();
        }
    } else if (page == Page::Reply && awaitingReply) {
        drawReplyText();
    } else if (page == Page::Home) {
        drawHomeNotice();
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    trackTaskStack(getArduinoLoopTaskStackSize());
    diagLogInit();
    auto config = M5.config();
    config.internal_spk = true;
    M5Cardputer.begin(config, true);
    auto& display = M5Cardputer.Display;
    display.setRotation(DisplayRotation);
    static LGFX_Sprite frame(&display);
    frame.setColorDepth(4);
    if (frame.createSprite(display.width(), display.height()) && frame.getPalette()) {
        frameBuffer = &frame;
    } else {
        frame.deleteSprite();
    }
    drawTarget = frameBuffer ? static_cast<LovyanGFX*>(frameBuffer) : &display;
    SPI.begin(SdClock, SdMiso, SdMosi, 12);
    if (preferences.begin("hermes-rec", false)) {
        themeIndex = preferences.getUChar("theme", 0) % ThemeCount;
        brightnessPct = std::max(10, std::min(100, static_cast<int>(preferences.getUChar("bright", 80))));
        volumeLevel = std::min(10, static_cast<int>(preferences.getUChar("volume", 8)));
        uiEnglish.store(preferences.getBool("english", false));
        silentMode = preferences.getUChar("silent", 0) != 0;
        const int oldPercent = preferences.getUShort("chatScale", preferences.getUChar("chatZoom", 4) * 25);
        const int oldPixels = oldPercent < 100 ? 10 : (oldPercent * 12 + 50) / 100;
        const int savedPixels = preferences.getUChar("chatFontPx", oldPixels);
        for (int i = 0; i < ReplyFontCount; ++i) {
            if (abs(ReplyFonts[i].pixels - savedPixels) < abs(ReplyFonts[replyFont].pixels - savedPixels)) {
                replyFont = i;
            }
        }
        const uint32_t savedEpoch = preferences.getUInt("epoch", 0);
        if (time(nullptr) < 1700000000 && savedEpoch >= 1700000000) {
            timeval tv{};
            tv.tv_sec = static_cast<time_t>(savedEpoch);
            settimeofday(&tv, nullptr);
        }
    }
    applyBrightness();
    applyVolume();
    batteryLevel = M5.Power.getBatteryLevel();
    beginNetwork();
    beginAudio();
    loadSavedReply();
    loadEvents();
    refreshHomeStats();
    historyLoaded = loadHistory();
    historyDirty = !historyLoaded;
    showHome();
    presentFrame();
}

void loop() {
    M5Cardputer.update();
    const bool keyDown = M5Cardputer.Keyboard.isKeyPressed(' ');
    if (keyDown && !keyWasDown) {
        spaceDownAt = millis();
        spaceHoldStarted = false;
    }
    const bool backButton = M5Cardputer.BtnA.wasPressed();
    const bool levelShortcut = handleLevelShortcuts();
    const auto& modifiers = M5Cardputer.Keyboard.keysState();
    const bool adjustingLevel = levelOverlay != LevelOverlay::None || modifiers.ctrl || modifiers.opt;
    if (!capturing && (backButton || (M5Cardputer.Keyboard.isChange() && !levelShortcut))) {
        handleUiKeys(backButton);
    }
    const bool editingSpace = page == Page::TextInput || page == Page::NetworkName || page == Page::Password
        || page == Page::WirelessDisk;
    const bool voice = page == Page::Voice;
    const bool holdingToRecord = keyDown && !capturing && !editingSpace && !spaceHoldStarted;
    const bool playbackBusy = holdingToRecord && audioBusy();
    const uint32_t heldMs = millis() - spaceDownAt;
    if (recordMicRequested && (!holdingToRecord || voice)) {
        stopMic();
    }
    if (holdingToRecord && !voice && !playbackBusy && !recordMicRequested) {
        // Start the codec while the hold gesture is being confirmed.
        recordMicRequested = true;
        prepareMic();
    }
    const int progress = holdingToRecord && page == Page::Home
        ? std::min(heldMs, RecordHoldMs) * RecordProgressSteps / RecordHoldMs : 0;
    if (progress != recordHoldProgress) {
        recordHoldProgress = progress;
        if (page == Page::Home && homeWidgetsVisible && !capturing) {
            drawRecordWidget();
        }
    }
    if (voice) {
        if (levelShortcut) {
            voiceVolumeDirection = 0;
        } else {
            updateVoiceVolume();
        }
        if (voiceVolume != volumeLevel) {
            drawVoice();
            presentFrame();
        }
    }
    if (holdingToRecord && heldMs >= (voice ? VoiceHoldMs : RecordHoldMs)) {
        doubleTapDeadline = 0;
        spaceTapCount = 0;
        if (playbackBusy) {
            spaceHoldStarted = true;
            if (page == Page::Home && homeWidgetsVisible) {
                recordHoldProgress = 0;
                drawRecordWidget();
            }
        } else if (!voice && !micReady) {
            spaceHoldStarted = true;
            stopMic();
            recordingError(tr("Микрофон недоступен", "Microphone unavailable"), tr("Ошибка микрофона", "Microphone error"), tr("Снова зажми SPACE", "Hold SPACE again"));
        } else if (voice ? millis() - lastVoiceDraw >= 35 : !micWarmingUp()) {
            spaceHoldStarted = startRecording();
            if (recordMicRequested) {
                recordMicRequested = false;
                if (!capturing) {
                    stopMic();
                }
            }
        }
        if (spaceHoldStarted) {
            recordHoldProgress = 0;
        }
    }
    if (capturing) {
        captureBlock(keyDown);
    } else {
        updateReplyAudio();
        if (page == Page::WirelessDisk && shownDiskState != wirelessDiskState()) {
            if (wirelessDiskState() == DiskState::Closed) {
                showScreen(0);
            } else {
                showWirelessDisk();
            }
        }
        if (page == Page::Monitor && !adjustingLevel) {
            updateMonitorScroll();
            updateMonitor();
        } else if (page == Page::Monitor) {
            monitorScrollDirection = 0;
        } else if (monitorRunning) {
            endCpuMonitor();
            monitorRunning = false;
        }
        checkSerial();
        {
            static uint32_t lastDiagLog = 0;
            if (millis() - lastDiagLog >= 15000) {
                lastDiagLog = millis();
                diagLogSnapshot("HB");
            }
        }
        if (!adjustingLevel && volumeDirty && millis() - volumeChangedAt >= 450 && !audioBusy()) {
            volumeDirty = preferences.putUChar("volume", volumeLevel) != sizeof(volumeLevel);
            volumeChangedAt = millis();
        }
        if (!adjustingLevel && brightnessDirty && millis() - brightnessChangedAt >= 450 && !audioBusy()) {
            brightnessDirty = preferences.putUChar("bright", brightnessPct) != sizeof(brightnessPct);
            brightnessChangedAt = millis();
        }
        if (!adjustingLevel && takeEventsUpdated()) {
            loadEvents();
            drawStatusBar();
            if (page == Page::Notifications) {
                showNotifications();
            }
        }
        if (!adjustingLevel && millis() - lastBatteryCheck >= 5000) {
            lastBatteryCheck = millis();
            const int level = M5.Power.getBatteryLevel();
            const bool batteryChanged = level != batteryLevel;
            if (batteryChanged) {
                batteryLevel = level;
            }
            const time_t now = time(nullptr);
            const int minute = now >= 1700000000 ? static_cast<int>(now / 60) : -1;
            if (minute != lastClockMinute || batteryChanged) {
                lastClockMinute = minute;
                drawStatusBar();
            }
            if (now >= 1700000000) {
                const int hour = static_cast<int>(now / 3600);
                if (hour != lastSavedHour) {
                    lastSavedHour = hour;
                    preferences.putUInt("epoch", static_cast<uint32_t>(now));
                }
            }
        }
        const uint32_t statsElapsed = millis() - lastHomeStatsCheck;
        const bool periodic = statsElapsed >= 10000;
        const bool queueDue = page == Page::Home && homeWidgetsVisible && homeQueueDirty && statsElapsed >= 250;
        if (!holdingToRecord && !adjustingLevel && page != Page::WirelessDisk && page != Page::Monitor
            && !audioBusy() && (periodic || queueDue)) {
            lastHomeStatsCheck = millis();
            const unsigned previousPending = homeStatsCache.pending;
            if (refreshHomeStats() && page == Page::Home && homeWidgetsVisible
                && previousPending != homeStatsCache.pending) {
                drawQueueWidget();
            }
            if (periodic && loadHistory()) {
                historyLoaded = true;
                historyDirty = false;
            }
        }
    }
    if (page == Page::Voice && millis() - lastVoiceDraw >= 35) {
        drawVoice();
    }
    if (!keyDown && keyWasDown && page == Page::Home && !capturing && !spaceHoldStarted) {
        if (lastSpaceTap != 0 && spaceDownAt - lastSpaceTap < 450) {
            spaceTapCount++;
        } else {
            spaceTapCount = 1;
        }
        lastSpaceTap = millis();
        if (spaceTapCount >= 3) {
            spaceTapCount = 0;
            doubleTapDeadline = 0;
            enterVoiceMode();
        } else if (spaceTapCount == 2) {
            doubleTapDeadline = millis() + 450;
        }
    }
    if (!keyDown && doubleTapDeadline != 0 && static_cast<int32_t>(millis() - doubleTapDeadline) >= 0) {
        doubleTapDeadline = 0;
        spaceTapCount = 0;
        if (page == Page::Home && !capturing) {
            messageInput = "";
            textFollowUp = false;
            page = Page::TextInput;
            showTextInput();
        }
    }
    handleConnectionEvents();
    updateWifiDisplay();
    presentFrame();
    keyWasDown = keyDown;
    delay(1);
}
