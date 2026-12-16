// ------------------- Includes -------------------
#include <Arduino.h>
#include <FastLED.h>
#include <WiFi.h>
#include <WebServer.h>
#include <FS.h>
#include <SPIFFS.h>
#include <AnimatedGIF.h>
#include <math.h>
#include <vector>
#include <algorithm>

// ------------------- LED Setup -------------------
#define LED_TYPE WS2812B
#define COLOR_ORDER GRB
#define NUM_PANELS 4
#define PANEL_WIDTH 16
#define PANEL_HEIGHT 16
#define NUM_LEDS_PER_PANEL (PANEL_WIDTH * PANEL_HEIGHT)

// defined pins
#define DATA_PIN_1 27
#define DATA_PIN_2 12
#define DATA_PIN_3 13
#define DATA_PIN_4 14

#define GRID_SIZE 32

CRGB leds[NUM_PANELS][NUM_LEDS_PER_PANEL];
CRGB inputImage[32][32];  // Virtual LED canvas

// ------------------- Panel Rotation Setup -------------------
enum Rotation { ROT_0, ROT_90, ROT_180, ROT_270 };
Rotation panelRotations[NUM_PANELS] = {ROT_0, ROT_0, ROT_0, ROT_0};  // default: no rotation

enum DisplayMode { MODE_IDLE, MODE_GIF, MODE_PARTY1, MODE_PARTY2, MODE_PARTY3, MODE_PARTY4, MODE_PARTY5, MODE_PARTY6 };

const DisplayMode CYCLE_MODES[] = { MODE_GIF, MODE_PARTY1, MODE_PARTY2, MODE_PARTY3, MODE_PARTY4, MODE_PARTY5, MODE_PARTY6 };
const size_t CYCLE_MODE_COUNT = sizeof(CYCLE_MODES) / sizeof(CYCLE_MODES[0]);

// ------------------- WiFi Config -------------------
#ifndef STATIC_IP
#define STATIC_IP "192.168.0.60"
#endif
#ifndef GATEWAY_IP
#define GATEWAY_IP "192.168.0.1"
#endif
#ifndef STATIC_SUBNET
#define STATIC_SUBNET "255.255.255.0"
#endif
#ifndef STATIC_DNS1
#define STATIC_DNS1 "8.8.8.8"
#endif

const char* WIFI_SSID_STR = WIFI_SSID;
const char* WIFI_PASSWORD_STR = WIFI_PASSWORD;
const char* STATIC_IP_STR = STATIC_IP;
const char* GATEWAY_IP_STR = GATEWAY_IP;
const char* STATIC_SUBNET_STR = STATIC_SUBNET;
const char* STATIC_DNS1_STR = STATIC_DNS1;

IPAddress local_IP;
IPAddress gateway;
IPAddress subnet;
IPAddress primaryDNS;

// -------------------- Connection State -------------------
unsigned long lastStatusCheck = 0;
unsigned long lastReconnectAttempt = 0;
wl_status_t lastWiFiStatus = WL_DISCONNECTED;
WebServer server(80);
AnimatedGIF gif;
bool gifPlaying = false;
unsigned long nextGifFrameAt = 0;
float gifSpeedMultiplier = 1.0f; // 1.0 = normal speed, <1 faster, >1 slower
bool spiffsReady = false;
uint8_t masterBrightness = 5; // 0-255 global brightness
DisplayMode displayMode = MODE_IDLE;
unsigned long animTick = 0;
bool cycleEnabled = false;
unsigned long cycleIntervalMs = 15000;
unsigned long nextCycleAt = 0;
int cycleIndex = -1;
bool gifCycleEnabled = false;
unsigned long gifCycleIntervalMs = 15000;
unsigned long nextGifCycleAt = 0;
int gifCycleIndex = -1;
std::vector<String> gifCycleFiles;
String currentGifPath;

// Auto-start the GIF cycle once, a few seconds after the first WiFi connection
const unsigned long BOOT_AUTOSTART_DELAY_MS = 5000;
const unsigned long BOOT_GIF_CYCLE_RATE_MS = 5000;
const float BOOT_GIF_SPEED = 1;
const uint8_t BOOT_BRIGHTNESS = 5;
bool bootAutoStartDone = false;
unsigned long bootAutoStartAt = 0;

// ------------------- Function Declarations -------------------
void clearCanvas(const CRGB& color = CRGB::Black);
void setPerimeterColor(const CRGB& color);
void fillAllColor(const CRGB& color);
bool parseIpOrFallback(IPAddress &ip, const char* str, const IPAddress& fallback);
void displayFrame();
void ensureWiFiConnected();
void handleWiFiStatusChange(wl_status_t status);
void handleGifRequest();
bool startGifPlayback(const char *path = "/image.gif");
void serviceGifPlayback();
void handleGifCycleRequest();
bool startGifCycle(unsigned long intervalMs);
void serviceGifCycle();
void serviceBootAutoStart();
void applySpeedArg();
std::vector<String> listGifFiles();
void GIFDraw(GIFDRAW *pDraw);
void *GIFOpenFile(const char *fname, int32_t *pSize);
void GIFCloseFile(void *pHandle);
int32_t GIFReadFile(GIFFILE *pFile, uint8_t *pBuf, int32_t iLen);
int32_t GIFSeekFile(GIFFILE *pFile, int32_t iPosition);
bool getGifDimensions(const char *path, uint16_t &width, uint16_t &height);
void handleParty1Request();
void handleParty2Request();
void handleParty3Request();
void handleParty4Request();
void handleParty5Request();
void handleParty6Request();
void handleBrightnessRequest();
void handleCycleRequest();
void stopGifPlayback();
void setDisplayMode(DisplayMode mode);
void servicePartyAnimations();
void serviceCycle();

void setup() {
  Serial.begin(115200);
  delay(1000);

  panelRotations[0] = ROT_0;
  panelRotations[1] = ROT_270;
  panelRotations[2] = ROT_90;
  panelRotations[3] = ROT_180;

  // Initialize LEDs
  FastLED.addLeds<LED_TYPE, DATA_PIN_1, COLOR_ORDER>(leds[0], NUM_LEDS_PER_PANEL);
  FastLED.addLeds<LED_TYPE, DATA_PIN_2, COLOR_ORDER>(leds[1], NUM_LEDS_PER_PANEL);
  FastLED.addLeds<LED_TYPE, DATA_PIN_3, COLOR_ORDER>(leds[2], NUM_LEDS_PER_PANEL);
  FastLED.addLeds<LED_TYPE, DATA_PIN_4, COLOR_ORDER>(leds[3], NUM_LEDS_PER_PANEL);
  FastLED.setBrightness(masterBrightness);

  clearCanvas();
  setPerimeterColor(CRGB::Red);

  WiFi.mode(WIFI_STA);
  parseIpOrFallback(local_IP, STATIC_IP_STR, IPAddress(192, 168, 0, 60));
  parseIpOrFallback(gateway, GATEWAY_IP_STR, IPAddress(192, 168, 0, 1));
  parseIpOrFallback(subnet, STATIC_SUBNET_STR, IPAddress(255, 255, 255, 0));
  parseIpOrFallback(primaryDNS, STATIC_DNS1_STR, IPAddress(8, 8, 8, 8));

  if (!WiFi.config(local_IP, gateway, subnet, primaryDNS)) {
    Serial.println("[WiFi] Failed to configure static IP; continuing with DHCP");
  }

  Serial.print("[WiFi] Connecting to ");
  Serial.println(WIFI_SSID_STR);
  WiFi.begin(WIFI_SSID_STR, WIFI_PASSWORD_STR);

  spiffsReady = SPIFFS.begin(true);
  if (!spiffsReady) {
    Serial.println("[SPIFFS] Mount failed; GIF playback unavailable");
  }

  gif.begin(LITTLE_ENDIAN_PIXELS);

  server.on("/gif", handleGifRequest);
  server.on("/party1", handleParty1Request);
  server.on("/party2", handleParty2Request);
  server.on("/party3", handleParty3Request);
  server.on("/party4", handleParty4Request);
  server.on("/party5", handleParty5Request);
  server.on("/party6", handleParty6Request);
  server.on("/brightness", handleBrightnessRequest);
  server.on("/cycle", handleCycleRequest);
  server.on("/gifCycle", handleGifCycleRequest);
  server.begin();
}

void loop() {
  ensureWiFiConnected();
  server.handleClient();
  serviceBootAutoStart();
  serviceCycle();
  serviceGifCycle();
  if (displayMode == MODE_GIF) {
    serviceGifPlayback();
  } else if (displayMode >= MODE_PARTY1 && displayMode <= MODE_PARTY6) {
    servicePartyAnimations();
  }
}

// ------------------- WiFi Helpers -------------------
void ensureWiFiConnected() {
  unsigned long now = millis();

  if (now - lastStatusCheck < 500) {
    return;
  }
  lastStatusCheck = now;

  wl_status_t currentStatus = WiFi.status();
  if (currentStatus != lastWiFiStatus) {
    handleWiFiStatusChange(currentStatus);
    lastWiFiStatus = currentStatus;
  }

  if (currentStatus != WL_CONNECTED && (now - lastReconnectAttempt) > 5000) {
    lastReconnectAttempt = now;
    Serial.println("[WiFi] Reconnecting...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID_STR, WIFI_PASSWORD_STR);
  }
}

void handleWiFiStatusChange(wl_status_t status) {
  if (status == WL_CONNECTED) {
    Serial.print("[WiFi] Connected. IP: ");
    Serial.println(WiFi.localIP());
    setPerimeterColor(CRGB::Green);
    if (!bootAutoStartDone && bootAutoStartAt == 0) {
      bootAutoStartAt = millis() + BOOT_AUTOSTART_DELAY_MS;
    }
  } else {
    Serial.print("[WiFi] Disconnected (status ");
    Serial.print(status);
    Serial.println(")");
    setPerimeterColor(CRGB::Red);
  }
}

// ------------------- LED Helpers -------------------
void clearCanvas(const CRGB& color) {
  for (int y = 0; y < GRID_SIZE; y++) {
    for (int x = 0; x < GRID_SIZE; x++) {
      inputImage[y][x] = color;
    }
  }
}

void setPerimeterColor(const CRGB& color) {
  clearCanvas(CRGB::Black);

  for (int x = 0; x < GRID_SIZE; x++) {
    inputImage[0][x] = color;                     // Top row
    inputImage[GRID_SIZE - 1][x] = color;         // Bottom row
  }

  for (int y = 1; y < GRID_SIZE - 1; y++) {
    inputImage[y][0] = color;                     // Left column
    inputImage[y][GRID_SIZE - 1] = color;         // Right column
  }

  displayFrame();
}

void fillAllColor(const CRGB& color) {
  clearCanvas(color);
  displayFrame();
}

bool parseIpOrFallback(IPAddress &ip, const char* str, const IPAddress& fallback) {
  if (str && ip.fromString(str)) {
    return true;
  }
  ip = fallback;
  Serial.println("[WiFi] Invalid IP string, using fallback");
  return false;
}

// ------------------- GIF Handling -------------------
void applySpeedArg() {
  if (server.hasArg("speed")) {
    float maybeSpeed = server.arg("speed").toFloat();
    if (maybeSpeed > 0.05f && maybeSpeed < 20.0f) {
      gifSpeedMultiplier = maybeSpeed;
    }
  }
}

void handleGifRequest() {
  applySpeedArg();

  String path = "/image.gif";
  if (server.hasArg("design")) {
    String design = server.arg("design");
    design.trim();
    String lower = design;
    lower.toLowerCase();
    if (lower.endsWith(".gif")) design.remove(design.length() - 4);
    if (design.length() == 0 || design.indexOf('/') >= 0) {
      server.send(400, "text/plain", "Invalid 'design' name");
      return;
    }
    path = "/" + design + ".gif";
  }

  if (!spiffsReady) {
    spiffsReady = SPIFFS.begin(true);
  }
  if (!spiffsReady || !SPIFFS.exists(path)) {
    server.send(404, "text/plain", String("GIF not found: ") + path);
    return;
  }

  cycleEnabled = false;
  gifCycleEnabled = false;
  if (startGifPlayback(path.c_str())) {
    server.send(200, "text/plain", String("Playing ") + path);
  } else {
    server.send(500, "text/plain", String("Failed to play ") + path);
  }
}

void handleParty1Request() {
  setDisplayMode(MODE_PARTY1);
  server.send(200, "text/plain", "Party 1 engaged");
}

void handleParty2Request() {
  setDisplayMode(MODE_PARTY2);
  server.send(200, "text/plain", "Party 2 engaged");
}

void handleParty3Request() {
  setDisplayMode(MODE_PARTY3);
  server.send(200, "text/plain", "Party 3 engaged");
}

void handleParty4Request() {
  setDisplayMode(MODE_PARTY4);
  server.send(200, "text/plain", "Party 4 engaged");
}

void handleParty5Request() {
  setDisplayMode(MODE_PARTY5);
  server.send(200, "text/plain", "Party 5 engaged");
}

void handleParty6Request() {
  setDisplayMode(MODE_PARTY6);
  server.send(200, "text/plain", "Party 6 engaged");
}

void handleBrightnessRequest() {
  if (!server.hasArg("value")) {
    server.send(400, "text/plain", "Missing 'value' query param 0-255");
    return;
  }

  int val = server.arg("value").toInt();
  if (val < 0) val = 0;
  if (val > 255) val = 255;

  masterBrightness = static_cast<uint8_t>(val);
  FastLED.setBrightness(masterBrightness);
  server.send(200, "text/plain", String("Brightness set to ") + val);
}

void handleCycleRequest() {
  unsigned long requested = 15000;
  if (server.hasArg("interval")) {
    long maybe = server.arg("interval").toInt();
    if (maybe > 500) { // minimum 0.5s to avoid thrash
      requested = static_cast<unsigned long>(maybe);
    }
  }

  cycleIntervalMs = requested;
  gifCycleEnabled = false;
  cycleEnabled = true;
  cycleIndex = -1; // so first advance starts at 0
  nextCycleAt = 0; // trigger immediate advance
  serviceCycle();
  server.send(200, "text/plain", String("Cycling through GIF + party modes every ") + cycleIntervalMs + " ms");
}

std::vector<String> listGifFiles() {
  std::vector<String> files;
  File root = SPIFFS.open("/");
  if (!root || !root.isDirectory()) return files;

  File entry = root.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      String name = entry.name();
      // Older ESP32 cores return "/name.gif", newer ones return "name.gif"
      if (!name.startsWith("/")) name = "/" + name;
      String lower = name;
      lower.toLowerCase();
      if (lower.endsWith(".gif")) files.push_back(name);
    }
    entry = root.openNextFile();
  }

  std::sort(files.begin(), files.end(), [](const String &a, const String &b) { return a < b; });
  return files;
}

bool startGifCycle(unsigned long intervalMs) {
  if (!spiffsReady) {
    spiffsReady = SPIFFS.begin(true);
  }
  gifCycleFiles = spiffsReady ? listGifFiles() : std::vector<String>();
  if (gifCycleFiles.empty()) return false;

  cycleEnabled = false;
  gifCycleIntervalMs = intervalMs;
  gifCycleEnabled = true;
  gifCycleIndex = -1; // so first advance starts at 0
  nextGifCycleAt = 0; // trigger immediate advance
  serviceGifCycle();
  return true;
}

void handleGifCycleRequest() {
  unsigned long requested = 15000;
  if (server.hasArg("rate")) {
    long maybe = server.arg("rate").toInt();
    if (maybe > 500) { // minimum 0.5s to avoid thrash
      requested = static_cast<unsigned long>(maybe);
    }
  }
  applySpeedArg();

  if (!startGifCycle(requested)) {
    server.send(404, "text/plain", "No .gif files found in SPIFFS");
    return;
  }

  String body = String("Cycling ") + gifCycleFiles.size() + " GIFs every " + gifCycleIntervalMs + " ms:";
  for (const String &f : gifCycleFiles) body += " " + f;
  server.send(200, "text/plain", body);
}

void serviceGifPlayback() {
  if (!gifPlaying) return;

  unsigned long now = millis();
  if (now < nextGifFrameAt) return;

  int delayMs = 0;
  int hasMore = gif.playFrame(false, &delayMs, nullptr);

  if (delayMs < 0) delayMs = 0;
  float scaledDelay = delayMs * gifSpeedMultiplier;
  nextGifFrameAt = now + (unsigned long)scaledDelay;

  if (hasMore == 0) {
    gif.reset();
  }
}

bool startGifPlayback(const char *path) {
  if (!spiffsReady) {
    spiffsReady = SPIFFS.begin(true);
  }
  if (!spiffsReady) {
    Serial.println("[SPIFFS] Mount failed");
    return false;
  }

  stopGifPlayback();
  displayMode = MODE_GIF;
  currentGifPath = path;

  uint16_t gifWidth = 0, gifHeight = 0;
  if (getGifDimensions(currentGifPath.c_str(), gifWidth, gifHeight)) {
    Serial.printf("[GIF] %s dimensions: %ux%u\n", currentGifPath.c_str(), gifWidth, gifHeight);
    if (gifWidth != GRID_SIZE || gifHeight != GRID_SIZE) {
      Serial.println("[GIF] Warning: GIF dimensions differ from grid (32x32). No scaling applied; out-of-range pixels will be clipped.");
    }
  } else {
    Serial.println("[GIF] Could not read GIF dimensions prior to playback");
  }

  if (!gif.open(currentGifPath.c_str(), GIFOpenFile, GIFCloseFile, GIFReadFile, GIFSeekFile, GIFDraw)) {
    Serial.printf("[GIF] Failed to open %s\n", currentGifPath.c_str());
    return false;
  }

  fillAllColor(CRGB::Black); // Ensure all pixels are off before displaying the first GIF frame
  gifPlaying = true;
  nextGifFrameAt = 0;
  return true;
}

void stopGifPlayback() {
  if (gifPlaying) {
    gif.close();
  }
  gifPlaying = false;
}

void setDisplayMode(DisplayMode mode) {
  gifCycleEnabled = false;
  if (mode != MODE_GIF) {
    stopGifPlayback();
  }
  displayMode = mode;
  animTick = 0;
  clearCanvas(CRGB::Black);
  displayFrame();
}

bool getGifDimensions(const char *path, uint16_t &width, uint16_t &height) {
  File file = SPIFFS.open(path, "r");
  if (!file) return false;

  uint8_t header[10];
  int readBytes = file.read(header, sizeof(header));
  file.close();

  if (readBytes < 10) return false;

  width = header[6] | (header[7] << 8);
  height = header[8] | (header[9] << 8);
  return true;
}

void *GIFOpenFile(const char *fname, int32_t *pSize) {
  File *fp = new File(SPIFFS.open(fname, "r"));
  if (!fp || !(*fp)) {
    if (fp) delete fp;
    return nullptr;
  }
  *pSize = fp->size();
  return (void *)fp;
}

void GIFCloseFile(void *pHandle) {
  File *fp = static_cast<File *>(pHandle);
  if (!fp) return;
  if (*fp) fp->close();
  delete fp;
}

int32_t GIFReadFile(GIFFILE *pFile, uint8_t *pBuf, int32_t iLen) {
  File *fp = static_cast<File *>(pFile->fHandle);
  if (!fp) return 0;
  int32_t bytesRead = fp->read(pBuf, iLen);
  pFile->iPos = fp->position();
  return bytesRead;
}

int32_t GIFSeekFile(GIFFILE *pFile, int32_t iPosition) {
  File *fp = static_cast<File *>(pFile->fHandle);
  if (!fp) return 0;
  fp->seek(iPosition);
  pFile->iPos = fp->position();
  return pFile->iPos;
}

void GIFDraw(GIFDRAW *pDraw) {
  // Clear the canvas at the start of each frame to avoid residual pixels from transparency/disposal
  if (pDraw->y == 0) {
    clearCanvas(CRGB::Black);
  }

  int y = pDraw->iY + pDraw->y;
  if (y < 0 || y >= GRID_SIZE) return;

  uint8_t *s = pDraw->pPixels;
  uint16_t *palette = pDraw->pPalette;
  int xStart = pDraw->iX;
  int width = pDraw->iWidth;

  for (int x = 0; x < width; x++) {
    int globalX = xStart + x;
    if (globalX < 0 || globalX >= GRID_SIZE) continue;

    uint8_t idx = s[x];
    if (pDraw->ucHasTransparency && idx == pDraw->ucTransparent) continue;

    uint16_t c565 = palette[idx];
    CRGB color = CRGB(
      ((c565 >> 11) & 0x1F) << 3,
      ((c565 >> 5) & 0x3F) << 2,
      (c565 & 0x1F) << 3
    );
    inputImage[y][globalX] = color;
  }

  if (pDraw->y == pDraw->iHeight - 1) {
    displayFrame();
  }
}

// ------------------- Cycle Scheduler -------------------
void serviceCycle() {
  if (!cycleEnabled) return;
  unsigned long now = millis();
  if (now < nextCycleAt) return;

  cycleIndex = (cycleIndex + 1) % CYCLE_MODE_COUNT;
  DisplayMode target = CYCLE_MODES[cycleIndex];

  bool ok = true;
  if (target == MODE_GIF) {
    ok = startGifPlayback();
  } else {
    setDisplayMode(target);
  }

  if (!ok) {
    // If GIF failed to start, retry the next mode soon
    nextCycleAt = now + 1000;
    return;
  }

  nextCycleAt = now + cycleIntervalMs;
}

void serviceBootAutoStart() {
  if (bootAutoStartDone || bootAutoStartAt == 0) return;
  if (millis() < bootAutoStartAt) return;

  bootAutoStartDone = true;
  masterBrightness = BOOT_BRIGHTNESS;
  FastLED.setBrightness(masterBrightness);
  gifSpeedMultiplier = BOOT_GIF_SPEED;
  if (startGifCycle(BOOT_GIF_CYCLE_RATE_MS)) {
    Serial.printf("[Boot] Started GIF cycle (%u GIFs)\n", (unsigned)gifCycleFiles.size());
  } else {
    Serial.println("[Boot] No GIFs found; GIF cycle not started");
  }
}

void serviceGifCycle() {
  if (!gifCycleEnabled || gifCycleFiles.empty()) return;
  unsigned long now = millis();
  if (now < nextGifCycleAt) return;

  int nextIndex = (gifCycleIndex + 1) % gifCycleFiles.size();
  // With a single GIF, keep it playing rather than restarting it every interval
  if (nextIndex == gifCycleIndex && gifPlaying) {
    nextGifCycleAt = now + gifCycleIntervalMs;
    return;
  }
  gifCycleIndex = nextIndex;

  if (!startGifPlayback(gifCycleFiles[gifCycleIndex].c_str())) {
    nextGifCycleAt = now + 1000; // skip to the next GIF soon
    return;
  }

  nextGifCycleAt = now + gifCycleIntervalMs;
}

// ------------------- Party Animations -------------------
void servicePartyAnimations() {
  unsigned long now = millis();

  switch (displayMode) {
    case MODE_PARTY1: {
      // Rainbow swirl across the grid
      if (now - animTick < 20) return;
      animTick = now;
      uint8_t baseHue = (now / 10) % 255;
      for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
          uint8_t hue = baseHue + x * 4 + y * 2;
          inputImage[y][x] = CHSV(hue, 255, 255);
        }
      }
      displayFrame();
      break;
    }
    case MODE_PARTY2: {
      // Confetti sparkle over a dim base
      if (now - animTick < 30) return;
      animTick = now;
      for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
          inputImage[y][x].fadeToBlackBy(40);
        }
      }
      for (int i = 0; i < 8; i++) {
        int rx = random16(GRID_SIZE);
        int ry = random16(GRID_SIZE);
        inputImage[ry][rx] = CHSV(random8(), 200 + random8(55), 255);
      }
      displayFrame();
      break;
    }
    case MODE_PARTY3: {
      // Breathing gradient between two contrasting colors
      if (now - animTick < 25) return;
      animTick = now;
      CRGB colorA = CRGB::Purple;
      CRGB colorB = CRGB::Aqua;
      for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
          uint8_t amount = sin8((now / 6) + (x + y) * 4);
          inputImage[y][x] = blend(colorA, colorB, amount);
        }
      }
      displayFrame();
      break;
    }
    case MODE_PARTY4: {
      // Centered ripple wave
      if (now - animTick < 18) return;
      animTick = now;
      clearCanvas(CRGB::Black);

      const float cx = (GRID_SIZE - 1) * 0.5f;
      const float cy = (GRID_SIZE - 1) * 0.5f;
      const float maxR = sqrtf(cx * cx + cy * cy);
      float radius = fmodf(now / 12.0f, maxR + 6.0f);
      uint8_t baseHue = (now / 8) & 0xFF;

      for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
          float dx = x - cx;
          float dy = y - cy;
          float dist = sqrtf(dx * dx + dy * dy);
          float diff = fabsf(dist - radius);
          if (diff < 1.8f) {
            uint8_t v = (uint8_t)(255.0f * (1.0f - (diff / 1.8f)));
            inputImage[y][x] = CHSV(baseHue + (uint8_t)(dist * 4), 255, v);
          } else {
            uint8_t v = qsub8(80, (uint8_t)(dist * 3));
            inputImage[y][x].nscale8_video(v);
          }
        }
      }
      displayFrame();
      break;
    }
    case MODE_PARTY5: {
      // Falling geometric bands (tetris-ish columns)
      if (now - animTick < 90) return;
      animTick = now;

      // Shift down
      for (int y = GRID_SIZE - 1; y > 0; y--) {
        for (int x = 0; x < GRID_SIZE; x++) {
          inputImage[y][x] = inputImage[y - 1][x];
        }
      }

      // New top row composed of chunky segments
      static const CRGB palette[] = {
        CRGB::Red, CRGB::Orange, CRGB::Yellow, CRGB::Aqua,
        CRGB::Blue, CRGB::Purple, CRGB::Green, CRGB::Pink
      };

      for (int x = 0; x < GRID_SIZE; x++) inputImage[0][x] = CRGB::Black;

      int x = 0;
      while (x < GRID_SIZE) {
        int seg = random(2, 6);  // width 2-5
        CRGB c = palette[random(0, (int)(sizeof(palette) / sizeof(palette[0])))];
        for (int i = 0; i < seg && (x + i) < GRID_SIZE; i++) {
          inputImage[0][x + i] = c;
        }
        x += seg + random(0, 3); // optional gap
      }

      displayFrame();
      break;
    }
    case MODE_PARTY6: {
      // Neon spiral geometry
      if (now - animTick < 25) return;
      animTick = now;
      const float cx = (GRID_SIZE - 1) * 0.5f;
      const float cy = (GRID_SIZE - 1) * 0.5f;

      for (int y = 0; y < GRID_SIZE; y++) {
        for (int x = 0; x < GRID_SIZE; x++) {
          float dx = x - cx;
          float dy = y - cy;
          float angle = atan2f(dy, dx);               // -pi..pi
          float radius = sqrtf(dx * dx + dy * dy);
          uint8_t hue = (uint8_t)((angle * 180.0f / PI) * 2 + (now / 10));
          uint8_t bright = qsub8(255, (uint8_t)(radius * 6));
          bright = scale8(bright, sin8((now / 4) + (int)(radius * 18)));
          inputImage[y][x] = CHSV(hue, 220, bright);
        }
      }
      displayFrame();
      break;
    }
    default:
      break;
  }
}

// ------------------- Frame Rendering -------------------
void displayFrame() {
  const int panelsPerRow = 2; // 2x2 grid

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    int panelX = panel % panelsPerRow;           // 0 or 1
    int panelY = panel / panelsPerRow;           // 0 or 1

    for (int y = 0; y < PANEL_HEIGHT; y++) {
      for (int x = 0; x < PANEL_WIDTH; x++) {
        // Global coordinates in the full 32x32 image
        int globalX = panelX * PANEL_WIDTH + x;
        int globalY = panelY * PANEL_HEIGHT + y;

        // Apply per-panel rotation
        int rx = x, ry = y;
        switch (panelRotations[panel]) {
          case ROT_90:
            rx = PANEL_HEIGHT - 1 - y;
            ry = x;
            break;
          case ROT_180:
            rx = PANEL_WIDTH - 1 - x;
            ry = PANEL_HEIGHT - 1 - y;
            break;
          case ROT_270:
            rx = y;
            ry = PANEL_WIDTH - 1 - x;
            break;
          default:
            break;
        }

        int index = (ry % 2 == 0)
                      ? (ry * PANEL_WIDTH + rx)
                      : (ry * PANEL_WIDTH + (PANEL_WIDTH - 1 - rx));

        leds[panel][index] = inputImage[globalY][globalX];
      }
    }
  }

  FastLED.show();
}
