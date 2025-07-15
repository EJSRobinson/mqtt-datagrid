#include <Arduino.h>
#include <FastLED.h>
#include <vector>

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

// -------------------- Frame Timing -------------------
unsigned long lastFrameTime = 0;
const int frameInterval = 30; // ms

// ------------------- Function Declarations -------------------
void displayFrame();
void generateTrippyPattern();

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
  FastLED.setBrightness(255);
}

void loop() {
  unsigned long now = millis();
  if (now - lastFrameTime >= frameInterval) {
    lastFrameTime = now;
    generateTrippyPattern();
    displayFrame();
  }
}

// ------------------- Generate Trippy Pattern -------------------
void generateTrippyPattern() {
  static uint8_t hue = 0;
  hue += 1;  // Increment hue for color cycling

  for (int y = 0; y < GRID_SIZE; y++) {
    for (int x = 0; x < GRID_SIZE; x++) {
      uint8_t brightness = (sin8(x * 8 + hue) + cos8(y * 8 + hue)) / 2;
      inputImage[y][x] = CHSV(hue + x * 4, 255, brightness);
    }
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
