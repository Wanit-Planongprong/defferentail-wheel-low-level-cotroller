/**
 * LEDController_example.ino
 *
 * Demonstrates all effects running in parallel on a 30-LED WS2812B strip.
 *
 * Wiring
 * ──────
 *  LED DATA → Arduino pin 6  (set LED_DATA_PIN in LEDController.h)
 *  LED GND  → GND
 *  LED VCC  → 5 V
 *
 * Files needed in the same sketch folder
 * ───────────────────────────────────────
 *  LEDController.h
 *  LEDController.cpp
 *  LEDController_example.ino  ← this file
 */

#include "LEDController.h"

LEDController strip;

// ── Demo sequencer ────────────────────────────────────────────────────────
enum Demo {
    DEMO_BLINK_ONLY = 0,
    DEMO_FADE_ONLY,
    DEMO_RAINBOW_ONLY,
    DEMO_BLINK_AND_FADE,   // parallel: different LED ranges
    DEMO_ALL_THREE,        // all effects at once
    DEMO_COUNT
};

uint8_t  currentDemo    = DEMO_BLINK_ONLY;
uint32_t demoStart      = 0;
const uint32_t DEMO_MS  = 6000;   // 6 s per scene

void startDemo(uint8_t d);

// ─────────────────────────────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    strip.begin();
    startDemo(currentDemo);
    demoStart = millis();
}

void loop() {
    strip.update();   // non-blocking – must be called every loop

    if (millis() - demoStart >= DEMO_MS) {
        strip.stopAll();
        currentDemo = (currentDemo + 1) % DEMO_COUNT;
        startDemo(currentDemo);
        demoStart = millis();
    }
}

// ─────────────────────────────────────────────────────────────────────────

void startDemo(uint8_t d) {
    switch (d) {

    // 1 – Blink only ────────────────────────────────────────────────────
    case DEMO_BLINK_ONLY:
        Serial.println("Demo: BLINK  red | 500 ms | infinite");
        strip.blink(CRGB::Red,   // colour
                    500,         // interval ms
                    -1);         // -1 = infinite
        break;

    // 2 – Fade only ─────────────────────────────────────────────────────
    case DEMO_FADE_ONLY:
        Serial.println("Demo: FADE  cyan | speed 6");
        strip.fade(CRGB::Cyan,   // colour
                   6);           // speed 1-10
        break;

    // 3 – Rainbow only ──────────────────────────────────────────────────
    case DEMO_RAINBOW_ONLY:
        Serial.println("Demo: RAINBOW  speed 4 | deltaHue 10");
        strip.rainbow(4,   // scroll speed 1-10
                      10); // hue spread per LED
        break;

    // 4 – Blink + Fade in parallel on different LED ranges ───────────────
    case DEMO_BLINK_AND_FADE:
        Serial.println("Demo: PARALLEL  blink[0-9] + fade[20-29]");

        strip.blink(CRGB::Green,  // colour
                    300,          // fast 300 ms interval
                    3,            // stop after 3 cycles
                    0, 9);        // LED range [0..9]

        strip.fade(CRGB(128, 0, 255),  // purple
                   7,                  // speed 7
                   20, 29);            // LED range [20..29]
        break;

    // 5 – All three at once ──────────────────────────────────────────────
    case DEMO_ALL_THREE:
        Serial.println("Demo: ALL THREE in parallel");
        strip.rainbow(3, 8);                              // full strip base
        strip.blink(CRGB::White, 400, -1,  0,  4);       // first 5 blink
        strip.fade (CRGB::OrangeRed,  5,  25, 29);       // last  5 breathe
        break;

    default:
        break;
    }
}
