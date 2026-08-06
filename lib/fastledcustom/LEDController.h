#pragma once
#include <FastLED.h>

// ── Strip configuration – edit these to match your hardware ───────────────
#define LED_DATA_PIN    14
#define LED_NUM         144
#define LED_TYPE        WS2812B
#define LED_COLOR_ORDER GRB
#define LED_BRIGHTNESS  50
// ─────────────────────────────────────────────────────────────────────────

// ── Effect state structs ──────────────────────────────────────────────────

struct BlinkState {
    CRGB     color;
    uint32_t intervalMs;   // on/off half-period in ms
    int      totalTimes;   // number of full on→off cycles (-1 = infinite)
    int      remaining;
    bool     ledOn;
    uint32_t lastToggle;
    bool     active;
    int      startLed;
    int      endLed;
};

struct FadeState {
    CRGB     color;
    uint8_t  brightness;   // current 0-255
    int8_t   direction;    // +1 = fade in, -1 = fade out
    uint32_t lastStep;
    uint8_t  stepDelay;    // ms between brightness steps
    bool     active;
    int      startLed;
    int      endLed;
};

struct RainbowState {
    uint8_t  hue;          // current starting hue
    uint8_t  deltaHue;     // hue spread per LED
    uint8_t  speed;        // hue increment per frame
    uint32_t lastStep;
    uint8_t  stepDelay;    // ms per frame
    bool     active;
};

enum State{
    IDLE = 0,
    WAITING = 1,
    CHARGING = 2,
    ERROR = 3,
    RUNING = 4,
    WARNING = 5,
    CLEAR = 99
};

enum Turning{
    LEFT = 0,
    RIGHT = 1
};

// ── LEDController class ───────────────────────────────────────────────────

class LEDController {
public:
    /**
     * Initialise FastLED. Call once from setup().
     */
    void begin();

    /**
     * Drive all active effects. Must be called every loop() iteration.
     */
    void update();

    // ── Effects ───────────────────────────────────────────────────────────

    /**
     * Blink LEDs on/off.
     * @param color       Blink colour.
     * @param intervalMs  On/off half-period in milliseconds (default 500).
     * @param times       Full on→off cycles; -1 = infinite (default -1).
     * @param startLed    First LED index (default 0).
     * @param endLed      Last LED index inclusive; -1 = last LED (default -1).
     */
    void blink(CRGB color,
               uint32_t intervalMs = 500,
               int      times      = -1,
               int      startLed   = 0,
               int      endLed     = -1);

    /**
     * Breathing / pulse fade effect (loops continuously).
     * @param color     Target colour at peak brightness.
     * @param speed     1 (slowest) – 10 (fastest). Default 5.
     * @param startLed  First LED index (default 0).
     * @param endLed    Last LED index inclusive; -1 = last LED (default -1).
     */
    void fade(CRGB color,
              uint8_t speed    = 5,
              int     startLed = 0,
              int     endLed   = -1);

    /**
     * Scrolling rainbow across the full strip.
     * @param speed     1 (slowest) – 10 (fastest). Default 5.
     * @param deltaHue  Hue spread between adjacent LEDs. Default 7.
     */
    void rainbow(uint8_t speed    = 5,
                 uint8_t deltaHue = 7);

    // ── Stop controls ─────────────────────────────────────────────────────

    void stopBlink();
    void stopFade();
    void stopRainbow();
    void stopAll();

    // ── Utilities ─────────────────────────────────────────────────────────

    /** Set a single LED to a solid colour immediately. */
    void setLed(int index, CRGB color);

    /** Turn off every LED immediately. */
    void clear();

    /** Raw access to the LED array (for advanced use). */
    CRGB* leds() { return _leds; }

    // ── State controls ─────────────────────────────────────────────────────

    void ByState(State state);
    void turning(Turning side);

    // ── State ─────────────────────────────────────────────────────────


private:
    CRGB _leds[LED_NUM];

    BlinkState   _blink   {};
    FadeState    _fade    {};
    RainbowState _rainbow {};

    void _tickBlink();
    void _tickFade();
    void _tickRainbow();

    /** Resolve end index: -1 becomes LED_NUM-1. */
    int _resolveEnd(int end) const;

    /** Map speed 1-10 to a millisecond delay per step. */
    static uint8_t _speedToDelay(uint8_t speed);
};