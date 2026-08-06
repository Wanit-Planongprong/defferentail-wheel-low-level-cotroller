#include "LEDController.h"

// ── Helpers ───────────────────────────────────────────────────────────────

uint8_t LEDController::_speedToDelay(uint8_t speed) {
    // speed 1 → 50 ms/step,  speed 10 → 5 ms/step
    speed = constrain(speed, 1, 10);
    return (uint8_t)(110 -( speed * 10));
}

int LEDController::_resolveEnd(int end) const {
    return (end < 0 || end >= LED_NUM) ? (LED_NUM - 1) : end;
}

// ── begin ─────────────────────────────────────────────────────────────────

void LEDController::begin() {
    FastLED.addLeds<LED_TYPE, LED_DATA_PIN, LED_COLOR_ORDER>(_leds, LED_NUM);
    FastLED.setBrightness(LED_BRIGHTNESS);
    FastLED.clear(true);
}

// ── update ────────────────────────────────────────────────────────────────

void LEDController::update() {
    bool dirty = false;

    if (_blink.active)   { _tickBlink();   dirty = true; }
    if (_fade.active)    { _tickFade();    dirty = true; }
    if (_rainbow.active) { _tickRainbow(); dirty = true; }

    if (dirty) FastLED.show();
}

// ── blink ─────────────────────────────────────────────────────────────────

void LEDController::blink(CRGB color, uint32_t intervalMs,
                           int times, int startLed, int endLed) {
    _blink.color      = color;
    _blink.intervalMs = intervalMs;
    _blink.totalTimes = times;
    _blink.remaining  = times;
    _blink.ledOn      = false;
    _blink.lastToggle = millis();
    _blink.startLed   = constrain(startLed, 0, LED_NUM - 1);
    _blink.endLed     = _resolveEnd(endLed);
    _blink.active     = true;
}

void LEDController::_tickBlink() {
    uint32_t now = millis();
    if (now - _blink.lastToggle < _blink.intervalMs) return;

    _blink.lastToggle = now;
    _blink.ledOn = !_blink.ledOn;

    CRGB c = _blink.ledOn ? _blink.color : CRGB::Black;
    for (int i = _blink.startLed; i <= _blink.endLed; i++) {
        _leds[i] = c;
    }

    // Count a full cycle each time the LED turns OFF
    if (!_blink.ledOn && _blink.totalTimes > 0) {
        _blink.remaining--;
        if (_blink.remaining <= 0) {
            _blink.active = false;
            for (int i = _blink.startLed; i <= _blink.endLed; i++) {
                _leds[i] = CRGB::Black;
            }
        }
    }
}

// ── fade ──────────────────────────────────────────────────────────────────

void LEDController::fade(CRGB color, uint8_t speed,
                          int startLed, int endLed) {
    _fade.color      = color;
    _fade.brightness = 0;
    _fade.direction  = 1;
    _fade.lastStep   = millis();
    _fade.stepDelay  = _speedToDelay(speed);
    _fade.startLed   = constrain(startLed, 0, LED_NUM - 1);
    _fade.endLed     = _resolveEnd(endLed);
    _fade.active     = true;
}

void LEDController::_tickFade() {
    uint32_t now = millis();
    if (now - _fade.lastStep < _fade.stepDelay) return;

    _fade.lastStep = now;
    int next = (int)_fade.brightness + (_fade.direction * 5); // Steps by 5 instead of 1
    // int next = (int)_fade.brightness + _fade.direction;
    _fade.brightness = (uint8_t)constrain(next, 0, LED_BRIGHTNESS);

    if (_fade.brightness == LED_BRIGHTNESS) _fade.direction = -1;
    if (_fade.brightness == 0)   _fade.direction =  1;

    CRGB c = _fade.color;
    c.nscale8(_fade.brightness);
    for (int i = _fade.startLed; i <= _fade.endLed; i++) {
        _leds[i] = c;
    }
}

// ── rainbow ───────────────────────────────────────────────────────────────

void LEDController::rainbow(uint8_t speed, uint8_t deltaHue) {
    _rainbow.hue       = 0;
    _rainbow.deltaHue  = deltaHue;
    _rainbow.speed     = speed;
    _rainbow.lastStep  = millis();
    _rainbow.stepDelay = _speedToDelay(speed);
    _rainbow.active    = true;
}

void LEDController::_tickRainbow() {
    uint32_t now = millis();
    if (now - _rainbow.lastStep < _rainbow.stepDelay) return;

    _rainbow.lastStep = now;
    fill_rainbow(_leds, LED_NUM, _rainbow.hue, _rainbow.deltaHue);
    _rainbow.hue += _rainbow.speed;   // uint8_t wraps at 255 automatically
}

// ── stop controls ─────────────────────────────────────────────────────────

void LEDController::stopBlink() {
    _blink.active = false;
    for (int i = _blink.startLed; i <= _blink.endLed; i++) {
        _leds[i] = CRGB::Black;
    }
    FastLED.show();
}

void LEDController::stopFade() {
    _fade.active = false;
    for (int i = _fade.startLed; i <= _fade.endLed; i++) {
        _leds[i] = CRGB::Black;
    }
    FastLED.show();
}

void LEDController::stopRainbow() {
    _rainbow.active = false;
    FastLED.clear(true);
}

void LEDController::stopAll() {
    _blink.active   = false;
    _fade.active    = false;
    _rainbow.active = false;
    FastLED.clear(true);
}

// ── utilities ─────────────────────────────────────────────────────────────

void LEDController::setLed(int index, CRGB color) {
    if (index >= 0 && index < LED_NUM) {
        _leds[index] = color;
        FastLED.show();
    }
}

void LEDController::clear() {
    FastLED.clear(true);
}
 // ── State controls ─────────────────────────────────────────────────────
void LEDController::ByState(State state){
    switch (state)
    {
    case State::IDLE:
        rainbow(10,    // scroll speed 1-10
                10);  // hue spread per LED
        break;
    case State::RUNING:
        fade(CRGB::Green1,   // colour
                   10);           // speed 1-10
        break;
    case State::WAITING:
        fade(CRGB::Orange1,
                10);
        break;
    case State::ERROR:
        blink(CRGB::Red1,
            250);
        break;
    case State::CHARGING:
        fade(CRGB::Cyan4,1);
        break;
    case State::WARNING:
        blink(CRGB::Yellow1,
            250);
        break;
    case State::CLEAR:
        stopAll();
        break;
    default:
        stopAll();
        break;
    }
}

void LEDController::turning(Turning side){

    switch (side)
    {
    case Turning::LEFT:
        blink(CRGB::Orange1,       // colour
                    100,               // fast 300 ms interval
                    3,                 // stop after 3 cycles
                    72, 143);             // LED range [0..9]
 
        // fade(CRGB::Green1,  // purple
        //            7,                  // speed 7
        //            0, 71);
        break;
    case Turning::RIGHT:
        blink(CRGB::Orange1,       // colour
                    100,               // fast 300 ms interval
                    3,                 // stop after 3 cycles
                    0, 71);             // LED range [0..9]
 
        // fade(CRGB::Green1,  // purple
        //            7,                  // speed 7
        //            72, 143);
        break;
    default:
        break;
    }
}