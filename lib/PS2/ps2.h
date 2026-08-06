#ifndef PS2_H
#define PS2_H
#include <Arduino.h>
#include "Reg.h"
#include "kinematics.h"

class PS2
{
public:
    /**
     * @brief Constructor : Assign PS2 pin connection
     *                  
     * 1 (PS2 Joy_data)         ->         9(Teensy4.1pin),
     * 2 (PS2 Joy_CMD)          ->        10(Teensy4.1pin),
     * 4 (PS2 Joy_GND),          
     * 5 (PS2 Joy_3.3v),      
     * 6 (PS2 Joy_select)       ->         11(Teensy4.1pin),
     * 7 (PS2 Joy_Clock)        ->        12(Teensy4.1pin)
     * @param dat_pin default 9
     * @param cmd_pin default 10
     * @param sel_pin default 11
     * @param clk_pin default 12
     * @param serial_debug define if need to print debug
     */
    PS2(uint8_t dat_pin, uint8_t cmd_pin, uint8_t sel_pin, uint8_t clk_pin,  Stream* serial_debug=nullptr);

    bool init();
    void read();  // replaces readJoystick()

    // Button state (data[1] & data[2])
    bool button(uint16_t mask) const;  // e.g. button(BTN_CROSS)
    
    // Analog sticks
    uint8_t leftX()  const { return _data[5]; }  // left stick X
    uint8_t leftY()  const { return _data[6]; }  // left stick Y
    uint8_t rightX() const { return _data[3]; }  // right stick X
    uint8_t rightY() const { return _data[4]; }  // right stick Y
    // Analog sticks protected by getters if called from outside tasks
    // uint8_t leftX()  const;
    // uint8_t leftY()  const;
    // uint8_t rightX() const;
    // uint8_t rightY() const;

    bool isActive()  const { return _joyOn; }
    
    // Button masks (data[2] << 8 | data[1], active LOW)
    static constexpr uint16_t BTN_SELECT   = (1 << 0);
    static constexpr uint16_t BTN_L3       = (1 << 1);
    static constexpr uint16_t BTN_R3       = (1 << 2);
    static constexpr uint16_t BTN_START    = (1 << 3);
    static constexpr uint16_t BTN_UP       = (1 << 4);
    static constexpr uint16_t BTN_RIGHT    = (1 << 5);
    static constexpr uint16_t BTN_DOWN     = (1 << 6);
    static constexpr uint16_t BTN_LEFT     = (1 << 7);
    static constexpr uint16_t BTN_L2       = (1 << 8);
    static constexpr uint16_t BTN_R2       = (1 << 9);
    static constexpr uint16_t BTN_L1       = (1 << 10);
    static constexpr uint16_t BTN_R1       = (1 << 11);
    static constexpr uint16_t BTN_TRIANGLE = (1 << 12);
    static constexpr uint16_t BTN_CIRCLE   = (1 << 13);
    static constexpr uint16_t BTN_CROSS    = (1 << 14);
    static constexpr uint16_t BTN_SQUARE   = (1 << 15);
    void joyToCmdvel();
private:
    uint8_t _dat_pin;
    uint8_t _cmd_pin;
    uint8_t _sel_pin;
    uint8_t _clk_pin;

    byte    _data[7]   = {0};
    bool    _joyOn     = false;
    uint32_t _prev     = 0;

    static constexpr uint32_t IDLE_TIMEOUT_MS = 2000;
    uint8_t _failCount = 0;
    static constexpr uint8_t MAX_FAIL = 5;
    // FreeRTOS Mutex handle for data thread safety

    // Raw protocol
    void sendCmd(byte cmd);
    byte readByte();
    
    // Validation helpers
    bool isAllFF(const byte* d)      const;
    bool isAllZero(const byte* d)    const;
    bool isChanged(const byte* d)    const;
    bool isNeutral(const byte* d)    const;
    bool isOff(const byte* d)        const;


    void printButtonState(uint16_t buttons, uint8_t bit, const char* name);
    void _printDebug();  // was _print_debug()
    Stream* _serial_debug;
    kinematics kt;
  
};

#endif