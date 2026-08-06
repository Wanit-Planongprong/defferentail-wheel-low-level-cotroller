#include "ps2.h"

PS2::PS2(uint8_t dat_pin = 9, uint8_t cmd_pin = 10, uint8_t sel_pin = 11, uint8_t clk_pin = 12,  Stream* serial_debug)
    : _dat_pin(dat_pin), _cmd_pin(cmd_pin), _sel_pin(sel_pin), _clk_pin(clk_pin),
      _serial_debug(serial_debug) {}

bool PS2::init() {
    pinMode(_dat_pin, INPUT_PULLUP);
    pinMode(_cmd_pin, OUTPUT);
    pinMode(_sel_pin, OUTPUT);
    pinMode(_clk_pin, OUTPUT);
    digitalWrite(_sel_pin, HIGH);
    digitalWrite(_clk_pin, HIGH);
    delay(10); // Give the controller time to power stable
    byte data[7] = {0};
    // 2. Perform a test read sequence to verify hardware response
    digitalWrite(_sel_pin, LOW);
    sendCmd(0x01);
    // byte header = readByte();   // should be 0xFF
    sendCmd(0x42);
    // byte id     = readByte();   // should be 0x41 (digital) or 0x73 (analog)
    // byte sep    = readByte();   // should be 0x5A
    for (int i = 0; i < 7; i++) data[i] = readByte();
    digitalWrite(_sel_pin, HIGH);

    // 3. Validate response tokens
    // If the controller isn't attached, lines float HIGH resulting in 0xFF
    if (data[0] == 0x41 || data[0] == 0x73 || data[0] == 0x5A) {
        // _joyOn = true;
        if (_serial_debug) {
            _serial_debug->printf("[SUCCESS] PS2 Controller detected! Mode ID: 0x%02X\n", data[0]);
        }
        return true;
    }

    _joyOn = false;
    if (_serial_debug) {
        _serial_debug->printf("[ERROR] PS2 Init Failed! Received ID=0x%02X Sep=0x%02X\n", data[0], data[0]);
    }
    return false;
}

// ── Public ────────────────────────────────────────────────────────────────────

void PS2::read() {
    byte data[7] = {0};

    digitalWrite(_sel_pin, LOW);
    sendCmd(0x01);
    // byte header = readByte();   // should be 0xFF
    sendCmd(0x42);
    // byte id     = readByte();   // should be 0x41 (digital) or 0x73 (analog)
    // byte sep    = readByte();   // should be 0x5A
    for (int i = 0; i < 7; i++) data[i] = readByte();
    digitalWrite(_sel_pin, HIGH);
    if(_serial_debug){
    //     _serial_debug->print("RAW: ");
    for (int i = 0; i < 7; i++) {
        _serial_debug->print("0x");
        if (data[i] < 0x10) _serial_debug->print("0");
        _serial_debug->print(data[i], HEX);
        _serial_debug->print(" ");
    }
    _serial_debug->println();
    }

    //  if (header != 0xFF || sep != 0x5A || (id != 0x41 && id != 0x73)) {
    //     // _connected = false;
    //     _joyOn     = false;
    //     if (_serial_debug) _serial_debug->printf("PS2 disconnected: hdr=0x%02X id=0x%02X sep=0x%02X\n", header, id, sep);
    //     // return;
    // }
    // Ignore all-FF (disconnected) or all-zero (noise) reads
    if (isAllFF(data) || isAllZero(data)||isOff(data) ||((data[5]==0xFF)&&(data[6]==0xFF))||((data[3]==0x80)&&(data[4]==0x80))){
        _joyOn = false;
        Joy_Active::set(isActive());
        // CommandVel::set(0.0f,0.0f);
        if (_serial_debug) _serial_debug->printf("(noise) reads: %s\n",((data[3]==0x80)&&(data[4]==0x80))? "true":"false");
        return;
    } 
    
    // // _serial_debug->print(data[6]);
    // if(data[6] == 128 && data[4]==128){
    //     _joyOn = false;
    //     return;
    // }
    
    // Detect change
    if (isChanged(data)) {
        _joyOn = true;
        Joy_Active::set(isActive());
        for (int i = 0; i < 7; i++) _data[i] = data[i];
    }

    // Detect any input away from neutral
    if (!isNeutral(data)) {
        _joyOn = true;
        _prev  = millis();
        Joy_Active::set(isActive());
    }

    // Auto-reset after idle timeout
    if (_prev > 0 && (millis() - _prev) > IDLE_TIMEOUT_MS) {
        _joyOn = false;
        _prev  = 0;
        Joy_Active::set(isActive());
    }

    joyToCmdvel();
    if (_serial_debug) _printDebug();
}

bool PS2::button(uint16_t mask) const {
    uint16_t buttons = ((uint16_t)_data[2] << 8) | _data[1];
    return !(buttons & mask);  // active LOW
}

// ── Private ───────────────────────────────────────────────────────────────────

void PS2::sendCmd(byte cmd) {
    for (int i = 0; i < 8; i++) {
        digitalWrite(_cmd_pin, (cmd & (1 << i)) ? HIGH : LOW);
        digitalWrite(_clk_pin, LOW);
        delayMicroseconds(10);
        digitalWrite(_clk_pin, HIGH);
        delayMicroseconds(10);
    }
}

byte PS2::readByte() {
    byte data = 0;
    for (int i = 0; i < 8; i++) {
        digitalWrite(_clk_pin, LOW);
        delayMicroseconds(10);
        if (digitalRead(_dat_pin)) {
            data |= (1 << i);
        }else{
            _joyOn = false;
        }
        digitalWrite(_clk_pin, HIGH);
        delayMicroseconds(10);
    }
    return data;
}

bool PS2::isAllFF(const byte* d) const {
    // for (int i = 3; i < 7; i++)
    //     if (d[i] != 0xFF) return false;
    // return true;
    return (d[3]==0xFF && d[4]==0xFF && d[5]==0xFF && d[6]==0xFF);
}

bool PS2::isOff(const byte* d) const{
    
    return d[3]==0x80 && d[4]==0x80 && d[5]==0x80 && d[6]==0x80;
}

bool PS2::isAllZero(const byte* d) const {
    return d[3]==0 && d[4]==0 && d[5]==0 && d[6]==0;
}

bool PS2::isChanged(const byte* d) const {
    for (int i = 1; i < 7; i++)
        if (_data[i] != d[i]) return true;
    return false;
}

bool PS2::isNeutral(const byte* d) const {
    // Buttons byte all released (0xFF active-low) and sticks at centre (128/127)
    return d[1]==0xFF && d[2]==0xFF &&
           d[3]==128  && d[4]==127  &&
           d[5]==128  && d[6]==127;
}

void PS2::_printDebug() {
    // Raw bytes
    _serial_debug->print("RAW: ");
    for (int i = 0; i < 7; i++) {
        _serial_debug->print("0x");
        if (_data[i] < 0x10) _serial_debug->print("0");
        _serial_debug->print(_data[i], HEX);
        _serial_debug->print(" ");
    }
    _serial_debug->println();
    uint16_t buttons = ((uint16_t)_data[2] << 8) | _data[1];
    _serial_debug->print("LX:"); _serial_debug->print(leftX());
    _serial_debug->print(" LY:"); _serial_debug->print(leftY());
    _serial_debug->print(" RX:"); _serial_debug->print(rightX());
    _serial_debug->print(" RY:"); _serial_debug->println(rightY());
    _serial_debug->print("Activate: "); _serial_debug->println(_joyOn);

    printButtonState(buttons, 0,  "Select");
    printButtonState(buttons, 1,  "L3");//0
    printButtonState(buttons, 2,  "R3");
    printButtonState(buttons, 3,  "Start");//11
    printButtonState(buttons, 4,  "Up");//12
    printButtonState(buttons, 5,  "Right");//13
    printButtonState(buttons, 6,  "Down");//14
    printButtonState(buttons, 7,  "Left");//15
    printButtonState(buttons, 8,  "L2");//0
    printButtonState(buttons, 9,  "R2");
    printButtonState(buttons, 10, "L1");
    printButtonState(buttons, 11, "R1");//3    
    printButtonState(buttons, 12, "Triangle");//4
    printButtonState(buttons, 13, "Circle"); //5
    printButtonState(buttons, 14, "Cross"); //6
    printButtonState(buttons, 15, "Square");//7
}

void PS2::printButtonState(uint16_t buttons, uint8_t bit, const char* name) {
    if (!(buttons & (1 << bit)))
        _serial_debug->println(name);
}
void PS2::joyToCmdvel(){
    if(!isActive()){
        return;
    }
    float ax = 0.0,az= 0.0;
    // ax = -map(leftY(),0,255,-500,500)/(float)(1000.0F);
    // az = -map(rightX(),0,255,-500,500)/(float)(1000.0F);
    ax = -map(leftY(),0,255,-500,500)/(float)(1000.0F);
    az = -map(rightX(),0,255,-500,500)/(float)(1000.0F);

    // ax = ((leftY()-127)/256.0f)*-1;
    // az = (rightX()-128)/256.0f;
    if(button(BTN_DOWN)){
        ax = -0.1;
    }
    if(button(BTN_UP)){
        ax = 0.1;
    }
    if(button(BTN_SQUARE)){
        az = 0.1;
    }
    if(button(BTN_CIRCLE)){
        az = -0.1;
    }
    if(button(BTN_L1)||button(BTN_R1)){
        az = az*2.0;
        ax = ax*2.0;
    }

    if(_joyOn){
        // k.rpmUpdate(ax,az);
        CommandVel::set(ax,az );
        
    }
    
}
