/**
 * @file ZLAC8015D.cpp
 * @brief ZLAC8015D Hub Servo Motor Driver – implementation
 * @author UTAC Group - corp_k2_prod_admin4@utacgroup.com
 *
 * All CAN traffic is handled through FlexCAN_T4 (CAN1 on Teensy 4.0).
 * SDO transactions use a simple blocking-with-timeout pattern safe for
 * Arduino's single-threaded loop().
 */

#include "ZLAC8015D.h"

// ─── Static singleton for ISR ────────────────────────────────────────────────
ZLAC8015D* ZLAC8015D::instance_ = nullptr;

// ─── FlexCAN bus instance (CAN1) ─────────────────────────────────────────────
static FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_64> CAN;

// ═════════════════════════════════════════════════════════════════════════════
//  Construction
// ═════════════════════════════════════════════════════════════════════════════
ZLAC8015D::ZLAC8015D(uint8_t nodeId) : nodeId_(nodeId) {
    instance_ = this;
}

// ═════════════════════════════════════════════════════════════════════════════
//  begin()
// ═════════════════════════════════════════════════════════════════════════════
bool ZLAC8015D::begin(uint32_t baudrate) {
    CAN.begin();
    CAN.setBaudRate(baudrate);
    CAN.setMaxMB(16);
    CAN.enableFIFO();
    CAN.enableFIFOInterrupt();
    CAN.onReceive(onReceive_);
    CAN.mailboxStatus();
    delay(100);          // let transceiver settle
    initialized_ = true;
    state_ = ZLAC_STATE_PREOP;
    return true;
}

// ═════════════════════════════════════════════════════════════════════════════
//  init()  – Full §3.4.2 velocity-mode startup sequence
// ═════════════════════════════════════════════════════════════════════════════
bool ZLAC8015D::init(uint32_t accelMs, uint32_t decelMs, bool asyncMode) {
    if (!initialized_) return false;

    Serial.println(F("[ZLAC] Starting velocity-mode initialisation..."));

    // ── Step 0: NMT – switch to pre-operational ───────────────────────────
    nmtSend_(NMT_PREOP);
    delay(100);

    // ── Step 1: Set async / sync control flag (0x200F) ───────────────────
    //   Datasheet §3.4.2: 2B 0F 20 00 00/01 00 00 00
    ZLACResult r;
    r = sdoWrite(0x200F, 0x00, asyncMode ? 0x0000 : 0x0001, 2);
    if (r != ZLAC_OK) {
        Serial.printf("[ZLAC] ERR set sync flag: %d\n", r);
        return false;
    }
    Serial.printf("[ZLAC] Sync flag = %s\n", asyncMode ? "async" : "sync");

    // ── Step 2: Set Profile Velocity Mode (6060h = 3) ────────────────────
    r = sdoWrite(0x6060, 0x00, OP_MODE_VELOCITY, 1);
    if (r != ZLAC_OK) {
        Serial.printf("[ZLAC] ERR set op mode: %d\n", r);
        return false;
    }
    Serial.println(F("[ZLAC] Op mode = Profile Velocity (3)"));

    // ── Step 3: Acceleration time ─────────────────────────────────────────
    r = sdoWrite(0x6083, 0x01, accelMs, 4);  // left
    if (r != ZLAC_OK) return false;
    r = sdoWrite(0x6083, 0x02, accelMs, 4);  // right
    if (r != ZLAC_OK) return false;
    Serial.printf("[ZLAC] Accel = %lu ms\n", (unsigned long)accelMs);

    // ── Step 4: Deceleration time ─────────────────────────────────────────
    r = sdoWrite(0x6084, 0x01, decelMs, 4);  // left
    if (r != ZLAC_OK) return false;
    r = sdoWrite(0x6084, 0x02, decelMs, 4);  // right
    if (r != ZLAC_OK) return false;
    Serial.printf("[ZLAC] Decel = %lu ms\n", (unsigned long)decelMs);

    setInputFunction(0, 0);

    // Remember to save the parameter change to EEPROM so it persists after power-off
    sdoWrite(0x2010, 0x00, 1, 2);
    
    sdoWrite(0x605A, 0x00, 0x07, 2); 

    // // 2. Set the post-stop behavior (e.g., Lock shaft = 0)
    // // Object: 0x2026, Sub-index: 0x03, Value: 0, Data length: 2 bytes (U16)
    // sdoWrite(0x2026, 0x03, 0, 2);

    // // 3. Optional: Adjust the Quick Stop Deceleration time (e.g., 50ms)
    // // Object: 0x6085, Sub-index: 0x01 (Left) and 0x02 (Right), Data length: 4 bytes (U32)
    // sdoWrite(0x6085, 0x01, 50, 4); 
    // sdoWrite(0x6085, 0x02, 50, 4); 

    // // 4. Don't forget to save to EEPROM using the code from earlier!
    // sdoWrite(0x2010, 0x00, 1, 2);


    // ── Step 5: CiA402 enable sequence (§3.2) ────────────────────────────
    if (!enableSequence_()) {
        Serial.println(F("[ZLAC] ERR enable sequence failed"));
        state_ = ZLAC_STATE_FAULT;
        return false;
    }

    // ── Step 6: NMT START ─────────────────────────────────────────────────
    nmtSend_(NMT_START);
    delay(50);

    state_ = ZLAC_STATE_ENABLED;
    Serial.println(F("[ZLAC] Init complete – OPERATION ENABLE"));
    // stop();  // stop motors until setVelocity() is called
    return true;
}

// ═════════════════════════════════════════════════════════════════════════════
//  process()
// ═════════════════════════════════════════════════════════════════════════════
void ZLAC8015D::process() {
    // uint32_t t1 = micros();
    CAN.events();
    // uint32_t t2 = micros();
    Velocities vel = CommandVel::get();
    rpm _rpm = kt.getRPM(vel.linear_x,vel.angular_z);
    // uint32_t t3 = micros();
    setVelocity(_rpm.motor_left, _rpm.motor_right);
   
    // uint32_t t4 = micros();
    int32_t leftTenth = 0, rightTenth = 0;
    getActualVelocity(leftTenth, rightTenth);
   

    readEMOStatus();
    // printStatus();
    // printErrorCode();
    // uint32_t t5 = micros();
    // // updateStatus();
    // uint32_t t6 = micros();

    // printf("can_event: %lu us | getRpm  %lu us | setVel: %lu us | getVel: %lu us | update: %lu us\n",
    //         t2-t1,t2-t2,t4-t3,t5-t4,t6-t5);
}



// ═════════════════════════════════════════════════════════════════════════════
//  setVelocity()  – individual axes
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::setVelocity(int32_t leftRpm, int32_t rightRpm) {
    if (state_ != ZLAC_STATE_ENABLED) return ZLAC_NOINIT;

    // Clamp to ±1000 rpm (datasheet limit)
    leftRpm  = constrain(leftRpm,  -1000, 1000);
    rightRpm = constrain(rightRpm, -1000, 1000);
    // leftRpm  = constrain(leftRpm,  -MAX_RPM, MAX_RPM);
    // rightRpm = constrain(rightRpm, -MAX_RPM, MAX_RPM);

    ZLACResult r;
    // 0x60FF sub 01 – left motor  (I32, 4 bytes → SDO_WR_4B = 0x23)
    r = sdoWrite(0x60FF, 0x01, (uint32_t)(int32_t)leftRpm,  4);
    if (r != ZLAC_OK) return r;
    // 0x60FF sub 02 – right motor
    r = sdoWrite(0x60FF, 0x02, (uint32_t)(int32_t)rightRpm, 4);
    return r;
}

// ═════════════════════════════════════════════════════════════════════════════
//  setVelocitySync()  – both axes at once via sub-index 03
//  §3.4 note: Low16 = left, High16 = right
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::setVelocitySync(int32_t leftRpm, int32_t rightRpm) {
    if (state_ != ZLAC_STATE_ENABLED) return ZLAC_NOINIT;
    // rightRpm = -rightRpm;
    leftRpm  = constrain((int)leftRpm,  -1000, 1000);
    rightRpm = constrain((int)rightRpm, -1000, 1000);
    Serial.printf("[ZLAC] input L=%d R=%d \n", leftRpm, rightRpm);
    // Pack: Low16 = left, High16 = right
    uint32_t combined = ((uint32_t)(int16_t)rightRpm << 16)
                      |  (uint32_t)(int16_t)leftRpm;
    Serial.printf("[ZLAC] setVelocitySync L=%d R=%d combined=0x%08X\n", leftRpm, rightRpm, combined);

    // return sdoWrite(0x60FF, 0x03, combined, 4);
    ZLACResult result = sdoWrite(0x60FF, 0x03, 0x00320032, 4);
    if (result != ZLAC_OK) {
        Serial.printf("[ZLAC] setVelocitySync FAILED: %d abort=0x%08X\n", result, sdoData_);
    }
    return result;
}

// ═════════════════════════════════════════════════════════════════════════════
//  stop()
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::stop() {
    if (!initialized_) return ZLAC_NOINIT;
    Serial.println(F("[ZLAC] stop() called – disabling voltage"));
    return sdoWrite(0x6040, 0x00, CW_DISABLE_VOLTAGE, 2);
}

// ═════════════════════════════════════════════════════════════════════════════
//  quickStop() / releaseStop()
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::quickStop() {
    // if (!initialized_) return ZLAC_NOINIT;
    // return sdoWrite(0x6040, 0x00, CW_QUICK_STOP, 2);
    if (!initialized_) return ZLAC_NOINIT;
    ZLACResult r = sdoWrite(0x6040, 0x00, CW_QUICK_STOP, 2);
    // if (r == ZLAC_OK) state_ = ZLAC_STATE_PREOP;  // mark as stopped
    return r;
}

ZLACResult ZLAC8015D::releaseStop() {
    if (!initialized_) return ZLAC_NOINIT;
    // return sdoWrite(0x6040, 0x00, CW_ENABLE_OP, 2);
    if (!enableSequence_()) {
        Serial.println(F("[ZLAC] ERR releaseStop: enable sequence failed"));
        // state_ = ZLAC_STATE_FAULT;
        return ZLAC_ABORT;
    }
    return ZLAC_OK;
}

// ═════════════════════════════════════════════════════════════════════════════
//  getActualVelocity()  – SDO read from 0x606C
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::getActualVelocity(int32_t& leftTenth, int32_t& rightTenth) {
    uint32_t rawL = 0, rawR = 0;
    ZLACResult r;
    r = sdoRead(0x606C, 0x01, rawL);
    if (r != ZLAC_OK) return r;
    r = sdoRead(0x606C, 0x02, rawR);
    if (r != ZLAC_OK) return r;
    leftTenth  = (int32_t)rawL;
    rightTenth = (int32_t)rawR;

    // k.vel_feedback(leftTenth/10,rightTenth/10);
    // MotorRpm::set(leftTenth/10.0f,rightTenth/10.0f);
    Velocities vel = kt.getVelocity(leftTenth/10,rightTenth/10);
    VelocitiesFeedback::set(vel.linear_x,vel.angular_z);
    MotorRpm::set(leftTenth/10,rightTenth/10);
    return ZLAC_OK;
}

// ═════════════════════════════════════════════════════════════════════════════
//  getRealtimeTorque()  – SDO read from 0x6077
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::getRealtimeTorque(int16_t& l, int16_t& r){
    uint32_t rawR = 0, rawL = 0;
    ZLACResult result;
    result = sdoRead(0x6077, 0x01, rawL);
    if (result != ZLAC_OK) return result;
    result = sdoRead(0x6077, 0x02, rawR);
    if (result != ZLAC_OK) return result;
    l = (int16_t)rawL;
    r = (int16_t)rawR;

    return ZLAC_OK;
}

// ═════════════════════════════════════════════════════════════════════════════
//  getTemperature()  – SDO read from 0x2023
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::getTemperature(int16_t& left, int16_t& right, int16_t& drive){
    uint32_t rawL = 0, rawR = 0, rawDrive =  0;
    ZLACResult r;
    r = sdoRead(0x2032, 0x01, rawL);
    if (r != ZLAC_OK) return r;
    r = sdoRead(0x2032, 0x02, rawR);
    if (r != ZLAC_OK) return r;
    r = sdoRead(0x2032, 0x03, rawDrive);
    if (r != ZLAC_OK) return r;

    left = (int16_t)rawL;
    right = (int16_t)rawR;
    drive = (int16_t)rawDrive;

    return ZLAC_OK;
}


// ═════════════════════════════════════════════════════════════════════════════
//  getStatusWord() / getErrorCode() / clearFault()
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::getStatusWord(uint16_t& sw) {
    uint32_t raw = 0;
    ZLACResult r = sdoRead(0x6041, 0x00, raw);
    sw = (uint16_t)raw;
    return r;
}

ZLACResult ZLAC8015D::getErrorCode(uint32_t& errCode) {
    return sdoRead(0x603F, 0x00, errCode);
}

ZLACResult ZLAC8015D::clearFault() {
    ZLACResult r = sdoWrite(0x6040, 0x00, CW_FAULT_RESET, 2);
    if (r == ZLAC_OK) state_ = ZLAC_STATE_PREOP;
    return r;
}

// ═════════════════════════════════════════════════════════════════════════════
//  Configuration helpers
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::setAccelTime(uint32_t ms) {
    ZLACResult r = sdoWrite(0x6083, 0x01, ms, 4);
    if (r != ZLAC_OK) return r;
    return sdoWrite(0x6083, 0x02, ms, 4);
}

ZLACResult ZLAC8015D::setDecelTime(uint32_t ms) {
    ZLACResult r = sdoWrite(0x6084, 0x01, ms, 4);
    if (r != ZLAC_OK) return r;
    return sdoWrite(0x6084, 0x02, ms, 4);
}

ZLACResult ZLAC8015D::setHeartbeat(uint16_t ms) {
    // 0x1017 sub 0 – producer heartbeat time (ms)
    return sdoWrite(0x1017, 0x00, ms, 2);
}

ZLACResult ZLAC8015D::saveToEEPROM() {
    return sdoWrite(0x2010, 0x00, 0x0001, 2);
}

ZLACResult ZLAC8015D::setBaudRateIndex(uint8_t baudIndex) {
    if (!initialized_) return ZLAC_NOINIT;
    ZLACResult r = sdoWrite(0x200B, 0x00, baudIndex, 2);
    if (r == ZLAC_OK) {
        Serial.printf("[ZLAC] Baudrate index set to %u (requires power cycle to take effect)\n", baudIndex);
    }
    return r;
}

ZLACResult ZLAC8015D::readEMOStatus(){
    uint32_t value = 0;
    ZLACResult r = sdoRead(0x2003, 0x00, value);
    
    // Serial.printf("[ZLAC] input=0x%04X, \n", value);
    if (_emo_swithch_on != value) {
        _emo_swithch_on = value;
        Serial.printf("[ZLAC] EMO status changed: %s\n", _emo_swithch_on ? "ON" : "OFF");
        if (_emo_swithch_on) {
            Serial.printf("[ZLAC] EMO activated! Stopping motors immediately.\n");
            // If EMO is activated, stop the motors immediately
            // r = sdoWrite(0x6040, 0x00, 0, 2);
            stop();
            // delay(50);  // Give some time for the quick stop to take effect
            Serial.printf("[ZLAC] stop result: %d\n", r);
        } else {
            // If EMO is deactivated, you may want to re-enable the motors
            r = releaseStop();
            Serial.printf("[ZLAC] releaseStop result: %d\n", r);
        }
    }
    return r;
}

ZLACResult ZLAC8015D::setIOControl(uint16_t inputLevelMask,
                                   uint16_t inputX0Function,
                                   uint16_t inputX1Function,
                                   uint16_t outputLevelMask,
                                   uint16_t outputY0Function,
                                   uint16_t outputY1Function,
                                   uint16_t outputB0Function,
                                   uint16_t outputB1Function) {
    if (!initialized_) return ZLAC_NOINIT;

    ZLACResult r = sdoWrite(0x2030, 0x01, inputLevelMask, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x02, inputX0Function, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x03, inputX1Function, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x04, outputLevelMask, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x05, outputY0Function, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x06, outputY1Function, 2);
    if (r != ZLAC_OK) return r;
    r = sdoWrite(0x2030, 0x07, outputB0Function, 2);
    if (r != ZLAC_OK) return r;
    return sdoWrite(0x2030, 0x08, outputB1Function, 2);
}

ZLACResult ZLAC8015D::getIOControl(uint16_t& inputLevelMask,
                                   uint16_t& inputX0Function,
                                   uint16_t& inputX1Function,
                                   uint16_t& outputLevelMask,
                                   uint16_t& outputY0Function,
                                   uint16_t& outputY1Function,
                                   uint16_t& outputB0Function,
                                   uint16_t& outputB1Function) {
    uint32_t value = 0;
    ZLACResult r = sdoRead(0x2030, 0x01, value);
    if (r != ZLAC_OK) return r;
    inputLevelMask = (uint16_t)value;

    r = sdoRead(0x2030, 0x02, value);
    if (r != ZLAC_OK) return r;
    inputX0Function = (uint16_t)value;

    r = sdoRead(0x2030, 0x03, value);
    if (r != ZLAC_OK) return r;
    inputX1Function = (uint16_t)value;

    r = sdoRead(0x2030, 0x04, value);
    if (r != ZLAC_OK) return r;
    outputLevelMask = (uint16_t)value;

    r = sdoRead(0x2030, 0x05, value);
    if (r != ZLAC_OK) return r;
    outputY0Function = (uint16_t)value;

    r = sdoRead(0x2030, 0x06, value);
    if (r != ZLAC_OK) return r;
    outputY1Function = (uint16_t)value;

    r = sdoRead(0x2030, 0x07, value);
    if (r != ZLAC_OK) return r;
    outputB0Function = (uint16_t)value;

    r = sdoRead(0x2030, 0x08, value);
    if (r != ZLAC_OK) return r;
    outputB1Function = (uint16_t)value;
    return ZLAC_OK;
}

ZLACResult ZLAC8015D::setInputLevelControl(uint16_t mask) {
    return sdoWrite(0x2030, 0x01, mask, 2);
}

ZLACResult ZLAC8015D::setInputFunction(uint8_t inputPort, uint16_t function) {
    if (inputPort == 0) return sdoWrite(0x2030, 0x02, function, 2);
    if (inputPort == 1) return sdoWrite(0x2030, 0x03, function, 2);
    return ZLAC_ABORT;
}

ZLACResult ZLAC8015D::setOutputLevelControl(uint16_t mask) {
    return sdoWrite(0x2030, 0x04, mask, 2);
}

ZLACResult ZLAC8015D::setOutputFunction(uint8_t outputPort, uint16_t function) {
    switch (outputPort) {
        case 0: return sdoWrite(0x2030, 0x05, function, 2);
        case 1: return sdoWrite(0x2030, 0x06, function, 2);
        case 2: return sdoWrite(0x2030, 0x07, function, 2);
        case 3: return sdoWrite(0x2030, 0x08, function, 2);
        default: return ZLAC_ABORT;
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  SDO write  – blocking with timeout
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::sdoWrite(uint16_t index, uint8_t subIdx,
                                uint32_t value, uint8_t nBytes) {
    if (!initialized_) return ZLAC_NOINIT;

    // Select SDO command byte based on data length
    uint8_t cmd;
    switch (nBytes) {
        case 1:  cmd = SDO_WR_1B; break;
        case 2:  cmd = SDO_WR_2B; break;
        case 3:  cmd = SDO_WR_3B; break;
        default: cmd = SDO_WR_4B; break;
    }

    uint8_t buf[8] = {
        cmd,
        (uint8_t)(index & 0xFF),
        (uint8_t)(index >> 8),
        subIdx,
        (uint8_t)(value),
        (uint8_t)(value >> 8),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 24)
    };

    sdoReady_  = false;
    sdoIsError_= false;
    if (!canSend_(ZLAC_COB_RSDO(nodeId_), buf, 8)) return ZLAC_TIMEOUT;

    // Wait for ACK from slave
    uint32_t start = millis();
    while (!sdoReady_) {
        CAN.events();
        if (millis() - start > ZLAC_SDO_TIMEOUT_MS) return ZLAC_TIMEOUT;
    }
    return sdoIsError_ ? ZLAC_ABORT : ZLAC_OK;
}

// ═════════════════════════════════════════════════════════════════════════════
//  SDO read  – blocking with timeout
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::sdoRead(uint16_t index, uint8_t subIdx, uint32_t& outValue) {
    if (!initialized_) return ZLAC_NOINIT;

    uint8_t buf[8] = {
        SDO_RD_REQ,
        (uint8_t)(index & 0xFF),
        (uint8_t)(index >> 8),
        subIdx,
        0x00, 0x00, 0x00, 0x00
    };

    sdoReady_   = false;
    sdoIsError_ = false;
    if (!canSend_(ZLAC_COB_RSDO(nodeId_), buf, 8)) return ZLAC_TIMEOUT;

    uint32_t start = millis();
    while (!sdoReady_) {
        CAN.events();
        if (millis() - start > ZLAC_SDO_TIMEOUT_MS) return ZLAC_TIMEOUT;
    }
    if (sdoIsError_) return ZLAC_ABORT;
    outValue = sdoData_;
    return ZLAC_OK;
}

// ═════════════════════════════════════════════════════════════════════════════
//  NMT send
// ═════════════════════════════════════════════════════════════════════════════
ZLACResult ZLAC8015D::nmtSend_(uint8_t cmd) {
    uint8_t buf[2] = { cmd, nodeId_ };
    return canSend_(ZLAC_COB_NMT, buf, 2) ? ZLAC_OK : ZLAC_TIMEOUT;
}

// ═════════════════════════════════════════════════════════════════════════════
//  CiA402 enable sequence  §3.2 / §3.1
//  Step  6040h value → expected 6041h low4 bits
//    0   → 0x0000   → 0000
//    1   → 0x0006   → 0001
//    2   → 0x0007   → 0011
//    3   → 0x000F   → 0111  (OPERATION ENABLE)
// ═════════════════════════════════════════════════════════════════════════════
bool ZLAC8015D::enableSequence_() {
    struct Step { uint16_t cw; uint16_t swMask; uint16_t swExpect; };
    const Step steps[] = {
        { 0x0000u, 0x000Fu, 0x0000u },
        { CW_SHUTDOWN,   0x000Fu, 0x0001u },
        { CW_SWITCH_ON,  0x000Fu, 0x0003u },
        { CW_ENABLE_OP,  0x000Fu, 0x0007u }
    };

    for (auto& s : steps) {
        ZLACResult r = sdoWrite(0x6040, 0x00, s.cw, 2);
        if (r != ZLAC_OK) {
            Serial.printf("[ZLAC] Enable seq SDO err=%d cw=0x%04X\n", r, s.cw);
            return false;
        }
        delay(30);
        if (!waitStatusBits_(s.swMask, s.swExpect, 2000)) {
            uint16_t sw = 0;
            getStatusWord(sw);
            Serial.printf("[ZLAC] Enable seq timeout cw=0x%04X sw=0x%04X\n",
                          s.cw, sw);
            return false;
        }
        Serial.printf("[ZLAC] CW=0x%04X  SW[3:0]=0x%X ✓\n",
                      s.cw, s.swExpect & 0xF);
    }
    return true;
}

// ═════════════════════════════════════════════════════════════════════════════
//  waitStatusBits_()
// ═════════════════════════════════════════════════════════════════════════════
bool ZLAC8015D::waitStatusBits_(uint16_t mask, uint16_t expected,
                                 uint32_t timeoutMs) {
    uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        uint16_t sw = 0;
        if (getStatusWord(sw) == ZLAC_OK) {
            if ((sw & mask) == expected) return true;
        }
        delay(10);
    }
    return false;
}

// ═════════════════════════════════════════════════════════════════════════════
//  canSend_()
// ═════════════════════════════════════════════════════════════════════════════
bool ZLAC8015D::canSend_(uint32_t cobId, const uint8_t* data, uint8_t len) {
  
    CAN_message_t msg;
    msg.id  = cobId;
    msg.len = len;
    msg.flags.extended = 0;   // 11-bit standard frame
    memcpy(msg.buf, data, len);
   
    return (CAN.write(msg) == 1);
}

// ═════════════════════════════════════════════════════════════════════════════
//  ISR / frame handler
// ═════════════════════════════════════════════════════════════════════════════
void ZLAC8015D::onReceive_(const CAN_message_t& msg) {
    if (instance_) instance_->handleFrame_(msg);
}

void ZLAC8015D::handleFrame_(const CAN_message_t& msg) {
    const uint32_t tsdo = ZLAC_COB_TSDO(nodeId_);
    const uint32_t hb   = ZLAC_COB_HEARTBEAT(nodeId_);
  
    if (msg.id == tsdo && msg.len >= 4) {
        
        // SDO response from slave
        uint8_t cmd = msg.buf[0];
        sdoIndex_  = (uint16_t)msg.buf[1] | ((uint16_t)msg.buf[2] << 8);
        sdoSubIdx_ = msg.buf[3];
        sdoCmd_    = cmd;

        if (cmd == SDO_ERR) {
            // Abort: bytes 4-7 = abort code
            sdoData_ = (uint32_t)msg.buf[4]
                     | ((uint32_t)msg.buf[5] << 8)
                     | ((uint32_t)msg.buf[6] << 16)
                     | ((uint32_t)msg.buf[7] << 24);
            sdoIsError_ = true;
        } else if (cmd == SDO_WR_ACK) {
            // Write confirmed
            sdoData_    = 0;
            sdoIsError_ = false;
        } else {
            // Read response: extract payload bytes based on cmd
            // 0x4F=1B, 0x4B=2B, 0x47=3B, 0x43=4B
            uint8_t n = 4;
            if      (cmd == SDO_RD_1B) n = 1;
            else if (cmd == SDO_RD_2B) n = 2;
            else if (cmd == SDO_RD_3B) n = 3;

            sdoData_ = 0;
            for (uint8_t i = 0; i < n; i++)
                sdoData_ |= ((uint32_t)msg.buf[4 + i] << (8 * i));
            sdoIsError_ = false;
        }
        sdoReady_ = true;
       
    }
    else if (msg.id == hb && msg.len >= 1) {
        // Heartbeat: update NMT state shadow
        uint8_t s = msg.buf[0];
        if      (s == 0x05) { /* operational */   }
        else if (s == 0x7F) { /* pre-op */        }
        else if (s == 0x04) { /* stopped */        }
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  printStatus() / printErrorCode()
// ═════════════════════════════════════════════════════════════════════════════
void ZLAC8015D::printStatus(Stream& s) {
    uint16_t sw = 0;
    getStatusWord(sw);
    s.printf("─── ZLAC8015D Node %d ───────────────────\n", nodeId_);
    s.printf("  Status Word             : 0x%04X\n", sw);
    s.printf("  Operational             : %s\n", (sw & SW_OP_ENABLED)    ? "YES" : "no");
    s.printf("  Fault                   : %s\n", (sw & SW_FAULT)         ? "YES" : "no");
    s.printf("  Motor Running           : %s\n", (sw & SW_MOTOR_RUNNING) ? "YES" : "no");
    s.printf("  Speed Reached           : %s\n", (sw & SW_SPEED_REACHED) ? "YES" : "no");
    s.printf("  Speed Zero              : %s\n", (sw & SW_SPEED_ZERO)    ? "YES" : "no");

    int32_t vL = 0, vR = 0;
    if (getActualVelocity(vL, vR) == ZLAC_OK) {
        s.printf("  Vel Left                : %.1f rpm\n", vL / 10.0f);
        s.printf("  Vel Right               : %.1f rpm\n", vR / 10.0f);
    }
    int16_t tqL = 0, tqR = 0;
    if (getRealtimeTorque(tqL, tqR) == ZLAC_OK){
        s.printf("  Torque Left             : %.1f A.\n", tqL / 10.0f);
        s.printf("  Torque Right            : %.1f A.\n", tqR / 10.0f);
    }
    int16_t tempL =0, tempR =0, tempDrive =0;
    if(getTemperature(tempL, tempR, tempDrive) == ZLAC_OK){
        s.printf("  Temperature Left        : %.1f C.\n", tempL / 10.0f);
        s.printf("  Temperature Right       : %.1f C.\n", tempR / 10.0f);
        s.printf("  Temperature Driver      : %.1f C.\n", tempDrive / 10.0f);
    }
    uint32_t err = 0;
    getErrorCode(err);

}
void ZLAC8015D::printErrorCode(Stream& s) {
    uint32_t err = 0;
    getErrorCode(err);
    if (err == 0) { s.println("[ZLAC] No errors"); return; }

    s.printf("[ZLAC] Error code: 0x%08X\n", err);
    if (err & 0x00000001UL) s.println("  ✗ Over-voltage");
    if (err & 0x00000002UL) s.println("  ✗ Under-voltage");
    if (err & 0x00000100UL) s.println("  ✗ EEPROM R/W error");
    if (err & ZLAC_ERR_OVERCURRENT_L) s.println("  ✗ LEFT:  Over-current");
    if (err & ZLAC_ERR_OVERLOAD_L)    s.println("  ✗ LEFT:  Overload");
    if (err & ZLAC_ERR_ENCODER_L)     s.println("  ✗ LEFT:  Encoder out of tolerance");
    if (err & ZLAC_ERR_HALL_L)        s.println("  ✗ LEFT:  Hall error");
    if (err & ZLAC_ERR_TEMP_L)        s.println("  ✗ LEFT:  High temperature");
    if (err & ZLAC_ERR_OVERCURRENT_R) s.println("  ✗ RIGHT: Over-current");
    if (err & ZLAC_ERR_OVERLOAD_R)    s.println("  ✗ RIGHT: Overload");
    if (err & ZLAC_ERR_ENCODER_R)     s.println("  ✗ RIGHT: Encoder out of tolerance");
    if (err & ZLAC_ERR_HALL_R)        s.println("  ✗ RIGHT: Hall error");
    if (err & ZLAC_ERR_TEMP_R)        s.println("  ✗ RIGHT: High temperature");
}
void ZLAC8015D::updateStatus(){
    _tick();
}
void ZLAC8015D::statusToJson(char* buf, size_t bufSize){
    uint16_t sw = 0;
    getStatusWord(sw);

    int32_t vL = 0, vR = 0;
    getActualVelocity(vL, vR);

    int16_t tqL = 0, tqR = 0;
    getRealtimeTorque(tqL, tqR);

    int16_t tempL = 0, tempR = 0, tempDrive = 0;
    getTemperature(tempL, tempR, tempDrive);

    uint32_t err = 0;
    getErrorCode(err);
    MotorStatus::set(
        sw, 
        vL/10, 
        vR/10, 
        (float)tqL/(float)10.0F, 
        (float)tqR/(float)10.0F, 
        (float)tempL/(float)10.0F, 
        (float)tempR/(float)10.0F, 
        (float)tempDrive/(float)10.0F, 
        err);
    snprintf(buf, bufSize,
        
            "{"
                "\"status_word\":\"0x%04X\","
                "\"operational\":%s,"
                "\"fault\":%s,"
                "\"motor_running\":%s,"
                "\"speed_reached\":%s,"
                "\"speed_zero\":%s,"
                "\"vel_left\":%.1f,"
                "\"vel_right\":%.1f,"
                "\"torque_left\":%.1f,"
                "\"torque_right\":%.1f,"
                "\"temp_left\":%.1f,"
                "\"temp_right\":%.1f,"
                "\"temp_drive\":%.1f,"
                "\"error_code\":%lu"    // ← removed trailing comma
            "}",
    
        sw,
        (sw & SW_OP_ENABLED)    ? "true" : "false",
        (sw & SW_FAULT)         ? "true" : "false",
        (sw & SW_MOTOR_RUNNING) ? "true" : "false",
        (sw & SW_SPEED_REACHED) ? "true" : "false",
        (sw & SW_SPEED_ZERO)    ? "true" : "false",
        vL / 10.0f,
        vR / 10.0f,
        tqL / 10.0f,
        tqR / 10.0f,
        tempL / 10.0f,
        tempR / 10.0f,
        tempDrive / 10.0f,
        err
    );
}
void ZLAC8015D::_tick(){
    uint32_t now = millis();
    if (now - _last_tick >= 5){
        _last_tick = now;
        uint16_t sw = 0;
        getStatusWord(sw);

        int32_t vL = 0, vR = 0;
        getActualVelocity(vL, vR);
        rpm Rpm = MotorRpm::get();

        int16_t tqL = 0, tqR = 0;
        getRealtimeTorque(tqL, tqR);

        int16_t tempL = 0, tempR = 0, tempDrive = 0;
        getTemperature(tempL, tempR, tempDrive);

        uint32_t err = 0;
        getErrorCode(err);
        MotorStatus::set(
            sw, 
            (int32_t)Rpm.motor_left, 
            (int32_t)Rpm.motor_left/10, 
            (float)tqL/(float)10.0F, 
            (float)tqR/(float)10.0F, 
            (float)tempL/(float)10.0F, 
            (float)tempR/(float)10.0F, 
            (float)tempDrive/(float)10.0F, 
            err);
    }
}