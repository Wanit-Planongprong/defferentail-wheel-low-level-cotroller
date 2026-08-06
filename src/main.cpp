


#include <Arduino.h>
#include "TeensyDHCP.h"
#include "TeensyUDP.h"
#include <ArduinoJson.h>
#include "Reg.h"
#include "kinematics.h"
#include "WaveshareModbusIO8CH.h"


#include "LEDController.h"
#include "YX6300.h"
#include "ps2.h"
#include "ZLAC8015D.h"
#include "INA226.h"
#include "INA226CUSTUM.h"
#include "VariableWeb.h"
// #include "ina226Test.h"

// TeensyUDP.h — add to private:
struct RateCounter {
    uint32_t count     = 0;
    uint32_t lastMs    = 0;
    float    hz        = 0.0f;

    void tick() {
        count++;
        uint32_t now = millis();
        if (now - lastMs >= 1000) {
            hz     = count * 1000.0f / (now - lastMs);
            count  = 0;
            lastMs = now;
        }
    }
};

RateCounter _rxRate;
RateCounter _txRate;

// ─── Configuration ───────────────────────────────────────────────────────────


#pragma region Object declaration

bool systemReady = false;
static unsigned long lastCmdVelTime = 0;
IPAddress clientIP = IPAddress(192, 168, 11, 100);
uint16_t  clientPort = 5006;
ZLAC8015D motor(ZLAC8015D_NODE_ID);
TeensyDHCP net;
TeensyUDP udp;
kinematics KMath;
WaveshareModbusIO8CH modbusIO(RS485_SERIAL_PORT); 
LEDController led;
YX6300 mp3(MP3_SERIAL_PORT,9600);
PS2 ps2(9,10,11,12);  // PS2 dat, cmd, sel, clk
// INA226 INA(0x40);
INA226CUSTUM INA(0x40, &Wire);
VariableWebServer variableWeb(80);

// const uint8_t INA226_I2C_ADDRESS = 0x40;
// INA226 _ina(INA226_I2C_ADDRESS, Wire);


#pragma endregion

#pragma region Forward declaration fuction

void iocontroll(JsonDocument doc, IPAddress remoteIP, uint16_t remotePort);
void handleIncoming(const uint8_t* data, int len, IPAddress remoteIP, uint16_t remotePort);
void initNetwork();
void cmd_reply(bool command_state, IPAddress ip, uint16_t port, String cmd);
bool findDocumentKey(JsonDocument doc, String key);
void motor_control_word(uint8_t word ,IPAddress remoteIP, uint16_t remotePort);
MsgType getMsgType(JsonDocument& doc);
static void hr(String h);
void odometry_update();
bool initINA226();
void printINA226();
void udpSendInitState(bool state, String modul_name);
bool initMotor();
void updatedata(IPAddress ip, uint16_t port);
#pragma endregion

#pragma region Helper function

static void hr(String h) { Serial.printf("─────────────────── %s ─────────────────\n",h); }
void cmd_reply(bool command_state, IPAddress ip, uint16_t port, String cmd){
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"res\":{\"cmd\":\"%s\",\"cmd_state\":\"%s\"}}", cmd.c_str(), command_state ? "OK" : "Failed");
    udp.send(ip, port, (const uint8_t*)buf, strlen(buf));

}

bool findDocumentKey(JsonDocument doc,String key)
{
    // return doc.containsKey(key);
    return doc[key].is<JsonVariant>();
}

MsgType getMsgType(JsonDocument& doc)
{
    if (findDocumentKey(doc, "cmd_vel"))        return MsgType::CMD_VEL;
    if (findDocumentKey(doc, "setup"))          return MsgType::SETUP;
    if (findDocumentKey(doc, "device_id"))      return MsgType::DEVICE_ID;
    if (findDocumentKey(doc, "led_state"))      return MsgType::LED_STATE;
    if (findDocumentKey(doc, "motor_control"))  return MsgType::MOTOR_CONTROL;
    if (findDocumentKey(doc, "request"))        return MsgType::UPDATE;
    Serial.println(findDocumentKey(doc, "cmd_vel"));
    return MsgType::UNKNOWN;
}

void iocontroll(JsonDocument doc, IPAddress remoteIP, uint16_t remotePort)
{
    uint8_t deviceId = doc["device_id"] | 0;
    uint8_t channel = doc["channel"] | 0;
    bool state = doc["state"] | false;
    Serial.printf("[*] Received device ID: %u, Channel: %u, State: %s\n", deviceId, channel, state ? "ON" : "OFF");
    bool cmd_reply_state;

    cmd_reply_state = modbusIO.setSingleOutput(deviceId, channel, state); // Example: turn on channel 0 when a specific device ID is received
    if (!cmd_reply_state){
        cmd_reply(cmd_reply_state, remoteIP, remotePort, "IO");
    }
    else{
        bool state_c;
    // delay(100); // Short delay to allow the command to take effect before reading the status
    modbusIO.readOutputBit(deviceId, channel, state_c); // Update the input/output status after sending the command
    char cmdTypeBuf[64];
    snprintf(cmdTypeBuf, sizeof(cmdTypeBuf), "{\"res\":{\"cmd\": \"IO_Ctl\", \"Channel\": \"%u\", \"State\": \"%s\"}}", channel, state_c ? "ON" : "OFF");
    udp.send(remoteIP, remotePort, (const uint8_t*)cmdTypeBuf, strlen(cmdTypeBuf)); // Send a response back to the client with the command type and channel information
    }
}

void motor_control_word(uint8_t word, IPAddress remoteIP, uint16_t remotePort)
{
    ZLACResult r;
    switch (word)
    {
    case 0:
        r = motor.stop();
        break;
    case 1:
        r = motor.quickStop();
        break;
    case 2:
        r = motor.releaseStop();
        break;
    case 3:
        r = motor.clearFault();
    default:
        break;
    }
    bool cmd_state = (r== ZLAC_OK);
    cmd_reply(cmd_state,remoteIP,remotePort,"motor_control");

}

void handleIncoming(const uint8_t* data, int len, IPAddress remoteIP, uint16_t remotePort)
{
    // Serial.printf("UDP Recv from %s: %d bytes\n", net.ipToString(remoteIP), len);
    IPAddress _ip  = remoteIP;   // remember who talked to us
    uint16_t _port = remotePort;
    // printf("Updated client IP to %s:%u\n", net.ipToString(_ip), _port);
   
    // Parse JSON
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);
    
    if (err) {
        Serial.printf("[!] JSON parse error: %s\n", err.c_str());
        return;
    }
    serializeJson(doc, Serial); 
    bool joy_pior = Joy_Active::get();
    Serial.println(); // Add a newline for readability
    switch (getMsgType(doc)) {
        
        case MsgType::CMD_VEL: {
            
            float ax = doc["cmd_vel"]["lx"] | 0.0f;
            float az = doc["cmd_vel"]["az"] | 0.0f;     
            Serial.printf("cmd_vel vx: %.0f \n", ax);       
            
            if (!joy_pior) {                
                CommandVel::set(ax, az);
                lastCmdVelTime = millis();  // Update timeout timer
            }
            
            break;
        }
        case MsgType::SETUP: {
            RobotInformation::set(
                doc["setup"]["wheel_distance"]      | WHEEL_DISTANCE,
                doc["setup"]["wheel_circumference"] | WHEEL_CIRCUMFERENCE,
                doc["setup"]["max_rpm"]             | MAX_RPM
            );
            break;
        }
        case MsgType::DEVICE_ID: {
            iocontroll(doc, _ip, _port);
            break;
        }
        case MsgType::LED_STATE: {      // ← braces added
            uint8_t state = doc["led_state"];
            led.stopAll();
            led.ByState((State)state);
            Serial.println("ledcontrol");
            cmd_reply(true, _ip, _port, "led_state");
            mp3.sendState((RobotState)state);
            break;
        }
        case MsgType::MOTOR_CONTROL:{
            uint8_t word =doc["motor_control"];
            motor_control_word(word, _ip, _port);
            break;
        }
        case MsgType::UPDATE: {
            _rxRate.tick();
            Serial.printf("[*] Received UPDATE request from %s:%u rate: %.1f Hz\n", net.ipToString(_ip), _port, _rxRate.hz);
            updatedata(_ip, _port);
            break;
        }
        default: {                      // ← braces added
            Serial.println("[!] Unknown message type");
            char err_buf[128];
            char received[64];
            serializeJson(doc, received, sizeof(received));
            snprintf(err_buf, sizeof(err_buf), "{\"error\":\"unknown message type\",\"received\":%s}", received);
            udp.send(_ip, _port, (const uint8_t*)err_buf, strlen(err_buf));
            break;
        }
    }

}

void initNetwork()
{
    NetworkConfigState::set(
        IPAddress(192, 168, 11, 1),
        IPAddress(255, 255, 255, 0),
        IPAddress(192, 168, 11, 255)
      
    );
}

void updatedata()
{
    uint32_t t0 = micros();
    Odom odom = KMath.Odometry();
    Velocities vf = VelocitiesFeedback::get();
    // Networkconfig net = NetworkConfigState::get();
    MotorStatus::Data motor = MotorStatus::get();
    BatteryState::State batt = BatteryState::get();

    BusIO io = BusIOState::get();
    rpm _rpm = MotorRpm::get();
    char buf[1024];
    int len = snprintf(buf,sizeof(buf),
        "{"
        "\"vel_feedback\":{\"linear_x\":%.3f,\"angular_z\":%.3f},"
        "\"wheel_odom\":{\"x\":%.3f,\"y\":%.3f,\"theta\":%.3f,\"q_z\":%.3f,\"q_w\":%.3f,\"lx\":%.3f,\"az\":%.3f},"
        "\"bus_io\":{\"bus_addr\":%u,\"all_output_status\":%u,\"all_input_status\":%u},"
        "\"motor_status\":{\"status_word\":\"0x%04X\",\"vel_left\":%d,\"vel_right\":%d,\"torque_left\":%.1f,\"torque_right\":%.1f,\"temp_left\":%.1f,\"temp_right\":%.1f,\"temp_drive\":%.1f,\"error_code\":%lu},"
        "\"battery_state\":{\"voltage\":%.3f,\"current\":%.3f,\"power\":%.3f,\"percentage\":%.3f}"
        "}",
        vf.linear_x, vf.angular_z,
        odom.x, odom.y, odom.theta, odom.q_z, odom.q_w, odom.lx, odom.az,
        io.deviceAddress, io.allOutputStatus, io.allInputStatus,
        motor.status_word, _rpm.motor_left, _rpm.motor_right, motor.torque_left, motor.torque_right,
        motor.temp_left, motor.temp_right, motor.temp_drive, motor.error_code,
        batt.voltage,batt.current,batt.power,batt.percentage
    );
    // udp.send(clientIP,clientPort, (const uint8_t*)buf, strlen(buf));
    uint32_t t_before = micros();
    udp.send(clientIP, clientPort, (const uint8_t*)buf, strlen(buf));
    uint32_t t_after = micros();
    if (t_after - t_before > 1000) {
        Serial.printf("udp.send blocked for %lu us\n", t_after - t_before);
    }
    
    
}
void updatedata(IPAddress ip, uint16_t port)
{
    uint32_t t0 = micros();
    Odom odom = KMath.Odometry();
    Velocities vf = VelocitiesFeedback::get();
    Networkconfig net = NetworkConfigState::get();
    MotorStatus::Data motor = MotorStatus::get();
    BatteryState::State batt = BatteryState::get();

    BusIO io = BusIOState::get();
    rpm _rpm = MotorRpm::get();
    char buf[1024];
    int len = snprintf(buf,sizeof(buf),
        "{"
        "\"vel_feedback\":{\"linear_x\":%.3f,\"angular_z\":%.3f},"
        "\"wheel_odom\":{\"x\":%.3f,\"y\":%.3f,\"theta\":%.3f,\"q_z\":%.3f,\"q_w\":%.3f,\"lx\":%.3f,\"az\":%.3f},"
        "\"bus_io\":{\"bus_addr\":%u,\"all_output_status\":%u,\"all_input_status\":%u},"
        "\"motor_status\":{\"status_word\":\"0x%04X\",\"vel_left\":%d,\"vel_right\":%d,\"torque_left\":%.1f,\"torque_right\":%.1f,\"temp_left\":%.1f,\"temp_right\":%.1f,\"temp_drive\":%.1f,\"error_code\":%lu},"
        "\"battery_state\":{\"voltage\":%.3f,\"current\":%.3f,\"power\":%.3f,\"percentage\":%.3f}"
        "}",
        vf.linear_x, vf.angular_z,
        odom.x, odom.y, odom.theta, odom.q_z, odom.q_w, odom.lx, odom.az,
        io.deviceAddress, io.allOutputStatus, io.allInputStatus,
        motor.status_word, _rpm.motor_left, _rpm.motor_right, motor.torque_left, motor.torque_right,
        motor.temp_left, motor.temp_right, motor.temp_drive, motor.error_code,
        batt.voltage,batt.current,batt.power,batt.percentage
    );
    // udp.send(clientIP,clientPort, (const uint8_t*)buf, strlen(buf));
    uint32_t t_before = micros();
    udp.send(ip, port, (const uint8_t*)buf, strlen(buf));
    uint32_t t_after = micros();
    if (t_after - t_before > 1000) {
        Serial.printf("udp.send blocked for %lu us\n", t_after - t_before);
    }        
}

void odometry_update()
{
    Odom odom;
    odom = KMath.Odometry();
    char buf[256];
    snprintf(buf, sizeof(buf),
        "{\"wheel_odom\":{"
            "\"x\":%.3f,"
            "\"y\":%.3f,"
            "\"theta\":%.3f,"
            "\"q_z\":%.3f,"
            "\"q_w\":%.3f,"
            "\"lx\":%.3f,"
            "\"az\":%.3f"
        "}}",
        odom.x, odom.y, odom.theta, odom.q_z, odom.q_w, odom.lx, odom.az
    );
    udp.send(clientIP, clientPort, (const uint8_t*)buf, strlen(buf));
    // Serial.println(buf);
   
}

bool initINA226()
{
    // Wire.begin();
    // Wire.setClock(400000); // 400kHz I2C, INA226 supports up to 1MHz "Fm+"
 
    // Serial.println("Initializing INA226...");
    // if (!_ina.begin(0.0015f, 50.0f)) {
    //     Serial.println("ERROR: INA226 not found or failed to configure. Check wiring/address.");
    //     while (true) {
    //         delay(1000); // halt here; adjust if you want retry logic instead
    //     }
    // }
 
    // Serial.print("INA226 ready. Current_LSB = ");
    // Serial.print(_ina.getCurrentLSB() * 1000.0f, 6);
    // Serial.println(" mA/bit");
    // // return INA.begin();
    if (!INA.begin()) return false;
    return true;
}

bool initMotor()
{
     // ── Initialise CAN bus ───────────────────────────────────────────────
    hr("init motor");
    if (!motor.begin((uint32_t)ZLAC8015D_CAN_SPEED)) {
        // Serial.println(F("[ERROR] CAN init failed – check wiring"));
        while (true) {}
    }
    Serial.printf("[OK] CAN3 started at %lu bit/s\n", (unsigned long)ZLAC8015D_CAN_SPEED);
    // motor.setBaudRateIndex(0);
    // motor.saveToEEPROM();
    // ── Run §3.4.2 initialisation sequence ───────────────────────────────
    if (!motor.init((uint32_t)ZLAC8015D_ACCEL, (uint32_t)ZLAC8015D_DECEL, /*asyncMode=*/true)) {
        // Serial.println(F("[ERROR] Motor init failed"));
        return false;
        // while (true) {}
    }
    return true;
    hr("end init motor");
}

void printINA226()
{
    INA.update();
    //  float busVoltage   = _ina.getBusVoltage_V();
    // float shuntVoltage  = _ina.getShuntVoltage_V();
    // float current       = _ina.getCurrent_A();
    // float power          = _ina.getPower_W();
 
    // Serial.print("Bus: ");
    // Serial.print(busVoltage, 4);
    // Serial.print(" V | Shunt: ");
    // Serial.print(shuntVoltage * 1000.0f, 4);
    // Serial.print(" mV | Current: ");
    // Serial.print(current * 1000.0f, 3);
    // Serial.print(" mA | Power: ");
    // Serial.print(power * 1000.0f, 3);
    // Serial.println(" mW");
  
}

void udpSendInitState(bool state, String module_name)
{
    char buf[128];
    snprintf(buf, sizeof(buf),"{\"initialize\":\"[%s] initialize : %s\"}", module_name.c_str(),state? "PASSED":"FAILED");
    udp.send(clientIP, clientPort,(const uint8_t*)buf, strlen(buf));
    delay(1000);
    return;
}

#pragma endregion

void setup()
{
    
    Serial.begin(115200);
    // while(!Serial) delay(10);
    delay(2000); // GIVE SERIAL TIME TO STABILIZE
    
    initNetwork();
    // udp.begin(5005,15000);
    lastCmdVelTime = millis();  // Initialize timeout timer at startup
    if (!udp.begin(5005, 3000)) {
        while (!udp.begin(5005,3000))
        {
            Serial.println("[ERROR] UDP init failed – check network");
            delay(1000);
        }       
        
    }
    udp.onPacketReceived(handleIncoming);

    // variableWeb.addFloatVariable("wheel_distance", &RobotInformation::robot.wheel_distance);
    // variableWeb.addFloatVariable("wheel_circumference", &RobotInformation::robot.wheel_circumference);
    // variableWeb.addUInt32Variable("max_rpm", &RobotInformation::robot.max_rpm);

    // variableWeb.addFloatVariable("cmd_vel_lx", &CommandVel::cmd_vel.linear_x);
    // variableWeb.addFloatVariable("cmd_vel_az", &CommandVel::cmd_vel.angular_z);
    // variableWeb.addFloatVariable("vel_feedback_lx", &VelocitiesFeedback::velocities.linear_x);
    // variableWeb.addFloatVariable("vel_feedback_az", &VelocitiesFeedback::velocities.angular_z);

    // variableWeb.addInt32Variable("motor_rpm_left", &MotorRpm::motor_rpm.motor_left, false);
    // variableWeb.addInt32Variable("motor_rpm_right", &MotorRpm::motor_rpm.motor_right, false);
    // variableWeb.addInt32Variable("rpm_target_left", &RPM::krpm.motor_left, false);
    // variableWeb.addInt32Variable("rpm_target_right", &RPM::krpm.motor_right, false);

    // variableWeb.addUInt16Variable("motor_status_word", &MotorStatus::_data.status_word, false);
    // variableWeb.addInt32Variable("motor_vel_left", &MotorStatus::_data.vel_left, false);
    // variableWeb.addInt32Variable("motor_vel_right", &MotorStatus::_data.vel_right, false);
    // variableWeb.addFloatVariable("motor_torque_left", &MotorStatus::_data.torque_left, false);
    // variableWeb.addFloatVariable("motor_torque_right", &MotorStatus::_data.torque_right, false);
    // variableWeb.addFloatVariable("motor_temp_left", &MotorStatus::_data.temp_left, false);
    // variableWeb.addFloatVariable("motor_temp_right", &MotorStatus::_data.temp_right, false);
    // variableWeb.addFloatVariable("motor_temp_drive", &MotorStatus::_data.temp_drive, false);
    // variableWeb.addUInt32Variable("motor_error_code", &MotorStatus::_data.error_code, false);

    // variableWeb.addFloatVariable("battery_voltage", &BatteryState::_state.voltage);
    // variableWeb.addFloatVariable("battery_current", &BatteryState::_state.current);
    // variableWeb.addFloatVariable("battery_power", &BatteryState::_state.power);
    // variableWeb.addFloatVariable("battery_percentage", &BatteryState::_state.percentage);

    // variableWeb.addUInt8Variable("bus_device_address", &BusIOState::io.deviceAddress);
    // variableWeb.addUInt16Variable("bus_all_output_status", &BusIOState::io.allOutputStatus);
    // variableWeb.addUInt16Variable("bus_all_input_status", &BusIOState::io.allInputStatus);

    // variableWeb.addBoolVariable("joy_active", &Joy_Active::joy_active);
    // variableWeb.begin();

    // delay(1000);

    if(!initMotor()){
        while (!initMotor())
        {
            udpSendInitState(false,"MOTOR");
        }
        
    }
    udpSendInitState(true,"MOTOR");
    if(!modbusIO.begin()){
        while (!modbusIO.begin())
        {
            udpSendInitState(false,"MODBUS_IO");
            printf("MODBUS_IO init failed\n");
        }
        
    }
    udpSendInitState(true,"MODBUS_IO");
    DeviceAddressState::clear();

    systemReady = true;
    

    if (!ps2.init()){
        while (!ps2.init())
        {
            udpSendInitState(false,"PS2_JOY");
            Serial.println("PS2_JOY init failed");
        }
        
    };
    udpSendInitState(true,"PS2_JOY");

    if(!mp3.init()){
        while (!mp3.init())
        {
            udpSendInitState(false,"MP3_PLAYER");
            Serial.println("MP3_PLAYER init failed");
        }
        
    }
    udpSendInitState(true,"MP3_PLAYER");

    
    mp3.sendCmd(SET_VOL,0x1E);
    delay(500);
    
    if(!initINA226()){
        while (!initINA226())
        {
            udpSendInitState(false,"INA226");
            Serial.println("INA226 init failed");

        }
        
    }
    udpSendInitState(true,"INA226");
    initINA226();

    led.begin();   // startDemo(currentDemo);  
}


RateCounter _hardware;
RateCounter _secound;
RateCounter _updateRate;
RateCounter _modbusRate;
RateCounter _mtRate;
RateCounter _ledRate;
RateCounter _udpRate;

void hardware(){
    uint32_t t1 = micros();
    motor.process();
    uint32_t t2 = micros();
    udp.update();
    uint32_t t3 = micros();
    ps2.read();
    uint32_t t4 = micros();
    // if(ps2.isActive()){
    ps2.joyToCmdvel();
    uint32_t t5 = micros();
    // }
    // Serial.printf("motor=%lu us, udp=%lu us, joy_read=%lu us, joyToCmdvel=%lu us\n",
    //                   t2 - t1, t3 - t2, t4 - t3, t5 - t4);
    
}

void secound(){
    led.update();
    modbusIO.readIOStatus();
    // uint32_t t1 = micros();
    motor.updateStatus();
    // uint32_t t2 = micros();        
    printINA226();
    // Serial.printf("motor=%lu us\n",
    //                   t2 - t1);
}

static unsigned long last_priority = 0;
static unsigned long last_udp_send = 0;
static unsigned long last_secound = 0;
static unsigned long last_debug = 0;

void loop() {
  
    uint32_t t_start = micros();
    unsigned long now = millis();
    // printf("%s\n", ps2.isActive()? "true":"false");

    // ── High frequency (every loop) 200HZ ──────────────────────────────────────
    
    if(now-last_priority >= 16){
        last_priority = now;
        hardware();
        _hardware.tick();
    }
    // variableWeb.update();

    uint32_t t1 = micros();
    // ── 100 Hz – udp ─────────────────────────────────────────────────
    
    if (now - last_udp_send >= 8) {
        last_udp_send = now;
        updatedata();
        _updateRate.tick();
    }
    uint32_t t2 = micros();
    
    // ── Low frequency (every loop) 5HZ ──────────────────────────────────────
    
    if(now-last_secound >=200){
        last_secound = now;
        secound();
        _secound.tick();
        
        // ── CMD_VEL timeout check (1000ms) ──────────────────────────────────
        // if (now - lastCmdVelTime > 1000) {
        //     bool joy_pior = Joy_Active::get();
        //     if (!joy_pior) {
        //         CommandVel::set(0.0f, 0.0f);  // Stop robot if no CMD_VEL received
        //         Serial.printf("[TIMEOUT] CMD_VEL timeout after %lu ms, stopping robot\n", now - lastCmdVelTime);
        //     }
        // }
    }
    uint32_t t3 = micros();

    // ── Debug print every 1s ─────────────────────────────────────────────
     
    // if (now - last_debug >= 200) {
    //     last_debug = now;
    //     Serial.printf("Priority: %.1f Hz | Secound: %.1f Hz | Update: %.1f Hz | \n",
    //                   _hardware.hz, _secound.hz, _updateRate.hz);
    //     Serial.printf("High_frequency=%lu us, udp=%lu us, lowfrequency=%lu us, total=%lu us\n",
    //                   t1 - t_start, t2 - t1, t3 - t2, t3 - t_start);
    // }
}