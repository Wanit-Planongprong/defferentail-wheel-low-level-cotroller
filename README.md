# Differential Wheel Low-Level Controller

This project implements a low-level controller for a differential-drive robot using a Teensy 4.1 and PlatformIO. It provides UDP-based command handling, CAN motor control, RS485 Modbus I/O, power monitoring, joystick support, LED effects, and MP3 feedback.

## Key Features

- Teensy 4.1 with Arduino framework
- UDP command server on port `5005`
- CAN-based motor control for `ZLAC8015D` servo driver
- RS485 Modbus `WaveshareModbusIO8CH` 8-channel I/O module
- INA226 current/voltage/power monitoring
- PS2 joystick input support
- WS2812B LED control via `LEDController`
- MP3 playback control using YX6300 module
- Optional web variable server support via `VariableWebServer`

## Hardware Components

- Teensy 4.1 microcontroller
- ZLAC8015D motor driver on CAN bus
- INA226 current/voltage monitor on I2C address `0x40`
- Waveshare RS485 Modbus IO 8-channel board over `Serial2`
- PS2 joystick connected to pins `9`, `10`, `11`, `12`
- MP3 module connected to `Serial7`
- Addressable LED strip on pin `14`

## Software Structure

- `platformio.ini` - build configuration for Teensy 4.1
- `src/main.cpp` - main application logic
- `lib/` - custom and third-party libraries
  - `INA226CUSTOM` - INA226 power sensor wrapper
  - `ZLAC8150D-Full` - ZLAC8015D motor driver support
  - `WaveshareModbusIO8CH` - RS485 Modbus I/O interface
  - `PS2` - PS2 joystick interface
  - `YX6300` - MP3 module interface
  - `VariableWeb` - web-accessible variable server

## UDP Command Protocol

The controller accepts JSON messages over UDP. Supported message types include:

- `cmd_vel`: send wheel velocity commands
  - Example: `{"cmd_vel":{"lx":0.0,"az":0.0}}`
- `setup`: configure robot geometry and limits
  - Example: `{"setup":{"wheel_distance":0.49,"wheel_circumference":0.5187,"max_rpm":50}}`
- `device_id`: control Modbus I/O output state
  - Example: `{"device_id":1,"channel":0,"state":true}`
- `led_state`: change LED animation or state
  - Example: `{"led_state":1}`
- `motor_control`: send a motor control command word
  - Example: `{"motor_control":0}`
- `request`: request telemetry update
  - Example: `{"request":true}`

## Telemetry Output

The controller replies with JSON telemetry such as:

- `vel_feedback`
- `wheel_odom`
- `bus_io`
- `motor_status`
- `battery_state`

Example response structure is assembled in `src/main.cpp`.

## Build and Upload

1. Install PlatformIO and the Teensy platform.
2. Connect Teensy 4.1 to your computer.
3. Run:
   ```bash
   pio run --target upload
   ```

## Notes

- The UDP server is initialized on port `5005`.
- Motor CAN speed is set to `1000000` bps.
- The default robot parameters are defined in `lib/variableReg/Reg.h`.
- `VariableWebServer` is included but mostly commented out in `src/main.cpp`.

---

## License

Add your project license here.
