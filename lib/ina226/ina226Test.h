#pragma once
#include <Arduino.h>
#include <Wire.h>

// INA226 register addresses
#define INA226_REG_CONFIG        0x00
#define INA226_REG_SHUNT_VOLTAGE 0x01
#define INA226_REG_BUS_VOLTAGE   0x02
#define INA226_REG_POWER         0x03
#define INA226_REG_CURRENT       0x04
#define INA226_REG_CALIBRATION   0x05
#define INA226_REG_MASK_ENABLE   0x06
#define INA226_REG_ALERT_LIMIT   0x07
#define INA226_REG_MANUFACTURER_ID 0xFE
#define INA226_REG_DIE_ID          0xFF

// Default I2C address (A1=GND, A0=GND). Adjust if you strapped the address pins differently:
// A1 A0 -> Addr
// GND GND -> 0x40 (default)
// GND VS  -> 0x41
// GND SDA -> 0x42
// GND SCL -> 0x43
// VS  GND -> 0x44  ... etc, see datasheet Table 2 for the full 16-address map.
#define INA226_DEFAULT_ADDRESS 0x40

// Config register bit values (see datasheet Table 3)
#define INA226_CONFIG_RESET         0x8000
#define INA226_CONFIG_AVG_1         0x0000
#define INA226_CONFIG_AVG_4         0x0200
#define INA226_CONFIG_AVG_16        0x0400
#define INA226_CONFIG_AVG_64        0x0600
#define INA226_CONFIG_AVG_128       0x0800
#define INA226_CONFIG_AVG_256       0x0A00
#define INA226_CONFIG_AVG_512       0x0C00
#define INA226_CONFIG_AVG_1024      0x0E00

#define INA226_CONFIG_VBUSCT_1100US 0x0018
#define INA226_CONFIG_VSHCT_1100US  0x0003

#define INA226_CONFIG_MODE_SHUNT_BUS_CONT 0x0007 // shunt + bus, continuous

class INA226 {
public:
    explicit INA226(uint8_t i2cAddress = INA226_DEFAULT_ADDRESS, TwoWire &wire = Wire);

    // shuntResistorOhms: your actual shunt resistor value
    // maxExpectedCurrentAmps: the largest current you expect to measure
    // Returns true if the device responded and calibration was written successfully.
    bool begin(float shuntResistorOhms, float maxExpectedCurrentAmps);

    // Raw register access
    bool     writeRegister(uint8_t reg, uint16_t value);
    uint16_t readRegister(uint8_t reg);

    // Measurements
    float getBusVoltage_V();      // Volts
    float getShuntVoltage_V();    // Volts
    float getCurrent_A();         // Amps
    float getPower_W();           // Watts

    float getCurrentLSB() const { return currentLSB_; }

private:
    uint8_t  address_;
    TwoWire &wire_;
    float    shuntResistorOhms_;
    float    currentLSB_;   // Amps per bit of the CURRENT register
    float    powerLSB_;     // Watts per bit of the POWER register
};