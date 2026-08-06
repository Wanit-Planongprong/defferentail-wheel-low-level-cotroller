#include "ina226Test.h"

INA226::INA226(uint8_t i2cAddress, TwoWire &wire)
    : address_(i2cAddress), wire_(wire), shuntResistorOhms_(0),
      currentLSB_(0), powerLSB_(0) {}

bool INA226::writeRegister(uint8_t reg, uint16_t value) {
    wire_.beginTransmission(address_);
    wire_.write(reg);
    wire_.write((uint8_t)(value >> 8));   // MSB first
    wire_.write((uint8_t)(value & 0xFF)); // LSB
    return wire_.endTransmission() == 0;
}

uint16_t INA226::readRegister(uint8_t reg) {
    wire_.beginTransmission(address_);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0) {
        return 0; // communication error
    }
    wire_.requestFrom((int)address_, 2);
    if (wire_.available() < 2) {
        return 0;
    }
    uint16_t msb = wire_.read();
    uint16_t lsb = wire_.read();
    return (msb << 8) | lsb;
}

bool INA226::begin(float shuntResistorOhms, float maxExpectedCurrentAmps) {
    shuntResistorOhms_ = shuntResistorOhms;

    // Verify the device is present and responding
    wire_.beginTransmission(address_);
    if (wire_.endTransmission() != 0) {
        return false; // no device at this address
    }

    // --- Calibration math per INA226 datasheet ---
    // Current_LSB should be chosen so the CURRENT register has good resolution
    // across the full expected range. 2^15 is used (not 2^16) because the
    // CURRENT register is a signed 16-bit value (supports bidirectional current).
    currentLSB_ = maxExpectedCurrentAmps / 32768.0f;

    // CAL = 0.00512 / (Current_LSB * R_SHUNT)   -- constant fixed by the datasheet
    uint16_t cal = (uint16_t)(0.00512f / (currentLSB_ * shuntResistorOhms_));

    // Power_LSB is fixed at 25x Current_LSB per the datasheet
    powerLSB_ = 25.0f * currentLSB_;

    // Reset device to known state, then configure averaging/conversion time/mode
    if (!writeRegister(INA226_REG_CONFIG, INA226_CONFIG_RESET)) return false;
    delay(1); // allow reset to complete

    uint16_t config = INA226_CONFIG_AVG_16 |
                       INA226_CONFIG_VBUSCT_1100US |
                       INA226_CONFIG_VSHCT_1100US |
                       INA226_CONFIG_MODE_SHUNT_BUS_CONT;
    if (!writeRegister(INA226_REG_CONFIG, config)) return false;

    if (!writeRegister(INA226_REG_CALIBRATION, cal)) return false;

    return true;
}

float INA226::getBusVoltage_V() {
    // Bus voltage LSB is fixed at 1.25 mV
    int16_t raw = (int16_t)readRegister(INA226_REG_BUS_VOLTAGE);
    return raw * 0.00125f;
}

float INA226::getShuntVoltage_V() {
    // Shunt voltage LSB is fixed at 2.5 uV
    int16_t raw = (int16_t)readRegister(INA226_REG_SHUNT_VOLTAGE);
    return raw * 0.0000025f;
}

float INA226::getCurrent_A() {
    int16_t raw = (int16_t)readRegister(INA226_REG_CURRENT);
    return raw * currentLSB_;
}

float INA226::getPower_W() {
    uint16_t raw = readRegister(INA226_REG_POWER); // POWER register is unsigned
    return raw * powerLSB_;
}