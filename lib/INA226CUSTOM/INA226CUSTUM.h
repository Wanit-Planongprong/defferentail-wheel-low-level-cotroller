#ifndef INA226CUSTUM_H
#define INA226CUSTUM_H

#include <Arduino.h>
#include <Wire.h>
#include <INA226.h> // Ensure your base INA226 library header name matches this
#include "Reg.h"
class INA226CUSTUM
{
private:
    INA226        _ina;
    uint8_t       _address;
    TwoWire* _wire;

public:
    /**
     * @brief Constructor: Initialize customized INA226 monitoring interface.
     * @param address  I2C address of the sensor (default: 0x40).
     * @param wire     Pointer to the TwoWire I2C bus interface (default: &Wire pin 19 -> SCL, 18 -> SDA).
     */
    INA226CUSTUM(const uint8_t address = 0x40, TwoWire *wire = &Wire);

    /**
     * @brief Destructor for cleaning up resources.
     */
    ~INA226CUSTUM();

    /**
     * @brief Initialize hardware I2C configurations and INA226 parameters.
     * @details Sets the I2C clock to 400kHz, sets calibration values for a 50A current 
     * limit using a 0.0015 Ohm shunt, and configures internal 16-sample averaging.
     * @return true on communication success, false if hardware connection fails.
     */
    bool begin();

    /**
     * @brief Fetch live telemetry samples and output them via formatted system logs.
     * @details Reads live Bus Voltage (V), Shunt Current (A), and Power (W) from the registers 
     * alongside calculating the State-of-Charge (SOC) battery capacity.
     */
    void update();

    /**
     * @brief Calculate the battery State of Charge (SOC) percentage.
     * @details Performs piecewise linear interpolation across an 8S LiFePO4 chemistry 
     * discharge profile curve ranging strictly between 24.0V (0%) and 27.2V (100%).
     * @return Calculated capacity metrics as a floating-point percentage value (0.0% to 100.0%).
     */
    float getBatteryPercent();
};

#endif // INA226CUSTUM_H