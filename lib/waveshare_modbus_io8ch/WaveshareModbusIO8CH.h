#ifndef WAVESHARE_MODBUS_IO_8CH_H
#define WAVESHARE_MODBUS_IO_8CH_H

#include <Arduino.h>
#include "Reg.h"

class WaveshareModbusIO8CH {
public:
    enum ControlMode {
        MODE_NORMAL  = 0x0000,
        MODE_LINKAGE = 0x0001,
        MODE_TOGGLE  = 0x0002,
        MODE_EDGE    = 0x0003
    };

    enum Parity {
        PARITY_NONE = 0x00,
        PARITY_EVEN = 0x01,
        PARITY_ODD  = 0x02
    };

    enum BaudRate {
        BAUD_4800   = 0x00, BAUD_9600   = 0x01, BAUD_19200  = 0x02,
        BAUD_38400  = 0x03, BAUD_57600  = 0x04, BAUD_115200 = 0x05
    };

    // Constructor: Assign the shared hardware Serial instance
    /**
     * @brief Constructor: -Assign the shared hardware Serial instance.
     *                     -Specifig Hardware serial2 pin(7->Rx2, 8->Tx2) 
     * @param serialPort Reference to the hardware serial port used for RS485/Modbus.
     */
    WaveshareModbusIO8CH(HardwareSerial &serialPort);

    // Dynamic Addressing Configuration (Perfect for shifting targets instantly in runtime loops)
    /**
     * @brief Set the current target Modbus device address.
     * @param deviceAddress The target device address to use for subsequent commands.
     */
    void setTargetAddress(uint8_t deviceAddress);

    /**
     * @brief Get the currently configured target device address.
     * @return The active Modbus device address.
     */
    uint8_t getTargetAddress() const;

    // --- Core Real-Time Command Set ---
    /**
     * @brief Initialize the serial port and device state for Modbus communication.
     * @return true if initialization succeeds.
     */
    bool begin();

    /**
     * @brief Read both input and output status registers from the currently targeted device and update shared bus state.
     */
    void readIOStatus();

    /**
     * @brief Set a single output channel on the current target device.
     * @param channel Output channel index (0-7).
     * @param state true = ON, false = OFF.
     * @return true if the device acknowledged the command.
     */
    bool setSingleOutput(uint8_t channel, bool state);

    /**
     * @brief Toggle a single output channel on the current target device.
     * @param channel Output channel index (0-7).
     * @return true if the device acknowledged the command.
     */
    bool toggleSingleOutput(uint8_t channel);

    /**
     * @brief Set all outputs on the current target device to the same state.
     * @param state true = ON, false = OFF.
     * @return true if the device acknowledged the command.
     */
    bool setAllOutputs(bool state);

    /**
     * @brief Write an 8-bit output mask to the current target device.
     * @param mask Output bit mask, where bit 0 corresponds to channel 0.
     * @return true if the device acknowledged the command.
     */
    bool writeAllOutputsMask(uint8_t mask);

    /**
     * @brief Read the output register status from the current target device.
     * @return 16-bit output status, or -1 on failure.
     */
    int16_t readOutputStatus();

    /**
     * @brief Read the input register status from the current target device.
     * @return 16-bit input status, or -1 on failure.
     */
    int16_t readInputStatus();

    /**
     * @brief Read the output bit mask from the current target device.
     * @param mask Reference to store the 8-bit output mask.
     * @return true if read succeeds.
     */
    bool readAllOutputBits(uint8_t &mask);

    /**
     * @brief Read the input bit mask from the current target device.
     * @param mask Reference to store the 8-bit input mask.
     * @return true if read succeeds.
     */
    bool readAllInputBits(uint8_t &mask);

    /**
     * @brief Read one output channel state from the current target device.
     * @param channel Output channel index (0-7).
     * @param state Reference to store the channel state.
     * @return true if read succeeds.
     */
    bool readOutputBit(uint8_t channel, bool &state);

    /**
     * @brief Read one input channel state from the current target device.
     * @param channel Input channel index (0-7).
     * @param state Reference to store the channel state.
     * @return true if read succeeds.
     */
    bool readInputBit(uint8_t channel, bool &state);

    /**
     * @brief Flash a single output channel on the current target device.
     * @param channel Output channel index (0-7).
     * @param durationMs Duration of the flash in milliseconds.
     * @return true if the device acknowledged the command.
     */
    bool flashOn(uint8_t channel, uint32_t durationMs);

    /**
     * @brief Turn off flash mode for a single output channel on the current target device.
     * @param channel Output channel index (0-7).
     * @param durationMs Duration of the flash off command in milliseconds.
     * @return true if the device acknowledged the command.
     */
    bool flashOff(uint8_t channel, uint32_t durationMs);

    // --- Device-specific variants (operate on an arbitrary device address)
    /**
     * @brief Set a single output channel on a specified device address.
     */
    bool setSingleOutput(uint8_t deviceAddress, uint8_t channel, bool state);

    /**
     * @brief Toggle a single output channel on a specified device address.
     */
    bool toggleSingleOutput(uint8_t deviceAddress, uint8_t channel);

    /**
     * @brief Set all outputs on a specified device address.
     */
    bool setAllOutputs(uint8_t deviceAddress, bool state);

    /**
     * @brief Write an output mask to a specified device address.
     */
    bool writeAllOutputsMask(uint8_t deviceAddress, uint8_t mask);

    /**
     * @brief Read the output register status from a specified device address.
     */
    int16_t readOutputStatus(uint8_t deviceAddress);

    /**
     * @brief Read the input register status from a specified device address.
     */
    int16_t readInputStatus(uint8_t deviceAddress);

    /**
     * @brief Read the 8-bit output mask from a specified device address.
     */
    bool readAllOutputBits(uint8_t deviceAddress, uint8_t &mask);

    /**
     * @brief Read the 8-bit input mask from a specified device address.
     */
    bool readAllInputBits(uint8_t deviceAddress, uint8_t &mask);

    /**
     * @brief Read a single output bit from a specified device address.
     */
    bool readOutputBit(uint8_t deviceAddress, uint8_t channel, bool &state);

    /**
     * @brief Read a single input bit from a specified device address.
     */
    bool readInputBit(uint8_t deviceAddress, uint8_t channel, bool &state);

    /**
     * @brief Flash a single output channel on a specified device address.
     */
    bool flashOn(uint8_t deviceAddress, uint8_t channel, uint32_t durationMs);

    /**
     * @brief Turn off flash mode for a single output channel on a specified device address.
     */
    bool flashOff(uint8_t deviceAddress, uint8_t channel, uint32_t durationMs);

    // --- Administration ---
    /**
     * @brief Change the device address stored in the device's configuration register.
     * @param targetAddress Current address of the device.
     * @param newAddress New address to assign to the device.
     * @return true if the device acknowledged the change.
     */
    bool changeDeviceAddress(uint8_t targetAddress,uint8_t newAddress);

    // --- Read Device Address Command
    /**
     * @brief Read the configured device address from the current target device.
     * @return The device address or -1 on failure.
     */
    int16_t readDeviceAddress();

    /**
     * @brief Read the configured device address from a specific target address.
     * @param targetAddress Device address to query.
     * @return The device address or -1 on failure.
     */
    int16_t readDeviceAddress(uint8_t targetAddress);

    // --- Set Baud Rate Command
    /**
     * @brief Set the baud rate and parity on the current target device.
     * @param parity 0x00 = no parity, 0x01 = even, 0x02 = odd.
     * @param baudValue Device-specific baud rate code.
     * @return true if the device acknowledged the command.
     */
    bool setBaudRate(uint8_t parity, uint8_t baudValue);

    /**
     * @brief Set the baud rate and parity on a specified device address.
     * @param targetAddress Device address to send the command to.
     * @param parity 0x00 = no parity, 0x01 = even, 0x02 = odd.
     * @param baudValue Device-specific baud rate code.
     * @return true if the device acknowledged the command.
     */
    bool setBaudRate(uint8_t targetAddress, uint8_t parity, uint8_t baudValue);

private:
    HardwareSerial &_serial;
    uint8_t _address; // Default to the shared system device address, can be overridden by setTargetAddress()
    
    // Shared static tracker ensures ALL class instances honor the line release timing together
    static uint32_t _lastTxMicros; 
    uint8_t currentDeviceIndex = 0; // For internal round-robin scheduling if needed

    uint16_t calculateCRC(const uint8_t *buffer, uint16_t length);
    void sendCommand(uint8_t *cmd, uint8_t len);
    bool receiveResponse(uint8_t *replyBuffer, uint8_t expectedLen, uint32_t timeoutMs = 60);
    void enforceInterFrameDelay();
};

#endif