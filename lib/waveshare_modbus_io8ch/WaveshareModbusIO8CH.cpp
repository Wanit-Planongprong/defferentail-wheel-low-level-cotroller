#include "WaveshareModbusIO8CH.h"
#include "Reg.h"
// Initialize the static time tracker tracking the shared bus state across all instances
uint32_t WaveshareModbusIO8CH::_lastTxMicros = 0;

    // Constructor: Assign the shared hardware Serial instance
    /**
     * @brief Constructor: -Assign the shared hardware Serial instance.
     *                     -Specifig Hardware serial2 pin(7->Rx2, 8->Tx2) 
     * @param serialPort Reference to the hardware serial port used for RS485/Modbus.
     */
WaveshareModbusIO8CH::WaveshareModbusIO8CH(HardwareSerial &serialPort)

    : _serial(serialPort), _address(0x00) {}

void WaveshareModbusIO8CH::setTargetAddress(uint8_t deviceAddress) {
    _address = deviceAddress;
}
/**
 * @brief Initializes the Modbus IO8CH device by starting the serial communication and setting all outputs to OFF.
 * This method should be called once during setup to prepare the device for operation.
 * @return true if initialization is successful, false otherwise.
 */
bool WaveshareModbusIO8CH::begin() {
    _serial.begin(9600, SERIAL_8N1); // Default to 9600 baud, 8 data bits, no parity, 1 stop bit
    setAllOutputs(false); // Ensure device starts with outputs OFF
    return true;
}

/**
 * @brief Reads both input and output status registers from the currently targeted device and prints the results to Serial for testing purposes.
 * This method also updates the shared BusIOState with the latest read values for other instances to reference if needed.
 * Note: This method is designed for testing and demonstration. In a production environment, you may want to separate the reading and printing functionalities for better modularity.
 */
void WaveshareModbusIO8CH::readIOStatus() {
    static uint32_t lastRun = 0;
    if (millis() - lastRun < 200) return;  // 5 Hz = 200ms interval
    lastRun = millis();
    uint8_t targetAddr = SYSTEM_IO_DEVICE[currentDeviceIndex]; // Use the shared system address for status reads
    setTargetAddress(targetAddr); // Ensure we're targeting the correct device for this read cycle
    int16_t outputStatus = readOutputStatus();
    int16_t inputStatus = readInputStatus();
    BusIOState::set(_address, outputStatus, inputStatus); // Update shared state for other instances to reference
    
    
    currentDeviceIndex++;
    if (currentDeviceIndex >= (uint8_t)sizeof(SYSTEM_IO_DEVICE)) {
        currentDeviceIndex = 0;
    }
}

/**
 * @brief Gets the target device address.
 * @return The target device address.
 */
uint8_t WaveshareModbusIO8CH::getTargetAddress() const {
    return _address;
}

/**
 * @brief Calculates the CRC16 checksum for a given buffer of data.
 * @param buffer Pointer to the data buffer for which the CRC is to be calculated.
 * @param length Length of the data buffer in bytes.
 * @return The calculated CRC16 checksum as a 16-bit unsigned integer.
 */
uint16_t WaveshareModbusIO8CH::calculateCRC(const uint8_t *buffer, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < length; pos++) {
        crc ^= (uint16_t)buffer[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Enforces a minimum inter-frame delay to ensure proper timing on the RS485 bus before sending the next command.
 * This method checks the elapsed time since the last transmission and waits if necessary to maintain a safe
 */
void WaveshareModbusIO8CH::enforceInterFrameDelay() {
    // 4000 microseconds = 4 milliseconds (Safe t3.5 window spacing for 9600 baud)
    while (micros() - _lastTxMicros < 5000) {
        #if defined(TEENSYDUINO)
        yield(); // Let the Teensy background operations breathe while waiting
        #endif
    }
}

/**
 * @brief Sends a Modbus command to the targeted device, appending the CRC16 checksum and enforcing inter-frame timing.
 * @param cmd Pointer to the command buffer to be sent. The last two bytes of this
 */
void WaveshareModbusIO8CH::sendCommand(uint8_t *cmd, uint8_t len) {
    enforceInterFrameDelay(); // Guarantee line is quiet before stomping onto it

    uint16_t crc = calculateCRC(cmd, len - 2);
    cmd[len - 2] = crc & 0xFF;        
    cmd[len - 1] = (crc >> 8) & 0xFF; 
    
    while(_serial.available()) _serial.read(); // Discard noise
    
    _serial.write(cmd, len);
    _serial.flush(); 

    // Capture precise moment data left the transceiver
    _lastTxMicros = micros();
}

/**
 * @brief Receives a Modbus response from the targeted device, validating the CRC16 checksum and ensuring it matches the expected length.
 * @param replyBuffer Pointer to the buffer where the received response will be stored. This buffer should be at least `expectedLen` bytes long.
 * @param expectedLen The expected length of the response in bytes, including the CRC16 checksum.
 * @param timeoutMs Maximum time to wait for the complete response in milliseconds. Default is 60ms, which is sufficient for typical Modbus responses at 9600 baud.
 * @return true if a valid response is received within the timeout period, false otherwise.
 */
bool WaveshareModbusIO8CH::receiveResponse(uint8_t *replyBuffer, uint8_t expectedLen, uint32_t timeoutMs) {
    uint32_t startTime = millis();
    uint8_t bytesRead = 0;

    while ((millis() - startTime < timeoutMs) && (bytesRead < expectedLen)) {
        if (_serial.available()) {
            replyBuffer[bytesRead++] = _serial.read();
        }
    }
    
    // Log turn-around activity update so consecutive writes don't overlap replies
    _lastTxMicros = micros();

    if (bytesRead < expectedLen) return false;

    uint16_t calculated = calculateCRC(replyBuffer, expectedLen - 2);
    uint16_t received = replyBuffer[expectedLen - 2] | (replyBuffer[expectedLen - 1] << 8);
    return (calculated == received);
}

/**
 * @brief Sets the state of a single output channel on the currently targeted device.
 * @param channel The output channel number (0-7) to be set.
 * @param state The desired state of the output channel (true for ON, false for OFF).
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::setSingleOutput(uint8_t channel, bool state) {
    if (channel > 7) return false;
    uint8_t cmd[8] = { _address, 0x05, 0x00, channel, (uint8_t)(state ? 0xFF : 0x00), 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Toggles the state of a single output channel on the currently targeted device.
 * @param channel The output channel number (0-7) to be toggled.
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::toggleSingleOutput(uint8_t channel) {
    if (channel > 7) return false;
    uint8_t cmd[8] = { _address, 0x05, 0x00, channel, 0x55, 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Sets the state of all output channels on the currently targeted device to the same value.
 * @param state The desired state for all output channels (true for ON, false for OFF).
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::setAllOutputs(bool state) {
    uint8_t cmd[8] = { _address, 0x05, 0x00, 0xFF, (uint8_t)(state ? 0xFF : 0x00), 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Reads the status of all output channels on the currently targeted device.
 * @return The status of all output channels as a 16-bit integer, or -1 on failure.
 */
int16_t WaveshareModbusIO8CH::readOutputStatus() {
    uint8_t cmd[8] = { _address, 0x01, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[6]; 
    if (receiveResponse(reply, 6)) return reply[3]; 
    return -1; 
}

/**
 * @brief Reads the status of all input channels on the currently targeted device.
 * @return The status of all input channels as a 16-bit integer, or -1 on failure.
 */
int16_t WaveshareModbusIO8CH::readInputStatus() {
    uint8_t cmd[8] = { _address, 0x02, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[6]; 
    if (receiveResponse(reply, 6)) return reply[3]; 
    return -1;
}

/**
 * @brief Flashes the state of a single output channel on the currently targeted device.
 * @param channel The output channel number (0-7) to be flashed.
 * @param durationMs The duration of the flash in milliseconds.
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::flashOn(uint8_t channel, uint32_t durationMs) {
    if (channel > 7) return false;
    uint16_t interval = (durationMs / 100) & 0x7FFF; 
    uint8_t cmd[8] = { _address, 0x05, 0x02, channel, (uint8_t)(interval >> 8), (uint8_t)(interval & 0xFF), 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Turns off the flash of a single output channel on the currently targeted device.
 * @param channel The output channel number (0-7) to be turned off.
 * @param durationMs The duration of the flash in milliseconds.
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::flashOff(uint8_t channel, uint32_t durationMs) {
    if (channel > 7) return false;
    uint16_t interval = (durationMs / 100) & 0x7FFF;
    uint8_t cmd[8] = { _address, 0x05, 0x04, channel, (uint8_t)(interval >> 8), (uint8_t)(interval & 0xFF), 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Reads the state of a single output channel on the currently targeted device.
 * @param channel The output channel number (0-7) to be read.
 * @param state Reference to a boolean variable where the state of the output channel will be stored (true for ON, false for OFF).
 * @return true if the state was successfully read, false otherwise.
 */
bool WaveshareModbusIO8CH::readOutputBit(uint8_t channel, bool &state) {
    if (channel > 7) return false;
    int16_t mask = readOutputStatus();
    if (mask < 0) return false;
    state = ((mask >> channel) & 0x01) != 0;
    return true;
}

/**
 * @brief Reads the state of a single input channel on the currently targeted device.
 * @param channel The input channel number (0-7) to be read.
 * @param state Reference to a boolean variable where the state of the input channel will be stored (true for ON, false for OFF).
 * @return true if the state was successfully read, false otherwise.
 */
bool WaveshareModbusIO8CH::readInputBit(uint8_t channel, bool &state) {
    if (channel > 7) return false;
    int16_t mask = readInputStatus();
    if (mask < 0) return false;
    state = ((mask >> channel) & 0x01) != 0;
    return true;
}

/**
 * @brief Reads the state of all output channels on the currently targeted device and returns it as an 8-bit mask.
 * Each bit in the mask corresponds to the state of an output channel (bit 0 for
 * channel 0, bit 1 for channel 1, ..., bit 7 for channel 7). A bit value of 1 indicates the channel is ON, while a bit value of 0 indicates the channel is OFF.
 * @param mask Reference to an 8-bit unsigned integer where the output status mask will be stored.
 * @return true if the output status was successfully read and stored in the mask, false otherwise.
 */
bool WaveshareModbusIO8CH::readAllOutputBits(uint8_t &mask) {
    int16_t status = readOutputStatus();
    if (status < 0) return false;
    mask = (uint8_t)(status & 0xFF);
    return true;
}

/**
 * @brief Reads the state of all input channels on the currently targeted device and returns it as an 8-bit mask.
 * Each bit in the mask corresponds to the state of an input channel (bit 0 for channel 0, bit 1 for channel 1, ..., bit 7 for channel 7). A bit value of 1 indicates the channel is ON, while a bit value of 0 indicates the channel is OFF.
 * @param mask Reference to an 8-bit unsigned integer where the input status mask will be stored.
 * @return true if the input status was successfully read and stored in the mask, false otherwise.
 */
bool WaveshareModbusIO8CH::readAllInputBits(uint8_t &mask) {
    int16_t status = readInputStatus();
    if (status < 0) return false;
    mask = (uint8_t)(status & 0xFF);
    return true;
}

/**
 * @brief Writes an 8-bit mask to set the state of all output channels on the currently targeted device. Each bit in the mask corresponds to an output channel (bit 0 for channel 0, bit 1 for channel 1, ..., bit 7 for channel 7). A bit value of 1 sets the corresponding channel to ON, while a bit value of 0 sets it to OFF.
 * @param mask The 8-bit mask representing the desired state of all output channels.
 * @return true if the command was successfully sent and acknowledged by the device, false otherwise.
 */
bool WaveshareModbusIO8CH::writeAllOutputsMask(uint8_t mask) {
    uint8_t cmd[10] = { _address, 0x0F, 0x00, 0x00, 0x00, 0x08, 0x01, mask, 0x00, 0x00 };
    sendCommand(cmd, 10);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Change the device address on the target device.
 * @param targetAddress Current device address to send the command to.
 * @param newAddress New address to assign to the device.
 * @return true if the command was acknowledged and applied.
 */
bool WaveshareModbusIO8CH::changeDeviceAddress(uint8_t targetAddress, uint8_t newAddress) {
    uint8_t cmd[8] = { targetAddress, 0x06, 0x40, 0x00, 0x00, newAddress, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    if (receiveResponse(reply, 8)) {
        _address = newAddress;
        return true;
    }
    return false;
}

// Device-specific implementations (operate on a provided device address)
/**
 * @brief Set a single output channel on a specified device address.
 */
bool WaveshareModbusIO8CH::setSingleOutput(uint8_t deviceAddress, uint8_t channel, bool state) {
    if (channel > 7) return false;
    uint8_t cmd[8] = { deviceAddress, 0x05, 0x00, channel, (uint8_t)(state ? 0xFF : 0x00), 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Toggle a single output channel on a specified device address.
 */
bool WaveshareModbusIO8CH::toggleSingleOutput(uint8_t deviceAddress, uint8_t channel) {
    if (channel > 7) return false;
    uint8_t cmd[8] = { deviceAddress, 0x05, 0x00, channel, 0x55, 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Set all outputs on a specified device address.
 */
/**
 * @brief Set all outputs on a specified device address.
 */
bool WaveshareModbusIO8CH::setAllOutputs(uint8_t deviceAddress, bool state) {
    uint8_t cmd[8] = { deviceAddress, 0x05, 0x00, 0xFF, (uint8_t)(state ? 0xFF : 0x00), 0x00, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Read the output register status from a specified device address.
 */
int16_t WaveshareModbusIO8CH::readOutputStatus(uint8_t deviceAddress) {
    uint8_t cmd[8] = { deviceAddress, 0x01, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[6];
    if (receiveResponse(reply, 6)) return reply[3];
    return -1;
}

/**
 * @brief Read the input register status from a specified device address.
 */
int16_t WaveshareModbusIO8CH::readInputStatus(uint8_t deviceAddress) {
    uint8_t cmd[8] = { deviceAddress, 0x02, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[6];
    if (receiveResponse(reply, 6)) return reply[3];
    return -1;
}

/**
 * @brief Start flashing a single output channel on a specified device address.
 */
bool WaveshareModbusIO8CH::flashOn(uint8_t deviceAddress, uint8_t channel, uint32_t durationMs) {
    if (channel > 7) return false;
    uint16_t interval = (durationMs / 100) & 0x7FFF;
    uint8_t cmd[8] = { deviceAddress, 0x05, 0x02, channel, (uint8_t)(interval >> 8), (uint8_t)(interval & 0xFF), 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Stop flashing a single output channel on a specified device address.
 */
bool WaveshareModbusIO8CH::flashOff(uint8_t deviceAddress, uint8_t channel, uint32_t durationMs) {
    if (channel > 7) return false;
    uint16_t interval = (durationMs / 100) & 0x7FFF;
    uint8_t cmd[8] = { deviceAddress, 0x05, 0x04, channel, (uint8_t)(interval >> 8), (uint8_t)(interval & 0xFF), 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Read a single output bit from a specified device address.
 */
bool WaveshareModbusIO8CH::readOutputBit(uint8_t deviceAddress, uint8_t channel, bool &state) {
    if (channel > 7) return false;
    int16_t mask = readOutputStatus(deviceAddress);
    if (mask < 0) return false;
    state = ((mask >> channel) & 0x01) != 0;
    return true;
}

/**
 * @brief Read a single input bit from a specified device address.
 */
bool WaveshareModbusIO8CH::readInputBit(uint8_t deviceAddress, uint8_t channel, bool &state) {
    if (channel > 7) return false;
    int16_t mask = readInputStatus(deviceAddress);
    if (mask < 0) return false;
    state = ((mask >> channel) & 0x01) != 0;
    return true;
}

/**
 * @brief Read the 8-bit output mask from a specified device address.
 */
bool WaveshareModbusIO8CH::readAllOutputBits(uint8_t deviceAddress, uint8_t &mask) {
    int16_t status = readOutputStatus(deviceAddress);
    if (status < 0) return false;
    mask = (uint8_t)(status & 0xFF);
    return true;
}

/**
 * @brief Read the 8-bit input mask from a specified device address.
 */
bool WaveshareModbusIO8CH::readAllInputBits(uint8_t deviceAddress, uint8_t &mask) {
    int16_t status = readInputStatus(deviceAddress);
    if (status < 0) return false;
    mask = (uint8_t)(status & 0xFF);
    return true;
}

/**
 * @brief Write an output mask to a specified device address.
 */
bool WaveshareModbusIO8CH::writeAllOutputsMask(uint8_t deviceAddress, uint8_t mask) {
    uint8_t cmd[10] = { deviceAddress, 0x0F, 0x00, 0x00, 0x00, 0x08, 0x01, mask, 0x00, 0x00 };
    sendCommand(cmd, 10);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Read the configured device address from the current target address.
 */
// Read device address (instance uses configured _address)
int16_t WaveshareModbusIO8CH::readDeviceAddress() {
    return readDeviceAddress(_address);
}

int16_t WaveshareModbusIO8CH::readDeviceAddress(uint8_t targetAddress) {
    // Construct Modbus Read Holding Register for register 0x4000 (device address)
    uint8_t cmd[8] = { targetAddress, 0x03, 0x40, 0x00, 0x00, 0x01, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[7]; // addr, func, bytecount, hi, lo, crcL, crcH
    if (!receiveResponse(reply, 7)) return -1;
    int16_t deviceAddr = (reply[3] << 8) | reply[4];
    return deviceAddr;
}

/**
 * @brief Set the baud rate and parity on the current target device.
 */
bool WaveshareModbusIO8CH::setBaudRate(uint8_t parity, uint8_t baudValue) {
    uint8_t cmd[8] = { _address, 0x06, 0x20, 0x00, parity, baudValue, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}

/**
 * @brief Set the baud rate and parity on a specified device address.
 */
bool WaveshareModbusIO8CH::setBaudRate(uint8_t targetAddress, uint8_t parity, uint8_t baudValue) {
    uint8_t cmd[8] = { targetAddress, 0x06, 0x20, 0x00, parity, baudValue, 0x00, 0x00 };
    sendCommand(cmd, 8);
    uint8_t reply[8];
    return receiveResponse(reply, 8);
}