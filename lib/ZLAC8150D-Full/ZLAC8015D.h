/**
 * @file ZLAC8015D.h
 * @brief ZLAC8015D Hub Servo Motor Driver – Profile Velocity Mode
 * @author UTAC Group - corp_k2_prod_admin4@utacgroup.com
 *
 * Implements CiA301 + CiA402 Profile Velocity Mode for the dual-axis
 * ZLAC8015D servo driver on Teensy 4.0 / PlatformIO.
 *
 * Hardware:
 *   Teensy 4.0  CAN1 (default) → CAN transceiver → ZLAC8015D
 *   Default baud rate : 500 kbit/s  (0x200B = 1)
 *   Default Node-ID   : 1          (0x200A = 1)
 *
 * Quick-start:
 * @code
 *   ZLAC8015D motor(1);           // slave node-ID = 1
 *   motor.begin(500000);          // 500 kbit/s
 *   motor.init();                 // NMT init + enable sequence
 *   motor.setVelocity(100, -100); // left +100 rpm, right -100 rpm
 *   while(true) { motor.process(); }
 * @endcode
 */

#pragma once
#include <Arduino.h>
#include <FlexCAN_T4.h>
#include "Reg.h"
#include "kinematics.h"


// ─── COB-ID helpers ──────────────────────────────────────────────────────────
#define ZLAC_COB_NMT           0x000U
#define ZLAC_COB_SYNC          0x080U
#define ZLAC_COB_RSDO(id)      (0x600U | (id))   // master → slave
#define ZLAC_COB_TSDO(id)      (0x580U | (id))   // slave  → master
#define ZLAC_COB_TPDO0(id)     (0x180U | (id))
#define ZLAC_COB_RPDO0(id)     (0x200U | (id))
#define ZLAC_COB_RPDO1(id)     (0x300U | (id))
#define ZLAC_COB_HEARTBEAT(id) (0x700U | (id))

// ─── SDO command bytes (ZLAC8015D §2.3) ─────────────────────────────────────
#define SDO_WR_1B    0x2Fu   // write 1 byte
#define SDO_WR_2B    0x2Bu   // write 2 bytes
#define SDO_WR_3B    0x27u   // write 3 bytes
#define SDO_WR_4B    0x23u   // write 4 bytes
#define SDO_WR_ACK   0x60u   // slave ACK on write
#define SDO_RD_REQ   0x40u   // read request
#define SDO_RD_1B    0x4Fu   // read response 1 byte
#define SDO_RD_2B    0x4Bu
#define SDO_RD_3B    0x47u
#define SDO_RD_4B    0x43u
#define SDO_ERR      0x80u   // error response

// ─── NMT commands (§2.4) ─────────────────────────────────────────────────────
#define NMT_START    0x01u
#define NMT_STOP     0x02u
#define NMT_PREOP    0x80u
#define NMT_RST_NODE 0x81u
#define NMT_RST_COMM 0x82u

// ─── CiA402 Control Word (6040h) ─────────────────────────────────────────────
#define CW_SHUTDOWN         0x0006u
#define CW_SWITCH_ON        0x0007u
#define CW_ENABLE_OP        0x000Fu
#define CW_DISABLE_VOLTAGE  0x0000u
#define CW_QUICK_STOP       0x0002u
#define CW_FAULT_RESET      0x0080u

// ─── Object dictionary addresses used by velocity mode ───────────────────────
#define OD_CONTROL_WORD     0x6040u, 0x00u
#define OD_STATUS_WORD      0x6041u, 0x00u
#define OD_OP_MODE          0x6060u, 0x00u
#define OD_OP_MODE_DISP     0x6061u, 0x00u
#define OD_SYNC_FLAG        0x200Fu, 0x00u   // 0=async, 1=sync
#define OD_ACCEL_LEFT       0x6083u, 0x01u
#define OD_ACCEL_RIGHT      0x6083u, 0x02u
#define OD_DECEL_LEFT       0x6084u, 0x01u
#define OD_DECEL_RIGHT      0x6084u, 0x02u
#define OD_VEL_LEFT         0x60FFu, 0x01u   // target velocity (RPM, I32)
#define OD_VEL_RIGHT        0x60FFu, 0x02u
#define OD_VEL_SYNC         0x60FFu, 0x03u   // Low16=left, High16=right
#define OD_ACT_VEL_LEFT     0x606Cu, 0x01u   // actual velocity (0.1 RPM, I32)
#define OD_ACT_VEL_RIGHT    0x606Cu, 0x02u
#define OD_ACT_VEL_SYNC     0x606Cu, 0x03u
#define OD_ERROR_CODE       0x603Fu, 0x00u
#define OD_HEARTBEAT_PROD   0x1017u, 0x00u   // ms, U16
#define OD_SAVE_EEPROM      0x2010u, 0x00u   // 1 = save
#define OD_BAUD_RATE        0x200Bu, 0x00u   // 0=1M,1=500k,2=250k,3=125k,4=100k
#define OD_IO_CONTROL       0x2030u, 0x00u   // I/O control object


// ─── Operation modes (6060h) ─────────────────────────────────────────────────
#define OP_MODE_VELOCITY     3
#define OP_MODE_POSITION     1
#define OP_MODE_TORQUE       4

// ─── Status word bit masks ───────────────────────────────────────────────────
#define SW_READY_TO_SWITCH_ON  0x0001u
#define SW_SWITCHED_ON         0x0002u
#define SW_OP_ENABLED          0x0004u
#define SW_FAULT               0x0008u
#define SW_QUICK_STOP_B        0x0020u
#define SW_SWITCH_ON_DISABLED  0x0040u
#define SW_SPEED_REACHED       0x0400u   // Bit10
#define SW_SPEED_ZERO          0x1000u   // Bit12
#define SW_MOTOR_RUNNING       0x4000u   // Bit14
#define SW_ALARM               0x0080u   // Bit7

// ─── Timeout / retries ───────────────────────────────────────────────────────
#ifndef ZLAC_SDO_TIMEOUT_MS
  #define ZLAC_SDO_TIMEOUT_MS  300
#endif

// ─── Error codes ─────────────────────────────────────────────────────────────
#define ZLAC_ERR_NONE          0x00000000UL
#define ZLAC_ERR_OVERVOLTAGE   0x00000001UL
#define ZLAC_ERR_UNDERVOLTAGE  0x00000002UL
#define ZLAC_ERR_OVERCURRENT_L 0x00000004UL
#define ZLAC_ERR_OVERLOAD_L    0x00000008UL
#define ZLAC_ERR_ENCODER_L     0x00000020UL
#define ZLAC_ERR_HALL_L        0x00000200UL
#define ZLAC_ERR_TEMP_L        0x00000400UL
#define ZLAC_ERR_OVERCURRENT_R 0x00040000UL
#define ZLAC_ERR_OVERLOAD_R    0x00080000UL
#define ZLAC_ERR_ENCODER_R     0x00200000UL
#define ZLAC_ERR_HALL_R        0x02000000UL
#define ZLAC_ERR_TEMP_R        0x04000000UL

/**
 * @brief SDO transaction result
 */
enum ZLACResult : uint8_t {
    ZLAC_OK      = 0,
    ZLAC_TIMEOUT = 1,
    ZLAC_ABORT   = 2,
    ZLAC_NOINIT  = 3
};

/**
 * @brief Driver enable state
 */
enum ZLACState : uint8_t {
    ZLAC_STATE_UNINIT       = 0,
    ZLAC_STATE_PREOP        = 1,
    ZLAC_STATE_ENABLED      = 2,
    ZLAC_STATE_FAULT        = 3
};



/**
 * @class ZLAC8015D
 * @brief Full driver for ZLAC8015D dual hub-motor servo in Profile Velocity Mode.
 *
 * The class manages one ZLAC8015D slave node on CAN3 (Teensy 4.0 pin 30->RX, 31'TX).
 * It wraps SDO reads/writes and PDO feedback for both left and right motors.
 */
class ZLAC8015D {
public:
    // ── Construction ────────────────────────────────────────────────────────
    /**
     * @param nodeId   CANopen slave node-ID (1-127, default=1)
     */
    explicit ZLAC8015D(uint8_t nodeId = 1);

    // ── Lifecycle ───────────────────────────────────────────────────────────
    /**
     * @brief Initialise CAN bus (FlexCAN1).
     * @param baudrate  500000 (default), 250000, 125000, 100000, 1000000
     * @return true on success
     */
    bool begin(uint32_t baudrate = 500000);

    /**
     * @brief Full initialisation sequence per §3.4.2:
     *        NMT reset → async mode → velocity mode → accel/decel → enable.
     * @param accelMs  Acceleration time [ms] (0-32767)
     * @param decelMs  Deceleration time [ms] (0-32767)
     * @param asyncMode  true = asynchronous (default), false = synchronous
     * @return true if driver reached OPERATION ENABLE state
     */
    bool init(uint32_t accelMs  = 100,
              uint32_t decelMs  = 100,
              bool     asyncMode = true);

    /**
     * @brief Must be called from loop() – polls for incoming CAN frames.
     */
    void process();

    // ── Motion control ──────────────────────────────────────────────────────
    /**
     * @brief Set individual motor target velocities.
     * @param leftRpm   Left  motor speed in RPM  (−1000 … +1000)
     * @param rightRpm  Right motor speed in RPM  (−1000 … +1000)
     * @return ZLAC_OK on success
     *
     * ※ From the datasheet §3.4.2: Write 0x60FF subindex 01 (left) and 02 (right).
     */
    ZLACResult setVelocity(int32_t leftRpm, int32_t rightRpm);

    /**
     * @brief Set both motors simultaneously via the sync combination register.
     *        §3.4 note: Low 16 = left motor, High 16 = right motor.
     * @param leftRpm   Left  motor RPM (−1000 … +1000)
     * @param rightRpm  Right motor RPM (−1000 … +1000)
     * @return ZLAC_OK on success
     */
    ZLACResult setVelocitySync(int32_t leftRpm, int32_t rightRpm);

    /**
     * @brief Stop both motors (write 0 to control word).
     */
    ZLACResult stop();

    /**
     * @brief Emergency quick-stop (control word = 0x0002).
     */
    ZLACResult quickStop();

    /**
     * @brief Re-enable after quick stop.
     */
    ZLACResult releaseStop();

  
    // ── Feedback ────────────────────────────────────────────────────────────
    /**
     * @brief Read actual velocities via SDO (§OD 0x606C).
     *        Unit returned: 0.1 RPM  →  divide by 10 for RPM.
     * @param leftTenth   Output: left  motor speed in 0.1 rpm units
     * @param rightTenth  Output: right motor speed in 0.1 rpm units
     */
    ZLACResult getActualVelocity(int32_t& leftTenth, int32_t& rightTenth);

    /**
     * @brief Read actual real-time torque via SDO (§OD 0x6077).
     *        Uint returned: 0.1 A  → divide by 10 for Amp.
     * @param l Output: left motor torque in 0.1 A units
     * @param r Output: right motor torque in 0.1 A units
     */
    ZLACResult getRealtimeTorque(int16_t& l, int16_t& r);

    /**
     * @brief Read actual real-time torque via SDO (§OD 0x6077).
     *        Uint returned: 0.1 A  → divide by 10 for Amp.
     * @param left Output: left motor temperature in 0.1 C units
     * @param right Output: right motor temperature in 0.1 C units
     * @param drive Output: driver motor temperature in 0.1 C units
     */
    ZLACResult getTemperature(int16_t& left, int16_t& right, int16_t& drive);


    /**
     * @brief Read status word (6041h) and extract drive state bits.
     */
    ZLACResult getStatusWord(uint16_t& sw);

    /**
     * @brief Read error code (603Fh). Returns 0 if no fault.
     *        High 16 = right motor errors, Low 16 = left motor errors.
     */
    ZLACResult getErrorCode(uint32_t& errCode);

    /**
     * @brief Clear faults (write 0x0080 to control word).
     */
    ZLACResult clearFault();

    // ── Configuration (saved to EEPROM) ─────────────────────────────────────
    ZLACResult setAccelTime(uint32_t ms);     ///< Set both motors
    ZLACResult setDecelTime(uint32_t ms);     ///< Set both motors
    ZLACResult setHeartbeat(uint16_t ms);     ///< 0 = disabled
    ZLACResult saveToEEPROM();                ///< Persist settings
    /**
     * @brief Set CAN baudrate stored in motor's EEPROM (0x200B).
     *        Takes effect after power cycle / saveToEEPROM().
     * @param baudIndex  0=1Mbps, 1=500kbps, 2=250kbps, 3=125kbps, 4=100kbps (per §2.x)
     */
    ZLACResult setBaudRateIndex(uint8_t baudIndex);

    /**
     * @brief Configure the I/O control object (0x3000) with the full set of
     *        input/output level-control and function-selection values.
     */
    ZLACResult setIOControl(uint16_t inputLevelMask,
                            uint16_t inputX0Function,
                            uint16_t inputX1Function,
                            uint16_t outputLevelMask,
                            uint16_t outputY0Function,
                            uint16_t outputY1Function,
                            uint16_t outputB0Function,
                            uint16_t outputB1Function);

    /**
     * @brief Read the full I/O control object (0x3000) values.
     */
    ZLACResult getIOControl(uint16_t& inputLevelMask,
                            uint16_t& inputX0Function,
                            uint16_t& inputX1Function,
                            uint16_t& outputLevelMask,
                            uint16_t& outputY0Function,
                            uint16_t& outputY1Function,
                            uint16_t& outputB0Function,
                            uint16_t& outputB1Function);

    /**
     * @brief Convenience wrapper for the input effective-level control bits.
     */
    ZLACResult setInputLevelControl(uint16_t mask);

    /**
     * @brief Convenience wrapper for one of the input function-selection entries.
     * @param inputPort 0 = X0, 1 = X1
     */
    ZLACResult setInputFunction(uint8_t inputPort, uint16_t function);

    /**
     * @brief Convenience wrapper for the output effective-level control bits.
     */
    ZLACResult setOutputLevelControl(uint16_t mask);

    /**
     * @brief Convenience wrapper for one of the output function-selection entries.
     * @param outputPort 0 = Y0, 1 = Y1, 2 = B0, 3 = B1
     */
    ZLACResult setOutputFunction(uint8_t outputPort, uint16_t function);

    ZLACResult readEMOStatus();

    // ── State accessors ──────────────────────────────────────────────────────
    ZLACState  getState()  const { return state_; }
    uint8_t    getNodeId() const { return nodeId_; }
    bool       isEnabled() const { return state_ == ZLAC_STATE_ENABLED; }
    bool       isFault()   const { return state_ == ZLAC_STATE_FAULT; }

    bool       isEmergencyStop() const { return _emo_swithch_on; }

    // ── Low-level SDO access ─────────────────────────────────────────────────
    ZLACResult sdoWrite(uint16_t index, uint8_t subIdx,
                        uint32_t value, uint8_t nBytes);
    ZLACResult sdoRead (uint16_t index, uint8_t subIdx,
                        uint32_t& outValue);

    // ── Debug ────────────────────────────────────────────────────────────────
    void printStatus(Stream& serial = Serial);
    void printErrorCode(Stream& serial = Serial);
    void statusToJson(char* buf, size_t bufSize);
    void updateStatus();
private:
    uint8_t    nodeId_;
    ZLACState  state_  = ZLAC_STATE_UNINIT;
    bool       initialized_ = false;

    // SDO response buffer (filled by ISR)
    volatile bool     sdoReady_    = false;
    volatile uint8_t  sdoCmd_      = 0;
    volatile uint32_t sdoData_     = 0;
    volatile uint16_t sdoIndex_    = 0;
    volatile uint8_t  sdoSubIdx_   = 0;
    volatile bool     sdoIsError_  = false;
    uint8_t           noInitCount_ = 0;

    // NMT initialisation helpers
    ZLACResult nmtSend_(uint8_t cmd);
    bool enableSequence_();
    bool       waitStatusBits_(uint16_t mask, uint16_t expected,
                                uint32_t timeoutMs = 2000);
    uint32_t _emo_swithch_on = 0;
    // CAN send
    bool canSend_(uint32_t cobId, const uint8_t* data, uint8_t len);

    // ISR callback (must be static for FlexCAN_T4)
    static ZLAC8015D* instance_;
    static void onReceive_(const CAN_message_t& msg);
    void        handleFrame_(const CAN_message_t& msg);
    void _tick();
    uint32_t _last_tick;    
    kinematics kt;
};
