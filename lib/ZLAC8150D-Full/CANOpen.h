/**
 * @file CANOpen.h
 * @brief CANOpen Protocol Library for Teensy 4.0
 * @author UTAC Group - corp_k2_prod_admin4@utacgroup.com
 * @version 1.0.0
 *
 * Implements CANOpen DS301 / CiA 301 standard:
 *  - NMT (Network Management)
 *  - SDO (Service Data Object) - Expedited & Segmented
 *  - PDO (Process Data Object) - TPDO & RPDO
 *  - SYNC / EMCY / HEARTBEAT
 *  - Object Dictionary (OD)
 */

#pragma once

#include <Arduino.h>
#include <FlexCAN_T4.h>
#include "CANOpen_Types.h"
#include "CANOpen_OD.h"
#include "CANOpen_NMT.h"
#include "CANOpen_SDO.h"
#include "CANOpen_PDO.h"
#include "CANOpen_SYNC.h"
#include "CANOpen_EMCY.h"
#include "CANOpen_Heartbeat.h"

// ─── Library version ────────────────────────────────────────────────────────
#define CANOPEN_VERSION_MAJOR  1
#define CANOPEN_VERSION_MINOR  0
#define CANOPEN_VERSION_PATCH  0

// ─── Default timing ─────────────────────────────────────────────────────────
#ifndef CANOPEN_HEARTBEAT_TIME_MS
  #define CANOPEN_HEARTBEAT_TIME_MS  1000
#endif

#ifndef CANOPEN_SYNC_PERIOD_MS
  #define CANOPEN_SYNC_PERIOD_MS     10
#endif

/**
 * @class CANOpen
 * @brief Top-level CANOpen node controller
 *
 * Usage:
 * @code
 *   CANOpen node(1);                // Node-ID = 1
 *   node.begin(500000);             // 500 kbit/s
 *   node.setHeartbeatTime(1000);
 *   // register PDO callbacks, map OD entries …
 *   while(true) { node.process(); }
 * @endcode
 */
class CANOpen {
public:
    // ── Construction ────────────────────────────────────────────────────────
    explicit CANOpen(uint8_t nodeId = 1);

    // ── Lifecycle ───────────────────────────────────────────────────────────
    /**
     * @brief Initialise CAN hardware and bring node to PRE-OPERATIONAL state.
     * @param baudrate  CAN bit-rate in bit/s (default 500 000)
     * @param canBus    FlexCAN instance selector: 1 = CAN1, 2 = CAN2, 3 = CAN3
     * @return true on success
     */
    bool begin(uint32_t baudrate = 500000, uint8_t canBus = 1);

    /**
     * @brief Main processing loop – call as fast as possible from loop().
     *        Dispatches received frames and fires periodic timers.
     */
    void process();

    // ── NMT control ─────────────────────────────────────────────────────────
    void startNode()     { nmt_.setState(NMT_STATE_OPERATIONAL); }
    void stopNode()      { nmt_.setState(NMT_STATE_STOPPED); }
    void preOperational(){ nmt_.setState(NMT_STATE_PRE_OPERATIONAL); }
    void resetNode()     { nmt_.sendCommand(NMT_CMD_RESET_NODE, nodeId_); }
    void resetComm()     { nmt_.sendCommand(NMT_CMD_RESET_COMM, nodeId_); }
    NMTState getNMTState() const { return nmt_.getState(); }

    // ── SDO (client-side helpers) ────────────────────────────────────────────
    /**
     * @brief Expedited SDO write to a remote node.
     * @param targetNode  Remote node-ID
     * @param index       OD index
     * @param subIndex    OD sub-index
     * @param data        Pointer to data bytes
     * @param dataLen     Byte count (1-4 for expedited)
     * @return SDO_OK on success, SDO_TIMEOUT or SDO_ABORT on failure
     */
    SDOResult sdoWrite(uint8_t targetNode, uint16_t index, uint8_t subIndex,
                       const void* data, uint8_t dataLen);

    /**
     * @brief Expedited SDO read from a remote node.
     * @param targetNode  Remote node-ID
     * @param index       OD index
     * @param subIndex    OD sub-index
     * @param outData     Buffer to receive data (at least 4 bytes)
     * @param outLen      Actual received byte count
     * @return SDO_OK on success
     */
    SDOResult sdoRead(uint8_t targetNode, uint16_t index, uint8_t subIndex,
                      void* outData, uint8_t& outLen);

    // ── PDO ─────────────────────────────────────────────────────────────────
    /**
     * @brief Map data into a TPDO slot.
     * @param pdoNum   TPDO number 1-4
     * @param slot     Byte-slot within the PDO (0-7)
     * @param src      Pointer to source variable
     * @param size     Variable size in bytes (1,2,4)
     * @return true on success
     */
    bool mapTPDO(uint8_t pdoNum, uint8_t slot, const void* src, uint8_t size);

    /**
     * @brief Map a destination for data arriving in an RPDO slot.
     * @param pdoNum   RPDO number 1-4
     * @param slot     Byte-slot within the PDO (0-7)
     * @param dst      Pointer to destination variable
     * @param size     Variable size in bytes (1,2,4)
     * @return true on success
     */
    bool mapRPDO(uint8_t pdoNum, uint8_t slot, void* dst, uint8_t size);

    /** @brief Force immediate TPDO transmission (event-driven). */
    void sendTPDO(uint8_t pdoNum);

    /** @brief Register callback for received RPDO. */
    void onRPDO(uint8_t pdoNum, void (*callback)(uint8_t pdoNum, const uint8_t* data, uint8_t len));

    // ── SYNC ────────────────────────────────────────────────────────────────
    void enableSync(bool master, uint32_t periodMs = CANOPEN_SYNC_PERIOD_MS);
    void onSync(void (*callback)());

    // ── EMCY ────────────────────────────────────────────────────────────────
    void sendEmergency(uint16_t errorCode, uint8_t errorRegister,
                       const uint8_t* errorData = nullptr);
    void onEmergency(void (*callback)(uint8_t nodeId, uint16_t errorCode,
                                      uint8_t errorRegister, const uint8_t* data));

    // ── Heartbeat ───────────────────────────────────────────────────────────
    void setHeartbeatTime(uint32_t ms);
    void onHeartbeat(uint8_t monitoredNode,
                     void (*callback)(uint8_t nodeId, NMTState state));

    // ── Object Dictionary ───────────────────────────────────────────────────
    ObjectDictionary& od() { return od_; }

    // ── Raw CAN access ──────────────────────────────────────────────────────
    bool sendRaw(uint32_t cobId, const uint8_t* data, uint8_t len);

    // ── Diagnostics ─────────────────────────────────────────────────────────
    uint32_t getRxCount()   const { return rxCount_; }
    uint32_t getTxCount()   const { return txCount_; }
    uint32_t getErrCount()  const { return errCount_; }

private:
    uint8_t           nodeId_;
    uint32_t          rxCount_  = 0;
    uint32_t          txCount_  = 0;
    uint32_t          errCount_ = 0;

    ObjectDictionary  od_;
    NMTHandler        nmt_;
    SDOHandler        sdo_;
    PDOHandler        pdo_;
    SYNCHandler       sync_;
    EMCYHandler       emcy_;
    HeartbeatHandler  heartbeat_;

    // Raw CAN send (shared by all sub-handlers)
    bool canSend_(uint32_t cobId, const uint8_t* data, uint8_t len);
    void dispatchFrame_(const CAN_message_t& msg);

    // FlexCAN instance pointer (runtime-selected bus)
    uint8_t canBus_ = 1;

    static CANOpen* instance_;   ///< singleton for ISR bridging
    static void rxISR_(const CAN_message_t& msg);
};
