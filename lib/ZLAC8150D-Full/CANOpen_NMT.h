/**
 * @file CANOpen_NMT.h
 * @brief NMT (Network Management) handler – DS301 §7.3
 */

#pragma once
#include "CANOpen_Types.h"
#include <functional>

class NMTHandler {
public:
    using SendFn = bool(*)(uint32_t cobId, const uint8_t* data, uint8_t len);

    void init(uint8_t nodeId, SendFn sendFn);

    // ── State machine ────────────────────────────────────────────────────────
    void     setState(NMTState state);
    NMTState getState() const { return state_; }

    // ── Send NMT command to network ──────────────────────────────────────────
    /** @param targetNode  0 = broadcast to all nodes */
    void sendCommand(NMTCommand cmd, uint8_t targetNode = 0);

    // ── Receive handling ─────────────────────────────────────────────────────
    /** Call from main dispatch when COB-ID == 0x000 */
    void onReceive(const uint8_t* data, uint8_t len);

    // ── Optional state-change callback ──────────────────────────────────────
    void onStateChange(void (*cb)(NMTState oldState, NMTState newState)) {
        stateChangeCb_ = cb;
    }

    bool isOperational()  const { return state_ == NMT_STATE_OPERATIONAL; }
    bool isPreOperational()const{ return state_ == NMT_STATE_PRE_OPERATIONAL; }
    bool isStopped()       const{ return state_ == NMT_STATE_STOPPED; }

private:
    uint8_t  nodeId_ = 1;
    NMTState state_  = NMT_STATE_INITIALISING;
    SendFn   send_   = nullptr;

    void (*stateChangeCb_)(NMTState, NMTState) = nullptr;
};
