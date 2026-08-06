/**
 * @file CANOpen_Types.h
 * @brief Shared types, COB-IDs and constants for CANOpen DS301
 */

#pragma once
#include <stdint.h>

// ─── COB-ID base addresses (11-bit) ─────────────────────────────────────────
#define COB_NMT           0x000U
#define COB_SYNC          0x080U
#define COB_EMCY_BASE     0x080U   // + Node-ID
#define COB_TIMESTAMP     0x100U
#define COB_TPDO1_BASE    0x180U   // + Node-ID
#define COB_RPDO1_BASE    0x200U   // + Node-ID
#define COB_TPDO2_BASE    0x280U   // + Node-ID
#define COB_RPDO2_BASE    0x300U   // + Node-ID
#define COB_TPDO3_BASE    0x380U   // + Node-ID
#define COB_RPDO3_BASE    0x400U   // + Node-ID
#define COB_TPDO4_BASE    0x480U   // + Node-ID
#define COB_RPDO4_BASE    0x500U   // + Node-ID
#define COB_TSDO_BASE     0x580U   // + Node-ID  (server → client)
#define COB_RSDO_BASE     0x600U   // + Node-ID  (client → server)
#define COB_HEARTBEAT_BASE 0x700U  // + Node-ID
#define COB_LSS           0x7E4U

// ─── NMT ────────────────────────────────────────────────────────────────────
enum NMTState : uint8_t {
    NMT_STATE_INITIALISING    = 0x00,
    NMT_STATE_PRE_OPERATIONAL = 0x7F,
    NMT_STATE_OPERATIONAL     = 0x05,
    NMT_STATE_STOPPED         = 0x04
};

enum NMTCommand : uint8_t {
    NMT_CMD_OPERATIONAL   = 0x01,
    NMT_CMD_STOPPED       = 0x02,
    NMT_CMD_PRE_OP        = 0x80,
    NMT_CMD_RESET_NODE    = 0x81,
    NMT_CMD_RESET_COMM    = 0x82
};

// ─── SDO ────────────────────────────────────────────────────────────────────
enum SDOResult : uint8_t {
    SDO_OK       = 0,
    SDO_TIMEOUT  = 1,
    SDO_ABORT    = 2,
    SDO_ERROR    = 3
};

// SDO command specifiers (cs field, bits 7-5)
#define SDO_CS_INITIATE_DOWNLOAD   0x20  // expedited write request (client→server)
#define SDO_CS_INITIATE_UPLOAD     0x40  // read request
#define SDO_CS_INITIATE_UPLOAD_RSP 0x43  // expedited read response (1 byte = 0x4F, etc.)
#define SDO_CS_ABORT               0x80

// SDO abort codes
#define SDO_ABORT_GENERAL          0x08000000UL
#define SDO_ABORT_NOT_EXIST        0x06020000UL
#define SDO_ABORT_NO_ACCESS        0x06010001UL
#define SDO_ABORT_TYPE_MISMATCH    0x06070010UL
#define SDO_ABORT_TIMEOUT          0x05040000UL

// ─── EMCY error codes ────────────────────────────────────────────────────────
#define EMCY_NO_ERROR              0x0000
#define EMCY_GENERIC               0x1000
#define EMCY_CURRENT               0x2000
#define EMCY_VOLTAGE               0x3000
#define EMCY_TEMPERATURE           0x4000
#define EMCY_COMM_ERROR            0x8100
#define EMCY_PROTOCOL_ERROR        0x8200
#define EMCY_PDO_WATCHDOG          0x8700

// ─── OD data types (DS301 §7.4.7) ───────────────────────────────────────────
enum ODDataType : uint8_t {
    OD_BOOL      = 0x01,
    OD_INT8      = 0x02,
    OD_INT16     = 0x03,
    OD_INT32     = 0x04,
    OD_UINT8     = 0x05,
    OD_UINT16    = 0x06,
    OD_UINT32    = 0x07,
    OD_REAL32    = 0x08,
    OD_STRING    = 0x09,
    OD_DOMAIN    = 0x0F
};

// OD access flags
#define OD_ACCESS_RO   0x01
#define OD_ACCESS_WO   0x02
#define OD_ACCESS_RW   0x03

// ─── PDO transmission types ──────────────────────────────────────────────────
#define PDO_TRANS_SYNC_CYCLIC_MIN  0x01   // every N SYNC (1-240)
#define PDO_TRANS_SYNC_CYCLIC_MAX  0xF0
#define PDO_TRANS_EVENT_DRIVEN     0xFF   // asynchronous / event

// ─── Misc ────────────────────────────────────────────────────────────────────
#define CANOPEN_MAX_NODE_ID        127
#define CANOPEN_MAX_PDO_BYTES      8
#define CANOPEN_SDO_TIMEOUT_MS     200

// Helper macro for COB-ID computation
#define MAKE_COB(base, nodeId)  ((uint32_t)(base) | ((uint32_t)(nodeId) & 0x7FU))
