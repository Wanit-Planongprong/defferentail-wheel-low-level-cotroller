/**
 * @file CANOpen_OD.h
 * @brief Object Dictionary (OD) for CANOpen DS301
 *
 * Provides a simple runtime OD with up to CANOPEN_OD_MAX_ENTRIES entries.
 * Pre-populated with mandatory DS301 communication profile objects.
 */

#pragma once
#include "CANOpen_Types.h"
#include <string.h>

#ifndef CANOPEN_OD_MAX_ENTRIES
  #define CANOPEN_OD_MAX_ENTRIES  64
#endif

/** Single OD entry */
struct ODEntry {
    uint16_t    index;
    uint8_t     subIndex;
    ODDataType  dataType;
    uint8_t     access;          ///< OD_ACCESS_RO / _WO / _RW
    uint8_t     dataLen;         ///< bytes
    uint8_t     data[4];         ///< inline storage (≤4 bytes); larger via ptr
    void*       dataPtr;         ///< optional pointer to external variable
    bool        valid;
};

class ObjectDictionary {
public:
    ObjectDictionary() { memset(entries_, 0, sizeof(entries_)); initDefaults_(); }

    /**
     * @brief Add or update an OD entry with inline data.
     */
    bool set(uint16_t index, uint8_t subIndex, ODDataType type,
             uint8_t access, const void* data, uint8_t dataLen);

    /**
     * @brief Add or update an OD entry that maps directly to an external variable.
     *        The OD reads/writes through the pointer at runtime.
     */
    bool link(uint16_t index, uint8_t subIndex, ODDataType type,
              uint8_t access, void* varPtr, uint8_t dataLen);

    /** @brief Read OD entry into outBuf. Returns actual byte count, or 0 on error. */
    uint8_t read(uint16_t index, uint8_t subIndex, void* outBuf, uint8_t bufLen) const;

    /** @brief Write to OD entry. Returns true on success. */
    bool write(uint16_t index, uint8_t subIndex, const void* data, uint8_t dataLen);

    /** @brief Find entry pointer (nullptr if not found). */
    const ODEntry* find(uint16_t index, uint8_t subIndex) const;
    ODEntry*       findMutable(uint16_t index, uint8_t subIndex);

    uint8_t count() const { return count_; }

private:
    ODEntry entries_[CANOPEN_OD_MAX_ENTRIES];
    uint8_t count_ = 0;

    ODEntry* allocate_(uint16_t index, uint8_t subIndex);
    void     initDefaults_();
};
