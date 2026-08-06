#ifndef VARIABLE_WEB_H
#define VARIABLE_WEB_H

#include <Arduino.h>
#include <QNEthernet.h>
#include <cstdint>
#include "Reg.h"

class VariableWebServer {
public:
    enum class ValueType {
        Float,
        Int8,
        UInt8,
        Int16,
        UInt16,
        Int32,
        UInt32,
        Bool
    };

    struct VariableBinding {
        const char* name;
        ValueType type;
        union {
            float* floatValue;
            int8_t* int8Value;
            uint8_t* uint8Value;
            int16_t* int16Value;
            uint16_t* uint16Value;
            int32_t* int32Value;
            uint32_t* uint32Value;
            bool* boolValue;
        };
        bool writable;
    };

    static constexpr uint8_t kMaxVariables = 64;

    VariableWebServer(uint16_t port = 80);
    void begin();
    void update();

    bool addFloatVariable(const char* name, float* value, bool writable = true);
    bool addInt8Variable(const char* name, int8_t* value, bool writable = true);
    bool addUInt8Variable(const char* name, uint8_t* value, bool writable = true);
    bool addInt16Variable(const char* name, int16_t* value, bool writable = true);
    bool addUInt16Variable(const char* name, uint16_t* value, bool writable = true);
    bool addInt32Variable(const char* name, int32_t* value, bool writable = true);
    bool addUInt32Variable(const char* name, uint32_t* value, bool writable = true);
    bool addBoolVariable(const char* name, bool* value, bool writable = true);
    bool setValue(const char* name, float value);
    bool getValue(const char* name, float& value) const;

private:
    qindesign::network::EthernetServer _server;
    VariableBinding _bindings[kMaxVariables];
    uint8_t _bindingCount = 0;

    void handleClient(qindesign::network::EthernetClient client);
    void sendResponse(qindesign::network::EthernetClient& client, const String& body, const String& contentType);
    String buildJson() const;
    String buildHtml() const;
    String formatValue(const VariableBinding& binding) const;
    bool parseFormData(const String& body);
    String urlDecode(const String& input) const;
    const VariableBinding* findBinding(const char* name) const;
};

#endif
