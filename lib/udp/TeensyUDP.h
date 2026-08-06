// #ifndef TEENSY_UDP_H
// #define TEENSY_UDP_H
// #include <Arduino.h>
// #include <QNEthernet.h>
// #include <functional>
// #include "Reg.h"

// class TeensyUDP {
// public:
//     // Function signature for when a message is received: void yourFunction(uint8_t* data, int len)
//     using UDPCallback = std::function<void(const uint8_t*, int, IPAddress, uint16_t)>;

//     TeensyUDP();

//     // Muititasking
//     void UDP_init();
    
//     // Starts Ethernet and UDP listener
//     bool begin(uint16_t port, uint32_t dhcpTimeout = 15000);
    
//     // Call this in your main loop()
//     void update();

//     // Send data to a specific target
//     void send(IPAddress destIP, uint16_t destPort, const char* message);
//     void send(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len);

//     // Register your callback function
//     void onPacketReceived(UDPCallback cb) { _callback = cb; }
//     void printStatus();
//     const char* ipToString(const IPAddress);

// private:
//     enum { kSendQueueSize = 4, kSendPacketMaxLen = 512 };

//     struct SendPacket {
//         IPAddress destIP;
//         uint16_t destPort;
//         size_t len;
//         uint8_t data[kSendPacketMaxLen];
//         bool valid = false;
//     };

//     qindesign::network::EthernetUDP _udp;
//     uint16_t _port;
//     uint8_t _packetBuffer[1460]; // Max standard MTU size

//     SendPacket _sendQueue[kSendQueueSize];
//     uint8_t _sendQueueHead = 0;
//     uint8_t _sendQueueTail = 0;
//     unsigned long _lastSendMs = 0;
//     static constexpr unsigned long kSendSpacingMs = 3;

//     UDPCallback _callback = nullptr;

//     bool enqueueSend(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len);
//     void processSendQueue();
//     bool sendQueuedPacket(const SendPacket& pkt);
// };

// #endif
#ifndef TEENSY_UDP_H
#define TEENSY_UDP_H

#include <Arduino.h>
#include <QNEthernet.h>
#include <functional>
#include "Reg.h"

class TeensyUDP {
public:
    using UDPCallback = std::function<void(const uint8_t*, int, IPAddress, uint16_t)>;

    TeensyUDP();

    bool begin(uint16_t port, uint32_t dhcpTimeout = 15000);
    void update();

    void send(IPAddress destIP, uint16_t destPort, const char* message);
    void send(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len);

    void onPacketReceived(UDPCallback cb) { _callback = cb; }

    void printStatus();
    const char* ipToString(IPAddress ip);  // removed const on IPAddress — it's passed by value
    void setupLinkCallback();
    bool isLinkUp() const;

private:
    static constexpr uint8_t  kSendQueueSize   = 8;      // increased from 4
    static constexpr size_t   kSendPacketMaxLen = 512;   // increased from 512
    static constexpr uint32_t kSendSpacingMs    = 0;      // reduced from 3ms → faster send

    struct SendPacket {
        IPAddress destIP;
        uint16_t  destPort = 0;
        size_t    len      = 0;
        uint8_t   data[kSendPacketMaxLen];
        bool      valid    = false;
    };

    qindesign::network::EthernetUDP _udp;
    uint16_t      _port           = 0;
    uint8_t       _packetBuffer[1460];  // max UDP payload (standard MTU)

    SendPacket    _sendQueue[kSendQueueSize];
    uint8_t       _sendQueueHead  = 0;
    uint8_t       _sendQueueTail  = 0;
    uint32_t      _lastSendMs     = 0;

    UDPCallback   _callback       = nullptr;
    volatile bool _linkUp = false;
    

    bool enqueueSend(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len);
    void processSendQueue();
    bool sendQueuedPacket(const SendPacket& pkt);
};

#endif