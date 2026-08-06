// #include "TeensyUDP.h"
// #include <Arduino.h>
// using namespace qindesign::network;

// TeensyUDP::TeensyUDP() : _port(0) {}


// bool TeensyUDP::begin(uint16_t port, uint32_t dhcpTimeout) {
   
//     _port = port;
//     Networkconfig netConfig = NetworkConfigState::get();

//     printf("Initializing Ethernet...\n");
//     if (!Ethernet.begin(netConfig.localIP, netConfig.mask, netConfig.gatewayIP)) {
//         printf("Hardware Error: Ethernet shield/chip not found.\n");
//         return false;
//     }

//     printf("Waiting for DHCP...\n");
//     if (!Ethernet.waitForLocalIP(dhcpTimeout)) {
//         printf("DHCP Failed. Check cable/router.\n");
//         return false;
//     }
//     printStatus();
//     // printf("IP  = %u.%u.%u.%u\r\n", ip[0], ip[1], ip[2], ip[3]);
//     // printf("\r\n");
    
//     return _udp.begin(_port);
// }


// void TeensyUDP::update() {
//     int packetSize = _udp.parsePacket();
//     if (packetSize > 0) {
//         int len = _udp.read(_packetBuffer, sizeof(_packetBuffer));
        
//         if (_callback) {
//             _callback(_packetBuffer, len, _udp.remoteIP(), _udp.remotePort());
//         }
//     }

//     processSendQueue();
// }

// void TeensyUDP::send(IPAddress destIP, uint16_t destPort, const char* message) {
//     send(destIP, destPort, (const uint8_t*)message, strlen(message));
// }

// void TeensyUDP::send(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len) {
//     if (len == 0) {
//         return;
//     }

//     if (len > kSendPacketMaxLen) {
//         len = kSendPacketMaxLen;
//     }

//     while (!enqueueSend(destIP, destPort, data, len)) {
//         processSendQueue();
//         // delay(1);
//     }

//     processSendQueue();
// }

// bool TeensyUDP::enqueueSend(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len) {
//     uint8_t next = (_sendQueueTail + 1) % kSendQueueSize;
//     if (next == _sendQueueHead) {
//         return false;
//     }

//     SendPacket& pkt = _sendQueue[_sendQueueTail];
//     pkt.destIP = destIP;
//     pkt.destPort = destPort;
//     pkt.len = len;
//     memcpy(pkt.data, data, len);
//     pkt.valid = true;

//     _sendQueueTail = next;
//     return true;
// }

// void TeensyUDP::processSendQueue() {
//     if (_sendQueueHead == _sendQueueTail) {
//         return;
//     }

//     if (millis() - _lastSendMs < kSendSpacingMs) {
//         return;
//     }

//     SendPacket& pkt = _sendQueue[_sendQueueHead];
//     if (!pkt.valid) {
//         _sendQueueHead = (_sendQueueHead + 1) % kSendQueueSize;
//         return;
//     }

//     if (sendQueuedPacket(pkt)) {
//         pkt.valid = false;
//         _sendQueueHead = (_sendQueueHead + 1) % kSendQueueSize;
//         _lastSendMs = millis();
//     } else {
//         delay(1);
//     }
// }

// bool TeensyUDP::sendQueuedPacket(const SendPacket& pkt) {
//     if (!_udp.beginPacket(pkt.destIP, pkt.destPort)) {
//         return false;
//     }

//     _udp.write(pkt.data, pkt.len);
//     return _udp.endPacket();
// }

// const char* TeensyUDP::ipToString(IPAddress ip) {
//   static char buffer[16]; // Static so the pointer remains valid after the function returns
//   sprintf(buffer, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
//   return buffer;
// }
// void TeensyUDP::printStatus() {
//     uint8_t mac[6];
//     Ethernet.macAddress(mac);
//     printf("--- Network Status ---\r\n");
//     printf("MAC:  %02x:%02x:%02x:%02x:%02x:%02x\r\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
//     printf("IP:   %s\r\n", ipToString(Ethernet.localIP()));
//     printf("GW:   %s\r\n", ipToString(Ethernet.gatewayIP()));
//     printf("DNS:  %s\r\n", ipToString(Ethernet.dnsServerIP()));
//     printf("----------------------\r\n");
// }

#include "TeensyUDP.h"
#include <Arduino.h>
using namespace qindesign::network;

TeensyUDP::TeensyUDP() : _port(0) {}

void TeensyUDP::setupLinkCallback() {
    Ethernet.onLinkState([this](bool state) {
        _linkUp = state;
        if (!state) {
            printf("Link lost — pausing network operations.\n");
        } else {
            printf("Link restored — re-acquiring DHCP...\n");
            Ethernet.waitForLocalIP(5000); // short retry, non-fatal if it fails
        }
    });
     auto info = Ethernet.linkInfo();
  Serial.printf("link=%s speed=%dMbps duplex=%s\n",
                Ethernet.linkState() ? "up" : "down",
                info.speed,
                
                info.fullNotHalfDuplex ? "full" : "half");
  
  delay(1000);
}

bool TeensyUDP::isLinkUp() const {
    return _linkUp;
}

bool TeensyUDP::begin(uint16_t port, uint32_t dhcpTimeout) {
    _port = port;
    Networkconfig netConfig = NetworkConfigState::get();
    
    // printf("Initializing Ethernet...\n");
    
    // // if (!Ethernet.begin()) {
    // if (!Ethernet.begin(netConfig.localIP, netConfig.mask, netConfig.gatewayIP)) {
    //     printf("Hardware Error: Ethernet shield/chip not found.\n");
    //     return false;
    // }
    // delay(dhcpTimeout);

    // setupLinkCallback();

    // if(!isLinkUp()) return false;
    

    // printf("Waiting for DHCP...\n");
    // if (!Ethernet.waitForLocalIP(dhcpTimeout)) {
    //     printf("DHCP Failed. Check cable/router.\n");
    //     return false;
    // }

    // Print link state changes as they happen
    Ethernet.onLinkState([](bool state) {
        Serial.printf("[Link] %s\n", state ? "UP" : "DOWN");
    });

    if (!Ethernet.begin(netConfig.localIP, netConfig.mask, netConfig.gatewayIP)) {
        Serial.println("Failed to start Ethernet (hardware not found?)");
        return false;
    }

    Serial.println("Waiting for link...");
    if (!Ethernet.waitForLink(20000)) {
        Serial.println("No link detected within 20s - check cable/port");
        return false;
    }

    Serial.println("Link detected, waiting for DHCP IP...");
    if (!Ethernet.waitForLocalIP(15000)) {
        Serial.println("No IP address assigned - check router's DHCP server");
        return false;
    }

    Serial.print("Connected! IP address: ");
    Serial.println(Ethernet.localIP());

    auto info = Ethernet.linkInfo();
    Serial.printf("Speed: %d Mbps, Duplex: %s\n",
                    info.speed,
                    info.fullNotHalfDuplex ? "Full" : "Half");


    // // ── Speed optimizations ───────────────────────────────────────────────
    // Ethernet.setReceiveQueueSize(32);   // larger RX queue
    // Ethernet.setSocketSize(8 * 1024);   // 8KB socket buffer

    printStatus();
    return _udp.begin(_port);
}

void TeensyUDP::update() {
    // Drain all pending packets in one call rather than one per loop
    int packetSize;
    while ((packetSize = _udp.parsePacket()) > 0) {
        int len = _udp.read(_packetBuffer, sizeof(_packetBuffer));
        if (_callback && len > 0) {
            _callback(_packetBuffer, len, _udp.remoteIP(), _udp.remotePort());
        }
    }
    processSendQueue();
}

void TeensyUDP::send(IPAddress destIP, uint16_t destPort, const char* message) {
    send(destIP, destPort, (const uint8_t*)message, strlen(message));
}

void TeensyUDP::send(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len) {
    if (len == 0) return;
    if (len > kSendPacketMaxLen) len = kSendPacketMaxLen;

    // Try direct send first — skip queue if possible
    if (_sendQueueHead == _sendQueueTail) {
        SendPacket pkt;
        pkt.destIP   = destIP;
        pkt.destPort = destPort;
        pkt.len      = len;
        pkt.valid    = true;
        memcpy(pkt.data, data, len);
        if (sendQueuedPacket(pkt)) {
            // _lastSendMs = millis();
            return;
        }
    }

    // Fall back to queue
    while (!enqueueSend(destIP, destPort, data, len)) {
        processSendQueue();
    }
    processSendQueue();
}

bool TeensyUDP::enqueueSend(IPAddress destIP, uint16_t destPort, const uint8_t* data, size_t len) {
    uint8_t next = (_sendQueueTail + 1) % kSendQueueSize;
    if (next == _sendQueueHead) return false;

    SendPacket& pkt  = _sendQueue[_sendQueueTail];
    pkt.destIP       = destIP;
    pkt.destPort     = destPort;
    pkt.len          = len;
    pkt.valid        = true;
    memcpy(pkt.data, data, len);

    _sendQueueTail = next;
    return true;
}

void TeensyUDP::processSendQueue() {
    // Flush as many packets as possible in one call
    while (_sendQueueHead != _sendQueueTail) {
        // if (millis() - _lastSendMs < kSendSpacingMs) break;

        SendPacket& pkt = _sendQueue[_sendQueueHead];
        if (!pkt.valid) {
            _sendQueueHead = (_sendQueueHead + 1) % kSendQueueSize;
            continue;
        }

        if (sendQueuedPacket(pkt)) {
            pkt.valid      = false;
            _sendQueueHead = (_sendQueueHead + 1) % kSendQueueSize;
            // _lastSendMs    = millis();
        } else {
            break;  // stop on failure, retry next loop
        }
    }
}

bool TeensyUDP::sendQueuedPacket(const SendPacket& pkt) {
    if (!_udp.beginPacket(pkt.destIP, pkt.destPort)) return false;
    _udp.write(pkt.data, pkt.len);
    return _udp.endPacket();
}

const char* TeensyUDP::ipToString(IPAddress ip) {
    static char buffer[16];
    sprintf(buffer, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    return buffer;
}

void TeensyUDP::printStatus() {
    uint8_t mac[6];
    Ethernet.macAddress(mac);
    printf("--- Network Status ---\r\n");
    printf("MAC:  %02x:%02x:%02x:%02x:%02x:%02x\r\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    printf("IP:   %s\r\n", ipToString(Ethernet.localIP()));
    printf("GW:   %s\r\n", ipToString(Ethernet.gatewayIP()));
    printf("DNS:  %s\r\n", ipToString(Ethernet.dnsServerIP()));
    printf("----------------------\r\n");
}