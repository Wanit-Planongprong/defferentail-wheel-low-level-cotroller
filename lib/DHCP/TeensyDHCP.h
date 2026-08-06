#ifndef TEENSY_DHCP_H
#define TEENSY_DHCP_H

#include <QNEthernet.h>

class TeensyDHCP {
public:
    TeensyDHCP();
    
    // Begins hardware and waits for DHCP IP
    bool begin(uint32_t timeout = 15000);
    
    // Checks if the cable is plugged in and we have an IP
    bool isConnected();
    
    // Returns the resolved IP for a given hostname (like wp.local)
    IPAddress getIPByName(const char* hostname);

    // Prints current network info to Serial
    void printStatus();
    const char* ipToString(const IPAddress);

private:
    bool _initialized = false;
    IPAddress _localIP = IPAddress(192, 168, 11, 1);
    IPAddress _gatewayIP = IPAddress(192, 168, 11, 255);
    IPAddress _netmask = IPAddress(255, 255, 255, 0);
};

#endif