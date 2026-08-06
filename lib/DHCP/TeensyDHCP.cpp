#include "TeensyDHCP.h"

using namespace qindesign::network;

TeensyDHCP::TeensyDHCP() : _initialized(false) {}

bool TeensyDHCP::begin(uint32_t timeout) {
    printf("Starting Ethernet hardware...\r\n");
    if (!Ethernet.begin(_localIP, _netmask, _gatewayIP)) {
        printf("Failed to start Ethernet hardware\r\n");
        return false;
    }

    printf("Waiting for DHCP IP...\r\n");
    if (!Ethernet.waitForLocalIP(timeout)) {
        printf("DHCP Timeout!\r\n");
        return false;
    }

    _initialized = true;
    printStatus();
    return true;
}

bool TeensyDHCP::isConnected() {
    return Ethernet.linkState() && (uint32_t)Ethernet.localIP() != 0;
}

IPAddress TeensyDHCP::getIPByName(const char* hostname) {
    IPAddress remoteIP;
    if (Ethernet.hostByName(hostname, remoteIP)) {
        return remoteIP;
    }
    return IPAddress(0, 0, 0, 0);
}

void TeensyDHCP::printStatus() {
    uint8_t mac[6];
    Ethernet.macAddress(mac);
    printf("--- Network Status ---\r\n");
    printf("MAC:  %02x:%02x:%02x:%02x:%02x:%02x\r\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    printf("IP:   %s\r\n", ipToString(Ethernet.localIP()));
    printf("GW:   %s\r\n", ipToString(Ethernet.gatewayIP()));
    printf("DNS:  %s\r\n", ipToString(Ethernet.dnsServerIP()));
    printf("----------------------\r\n");
}

// Add this to your .cpp file
const char* TeensyDHCP::ipToString(IPAddress ip) {
  static char buffer[16]; // Static so the pointer remains valid after the function returns
  sprintf(buffer, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return buffer;
}