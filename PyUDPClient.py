#!/usr/bin/python3
import socket
import time
import platform

# --- Configuration ---
TEENSY_IP = "192.168.1.100" 
TEENSY_PORT = 5005
PACKET_SIZE = 1460  # Max size for standard Ethernet MTU minus UDP/IP headers
NUM_PACKETS = 5000  # Total packets to send in one burst
TIMEOUT = 2.0

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(TIMEOUT)
    
    # Create a dummy payload of max size
    data_payload = b"X" * PACKET_SIZE
    
    print(f"[*] Starting Load Test to {TEENSY_IP}:{TEENSY_PORT}")
    print(f"[*] Sending {NUM_PACKETS} packets of {PACKET_SIZE} bytes each...")

    start_time = time.perf_counter()
    packets_sent = 0

    try:
        for i in range(NUM_PACKETS):
            sock.sendto(data_payload, (TEENSY_IP, TEENSY_PORT))
            packets_sent += 1
            
            # Optional: Tiny sleep if the Teensy buffer overflows
            # time.sleep(0.0001) 

        end_time = time.perf_counter()
        
        # Calculations
        duration = end_time - start_time
        total_bytes = packets_sent * PACKET_SIZE
        megabits = (total_bytes * 8) / 1_000_000
        mbps = megabits / duration

        print("-" * 30)
        print(f"[RESULTS]")
        print(f"Time Taken:    {duration:.4f} seconds")
        print(f"Total Sent:    {total_bytes / 1024:.2f} KB")
        print(f"Throughput:    {mbps:.2f} Mbps")
        print("-" * 30)

        # 3. Verify if Teensy is still alive by asking for one echo
        print("[*] Verifying Teensy status...")
        sock.sendto(b"ARE_YOU_ALIVE", (TEENSY_IP, TEENSY_PORT))
        try:
            response, _ = sock.recvfrom(1024)
            print(f"[OK] Teensy responded: {response.decode()}")
        except socket.timeout:
            print("[!] No response. Teensy might have crashed or dropped packets under load.")

    finally:
        sock.close()

if __name__ == "__main__":
    main()