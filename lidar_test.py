#!/usr/bin/env python3
"""
TF Mini LiDAR Test Script - Fixed Version
Tests LiDAR readings with proper byte parsing
"""

import serial
import time

# Configuration
SERIAL_PORT = "/dev/serial0"
BAUDRATE = 115200

print("=== TF Mini LiDAR Test ===\n")
print("Starting connection...")

try:
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=1)
    time.sleep(0.5)  # Give it time to initialize
    ser.reset_input_buffer()  # Clear any old data
    print(f"✓ Connected to {SERIAL_PORT}\n")
    print("Reading data... (Press Ctrl+C to stop)\n")
    
    valid_count = 0
    error_count = 0
    
    while True:
        # Wait for enough bytes
        if ser.in_waiting >= 9:
            # Read 9-byte frame
            frame = ser.read(9)
            
            # Check header bytes (0x59 0x59)
            if frame[0] == 0x59 and frame[1] == 0x59:
                # CORRECT byte parsing for TF Mini
                distance = frame[2] + (frame[3] << 8)  # Low byte + High byte
                strength = frame[4] + (frame[5] << 8)  # Signal strength
                
                # Quality check (temperature byte is frame[6])
                checksum = sum(frame[0:8]) & 0xFF
                
                # Validate reading
                if checksum == frame[8]:
                    valid_count += 1
                    
                    # Display with quality indicator
                    quality = "🟢 Excellent" if strength > 200 else "🟡 Good" if strength > 100 else "🔴 Weak"
                    
                    print(f"Distance: {distance:4d} cm | Strength: {strength:4d} | {quality} | Valid: {valid_count}")
                    
                    # Warning for edge cases
                    if distance < 30:
                        print("   ⚠ Warning: Too close!")
                    elif distance > 1200:
                        print("   ⚠ Warning: Out of range!")
                    
                else:
                    error_count += 1
                    print(f"✗ Checksum error (errors: {error_count})")
                
                # Clear buffer to prevent lag
                ser.reset_input_buffer()
            else:
                # Bad frame - skip one byte and try again
                ser.read(1)
        
        time.sleep(0.05)  # 20Hz reading rate

except serial.SerialException as e:
    print(f"\n✗ Serial Error: {e}")
    print("\nTroubleshooting:")
    print("1. Check if serial port is enabled: sudo raspi-config")
    print("2. Check wiring: TX(LiDAR) → RX(GPIO15), RX(LiDAR) → TX(GPIO14)")
    print("3. Check power: TF Mini needs 5V")
    
except KeyboardInterrupt:
    print("\n\n=== Test Stopped ===")
    print(f"Total valid readings: {valid_count}")
    print(f"Total errors: {error_count}")
    if valid_count > 0:
        success_rate = (valid_count / (valid_count + error_count)) * 100
        print(f"Success rate: {success_rate:.1f}%")

finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
        print("✓ Serial port closed")
