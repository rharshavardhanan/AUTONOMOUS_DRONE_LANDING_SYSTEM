#!/usr/bin/env python3
"""
Autonomous Landing System - Raspberry Pi OS Trixie + Logitech USB Camera
Optimized for: RPi 4B, Debian Trixie, TF Mini LiDAR, Logitech USB Webcam
"""

import serial
import time
import cv2
import numpy as np
from collections import deque
import threading

# ==================== CONFIGURATION ====================
LIDAR_PORT = '/dev/serial0'
LIDAR_BAUDRATE = 115200

# Optimized for Logitech USB camera
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FPS = 30

# Colors for display
COLOR_SAFE = (0, 255, 0)      # Green
COLOR_WARNING = (0, 165, 255)  # Orange
COLOR_DANGER = (0, 0, 255)     # Red
COLOR_WHITE = (255, 255, 255)
COLOR_BLACK = (0, 0, 0)

# ==================== SMOOTHING FILTER ====================
class SimpleFilter:
    """Simple exponential moving average filter"""
    def __init__(self, alpha=0.6):  # Increased from 0.3 for faster response
        self.alpha = alpha
        self.value = None
    
    def update(self, new_value):
        if self.value is None:
            self.value = new_value
        else:
            self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value

# ==================== LIDAR READER ====================
class LiDARReader:
    def __init__(self):
        self.ser = None
        self.distance = 0
        self.strength = 0
        self.filter = SimpleFilter(alpha=0.6)  # Faster response
        self.running = False
        self.thread = None
        self.readings = deque(maxlen=10)  # Reduced from 20 for faster response
        self.last_valid_time = time.time()
        
    def connect(self):
        try:
            self.ser = serial.Serial(LIDAR_PORT, LIDAR_BAUDRATE, timeout=0.5)
            time.sleep(0.5)
            self.ser.reset_input_buffer()
            print("✓ LiDAR connected on", LIDAR_PORT)
            return True
        except Exception as e:
            print(f"✗ LiDAR connection failed: {e}")
            print("  Troubleshooting:")
            print("  1. Enable serial: sudo raspi-config → Interface → Serial")
            print("  2. Check wiring: TX→GPIO15(RX), RX→GPIO14(TX), 5V→5V, GND→GND")
            return False
    
    def read_loop(self):
        """Continuously read LiDAR in background thread"""
        consecutive_errors = 0
        
        while self.running:
            try:
                if self.ser.in_waiting >= 9:
                    frame = self.ser.read(9)
                    
                    # Check header (0x59 0x59)
                    if frame[0] == 0x59 and frame[1] == 0x59:
                        # CORRECT byte parsing for TF Mini
                        raw_dist = frame[2] + (frame[3] << 8)  # Low + High byte
                        raw_strength = frame[4] + (frame[5] << 8)
                        
                        # Validate checksum
                        checksum = sum(frame[0:8]) & 0xFF
                        
                        if checksum == frame[8]:
                            # Valid reading
                            if 30 <= raw_dist <= 1200 and raw_strength > 50:
                                # Apply smoothing filter
                                self.distance = int(self.filter.update(raw_dist))
                                self.strength = raw_strength
                                self.readings.append(self.distance)
                                self.last_valid_time = time.time()
                                consecutive_errors = 0
                            
                            self.ser.reset_input_buffer()
                        else:
                            consecutive_errors += 1
                    else:
                        # Bad header, skip one byte
                        self.ser.read(1)
                        consecutive_errors += 1
                
                # Timeout check - if no valid data for 3 seconds
                if time.time() - self.last_valid_time > 3.0:
                    print("⚠ LiDAR timeout - no valid data")
                    consecutive_errors = 100  # Force reconnect
                
                # If too many errors, try reconnecting
                if consecutive_errors > 50:
                    print("⚠ Too many LiDAR errors, reconnecting...")
                    if self.ser.is_open:
                        self.ser.close()
                    time.sleep(1)
                    if self.connect():
                        consecutive_errors = 0
                    else:
                        time.sleep(2)
                
                time.sleep(0.01)  # 100Hz check rate
                
            except Exception as e:
                print(f"LiDAR error: {e}")
                time.sleep(0.5)
    
    def start(self):
        """Start background reading thread"""
        self.running = True
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
    
    def get_distance(self):
        return self.distance
    
    def get_strength(self):
        return self.strength
    
    def get_stability(self):
        """Calculate reading stability (0-1, higher = more stable)"""
        if len(self.readings) < 5:
            return 0.0
        
        readings_list = list(self.readings)
        std = np.std(readings_list)
        mean = np.mean(readings_list)
        
        if mean == 0:
            return 0.0
        
        # Lower coefficient of variation = higher stability
        stability = max(0.0, 1.0 - (std / mean))
        return stability
    
    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=2)
        if self.ser and self.ser.is_open:
            self.ser.close()

# ==================== SURFACE ANALYZER ====================
class SurfaceAnalyzer:
    def __init__(self):
        self.texture_history = deque(maxlen=10)
        self.edge_history = deque(maxlen=10)
    
    def analyze(self, frame):
        """Analyze frame for landing safety"""
        # Convert to grayscale
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Apply stronger Gaussian blur for noise reduction
        blurred = cv2.GaussianBlur(gray, (7, 7), 0)
        
        # Texture variance using Laplacian
        laplacian = cv2.Laplacian(blurred, cv2.CV_64F)
        texture = laplacian.var()
        
        # Edge detection with more sensitive parameters
        edges = cv2.Canny(blurred, 30, 100)  # Lower thresholds = more edges detected
        edge_density = np.count_nonzero(edges) / edges.size * 100
        
        # Calculate standard deviation (higher = more uneven)
        texture_std = np.std(gray)
        
        # Brightness
        brightness = np.mean(gray)
        
        # Store history for smoothing
        self.texture_history.append(texture)
        self.edge_history.append(edge_density)
        
        # Average over recent history
        avg_texture = np.mean(list(self.texture_history)) if self.texture_history else texture
        avg_edges = np.mean(list(self.edge_history)) if self.edge_history else edge_density
        
        return {
            'texture': texture,
            'avg_texture': avg_texture,
            'edges': edge_density,
            'avg_edges': avg_edges,
            'brightness': brightness,
            'texture_std': texture_std,
            'edge_image': edges
        }

# ==================== DECISION MAKER ====================
class DecisionMaker:
    def __init__(self):
        self.decisions = deque(maxlen=5)
    
    def evaluate(self, distance, stability, surface_metrics):
        """Make landing decision with adaptive thresholds"""
        
        # Distance safety check
        dist_safe = 30 <= distance <= 150
        
        # Stability check (must be stable for reliable readings)
        stable = stability > 0.75  # Stricter stability requirement
        
        # Adaptive thresholds based on altitude - MUCH STRICTER
        if distance > 100:
            texture_min = 150  # Increased from 80
            edge_max = 12      # Decreased from 180 (lower = flatter)
            std_max = 35       # Maximum texture variation
        elif distance > 50:
            texture_min = 200  # Increased from 100
            edge_max = 10      # Decreased from 150
            std_max = 30
        else:
            texture_min = 250  # Increased from 120
            edge_max = 8       # Decreased from 120
            std_max = 25
        
        # Surface quality checks - MORE STRICT
        texture_ok = surface_metrics['avg_texture'] >= texture_min
        edges_ok = surface_metrics['avg_edges'] <= edge_max  # Very flat surface needed
        brightness_ok = 40 <= surface_metrics['brightness'] <= 210  # Stricter brightness
        std_ok = surface_metrics['texture_std'] <= std_max  # Low variation = flat
        
        # Count passing criteria - now 4 checks instead of 3
        surface_score = sum([texture_ok, edges_ok, brightness_ok, std_ok])
        
        # Decision logic - require 3 out of 4 checks to pass
        if not dist_safe:
            if distance < 30:
                decision = "TOO CLOSE"
                color = COLOR_DANGER
            elif distance == 0:
                decision = "NO LIDAR DATA"
                color = COLOR_DANGER
            else:
                decision = "TOO HIGH"
                color = COLOR_WARNING
        elif not stable:
            decision = "READINGS UNSTABLE"
            color = COLOR_WARNING
        elif surface_score < 3:  # Need at least 3 out of 4
            decision = "UNSAFE SURFACE"
            color = COLOR_DANGER
        else:
            decision = "SAFE TO LAND"
            color = COLOR_SAFE
        
        # Store decision history
        self.decisions.append(decision)
        
        # Confidence based on decision consistency
        if len(self.decisions) >= 3:
            consistency = sum([1 for d in self.decisions if d == decision]) / len(self.decisions)
        else:
            consistency = 0.5
        
        return {
            'decision': decision,
            'color': color,
            'confidence': consistency,
            'checks': {
                'distance': dist_safe,
                'stability': stable,
                'texture': texture_ok,
                'edges': edges_ok,
                'brightness': brightness_ok,
                'flatness': std_ok
            }
        }

# ==================== DISPLAY MANAGER ====================
class DisplayManager:
    @staticmethod
    def draw_hud(frame, distance, strength, stability, surface_metrics, decision_result):
        """Draw heads-up display overlay on video frame"""
        h, w = frame.shape[:2]
        overlay = frame.copy()
        
        # === TOP PANEL: LiDAR Information ===
        cv2.rectangle(overlay, (10, 10), (w-10, 120), COLOR_BLACK, -1)
        cv2.rectangle(overlay, (10, 10), (w-10, 120), COLOR_WHITE, 2)
        
        # Distance - large and prominent
        dist_color = COLOR_SAFE if 30 <= distance <= 150 else COLOR_DANGER
        cv2.putText(overlay, f"DISTANCE: {distance} cm", (25, 45), 
                   cv2.FONT_HERSHEY_SIMPLEX, 1.2, dist_color, 3)
        
        # Stability bar
        stability_width = int(300 * stability)
        bar_color = COLOR_SAFE if stability > 0.7 else COLOR_WARNING if stability > 0.5 else COLOR_DANGER
        cv2.rectangle(overlay, (25, 60), (325, 85), COLOR_WHITE, 1)
        cv2.rectangle(overlay, (25, 60), (25 + stability_width, 85), bar_color, -1)
        cv2.putText(overlay, f"Stability: {stability:.1%}", (340, 78), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_WHITE, 2)
        
        # Signal strength
        strength_text = f"Signal: {strength}"
        strength_color = COLOR_SAFE if strength > 200 else COLOR_WARNING if strength > 100 else COLOR_DANGER
        cv2.putText(overlay, strength_text, (25, 108), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, strength_color, 2)
        
        # === BOTTOM LEFT: Surface Analysis ===
        cv2.rectangle(overlay, (10, h-150), (350, h-10), COLOR_BLACK, -1)
        cv2.rectangle(overlay, (10, h-150), (350, h-10), COLOR_WHITE, 2)
        
        cv2.putText(overlay, "SURFACE ANALYSIS", (20, h-120), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, COLOR_WHITE, 2)
        
        checks = decision_result['checks']
        y_pos = h - 95
        
        check_labels = {
            'distance': 'Distance',
            'stability': 'Stability',
            'texture': 'Texture',
            'edges': 'Edges',
            'brightness': 'Brightness',
            'flatness': 'Flatness'
        }
        
        for check_name, check_value in checks.items():
            status = "✓" if check_value else "✗"
            check_color = COLOR_SAFE if check_value else COLOR_DANGER
            label = check_labels.get(check_name, check_name.title())
            cv2.putText(overlay, f"{status} {label}", (25, y_pos),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, check_color, 1)
            y_pos += 22
        
        # === BOTTOM RIGHT: Edge Detection Preview ===
        edge_img = surface_metrics['edge_image']
        edge_h, edge_w = 130, 200
        edge_resized = cv2.resize(edge_img, (edge_w, edge_h))
        edge_colored = cv2.cvtColor(edge_resized, cv2.COLOR_GRAY2BGR)
        
        x_start = w - edge_w - 15
        y_start = h - edge_h - 15
        overlay[y_start:y_start+edge_h, x_start:x_start+edge_w] = edge_colored
        cv2.rectangle(overlay, (x_start, y_start), (x_start+edge_w, y_start+edge_h), COLOR_WHITE, 2)
        cv2.putText(overlay, "EDGE DETECTION", (x_start+5, y_start+20),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_WHITE, 1)
        
        # === CENTER: Landing Decision ===
        decision = decision_result['decision']
        confidence = decision_result['confidence']
        dec_color = decision_result['color']
        
        # Background box for decision
        box_height = 80
        box_y = (h // 2) - (box_height // 2)
        cv2.rectangle(overlay, (50, box_y), (w-50, box_y+box_height), COLOR_BLACK, -1)
        cv2.rectangle(overlay, (50, box_y), (w-50, box_y+box_height), dec_color, 4)
        
        # Decision text
        text_size = cv2.getTextSize(decision, cv2.FONT_HERSHEY_SIMPLEX, 1.5, 3)[0]
        text_x = (w - text_size[0]) // 2
        cv2.putText(overlay, decision, (text_x, box_y+50),
                   cv2.FONT_HERSHEY_SIMPLEX, 1.5, dec_color, 3)
        
        # Confidence percentage
        conf_text = f"Confidence: {confidence:.0%}"
        cv2.putText(overlay, conf_text, (text_x, box_y+75),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_WHITE, 2)
        
        # Blend overlay with original frame
        cv2.addWeighted(overlay, 0.85, frame, 0.15, 0, frame)
        
        return frame

# ==================== MAIN DEMO SYSTEM ====================
def main():
    print("\n" + "="*60)
    print("  AUTONOMOUS LANDING SYSTEM DEMO")
    print("  Raspberry Pi OS Trixie + Logitech USB Camera")
    print("="*60 + "\n")
    
    # Initialize components
    lidar = LiDARReader()
    analyzer = SurfaceAnalyzer()
    decision_maker = DecisionMaker()
    
    # Connect LiDAR
    print("Connecting to LiDAR...")
    if not lidar.connect():
        print("\n✗ Failed to initialize LiDAR")
        print("Demo will run with camera only (LiDAR readings will show 0)")
        response = input("Continue anyway? (y/n): ")
        if response.lower() != 'y':
            return
    
    # Start LiDAR reading thread
    lidar.start()
    time.sleep(1)  # Give it time to collect readings
    
    # Initialize Logitech USB camera
    print("\nInitializing Logitech USB camera...")
    cap = cv2.VideoCapture(0)
    
    if not cap.isOpened():
        print("✗ Failed to open camera on /dev/video0")
        print("  Check: ls /dev/video*")
        lidar.stop()
        return
    
    # Configure camera for Logitech USB webcam
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAM_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Reduce latency
    
    # Fix for green/purple tint on some Logitech cameras
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    
    # Warm up camera
    print("Warming up camera...")
    for _ in range(10):
        cap.read()
    
    print("✓ Camera ready\n")
    
    print("="*60)
    print("  DEMO RUNNING - Press 'Q' or 'ESC' to quit")
    print("="*60 + "\n")
    
    # Create fullscreen window
    window_name = 'Autonomous Landing System - Press Q to Quit'
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(window_name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    
    frame_count = 0
    start_time = time.time()
    
    try:
        while True:
            # Read camera frame
            ret, frame = cap.read()
            if not ret:
                print("✗ Camera read failed")
                break
            
            # Get LiDAR data
            distance = lidar.get_distance()
            strength = lidar.get_strength()
            stability = lidar.get_stability()
            
            # Analyze surface
            surface_metrics = analyzer.analyze(frame)
            
            # Make landing decision
            decision_result = decision_maker.evaluate(distance, stability, surface_metrics)
            
            # Draw HUD overlay
            display_frame = DisplayManager.draw_hud(
                frame, distance, strength, stability, 
                surface_metrics, decision_result
            )
            
            # Calculate and display FPS
            frame_count += 1
            if frame_count % 30 == 0:
                elapsed = time.time() - start_time
                fps = frame_count / elapsed
                print(f"FPS: {fps:.1f} | Distance: {distance}cm | Decision: {decision_result['decision']}")
            
            # Show frame
            cv2.imshow(window_name, display_frame)
            
            # Check for quit key
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == ord('Q') or key == 27:  # Q or ESC
                break
    
    except KeyboardInterrupt:
        print("\n\n⚠ Demo interrupted by user (Ctrl+C)")
    
    except Exception as e:
        print(f"\n✗ Error occurred: {e}")
    
    finally:
        print("\n" + "="*60)
        print("  SHUTTING DOWN")
        print("="*60)
        
        lidar.stop()
        cap.release()
        cv2.destroyAllWindows()
        
        print("\n✓ Demo complete - All systems shutdown")
        print()

if __name__ == "__main__":
    main()
