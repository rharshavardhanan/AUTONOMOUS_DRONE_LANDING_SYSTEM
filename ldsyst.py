#!/usr/bin/env python3
"""
Enhanced Autonomous Landing System - Raspberry Pi OS Trixie + Logitech USB Camera
Features: Advanced GUI + 5-second continuous safety check + MAVLink integration ready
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

CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FPS = 30

# Safety parameters
SAFE_DURATION_REQUIRED = 5.0  # Seconds of continuous safe conditions before landing
ALTITUDE_MIN = 30   # cm
ALTITUDE_MAX = 150  # cm

# Colors for display
COLOR_SAFE = (0, 255, 0)      # Green
COLOR_WARNING = (0, 165, 255)  # Orange
COLOR_DANGER = (0, 0, 255)     # Red
COLOR_WHITE = (255, 255, 255)
COLOR_BLACK = (0, 0, 0)

# ==================== SMOOTHING FILTER ====================
class SimpleFilter:
    """Simple exponential moving average filter"""
    def __init__(self, alpha=0.6):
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
        self.filter = SimpleFilter(alpha=0.7)
        self.running = False
        self.thread = None
        self.readings = deque(maxlen=8)
        self.last_valid_time = time.time()
        
    def connect(self):
        try:
            self.ser = serial.Serial(LIDAR_PORT, LIDAR_BAUDRATE, timeout=0.05)
            time.sleep(0.3)
            self.ser.reset_input_buffer()
            print("✓ LiDAR connected on", LIDAR_PORT)
            return True
        except Exception as e:
            print(f"✗ LiDAR connection failed: {e}")
            print("  Check: serial enabled & wiring correct")
            return False
    
    def read_loop(self):
        """Continuously read LiDAR in background thread"""
        consecutive_errors = 0
        while self.running:
            try:
                if self.ser.in_waiting >= 9:
                    frame = self.ser.read(9)
                    if frame[0] == 0x59 and frame[1] == 0x59:
                        raw_dist = frame[2] + (frame[3] << 8)
                        raw_strength = frame[4] + (frame[5] << 8)
                        checksum = sum(frame[0:8]) & 0xFF
                        if checksum == frame[8]:
                            if 30 <= raw_dist <= 1200 and raw_strength > 50:
                                self.distance = int(self.filter.update(raw_dist))
                                self.strength = raw_strength
                                self.readings.append(self.distance)
                                self.last_valid_time = time.time()
                                consecutive_errors = 0
                        self.ser.reset_input_buffer()
                    else:
                        self.ser.read(1)
                        consecutive_errors += 1
                if time.time() - self.last_valid_time > 2.0:
                    print("⚠ LiDAR timeout - no valid data")
                    consecutive_errors = 100
                if consecutive_errors > 40:
                    print("⚠ Too many LiDAR errors, reconnecting...")
                    try:
                        self.ser.close()
                        time.sleep(1)
                        if self.connect():
                            consecutive_errors = 0
                    except Exception:
                        time.sleep(1)
                time.sleep(0.005)
            except Exception as e:
                print(f"LiDAR error: {e}")
                time.sleep(0.1)
    
    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
    
    def get_distance(self):
        return self.distance
    
    def get_strength(self):
        return self.strength
    
    def get_stability(self):
        if len(self.readings) < 3:
            return 0.0
        readings_list = list(self.readings)
        std = np.std(readings_list)
        mean = np.mean(readings_list)
        if mean == 0:
            return 0.0
        return max(0.0, 1.0 - (std / mean))
    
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
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (7, 7), 0)
        
        # Texture variance using Laplacian
        laplacian = cv2.Laplacian(blurred, cv2.CV_64F)
        texture = laplacian.var()
        
        # Edge detection
        edges = cv2.Canny(blurred, 30, 100)
        edge_density = np.count_nonzero(edges) / edges.size * 100
        
        # Standard deviation (higher = more uneven)
        texture_std = np.std(gray)
        
        # Brightness
        brightness = np.mean(gray)
        
        # Store history
        self.texture_history.append(texture)
        self.edge_history.append(edge_density)
        
        return {
            'texture': texture,
            'avg_texture': np.mean(list(self.texture_history)),
            'edges': edge_density,
            'avg_edges': np.mean(list(self.edge_history)),
            'brightness': brightness,
            'texture_std': texture_std,
            'edge_image': edges
        }

# ==================== DECISION MAKER ====================
class DecisionMaker:
    def __init__(self):
        self.decisions = deque(maxlen=5)
    
    def evaluate(self, distance, stability, surface):
        """Make landing decision with strict thresholds"""
        
        # Distance safety check
        dist_safe = ALTITUDE_MIN <= distance <= ALTITUDE_MAX
        
        # Stability check
        stable = stability > 0.75
        
        # Adaptive thresholds based on altitude
        if distance > 100:
            texture_min = 150
            edge_max = 12
            std_max = 35
        elif distance > 50:
            texture_min = 200
            edge_max = 10
            std_max = 30
        else:
            texture_min = 250
            edge_max = 8
            std_max = 25
        
        # Surface quality checks
        texture_ok = surface['avg_texture'] >= texture_min
        edges_ok = surface['avg_edges'] <= edge_max
        brightness_ok = 40 <= surface['brightness'] <= 210
        flat_ok = surface['texture_std'] <= std_max
        
        # Count passing criteria
        surface_score = sum([texture_ok, edges_ok, brightness_ok, flat_ok])
        
        # Decision logic
        if not dist_safe:
            if distance < ALTITUDE_MIN:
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
        elif surface_score < 3:
            decision = "UNSAFE SURFACE"
            color = COLOR_DANGER
        else:
            decision = "SAFE TO LAND"
            color = COLOR_SAFE
        
        self.decisions.append(decision)
        
        # Confidence based on consistency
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
                'flatness': flat_ok
            }
        }

# ==================== DISPLAY MANAGER ====================
class DisplayManager:
    @staticmethod
    def draw_hud(frame, distance, strength, stability, surface, decision_result, safe_timer=None):
        """Draw comprehensive HUD overlay"""
        h, w = frame.shape[:2]
        overlay = frame.copy()
        
        # === TOP PANEL: LiDAR Information ===
        cv2.rectangle(overlay, (10, 10), (w-10, 120), COLOR_BLACK, -1)
        cv2.rectangle(overlay, (10, 10), (w-10, 120), COLOR_WHITE, 2)
        
        # Distance display
        dist_color = COLOR_SAFE if ALTITUDE_MIN <= distance <= ALTITUDE_MAX else COLOR_DANGER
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
        strength_color = COLOR_SAFE if strength > 200 else COLOR_WARNING if strength > 100 else COLOR_DANGER
        cv2.putText(overlay, f"Signal: {strength}", (25, 108), 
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
        edge_img = surface['edge_image']
        edge_h, edge_w = 130, 200
        edge_resized = cv2.resize(edge_img, (edge_w, edge_h))
        edge_colored = cv2.cvtColor(edge_resized, cv2.COLOR_GRAY2BGR)
        
        x_start = w - edge_w - 15
        y_start = h - edge_h - 15
        overlay[y_start:y_start+edge_h, x_start:x_start+edge_w] = edge_colored
        cv2.rectangle(overlay, (x_start, y_start), (x_start+edge_w, y_start+edge_h), COLOR_WHITE, 2)
        cv2.putText(overlay, "EDGE DETECTION", (x_start+5, y_start+20),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_WHITE, 1)
        
        # === CENTER: Landing Decision with Timer ===
        decision = decision_result['decision']
        confidence = decision_result['confidence']
        dec_color = decision_result['color']
        
        # Adjust box height if timer is active
        box_height = 100 if safe_timer is not None else 80
        box_y = (h // 2) - (box_height // 2)
        
        cv2.rectangle(overlay, (50, box_y), (w-50, box_y+box_height), COLOR_BLACK, -1)
        cv2.rectangle(overlay, (50, box_y), (w-50, box_y+box_height), dec_color, 4)
        
        # Decision text
        text_size = cv2.getTextSize(decision, cv2.FONT_HERSHEY_SIMPLEX, 1.5, 3)[0]
        text_x = (w - text_size[0]) // 2
        cv2.putText(overlay, decision, (text_x, box_y+45),
                   cv2.FONT_HERSHEY_SIMPLEX, 1.5, dec_color, 3)
        
        # Safe timer display
        if safe_timer is not None:
            elapsed = time.time() - safe_timer
            remaining = SAFE_DURATION_REQUIRED - elapsed
            
            # Progress bar
            progress = min(1.0, elapsed / SAFE_DURATION_REQUIRED)
            bar_width = w - 140
            bar_filled = int(bar_width * progress)
            
            bar_y = box_y + 60
            cv2.rectangle(overlay, (70, bar_y), (70 + bar_width, bar_y + 20), COLOR_WHITE, 2)
            cv2.rectangle(overlay, (70, bar_y), (70 + bar_filled, bar_y + 20), COLOR_SAFE, -1)
            
            # Timer text
            timer_text = f"SAFE for {elapsed:.1f}s / {SAFE_DURATION_REQUIRED:.0f}s"
            cv2.putText(overlay, timer_text, (text_x - 50, box_y + 90),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.8, COLOR_SAFE, 2)
        else:
            # Confidence when not in safe countdown
            conf_text = f"Confidence: {confidence:.0%}"
            cv2.putText(overlay, conf_text, (text_x, box_y + 75),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_WHITE, 2)
        
        # Blend overlay
        cv2.addWeighted(overlay, 0.85, frame, 0.15, 0, frame)
        
        return frame

# ==================== MAIN SYSTEM ====================
def main():
    print("\n" + "="*60)
    print("  ENHANCED AUTONOMOUS LANDING SYSTEM")
    print("  5-Second Continuous Safety Check + Advanced GUI")
    print("="*60 + "\n")
    
    # Initialize components
    lidar = LiDARReader()
    analyzer = SurfaceAnalyzer()
    decision_maker = DecisionMaker()
    
    # Connect LiDAR
    if not lidar.connect():
        return
    
    lidar.start()
    time.sleep(0.5)
    
    # Initialize camera
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAM_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    
    print("Warming up camera...")
    for _ in range(10):
        cap.read()
    print("✓ Camera ready. Starting continuous scan...\n")
    
    safe_start = None
    window = "Autonomous Landing System - Press Q/ESC to Quit"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    
    frame_count = 0
    start_time = time.time()
    
    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                continue
            
            # Get sensor data
            distance = lidar.get_distance()
            strength = lidar.get_strength()
            stability = lidar.get_stability()
            
            # Analyze surface
            surface = analyzer.analyze(frame)
            
            # Make decision
            decision_result = decision_maker.evaluate(distance, stability, surface)
            decision = decision_result['decision']
            
            # Handle safe countdown
            if decision == "SAFE TO LAND":
                if safe_start is None:
                    safe_start = time.time()
                    print(f"\n{'='*50}")
                    print("⏱️  SAFE SURFACE DETECTED - Starting countdown")
                    print(f"{'='*50}")
                
                elapsed = time.time() - safe_start
                
                # Display with timer
                display_frame = DisplayManager.draw_hud(
                    frame, distance, strength, stability, 
                    surface, decision_result, safe_start
                )
                
                # Check if safe duration reached
                if elapsed >= SAFE_DURATION_REQUIRED:
                    print(f"\n{'='*50}")
                    print("✅ LANDING APPROVED")
                    print(f"Surface confirmed SAFE for {SAFE_DURATION_REQUIRED}s")
                    print("Ready to initiate landing sequence")
                    print(f"{'='*50}\n")
                    
                    # HERE: Add MAVLink/MAVROS landing command
                    # Example: ros_land_command() or mavlink_land()
                    
                    break
            else:
                # Not safe - reset timer
                if safe_start is not None:
                    print(f"\n⚠️  UNSAFE condition detected - Timer reset")
                    print(f"   Reason: {decision}\n")
                safe_start = None
                
                # Display without timer
                display_frame = DisplayManager.draw_hud(
                    frame, distance, strength, stability,
                    surface, decision_result, None
                )
            
            # FPS counter
            frame_count += 1
            if frame_count % 30 == 0:
                elapsed = time.time() - start_time
                fps = frame_count / elapsed
                status = f"SAFE {(time.time()-safe_start):.1f}s" if safe_start else decision
                print(f"FPS: {fps:.1f} | Dist: {distance}cm | Status: {status}")
            
            cv2.imshow(window, display_frame)
            
            key = cv2.waitKey(1) & 0xFF
            if key == 27 or key == ord('q'):
                print("\n🛑 User interrupted.")
                break
    
    except KeyboardInterrupt:
        print("\n⚠ Interrupted by user.")
    
    finally:
        lidar.stop()
        cap.release()
        cv2.destroyAllWindows()
        print("\n✓ System shutdown complete.\n")

if __name__ == "__main__":
    main()
