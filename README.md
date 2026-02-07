# Autonomous Drone Landing System

An intelligent autonomous landing system for drones using computer vision and LiDAR sensor fusion. Built for Raspberry Pi with real-time surface analysis and safety validation.

## 🎯 Project Overview

This system enables drones to autonomously identify and validate safe landing surfaces using:
- **TF Mini LiDAR** for precise altitude measurement
- **Logitech USB Camera** for real-time surface analysis
- **Computer Vision** algorithms for terrain evaluation
- **Multi-criteria safety checks** with continuous monitoring

## ✨ Key Features

- **Real-time Surface Analysis**: Texture, edge detection, and flatness evaluation
- **LiDAR Integration**: Accurate distance measurement with signal strength monitoring
- **Safety Validation**: 5-second continuous safety check before landing approval
- **Advanced HUD**: Comprehensive heads-up display with live metrics
- **Adaptive Thresholds**: Dynamic safety criteria based on altitude
- **Stability Filtering**: Exponential moving average for smooth readings
- **MAVLink Ready**: Prepared for integration with flight controllers

## 🛠️ Hardware Requirements

- **Raspberry Pi 4B** (or compatible)
- **TF Mini LiDAR** sensor
- **Logitech USB Webcam** (or compatible)
- **Power supply** (5V for LiDAR and Pi)

### Wiring Diagram

```
TF Mini LiDAR → Raspberry Pi
├─ TX (Green)  → GPIO15 (RX)
├─ RX (White)  → GPIO14 (TX)
├─ 5V (Red)    → 5V Pin
└─ GND (Black) → GND Pin
```

## 📦 Software Requirements

```bash
# Python 3.7+
sudo apt update
sudo apt install python3-opencv python3-serial python3-numpy

# Or using pip
pip3 install opencv-python pyserial numpy
```

## 🚀 Quick Start

### 1. Enable Serial Port

```bash
sudo raspi-config
# Navigate to: Interface Options → Serial Port
# Disable login shell, Enable serial hardware
```

### 2. Test LiDAR Connection

```bash
python3 lidar_test.py
```

Expected output:
```
Distance: 125 cm | Strength: 245 | 🟢 Excellent | Valid: 1
Distance: 126 cm | Strength: 248 | 🟢 Excellent | Valid: 2
```

### 3. Run Basic Landing System

```bash
python3 landing_system.py
```

### 4. Run Enhanced System (with 5s safety timer)

```bash
python3 ldsyst.py
```

## 📁 Project Structure

```
.
├── landing_system.py    # Core landing system with real-time HUD
├── ldsyst.py           # Enhanced version with 5-second safety validation
├── lidar_test.py       # LiDAR diagnostic and testing tool
├── DRONE_LAB_VID (1).mp4           # Demo video
├── projectPoster.pdf (1).png       # Project poster/documentation
└── README.md           # This file
```

## 🎮 Usage

### Controls

- **Q** or **ESC**: Quit the application
- System runs in fullscreen mode by default

### Safety Criteria

The system evaluates multiple parameters:

| Parameter | Safe Range | Purpose |
|-----------|------------|---------|
| Distance | 30-150 cm | Optimal landing altitude |
| Stability | > 75% | Reading consistency |
| Texture | Adaptive | Surface roughness |
| Edge Density | < 8-12% | Flatness indicator |
| Brightness | 40-210 | Visibility check |
| Flatness | Std < 25-35 | Surface uniformity |

### Decision States

- 🟢 **SAFE TO LAND**: All criteria met, landing approved
- 🟡 **TOO HIGH/TOO CLOSE**: Altitude out of range
- 🟡 **READINGS UNSTABLE**: Sensor data inconsistent
- 🔴 **UNSAFE SURFACE**: Terrain not suitable for landing
- 🔴 **NO LIDAR DATA**: Sensor connection lost

## 🔧 Configuration

Edit the configuration section in the Python files:

```python
# LiDAR Settings
LIDAR_PORT = '/dev/serial0'
LIDAR_BAUDRATE = 115200

# Camera Settings
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FPS = 30

# Safety Parameters
SAFE_DURATION_REQUIRED = 5.0  # Seconds
ALTITUDE_MIN = 30   # cm
ALTITUDE_MAX = 150  # cm
```

## 🧪 Testing

### LiDAR Diagnostics

```bash
python3 lidar_test.py
```

Checks:
- Serial connection
- Data frame parsing
- Signal strength
- Reading accuracy

### Camera Test

```bash
# Check available cameras
ls /dev/video*

# Test camera feed
python3 -c "import cv2; cap = cv2.VideoCapture(0); print('Camera OK' if cap.isOpened() else 'Camera Failed')"
```

## 🔍 Troubleshooting

### LiDAR Issues

**Problem**: No LiDAR data
```bash
# Check serial port
ls -l /dev/serial0

# Verify permissions
sudo usermod -a -G dialout $USER
# Logout and login again
```

**Problem**: Incorrect readings
- Verify wiring (TX↔RX crossover)
- Check 5V power supply
- Ensure no electromagnetic interference

### Camera Issues

**Problem**: Green/purple tint
- System automatically applies MJPG codec fix
- Try different USB port
- Update camera firmware

**Problem**: Low FPS
- Reduce resolution in configuration
- Close other applications
- Check CPU temperature

## 🎓 How It Works

### 1. LiDAR Processing
- Reads 9-byte frames at 100Hz
- Validates checksums and signal strength
- Applies exponential moving average filter
- Calculates reading stability

### 2. Surface Analysis
- Converts frame to grayscale
- Applies Gaussian blur for noise reduction
- Calculates texture variance using Laplacian
- Performs Canny edge detection
- Measures brightness and standard deviation

### 3. Decision Making
- Evaluates 6 safety criteria
- Uses adaptive thresholds based on altitude
- Requires 3/4 surface checks to pass
- Tracks decision consistency for confidence

### 4. Safety Timer (ldsyst.py)
- Monitors continuous safe conditions
- Requires 5 seconds of uninterrupted safety
- Resets on any unsafe detection
- Displays progress bar and countdown

## 🔮 Future Enhancements

- [ ] MAVLink/MAVROS integration for autopilot control
- [ ] GPS coordinate logging
- [ ] Machine learning for terrain classification
- [ ] Multi-camera support for 360° analysis
- [ ] Wind speed sensor integration
- [ ] Obstacle avoidance system
- [ ] Cloud-based telemetry logging

## 📊 Performance

- **Processing Speed**: ~30 FPS
- **LiDAR Update Rate**: 100 Hz
- **Decision Latency**: < 50ms
- **Memory Usage**: ~150 MB
- **CPU Usage**: ~40% (single core)

## 🤝 Contributing

Contributions are welcome! Areas for improvement:
- Algorithm optimization
- Additional sensor support
- UI/UX enhancements
- Documentation improvements

## 📄 License

This project is open source and available for educational and research purposes.

## 👥 Authors

Developed as part of a drone autonomy research project.

## 🙏 Acknowledgments

- OpenCV community for computer vision tools
- TF Mini LiDAR documentation
- Raspberry Pi Foundation

## 📞 Support

For issues or questions:
1. Check the troubleshooting section
2. Review the demo video for expected behavior
3. Test individual components (LiDAR, camera) separately

---

**⚠️ Safety Notice**: This system is for research and development purposes. Always maintain manual override capability and follow local drone regulations.
