# Autonomous Robot Control System

A comprehensive autonomous robot control system developed in C++ for robotics and embedded systems. This project combines artificial intelligence and systems engineering techniques to create a fully functional robot control platform.

## Features

### Sensor Management
- **LIDAR Sensor**: 360° scanning, obstacle detection, and distance measurement
- **Ultrasonic Sensors**: Multi-sensor support (front, back, left, right)
- **IMU Sensor**: Accelerometer, gyroscope, and magnetometer data
- **Sensor Manager**: Centralized sensor data collection and management

### Motor Control
- **PID Controller**: Precise speed and position control
- **Differential Drive**: Two-motor robot control
- **Real-time Motor Update**: 50 Hz update rate

### Path Planning
- **A* Algorithm**: Optimal path finding
- **Grid Map**: Dynamic map management
- **Obstacle Avoidance**: Real-time obstacle detection and avoidance

### Artificial Intelligence
- **State Machine**: Robot state management (IDLE, EXPLORING, NAVIGATING, etc.)
- **Neural Network**: Multi-layer artificial neural network for decision making
- **Decision Engine**: Hybrid decision-making system (state machine + neural network + rule-based)

### Systems Engineering
- **Task Scheduler**: Priority-based, real-time task management
- **Communication Modules**: UART and I2C protocol support
- **Logger System**: Comprehensive logging and error tracking
- **Odometry**: Position tracking and estimation



## Building

### Requirements
- C++17 compatible compiler (GCC 7+, Clang 5+, MSVC 2017+)
- CMake 3.15 or higher
- Make or Ninja




## Technical Details

### PID Controller
- **Proportional (P)**: Instant error correction
- **Integral (I)**: Eliminates accumulated error
- **Derivative (D)**: Controls rate of change

### A* Algorithm
- **Heuristic**: Euclidean distance
- **Cost**: Diagonal movements are more expensive (√2)
- **Optimization**: Efficient search with priority queue

### Neural Network
- **Architecture**: 12-8-5 (input-hidden-output)
- **Activation**: Sigmoid function
- **Training**: Backpropagation

### Task Scheduler
- **Priority System**: Lower number = higher priority
- **Periodic Tasks**: Run at fixed intervals
- **One-shot Tasks**: Run after specified delay


Logs are written to both console and `robot_system.log` file.



## Future Features

- [ ] ROS (Robot Operating System) integration
- [ ] SLAM (Simultaneous Localization and Mapping) algorithm
- [ ] Camera and image processing support
- [ ] Wireless communication (WiFi, Bluetooth)
- [ ] Web interface for remote control
- [ ] Data logging and analysis tools
- [ ] Real-time visualization


