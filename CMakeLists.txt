cmake_minimum_required(VERSION 3.15)
project(AutonomousRobotSystem VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Derleyici bayrakları
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -O2")

# Include dizinleri
include_directories(${CMAKE_SOURCE_DIR}/include)

# Kaynak dosyalar
set(SOURCES
    src/main.cpp
    src/sensor/LidarSensor.cpp
    src/sensor/UltrasonicSensor.cpp
    src/sensor/IMUSensor.cpp
    src/sensor/SensorManager.cpp
    src/motor/MotorController.cpp
    src/motor/PIDController.cpp
    src/pathfinding/AStar.cpp
    src/pathfinding/GridMap.cpp
    src/ai/DecisionEngine.cpp
    src/ai/NeuralNetwork.cpp
    src/ai/StateMachine.cpp
    src/communication/UART.cpp
    src/communication/I2C.cpp
    src/utils/Logger.cpp
    src/utils/Timer.cpp
    src/system/RobotController.cpp
    src/system/TaskScheduler.cpp
)

# Header dosyalar
set(HEADERS
    include/sensor/LidarSensor.h
    include/sensor/UltrasonicSensor.h
    include/sensor/IMUSensor.h
    include/sensor/SensorManager.h
    include/motor/MotorController.h
    include/motor/PIDController.h
    include/pathfinding/AStar.h
    include/pathfinding/GridMap.h
    include/ai/DecisionEngine.h
    include/ai/NeuralNetwork.h
    include/ai/StateMachine.h
    include/communication/UART.h
    include/communication/I2C.h
    include/utils/Logger.h
    include/utils/Timer.h
    include/system/RobotController.h
    include/system/TaskScheduler.h
)

# Executable
add_executable(${PROJECT_NAME} ${SOURCES} ${HEADERS})

# Test modu (opsiyonel)
option(BUILD_TESTS "Build test suite" OFF)
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

