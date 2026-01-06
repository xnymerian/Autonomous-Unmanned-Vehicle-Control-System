#include "system/RobotController.h"
#include "utils/Logger.h"
#include "pathfinding/GridMap.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <signal.h>
#include <iomanip>
#include <cmath>

std::atomic<bool> g_running(true);

void signalHandler(int signal) {
    if (signal == SIGINT || signal == SIGTERM) {
        g_running = false;
        std::cout << "\nShutdown signal received...\n";
    }
}

int main(int argc, char* argv[]) {
    // Signal handlers
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);
    
    // Logger configuration
    Logger::getInstance().setLogFile("robot_system.log");
    Logger::getInstance().setLogLevel(LogLevel::INFO);
    
    LOG_INFO("========================================");
    LOG_INFO("Autonomous Robot Control System Starting");
    LOG_INFO("========================================");
    
    // Create robot controller
    RobotController robot;
    
    if (!robot.initialize()) {
        LOG_CRITICAL("Failed to initialize robot!");
        return 1;
    }
    
    // Add obstacles for simulation
    auto* lidar = robot.getMap();
    if (lidar) {
        // Example obstacles
        lidar->addObstacle(50, 50, 5);
        lidar->addObstacle(100, 80, 8);
        lidar->addRectangleObstacle(30, 30, 40, 35);
    }
    
    // Start robot
    robot.start();
    
    // Set target
    robot.setTarget(5.0f, 5.0f);
    
    LOG_INFO("Robot system running. Press Ctrl+C to exit.");
    
    // Main loop
    while (g_running && robot.isRunning()) {
        // Print status information
        RobotPose pose = robot.getCurrentPose();
        
        std::cout << "\rPosition: (" 
                  << std::fixed << std::setprecision(2) 
                  << pose.x << ", " << pose.y << ") "
                  << "Heading: " << pose.theta * 180.0f / M_PI << "° "
                  << "Velocity: " << pose.velocity << " m/s"
                  << std::flush;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // Check if target reached
        if (robot.hasReachedTarget()) {
            LOG_INFO("Target reached!");
            robot.setTarget(pose.x + 2.0f, pose.y + 2.0f);
        }
    }
    
    std::cout << "\n";
    LOG_INFO("Shutting down robot system...");
    
    // Stop robot
    robot.stop();
    
    LOG_INFO("Robot system shut down.");
    return 0;
}

