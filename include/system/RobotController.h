#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include "sensor/SensorManager.h"
#include "motor/MotorController.h"
#include "pathfinding/AStar.h"
#include "pathfinding/GridMap.h"
#include "ai/DecisionEngine.h"
#include "system/TaskScheduler.h"
#include "communication/UART.h"
#include <memory>
#include <atomic>

struct RobotPose {
    float x, y;        // Pozisyon (metre)
    float theta;       // Yön (radyan)
    float velocity;    // Hız (m/s)
    float angularVelocity; // Açısal hız (rad/s)
};

class RobotController {
public:
    RobotController();
    ~RobotController();
    
    bool initialize();
    void start();
    void stop();
    
    // Robot kontrolü
    void setTarget(float x, float y);
    void setTargetPose(float x, float y, float theta);
    RobotPose getCurrentPose() const;
    
    // Durum bilgisi
    bool isRunning() const { return running_; }
    bool hasReachedTarget() const;
    
    // Harita yönetimi
    void updateMapFromLidar();
    GridMap* getMap() { return map_.get(); }
    
    // Parametreler
    void setMaxSpeed(float speed);
    void setSafetyDistance(float distance);
    
private:
    std::unique_ptr<SensorManager> sensorManager_;
    std::unique_ptr<MotorController> leftMotor_;
    std::unique_ptr<MotorController> rightMotor_;
    std::unique_ptr<GridMap> map_;
    std::unique_ptr<AStar> pathPlanner_;
    std::unique_ptr<DecisionEngine> decisionEngine_;
    std::unique_ptr<TaskScheduler> taskScheduler_;
    std::unique_ptr<UART> uart_;
    
    RobotPose currentPose_;
    float targetX_, targetY_;
    std::atomic<bool> running_;
    std::atomic<bool> hasTarget_;
    
    float maxSpeed_;
    float wheelBase_; // Tekerlekler arası mesafe (metre)
    
    // Görev fonksiyonları
    void sensorUpdateTask();
    void controlTask();
    void pathPlanningTask();
    void decisionTask();
    void motorUpdateTask();
    
    // Yardımcı fonksiyonlar
    void updateOdometry(float dt);
    void applyDifferentialDrive(float linearVel, float angularVel);
    DecisionInput prepareDecisionInput();
    void updatePoseFromIMU();
};

#endif // ROBOT_CONTROLLER_H

