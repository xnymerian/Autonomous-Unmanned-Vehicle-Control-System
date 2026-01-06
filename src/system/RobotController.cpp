#include "system/RobotController.h"
#include "utils/Logger.h"
#include "sensor/LidarSensor.h"
#include "pathfinding/GridMap.h"
#include "ai/DecisionEngine.h"
#include <cmath>
#include <algorithm>
#include <iomanip>

RobotController::RobotController()
    : running_(false), hasTarget_(false),
      targetX_(0.0f), targetY_(0.0f),
      maxSpeed_(1.0f), wheelBase_(0.3f) {
    currentPose_ = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
}

RobotController::~RobotController() {
    stop();
}

bool RobotController::initialize() {
    LOG_INFO("Initializing RobotController...");
    
    // Sensör yöneticisi
    sensorManager_ = std::make_unique<SensorManager>();
    if (!sensorManager_->initialize()) {
        LOG_ERROR("Failed to initialize SensorManager");
        return false;
    }
    
    // Motorlar
    leftMotor_ = std::make_unique<MotorController>(1, maxSpeed_);
    rightMotor_ = std::make_unique<MotorController>(2, maxSpeed_);
    leftMotor_->initialize();
    rightMotor_->initialize();
    
    // Harita ve yol planlama
    map_ = std::make_unique<GridMap>(200, 200, 0.1f); // 20m x 20m harita
    pathPlanner_ = std::make_unique<AStar>(map_.get());
    
    // Karar motoru
    decisionEngine_ = std::make_unique<DecisionEngine>();
    if (!decisionEngine_->initialize()) {
        LOG_ERROR("Failed to initialize DecisionEngine");
        return false;
    }
    
    // Görev zamanlayıcı
    taskScheduler_ = std::make_unique<TaskScheduler>();
    
    // Haberleşme
    uart_ = std::make_unique<UART>("/dev/ttyUSB0", 115200);
    uart_->initialize();
    
    LOG_INFO("RobotController initialized successfully");
    return true;
}

void RobotController::start() {
    if (running_) {
        return;
    }
    
    running_ = true;
    
    // Sensör yöneticisini başlat
    sensorManager_->start();
    
    // Görevleri zamanla
    taskScheduler_->addPeriodicTask("sensor_update", 
                                   [this]() { sensorUpdateTask(); },
                                   std::chrono::milliseconds(50), // 20 Hz
                                   1);
    
    taskScheduler_->addPeriodicTask("control", 
                                   [this]() { controlTask(); },
                                   std::chrono::milliseconds(100), // 10 Hz
                                   2);
    
    taskScheduler_->addPeriodicTask("path_planning", 
                                   [this]() { pathPlanningTask(); },
                                   std::chrono::milliseconds(500), // 2 Hz
                                   3);
    
    taskScheduler_->addPeriodicTask("decision", 
                                   [this]() { decisionTask(); },
                                   std::chrono::milliseconds(100), // 10 Hz
                                   2);
    
    taskScheduler_->addPeriodicTask("motor_update", 
                                   [this]() { motorUpdateTask(); },
                                   std::chrono::milliseconds(20), // 50 Hz
                                   1);
    
    taskScheduler_->start();
    
    LOG_INFO("RobotController started");
}

void RobotController::stop() {
    if (!running_) {
        return;
    }
    
    running_ = false;
    
    // Motorları durdur
    leftMotor_->setSpeed(0.0f);
    rightMotor_->setSpeed(0.0f);
    
    // Sistemleri durdur
    sensorManager_->stop();
    taskScheduler_->stop();
    
    LOG_INFO("RobotController stopped");
}

void RobotController::setTarget(float x, float y) {
    targetX_ = x;
    targetY_ = y;
    hasTarget_ = true;
    LOG_INFO("Target set: (" + std::to_string(x) + ", " + 
            std::to_string(y) + ")");
}

void RobotController::setTargetPose(float x, float y, float theta) {
    setTarget(x, y);
    // Theta hedefi için ek mantık eklenebilir
}

RobotPose RobotController::getCurrentPose() const {
    return currentPose_;
}

bool RobotController::hasReachedTarget() const {
    if (!hasTarget_) {
        return false;
    }
    
    float dx = targetX_ - currentPose_.x;
    float dy = targetY_ - currentPose_.y;
    float distance = std::sqrt(dx * dx + dy * dy);
    
    return distance < 0.2f; // 20 cm tolerans
}

void RobotController::updateMapFromLidar() {
    if (!sensorManager_ || !map_) {
        return;
    }
    
    auto lidarData = sensorManager_->getLidarData();
    for (const auto& reading : lidarData) {
        if (reading.distance < 9.5f && reading.quality > 0.5f) {
            float rad = reading.angle * M_PI / 180.0f;
            float obstacleX = currentPose_.x + reading.distance * std::cos(rad + currentPose_.theta);
            float obstacleY = currentPose_.y + reading.distance * std::sin(rad + currentPose_.theta);
            
            Point gridPos = map_->worldToGrid(obstacleX, obstacleY);
            map_->addObstacle(gridPos.x, gridPos.y, 2); // 2 hücre yarıçap
        }
    }
}

void RobotController::setMaxSpeed(float speed) {
    maxSpeed_ = speed;
    if (leftMotor_) leftMotor_->setSpeed(maxSpeed_);
    if (rightMotor_) rightMotor_->setSpeed(maxSpeed_);
}

void RobotController::setSafetyDistance(float distance) {
    if (decisionEngine_) {
        decisionEngine_->setSafetyDistance(distance);
    }
}

void RobotController::sensorUpdateTask() {
    // Sensör verileri otomatik olarak SensorManager tarafından güncelleniyor
    updateMapFromLidar();
}

void RobotController::controlTask() {
    if (!hasTarget_ || hasReachedTarget()) {
        return;
    }
    
    // Yol planlama ve kontrol mantığı burada
}

void RobotController::pathPlanningTask() {
    if (!hasTarget_ || !map_ || !pathPlanner_) {
        return;
    }
    
    // Yol planlama işlemi
    Point start = map_->worldToGrid(currentPose_.x, currentPose_.y);
    Point goal = map_->worldToGrid(targetX_, targetY_);
    
    std::vector<Point> path = pathPlanner_->findPath(start, goal);
    
    if (!path.empty()) {
        LOG_DEBUG("Path found with " + std::to_string(path.size()) + " waypoints");
    }
}

void RobotController::decisionTask() {
    if (!decisionEngine_ || !sensorManager_) {
        return;
    }
    
    DecisionInput input = prepareDecisionInput();
    DecisionOutput output = decisionEngine_->makeDecision(input);
    
    // Kararı uygula
    if (output.shouldStop) {
        applyDifferentialDrive(0.0f, 0.0f);
    } else {
        applyDifferentialDrive(output.linearVelocity, output.angularVelocity);
    }
}

void RobotController::motorUpdateTask() {
    float dt = 0.02f; // 20ms = 50Hz
    
    if (leftMotor_) {
        leftMotor_->update(dt);
    }
    if (rightMotor_) {
        rightMotor_->update(dt);
    }
    
    // Odometri güncelle
    updateOdometry(dt);
}

void RobotController::updateOdometry(float dt) {
    if (!leftMotor_ || !rightMotor_) {
        return;
    }
    
    float leftSpeed = leftMotor_->getCurrentSpeed();
    float rightSpeed = rightMotor_->getCurrentSpeed();
    
    // Diferansiyel sürüş odometrisi
    float linearVel = (leftSpeed + rightSpeed) / 2.0f;
    float angularVel = (rightSpeed - leftSpeed) / wheelBase_;
    
    currentPose_.velocity = linearVel;
    currentPose_.angularVelocity = angularVel;
    
    // Pozisyon güncelle
    currentPose_.x += linearVel * std::cos(currentPose_.theta) * dt;
    currentPose_.y += linearVel * std::sin(currentPose_.theta) * dt;
    currentPose_.theta += angularVel * dt;
    
    // Theta'yı -π ile π arasına normalize et
    while (currentPose_.theta > M_PI) currentPose_.theta -= 2.0f * M_PI;
    while (currentPose_.theta < -M_PI) currentPose_.theta += 2.0f * M_PI;
}

void RobotController::applyDifferentialDrive(float linearVel, float angularVel) {
    if (!leftMotor_ || !rightMotor_) {
        return;
    }
    
    // Diferansiyel sürüş kinematiği
    float leftVel = linearVel - (angularVel * wheelBase_ / 2.0f);
    float rightVel = linearVel + (angularVel * wheelBase_ / 2.0f);
    
    // Hızları sınırla
    leftVel = std::max(-maxSpeed_, std::min(maxSpeed_, leftVel));
    rightVel = std::max(-maxSpeed_, std::min(maxSpeed_, rightVel));
    
    leftMotor_->setSpeed(leftVel);
    rightMotor_->setSpeed(rightVel);
}

DecisionInput RobotController::prepareDecisionInput() {
    DecisionInput input = {0};
    
    if (!sensorManager_) {
        return input;
    }
    
    // Ultrasonik sensör verileri
    input.frontDistance = sensorManager_->getUltrasonicDistance(0);
    input.leftDistance = sensorManager_->getUltrasonicDistance(1);
    input.rightDistance = sensorManager_->getUltrasonicDistance(2);
    input.backDistance = sensorManager_->getUltrasonicDistance(3);
    
    // LIDAR verileri
    auto lidarData = sensorManager_->getLidarData();
    if (!lidarData.empty()) {
        auto nearest = std::min_element(lidarData.begin(), lidarData.end(),
            [](const LidarReading& a, const LidarReading& b) {
                return a.distance < b.distance;
            });
        if (nearest != lidarData.end()) {
            input.nearestObstacleDistance = nearest->distance;
            input.nearestObstacleAngle = nearest->angle * M_PI / 180.0f;
        }
    }
    
    // Hedef ve pozisyon
    input.targetX = targetX_;
    input.targetY = targetY_;
    input.currentX = currentPose_.x;
    input.currentY = currentPose_.y;
    input.currentHeading = currentPose_.theta;
    
    // Durum
    input.batteryLevel = 100.0f; // Simülasyon
    input.hasPath = hasTarget_;
    
    return input;
}

void RobotController::updatePoseFromIMU() {
    if (!sensorManager_) {
        return;
    }
    
    IMUData imuData = sensorManager_->getIMUData();
    // IMU verilerinden yön güncellemesi yapılabilir
    // (Basitleştirilmiş - gerçek uygulamada daha karmaşık)
}

