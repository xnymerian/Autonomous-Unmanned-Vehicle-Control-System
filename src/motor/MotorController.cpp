#include "motor/MotorController.h"
#include "utils/Logger.h"
#include <algorithm>
#include <cmath>

MotorController::MotorController(int motorId, float maxSpeed)
    : motorId_(motorId), maxSpeed_(maxSpeed), enabled_(false),
      acceleration_(1.0f), deceleration_(1.5f) {
    state_.currentSpeed = 0.0f;
    state_.targetSpeed = 0.0f;
    state_.direction = MotorDirection::STOP;
    state_.position = 0.0f;
    state_.isEnabled = false;
    
    // PID parametreleri (hız kontrolü için)
    pidController_.setParameters(2.0f, 0.5f, 0.1f);
    pidController_.setOutputLimits(-maxSpeed_, maxSpeed_);
}

MotorController::~MotorController() {
    disable();
}

bool MotorController::initialize() {
    enable();
    LOG_INFO("Motor " + std::to_string(motorId_) + " initialized");
    return true;
}

void MotorController::setSpeed(float speed) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    speed = std::max(-maxSpeed_, std::min(maxSpeed_, speed));
    state_.targetSpeed = std::abs(speed);
    
    if (speed > 0.01f) {
        state_.direction = MotorDirection::FORWARD;
    } else if (speed < -0.01f) {
        state_.direction = MotorDirection::BACKWARD;
    } else {
        state_.direction = MotorDirection::STOP;
        state_.targetSpeed = 0.0f;
    }
}

void MotorController::setTargetSpeed(float speed) {
    setSpeed(speed);
}

float MotorController::getCurrentSpeed() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    float speed = state_.currentSpeed;
    if (state_.direction == MotorDirection::BACKWARD) {
        speed = -speed;
    }
    return speed;
}

void MotorController::setDirection(MotorDirection direction) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    state_.direction = direction;
    if (direction == MotorDirection::STOP) {
        state_.targetSpeed = 0.0f;
    }
}

MotorDirection MotorController::getDirection() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return state_.direction;
}

void MotorController::update(float dt) {
    if (!enabled_) {
        return;
    }
    
    std::lock_guard<std::mutex> lock(stateMutex_);
    
    // PID kontrolü ile hız ayarlama
    float currentSpeed = state_.currentSpeed;
    float targetSpeed = state_.targetSpeed;
    
    // PID çıkışı
    float pidOutput = pidController_.compute(targetSpeed, currentSpeed, dt);
    
    // Hızı güncelle
    float newSpeed = currentSpeed + pidOutput * dt;
    newSpeed = std::max(0.0f, std::min(maxSpeed_, newSpeed));
    
    state_.currentSpeed = newSpeed;
    
    // Pozisyonu güncelle
    float distance = state_.currentSpeed * dt;
    if (state_.direction == MotorDirection::BACKWARD) {
        distance = -distance;
    }
    state_.position += distance;
    
    // Simülasyon
    simulatePhysics(dt);
}

MotorState MotorController::getState() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return state_;
}

void MotorController::enable() {
    enabled_ = true;
    std::lock_guard<std::mutex> lock(stateMutex_);
    state_.isEnabled = true;
}

void MotorController::disable() {
    enabled_ = false;
    std::lock_guard<std::mutex> lock(stateMutex_);
    state_.isEnabled = false;
    state_.targetSpeed = 0.0f;
    state_.currentSpeed = 0.0f;
    state_.direction = MotorDirection::STOP;
    pidController_.reset();
}

bool MotorController::isEnabled() const {
    return enabled_;
}

void MotorController::setPIDParameters(float kp, float ki, float kd) {
    pidController_.setParameters(kp, ki, kd);
}

void MotorController::simulatePhysics(float dt) {
    // Fizik simülasyonu: sürtünme, atalet vb.
    if (state_.targetSpeed == 0.0f && state_.currentSpeed > 0.01f) {
        // Yavaşlama
        float friction = deceleration_ * dt;
        state_.currentSpeed = std::max(0.0f, state_.currentSpeed - friction);
    }
}

void MotorController::applySpeed(float speed) {
    state_.currentSpeed = std::max(0.0f, std::min(maxSpeed_, speed));
}

