#include "motor/PIDController.h"
#include <chrono>
#include <algorithm>

PIDController::PIDController(float kp, float ki, float kd)
    : kp_(kp), ki_(ki), kd_(kd),
      integral_(0.0f), lastError_(0.0f),
      outputMin_(-100.0f), outputMax_(100.0f),
      integralLimit_(100.0f), firstRun_(true) {
    lastTime_ = std::chrono::duration<float>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void PIDController::setParameters(float kp, float ki, float kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PIDController::setKp(float kp) {
    kp_ = kp;
}

void PIDController::setKi(float ki) {
    ki_ = ki;
}

void PIDController::setKd(float kd) {
    kd_ = kd;
}

void PIDController::setOutputLimits(float min, float max) {
    outputMin_ = min;
    outputMax_ = max;
}

void PIDController::setIntegralLimit(float limit) {
    integralLimit_ = limit;
}

float PIDController::compute(float setpoint, float currentValue, float dt) {
    float error = setpoint - currentValue;
    
    // Proportional term
    float pTerm = kp_ * error;
    
    // Integral term
    integral_ += error * dt;
    integral_ = clamp(integral_, -integralLimit_, integralLimit_);
    float iTerm = ki_ * integral_;
    
    // Derivative term
    float dTerm = 0.0f;
    if (dt > 0.0f && !firstRun_) {
        dTerm = kd_ * (error - lastError_) / dt;
    }
    
    // Compute output
    float output = pTerm + iTerm + dTerm;
    output = clamp(output, outputMin_, outputMax_);
    
    // Update state
    lastError_ = error;
    firstRun_ = false;
    
    return output;
}

float PIDController::compute(float setpoint, float currentValue) {
    auto now = std::chrono::steady_clock::now();
    float currentTime = std::chrono::duration<float>(
        now.time_since_epoch()).count();
    
    float dt = firstRun_ ? 0.01f : (currentTime - lastTime_);
    lastTime_ = currentTime;
    
    return compute(setpoint, currentValue, dt);
}

void PIDController::reset() {
    integral_ = 0.0f;
    lastError_ = 0.0f;
    firstRun_ = true;
}

float PIDController::getLastError() const {
    return lastError_;
}

float PIDController::getIntegral() const {
    return integral_;
}

float PIDController::clamp(float value, float min, float max) {
    return std::max(min, std::min(max, value));
}

