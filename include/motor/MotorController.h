#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include "PIDController.h"
#include <mutex>
#include <atomic>

enum class MotorDirection {
    FORWARD,
    BACKWARD,
    STOP
};

struct MotorState {
    float currentSpeed;      // m/s
    float targetSpeed;       // m/s
    MotorDirection direction;
    float position;          // Metre cinsinden toplam mesafe
    bool isEnabled;
};

class MotorController {
public:
    MotorController(int motorId, float maxSpeed = 2.0f);
    ~MotorController();
    
    bool initialize();
    
    // Hız kontrolü
    void setSpeed(float speed); // m/s
    void setTargetSpeed(float speed);
    float getCurrentSpeed() const;
    
    // Yön kontrolü
    void setDirection(MotorDirection direction);
    MotorDirection getDirection() const;
    
    // PID kontrolü ile hız ayarlama
    void update(float dt);
    
    // Motor durumu
    MotorState getState() const;
    void enable();
    void disable();
    bool isEnabled() const;
    
    // PID parametrelerini ayarla
    void setPIDParameters(float kp, float ki, float kd);
    
    // Simülasyon için
    void simulatePhysics(float dt);
    
private:
    int motorId_;
    float maxSpeed_;
    MotorState state_;
    PIDController pidController_;
    std::mutex stateMutex_;
    std::atomic<bool> enabled_;
    
    float acceleration_; // m/s²
    float deceleration_; // m/s²
    
    void applySpeed(float speed);
};

#endif // MOTOR_CONTROLLER_H

