#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
public:
    PIDController(float kp = 1.0f, float ki = 0.0f, float kd = 0.0f);
    
    // PID parametrelerini ayarla
    void setParameters(float kp, float ki, float kd);
    void setKp(float kp);
    void setKi(float ki);
    void setKd(float kd);
    
    // Limit ayarları
    void setOutputLimits(float min, float max);
    void setIntegralLimit(float limit);
    
    // PID hesaplama
    float compute(float setpoint, float currentValue, float dt);
    float compute(float setpoint, float currentValue);
    
    // Reset
    void reset();
    
    // Durum bilgisi
    float getLastError() const;
    float getIntegral() const;
    
private:
    float kp_, ki_, kd_;
    float integral_;
    float lastError_;
    float lastTime_;
    float outputMin_, outputMax_;
    float integralLimit_;
    bool firstRun_;
    
    float clamp(float value, float min, float max);
};

#endif // PID_CONTROLLER_H

