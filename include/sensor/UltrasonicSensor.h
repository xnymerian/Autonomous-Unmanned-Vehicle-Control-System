#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

#include <mutex>
#include <random>

class UltrasonicSensor {
public:
    UltrasonicSensor(float maxRange = 4.0f);
    ~UltrasonicSensor();
    
    bool initialize();
    float readDistance(); // Metre cinsinden mesafe
    void setMaxRange(float range);
    
    // Simülasyon için
    void setObstacleDistance(float distance);
    
private:
    float maxRange_;
    float obstacleDistance_;
    std::mutex dataMutex_;
    std::mt19937 rng_;
    
    float simulateReading();
};

#endif // ULTRASONIC_SENSOR_H

