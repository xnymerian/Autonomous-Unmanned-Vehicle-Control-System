#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include <mutex>
#include <random>

struct IMUData {
    float accelX, accelY, accelZ;  // m/s²
    float gyroX, gyroY, gyroZ;     // rad/s
    float magX, magY, magZ;         // Gauss
    float temperature;              // Celsius
};

class IMUSensor {
public:
    IMUSensor();
    ~IMUSensor();
    
    bool initialize();
    IMUData read();
    
    // Kalibrasyon
    void calibrate();
    bool isCalibrated() const;
    
private:
    IMUData data_;
    std::mutex dataMutex_;
    std::mt19937 rng_;
    bool calibrated_;
    
    // Kalibrasyon offsetleri
    float accelOffsetX_, accelOffsetY_, accelOffsetZ_;
    float gyroOffsetX_, gyroOffsetY_, gyroOffsetZ_;
    
    void simulateReading();
};

#endif // IMU_SENSOR_H

