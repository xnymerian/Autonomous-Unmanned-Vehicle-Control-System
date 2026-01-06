#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include "LidarSensor.h"
#include "UltrasonicSensor.h"
#include "IMUSensor.h"
#include <vector>
#include <memory>
#include <thread>
#include <atomic>
#include <chrono>

class SensorManager {
public:
    SensorManager();
    ~SensorManager();
    
    bool initialize();
    void start();
    void stop();
    
    // Sensör verilerine erişim
    std::vector<LidarReading> getLidarData();
    float getUltrasonicDistance(int sensorId = 0);
    IMUData getIMUData();
    
    // Sensör yönetimi
    void addUltrasonicSensor(std::unique_ptr<UltrasonicSensor> sensor);
    void setLidarSensor(std::unique_ptr<LidarSensor> lidar);
    void setIMUSensor(std::unique_ptr<IMUSensor> imu);
    
    // Durum kontrolü
    bool isRunning() const;
    
private:
    std::unique_ptr<LidarSensor> lidar_;
    std::vector<std::unique_ptr<UltrasonicSensor>> ultrasonicSensors_;
    std::unique_ptr<IMUSensor> imu_;
    
    std::atomic<bool> running_;
    std::thread sensorThread_;
    
    std::vector<LidarReading> lastLidarData_;
    std::vector<float> lastUltrasonicData_;
    IMUData lastIMUData_;
    
    std::mutex dataMutex_;
    
    void sensorLoop();
    void updateSensors();
};

#endif // SENSOR_MANAGER_H

