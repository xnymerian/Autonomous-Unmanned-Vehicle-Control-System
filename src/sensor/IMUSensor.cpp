#include "sensor/IMUSensor.h"
#include <cmath>

IMUSensor::IMUSensor() 
    : rng_(std::random_device{}()), calibrated_(false),
      accelOffsetX_(0), accelOffsetY_(0), accelOffsetZ_(0),
      gyroOffsetX_(0), gyroOffsetY_(0), gyroOffsetZ_(0) {
    data_ = {0, 0, 0, 0, 0, 0, 0, 0, 0, 25.0f};
}

IMUSensor::~IMUSensor() {
}

bool IMUSensor::initialize() {
    calibrate();
    return true;
}

IMUData IMUSensor::read() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    simulateReading();
    return data_;
}

void IMUSensor::calibrate() {
    // Basit kalibrasyon: offset hesaplama
    const int samples = 100;
    float sumAccelX = 0, sumAccelY = 0, sumAccelZ = 0;
    float sumGyroX = 0, sumGyroY = 0, sumGyroZ = 0;
    
    for (int i = 0; i < samples; ++i) {
        simulateReading();
        sumAccelX += data_.accelX;
        sumAccelY += data_.accelY;
        sumAccelZ += data_.accelZ - 9.81f; // Yerçekimi offseti
        sumGyroX += data_.gyroX;
        sumGyroY += data_.gyroY;
        sumGyroZ += data_.gyroZ;
    }
    
    accelOffsetX_ = sumAccelX / samples;
    accelOffsetY_ = sumAccelY / samples;
    accelOffsetZ_ = sumAccelZ / samples;
    gyroOffsetX_ = sumGyroX / samples;
    gyroOffsetY_ = sumGyroY / samples;
    gyroOffsetZ_ = sumGyroZ / samples;
    
    calibrated_ = true;
}

bool IMUSensor::isCalibrated() const {
    return calibrated_;
}

void IMUSensor::simulateReading() {
    // Basit simülasyon: hafif gürültü ile statik değerler
    std::uniform_real_distribution<float> accelNoise(-0.1f, 0.1f);
    std::uniform_real_distribution<float> gyroNoise(-0.01f, 0.01f);
    std::uniform_real_distribution<float> magNoise(-0.01f, 0.01f);
    std::uniform_real_distribution<float> tempNoise(-0.5f, 0.5f);
    
    data_.accelX = accelNoise(rng_) - accelOffsetX_;
    data_.accelY = accelNoise(rng_) - accelOffsetY_;
    data_.accelZ = 9.81f + accelNoise(rng_) - accelOffsetZ_;
    
    data_.gyroX = gyroNoise(rng_) - gyroOffsetX_;
    data_.gyroY = gyroNoise(rng_) - gyroOffsetY_;
    data_.gyroZ = gyroNoise(rng_) - gyroOffsetZ_;
    
    data_.magX = 0.2f + magNoise(rng_);
    data_.magY = 0.0f + magNoise(rng_);
    data_.magZ = 0.4f + magNoise(rng_);
    
    data_.temperature = 25.0f + tempNoise(rng_);
}

