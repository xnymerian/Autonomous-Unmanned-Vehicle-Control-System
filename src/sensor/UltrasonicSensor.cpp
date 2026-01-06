#include "sensor/UltrasonicSensor.h"
#include <algorithm>

UltrasonicSensor::UltrasonicSensor(float maxRange) 
    : maxRange_(maxRange), obstacleDistance_(maxRange_), rng_(std::random_device{}()) {
}

UltrasonicSensor::~UltrasonicSensor() {
}

bool UltrasonicSensor::initialize() {
    return true;
}

float UltrasonicSensor::readDistance() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return simulateReading();
}

void UltrasonicSensor::setMaxRange(float range) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    maxRange_ = range;
}

void UltrasonicSensor::setObstacleDistance(float distance) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    obstacleDistance_ = distance;
}

float UltrasonicSensor::simulateReading() {
    // Gürültü ekle
    std::uniform_real_distribution<float> noise(-0.02f, 0.02f);
    float reading = obstacleDistance_ + noise(rng_);
    return std::max(0.02f, std::min(reading, maxRange_));
}

