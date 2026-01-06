#include "sensor/LidarSensor.h"
#include <algorithm>
#include <limits>

LidarSensor::LidarSensor(int numPoints, float maxRange) 
    : numPoints_(numPoints), maxRange_(maxRange), rng_(std::random_device{}()) {
}

LidarSensor::~LidarSensor() {
}

bool LidarSensor::initialize() {
    lastScan_.clear();
    lastScan_.reserve(numPoints_);
    return true;
}

std::vector<LidarReading> LidarSensor::scan() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    lastScan_.clear();
    
    float angleStep = 360.0f / numPoints_;
    
    for (int i = 0; i < numPoints_; ++i) {
        float angle = i * angleStep;
        float distance = simulateDistance(angle);
        
        LidarReading reading;
        reading.angle = angle;
        reading.distance = distance;
        reading.quality = (distance < maxRange_ * 0.9f) ? 1.0f : 0.5f;
        
        lastScan_.push_back(reading);
    }
    
    return lastScan_;
}

float LidarSensor::getDistanceAtAngle(float angle) {
    // Açıyı 0-360 aralığına normalize et
    while (angle < 0) angle += 360;
    while (angle >= 360) angle -= 360;
    
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (lastScan_.empty()) {
        scan();
    }
    
    float angleStep = 360.0f / numPoints_;
    int index = static_cast<int>(angle / angleStep) % numPoints_;
    
    return lastScan_[index].distance;
}

LidarReading LidarSensor::findNearestObstacle() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (lastScan_.empty()) {
        scan();
    }
    
    LidarReading nearest;
    nearest.distance = maxRange_;
    nearest.angle = 0;
    nearest.quality = 0;
    
    for (const auto& reading : lastScan_) {
        if (reading.distance < nearest.distance && 
            reading.distance < maxRange_ * 0.95f) {
            nearest = reading;
        }
    }
    
    return nearest;
}

void LidarSensor::setMaxRange(float range) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    maxRange_ = range;
}

void LidarSensor::setNumPoints(int points) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    numPoints_ = points;
}

void LidarSensor::addObstacle(float x, float y, float radius) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    obstacles_.push_back({x, y, radius});
}

void LidarSensor::clearObstacles() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    obstacles_.clear();
}

float LidarSensor::simulateDistance(float angle) {
    // Robotun pozisyonu (0, 0) kabul edilir
    float rad = angle * M_PI / 180.0f;
    float dx = cos(rad);
    float dy = sin(rad);
    
    float minDistance = maxRange_;
    
    // Her engel için kontrol et
    for (const auto& obs : obstacles_) {
        // Işın-çember kesişim kontrolü
        float a = dx * dx + dy * dy;
        float b = 2 * (dx * obs.x + dy * obs.y);
        float c = obs.x * obs.x + obs.y * obs.y - obs.radius * obs.radius;
        
        float discriminant = b * b - 4 * a * c;
        
        if (discriminant >= 0) {
            float t1 = (-b - sqrt(discriminant)) / (2 * a);
            float t2 = (-b + sqrt(discriminant)) / (2 * a);
            
            if (t1 > 0 && t1 < minDistance) {
                minDistance = t1;
            }
            if (t2 > 0 && t2 < minDistance) {
                minDistance = t2;
            }
        }
    }
    
    // Gürültü ekle (gerçekçilik için)
    std::uniform_real_distribution<float> noise(-0.05f, 0.05f);
    minDistance += noise(rng_);
    
    return std::max(0.1f, std::min(minDistance, maxRange_));
}

bool LidarSensor::isPointInObstacle(float x, float y) {
    for (const auto& obs : obstacles_) {
        float dist = sqrt((x - obs.x) * (x - obs.x) + 
                         (y - obs.y) * (y - obs.y));
        if (dist < obs.radius) {
            return true;
        }
    }
    return false;
}

