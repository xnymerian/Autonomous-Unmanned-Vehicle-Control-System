#include "sensor/SensorManager.h"
#include "utils/Logger.h"

SensorManager::SensorManager() : running_(false) {
}

SensorManager::~SensorManager() {
    stop();
}

bool SensorManager::initialize() {
    // Varsayılan sensörleri oluştur
    if (!lidar_) {
        lidar_ = std::make_unique<LidarSensor>(360, 10.0f);
        lidar_->initialize();
    }
    
    if (ultrasonicSensors_.empty()) {
        // 4 ultrasonik sensör (ön, arka, sol, sağ)
        for (int i = 0; i < 4; ++i) {
            auto sensor = std::make_unique<UltrasonicSensor>(4.0f);
            sensor->initialize();
            ultrasonicSensors_.push_back(std::move(sensor));
        }
    }
    
    if (!imu_) {
        imu_ = std::make_unique<IMUSensor>();
        imu_->initialize();
    }
    
    lastUltrasonicData_.resize(ultrasonicSensors_.size());
    
    LOG_INFO("SensorManager initialized successfully");
    return true;
}

void SensorManager::start() {
    if (running_) {
        return;
    }
    
    running_ = true;
    sensorThread_ = std::thread(&SensorManager::sensorLoop, this);
    LOG_INFO("SensorManager started");
}

void SensorManager::stop() {
    if (running_) {
        running_ = false;
        if (sensorThread_.joinable()) {
            sensorThread_.join();
        }
        LOG_INFO("SensorManager stopped");
    }
}

std::vector<LidarReading> SensorManager::getLidarData() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return lastLidarData_;
}

float SensorManager::getUltrasonicDistance(int sensorId) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (sensorId >= 0 && sensorId < static_cast<int>(lastUltrasonicData_.size())) {
        return lastUltrasonicData_[sensorId];
    }
    return -1.0f;
}

IMUData SensorManager::getIMUData() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return lastIMUData_;
}

void SensorManager::addUltrasonicSensor(std::unique_ptr<UltrasonicSensor> sensor) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    ultrasonicSensors_.push_back(std::move(sensor));
    lastUltrasonicData_.resize(ultrasonicSensors_.size());
}

void SensorManager::setLidarSensor(std::unique_ptr<LidarSensor> lidar) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    lidar_ = std::move(lidar);
}

void SensorManager::setIMUSensor(std::unique_ptr<IMUSensor> imu) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    imu_ = std::move(imu);
}

bool SensorManager::isRunning() const {
    return running_;
}

void SensorManager::sensorLoop() {
    while (running_) {
        updateSensors();
        std::this_thread::sleep_for(std::chrono::milliseconds(50)); // 20 Hz
    }
}

void SensorManager::updateSensors() {
    std::lock_guard<std::mutex> lock(dataMutex_);
    
    // LIDAR güncelle
    if (lidar_) {
        lastLidarData_ = lidar_->scan();
    }
    
    // Ultrasonik sensörleri güncelle
    for (size_t i = 0; i < ultrasonicSensors_.size(); ++i) {
        if (ultrasonicSensors_[i]) {
            lastUltrasonicData_[i] = ultrasonicSensors_[i]->readDistance();
        }
    }
    
    // IMU güncelle
    if (imu_) {
        lastIMUData_ = imu_->read();
    }
}

