#ifndef LIDAR_SENSOR_H
#define LIDAR_SENSOR_H

#include <vector>
#include <cmath>
#include <random>
#include <mutex>

struct LidarReading {
    float angle;      // Derece cinsinden açı
    float distance;   // Metre cinsinden mesafe
    float quality;    // Okuma kalitesi (0-1)
};

class LidarSensor {
public:
    LidarSensor(int numPoints = 360, float maxRange = 10.0f);
    ~LidarSensor();
    
    // Sensörü başlat
    bool initialize();
    
    // Tarama yap ve veri al
    std::vector<LidarReading> scan();
    
    // Belirli bir açıda mesafe ölç
    float getDistanceAtAngle(float angle);
    
    // En yakın engeli bul
    LidarReading findNearestObstacle();
    
    // Sensör parametrelerini ayarla
    void setMaxRange(float range);
    void setNumPoints(int points);
    
    // Simülasyon için: engel ekle/kaldır
    void addObstacle(float x, float y, float radius);
    void clearObstacles();
    
private:
    int numPoints_;
    float maxRange_;
    std::vector<LidarReading> lastScan_;
    std::mutex dataMutex_;
    
    // Simülasyon için engel verileri
    struct Obstacle {
        float x, y, radius;
    };
    std::vector<Obstacle> obstacles_;
    std::mt19937 rng_;
    
    // Simüle edilmiş mesafe hesaplama
    float simulateDistance(float angle);
    bool isPointInObstacle(float x, float y);
};

#endif // LIDAR_SENSOR_H

