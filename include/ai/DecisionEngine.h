#ifndef DECISION_ENGINE_H
#define DECISION_ENGINE_H

#include "StateMachine.h"
#include "NeuralNetwork.h"
#include "sensor/SensorManager.h"
#include "pathfinding/GridMap.h"
#include <vector>
#include <memory>

struct DecisionInput {
    // Sensör verileri
    float frontDistance;
    float leftDistance;
    float rightDistance;
    float backDistance;
    float nearestObstacleDistance;
    float nearestObstacleAngle;
    
    // Hedef bilgisi
    float targetX, targetY;
    float currentX, currentY;
    float currentHeading;
    
    // Durum bilgisi
    float batteryLevel;
    bool hasPath;
};

struct DecisionOutput {
    float linearVelocity;   // m/s
    float angularVelocity;  // rad/s
    bool shouldStop;
    bool shouldAvoid;
    float avoidanceAngle;   // rad
};

class DecisionEngine {
public:
    DecisionEngine();
    ~DecisionEngine();
    
    bool initialize();
    
    // Karar verme
    DecisionOutput makeDecision(const DecisionInput& input);
    
    // Yapay zeka modelleri
    void trainNeuralNetwork(const std::vector<DecisionInput>& inputs,
                           const std::vector<DecisionOutput>& outputs,
                           int epochs = 100);
    
    // Durum makinesi erişimi
    StateMachine& getStateMachine() { return stateMachine_; }
    
    // Parametreler
    void setObstacleThreshold(float threshold) { obstacleThreshold_ = threshold; }
    void setSafetyDistance(float distance) { safetyDistance_ = distance; }
    
private:
    StateMachine stateMachine_;
    std::unique_ptr<NeuralNetwork> neuralNetwork_;
    
    float obstacleThreshold_;  // Engel algılama mesafesi (metre)
    float safetyDistance_;     // Güvenli mesafe (metre)
    
    // Karar verme fonksiyonları
    DecisionOutput decideWithStateMachine(const DecisionInput& input);
    DecisionOutput decideWithNeuralNetwork(const DecisionInput& input);
    DecisionOutput decideWithRuleBased(const DecisionInput& input);
    
    // Yardımcı fonksiyonlar
    bool isObstacleNear(const DecisionInput& input) const;
    float calculateAvoidanceAngle(const DecisionInput& input) const;
    float calculateHeadingToTarget(const DecisionInput& input) const;
    
    // Veri normalizasyonu
    std::vector<float> normalizeInput(const DecisionInput& input) const;
};

#endif // DECISION_ENGINE_H

