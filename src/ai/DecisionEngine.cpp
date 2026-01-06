#include "ai/DecisionEngine.h"
#include "utils/Logger.h"
#include <cmath>
#include <algorithm>

DecisionEngine::DecisionEngine() 
    : obstacleThreshold_(1.5f), safetyDistance_(0.5f) {
}

DecisionEngine::~DecisionEngine() {
}

bool DecisionEngine::initialize() {
    // Sinir ağı oluştur: 12 giriş, 8 gizli, 5 çıkış
    neuralNetwork_ = std::make_unique<NeuralNetwork>(
        std::vector<int>{12, 8, 5});
    neuralNetwork_->randomizeWeights();
    
    // Durum makinesi geçişlerini tanımla
    stateMachine_.addTransition(
        RobotState::IDLE, RobotState::EXPLORING,
        []() { return true; }, "Start Exploring");
    
    stateMachine_.addTransition(
        RobotState::EXPLORING, RobotState::AVOIDING_OBSTACLE,
        [this]() { 
            // Bu gerçek uygulamada sensör verilerine göre belirlenir
            return false; 
        }, "Obstacle Detected");
    
    stateMachine_.addTransition(
        RobotState::AVOIDING_OBSTACLE, RobotState::EXPLORING,
        [this]() { return false; }, "Obstacle Cleared");
    
    stateMachine_.addTransition(
        RobotState::EXPLORING, RobotState::NAVIGATING,
        []() { return false; }, "Path Found");
    
    stateMachine_.addTransition(
        RobotState::NAVIGATING, RobotState::AVOIDING_OBSTACLE,
        []() { return false; }, "Obstacle in Path");
    
    LOG_INFO("DecisionEngine initialized");
    return true;
}

DecisionOutput DecisionEngine::makeDecision(const DecisionInput& input) {
    // Durum makinesi tabanlı karar verme (birincil)
    DecisionOutput output = decideWithStateMachine(input);
    
    // Kural tabanlı kontrol (güvenlik için)
    DecisionOutput ruleBased = decideWithRuleBased(input);
    
    // Güvenlik öncelikli: eğer kural tabanlı sistem dur diyorsa, dur
    if (ruleBased.shouldStop) {
        output.shouldStop = true;
        output.linearVelocity = 0.0f;
        output.angularVelocity = 0.0f;
    }
    
    return output;
}

DecisionOutput DecisionEngine::decideWithStateMachine(const DecisionInput& input) {
    DecisionOutput output = {0.0f, 0.0f, false, false, 0.0f};
    
    RobotState currentState = stateMachine_.getCurrentState();
    
    switch (currentState) {
        case RobotState::IDLE:
            output.shouldStop = true;
            break;
            
        case RobotState::EXPLORING:
            output.linearVelocity = 0.5f;
            if (isObstacleNear(input)) {
                output.shouldAvoid = true;
                output.avoidanceAngle = calculateAvoidanceAngle(input);
                output.angularVelocity = output.avoidanceAngle * 0.5f;
            } else {
                output.angularVelocity = 0.2f; // Hafif dönüş
            }
            break;
            
        case RobotState::NAVIGATING:
            output.linearVelocity = 0.8f;
            float headingError = calculateHeadingToTarget(input);
            output.angularVelocity = headingError * 0.8f;
            break;
            
        case RobotState::AVOIDING_OBSTACLE:
            output.linearVelocity = 0.3f;
            output.shouldAvoid = true;
            output.avoidanceAngle = calculateAvoidanceAngle(input);
            output.angularVelocity = output.avoidanceAngle * 1.0f;
            break;
            
        case RobotState::EMERGENCY_STOP:
            output.shouldStop = true;
            output.linearVelocity = 0.0f;
            output.angularVelocity = 0.0f;
            break;
            
        default:
            output.shouldStop = true;
            break;
    }
    
    return output;
}

DecisionOutput DecisionEngine::decideWithNeuralNetwork(const DecisionInput& input) {
    DecisionOutput output = {0.0f, 0.0f, false, false, 0.0f};
    
    if (!neuralNetwork_) {
        return output;
    }
    
    std::vector<float> normalizedInput = normalizeInput(input);
    std::vector<float> nnOutput = neuralNetwork_->feedForward(normalizedInput);
    
    if (nnOutput.size() >= 5) {
        output.linearVelocity = nnOutput[0] * 2.0f; // 0-2 m/s
        output.angularVelocity = (nnOutput[1] - 0.5f) * 2.0f; // -1 to 1 rad/s
        output.shouldStop = nnOutput[2] > 0.5f;
        output.shouldAvoid = nnOutput[3] > 0.5f;
        output.avoidanceAngle = (nnOutput[4] - 0.5f) * M_PI; // -π to π
    }
    
    return output;
}

DecisionOutput DecisionEngine::decideWithRuleBased(const DecisionInput& input) {
    DecisionOutput output = {0.0f, 0.0f, false, false, 0.0f};
    
    // Güvenlik kuralları
    if (input.frontDistance < safetyDistance_) {
        output.shouldStop = true;
        output.shouldAvoid = true;
        output.avoidanceAngle = calculateAvoidanceAngle(input);
        return output;
    }
    
    if (input.nearestObstacleDistance < obstacleThreshold_) {
        output.shouldAvoid = true;
        output.avoidanceAngle = calculateAvoidanceAngle(input);
        output.linearVelocity = 0.3f;
        output.angularVelocity = output.avoidanceAngle * 0.8f;
    } else {
        output.linearVelocity = 0.8f;
    }
    
    return output;
}

bool DecisionEngine::isObstacleNear(const DecisionInput& input) const {
    return input.nearestObstacleDistance < obstacleThreshold_;
}

float DecisionEngine::calculateAvoidanceAngle(const DecisionInput& input) const {
    // En iyi kaçınma açısını hesapla
    float leftClear = input.leftDistance;
    float rightClear = input.rightDistance;
    
    if (leftClear > rightClear) {
        return M_PI / 4.0f; // Sola dön
    } else {
        return -M_PI / 4.0f; // Sağa dön
    }
}

float DecisionEngine::calculateHeadingToTarget(const DecisionInput& input) const {
    float dx = input.targetX - input.currentX;
    float dy = input.targetY - input.currentY;
    
    float targetHeading = std::atan2(dy, dx);
    float headingError = targetHeading - input.currentHeading;
    
    // Açıyı -π ile π arasına normalize et
    while (headingError > M_PI) headingError -= 2.0f * M_PI;
    while (headingError < -M_PI) headingError += 2.0f * M_PI;
    
    return headingError;
}

std::vector<float> DecisionEngine::normalizeInput(const DecisionInput& input) const {
    std::vector<float> normalized;
    
    // Mesafeleri normalize et (0-10m -> 0-1)
    normalized.push_back(std::min(1.0f, input.frontDistance / 10.0f));
    normalized.push_back(std::min(1.0f, input.leftDistance / 10.0f));
    normalized.push_back(std::min(1.0f, input.rightDistance / 10.0f));
    normalized.push_back(std::min(1.0f, input.backDistance / 10.0f));
    normalized.push_back(std::min(1.0f, input.nearestObstacleDistance / 10.0f));
    normalized.push_back(input.nearestObstacleAngle / (2.0f * M_PI)); // -1 to 1
    
    // Pozisyon bilgisi (normalize)
    normalized.push_back(input.targetX / 50.0f);
    normalized.push_back(input.targetY / 50.0f);
    normalized.push_back(input.currentX / 50.0f);
    normalized.push_back(input.currentY / 50.0f);
    normalized.push_back(input.currentHeading / (2.0f * M_PI));
    normalized.push_back(input.batteryLevel / 100.0f);
    
    return normalized;
}

void DecisionEngine::trainNeuralNetwork(const std::vector<DecisionInput>& inputs,
                                       const std::vector<DecisionOutput>& outputs,
                                       int epochs) {
    if (!neuralNetwork_ || inputs.size() != outputs.size()) {
        return;
    }
    
    LOG_INFO("Training neural network with " + std::to_string(inputs.size()) + 
             " samples for " + std::to_string(epochs) + " epochs");
    
    for (int epoch = 0; epoch < epochs; ++epoch) {
        float totalError = 0.0f;
        
        for (size_t i = 0; i < inputs.size(); ++i) {
            std::vector<float> normalizedInput = normalizeInput(inputs[i]);
            std::vector<float> nnOutput = neuralNetwork_->feedForward(normalizedInput);
            
            // Hedef çıkış
            std::vector<float> target = {
                outputs[i].linearVelocity / 2.0f,
                (outputs[i].angularVelocity + 1.0f) / 2.0f,
                outputs[i].shouldStop ? 1.0f : 0.0f,
                outputs[i].shouldAvoid ? 1.0f : 0.0f,
                (outputs[i].avoidanceAngle / M_PI + 1.0f) / 2.0f
            };
            
            totalError += neuralNetwork_->calculateError(target, nnOutput);
            neuralNetwork_->backPropagate(target, 0.1f);
        }
        
        if (epoch % 10 == 0) {
            LOG_INFO("Epoch " + std::to_string(epoch) + 
                    ", Average Error: " + std::to_string(totalError / inputs.size()));
        }
    }
    
    LOG_INFO("Neural network training completed");
}

