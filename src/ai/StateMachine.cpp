#include "ai/StateMachine.h"
#include "utils/Logger.h"
#include <sstream>

StateMachine::StateMachine() : currentState_(RobotState::IDLE) {
}

StateMachine::~StateMachine() {
}

void StateMachine::setState(RobotState newState) {
    if (newState == currentState_) {
        return;
    }
    
    // Çıkış işleyicisini çağır
    auto exitIt = onExitHandlers_.find(currentState_);
    if (exitIt != onExitHandlers_.end()) {
        exitIt->second();
    }
    
    RobotState oldState = currentState_;
    currentState_ = newState;
    
    // Geçiş geçmişine ekle
    std::stringstream ss;
    ss << getStateName(oldState) << " -> " << getStateName(newState);
    transitionHistory_.push_back(ss.str());
    if (transitionHistory_.size() > 100) {
        transitionHistory_.erase(transitionHistory_.begin());
    }
    
    LOG_INFO("State transition: " + ss.str());
    
    // Giriş işleyicisini çağır
    auto enterIt = onEnterHandlers_.find(currentState_);
    if (enterIt != onEnterHandlers_.end()) {
        enterIt->second();
    }
}

void StateMachine::addTransition(RobotState from, RobotState to, 
                                 std::function<bool()> condition,
                                 const std::string& name) {
    StateTransition transition;
    transition.from = from;
    transition.to = to;
    transition.condition = condition;
    transition.name = name.empty() ? 
        (getStateName(from) + "->" + getStateName(to)) : name;
    
    transitions_.push_back(transition);
}

void StateMachine::setOnEnter(RobotState state, std::function<void()> handler) {
    onEnterHandlers_[state] = handler;
}

void StateMachine::setOnExit(RobotState state, std::function<void()> handler) {
    onExitHandlers_[state] = handler;
}

void StateMachine::setOnUpdate(RobotState state, std::function<void()> handler) {
    onUpdateHandlers_[state] = handler;
}

void StateMachine::update() {
    // Mevcut durumun güncelleme işleyicisini çağır
    auto updateIt = onUpdateHandlers_.find(currentState_);
    if (updateIt != onUpdateHandlers_.end()) {
        updateIt->second();
    }
    
    // Geçişleri kontrol et
    checkTransitions();
}

std::string StateMachine::getStateName(RobotState state) const {
    switch (state) {
        case RobotState::IDLE: return "IDLE";
        case RobotState::EXPLORING: return "EXPLORING";
        case RobotState::NAVIGATING: return "NAVIGATING";
        case RobotState::AVOIDING_OBSTACLE: return "AVOIDING_OBSTACLE";
        case RobotState::RETURNING_HOME: return "RETURNING_HOME";
        case RobotState::EMERGENCY_STOP: return "EMERGENCY_STOP";
        case RobotState::CALIBRATING: return "CALIBRATING";
        default: return "UNKNOWN";
    }
}

std::vector<std::string> StateMachine::getTransitionHistory() const {
    return transitionHistory_;
}

void StateMachine::checkTransitions() {
    for (const auto& transition : transitions_) {
        if (transition.from == currentState_ && canTransition(transition)) {
            setState(transition.to);
            break; // Bir seferde bir geçiş
        }
    }
}

bool StateMachine::canTransition(const StateTransition& transition) {
    if (transition.condition) {
        return transition.condition();
    }
    return false;
}

