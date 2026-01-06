#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <string>
#include <functional>
#include <unordered_map>
#include <vector>

enum class RobotState {
    IDLE,
    EXPLORING,
    NAVIGATING,
    AVOIDING_OBSTACLE,
    RETURNING_HOME,
    EMERGENCY_STOP,
    CALIBRATING
};

struct StateTransition {
    RobotState from;
    RobotState to;
    std::function<bool()> condition; // Geçiş koşulu
    std::string name;
};

class StateMachine {
public:
    StateMachine();
    ~StateMachine();
    
    // Durum yönetimi
    RobotState getCurrentState() const { return currentState_; }
    void setState(RobotState newState);
    
    // Geçiş tanımlama
    void addTransition(RobotState from, RobotState to, 
                      std::function<bool()> condition,
                      const std::string& name = "");
    
    // Durum işleyicileri
    void setOnEnter(RobotState state, std::function<void()> handler);
    void setOnExit(RobotState state, std::function<void()> handler);
    void setOnUpdate(RobotState state, std::function<void()> handler);
    
    // Durum makinesini güncelle
    void update();
    
    // Durum isimleri
    std::string getStateName(RobotState state) const;
    
    // Geçiş geçmişi
    std::vector<std::string> getTransitionHistory() const;
    
private:
    RobotState currentState_;
    std::vector<StateTransition> transitions_;
    std::unordered_map<RobotState, std::function<void()>> onEnterHandlers_;
    std::unordered_map<RobotState, std::function<void()>> onExitHandlers_;
    std::unordered_map<RobotState, std::function<void()>> onUpdateHandlers_;
    std::vector<std::string> transitionHistory_;
    
    void checkTransitions();
    bool canTransition(const StateTransition& transition);
};

#endif // STATE_MACHINE_H

