#ifndef TIMER_H
#define TIMER_H

#include <chrono>
#include <functional>
#include <thread>
#include <atomic>
#include <memory>

class Timer {
public:
    Timer();
    ~Timer();
    
    // Periyodik görev başlat
    void startPeriodicTask(std::function<void()> task, 
                          std::chrono::milliseconds interval);
    
    // Tek seferlik görev zamanla
    void scheduleOnce(std::function<void()> task, 
                     std::chrono::milliseconds delay);
    
    // Timer'ı durdur
    void stop();
    
    // Zaman ölçümü için
    void reset();
    double getElapsedSeconds() const;
    double getElapsedMilliseconds() const;
    
private:
    std::atomic<bool> running_;
    std::thread timerThread_;
    std::chrono::steady_clock::time_point startTime_;
    
    void timerLoop(std::function<void()> task, 
                   std::chrono::milliseconds interval);
};

#endif // TIMER_H

