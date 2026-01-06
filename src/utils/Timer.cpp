#include "utils/Timer.h"

Timer::Timer() : running_(false) {
    reset();
}

Timer::~Timer() {
    stop();
}

void Timer::startPeriodicTask(std::function<void()> task, 
                              std::chrono::milliseconds interval) {
    stop();
    running_ = true;
    timerThread_ = std::thread(&Timer::timerLoop, this, task, interval);
}

void Timer::scheduleOnce(std::function<void()> task, 
                        std::chrono::milliseconds delay) {
    std::thread([task, delay]() {
        std::this_thread::sleep_for(delay);
        task();
    }).detach();
}

void Timer::stop() {
    if (running_) {
        running_ = false;
        if (timerThread_.joinable()) {
            timerThread_.join();
        }
    }
}

void Timer::reset() {
    startTime_ = std::chrono::steady_clock::now();
}

double Timer::getElapsedSeconds() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - startTime_);
    return duration.count() / 1000.0;
}

double Timer::getElapsedMilliseconds() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - startTime_);
    return duration.count();
}

void Timer::timerLoop(std::function<void()> task, 
                     std::chrono::milliseconds interval) {
    while (running_) {
        auto start = std::chrono::steady_clock::now();
        task();
        auto end = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            end - start);
        auto sleepTime = interval - elapsed;
        
        if (sleepTime.count() > 0) {
            std::this_thread::sleep_for(sleepTime);
        }
    }
}

