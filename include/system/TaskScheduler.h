#ifndef TASK_SCHEDULER_H
#define TASK_SCHEDULER_H

#include <functional>
#include <vector>
#include <thread>
#include <atomic>
#include <chrono>
#include <mutex>
#include <queue>
#include <condition_variable>

struct Task {
    std::function<void()> function;
    std::chrono::milliseconds period;
    std::chrono::steady_clock::time_point nextExecution;
    int priority; // Düşük sayı = yüksek öncelik
    bool isPeriodic;
    std::string name;
    
    bool operator<(const Task& other) const {
        if (nextExecution != other.nextExecution) {
            return nextExecution > other.nextExecution; // Min heap için
        }
        return priority > other.priority;
    }
};

class TaskScheduler {
public:
    TaskScheduler();
    ~TaskScheduler();
    
    // Görev ekleme
    void addPeriodicTask(const std::string& name,
                        std::function<void()> task,
                        std::chrono::milliseconds period,
                        int priority = 5);
    
    void addOneShotTask(const std::string& name,
                       std::function<void()> task,
                       std::chrono::milliseconds delay,
                       int priority = 5);
    
    // Görev yönetimi
    void start();
    void stop();
    void removeTask(const std::string& name);
    void clear();
    
    // Durum
    bool isRunning() const { return running_; }
    size_t getTaskCount() const;
    
private:
    std::priority_queue<Task> taskQueue_;
    std::mutex queueMutex_;
    std::condition_variable condition_;
    std::atomic<bool> running_;
    std::thread schedulerThread_;
    
    void schedulerLoop();
    void executeTask(const Task& task);
};

#endif // TASK_SCHEDULER_H

