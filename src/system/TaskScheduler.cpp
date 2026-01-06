#include "system/TaskScheduler.h"
#include "utils/Logger.h"
#include <algorithm>

TaskScheduler::TaskScheduler() : running_(false) {
}

TaskScheduler::~TaskScheduler() {
    stop();
}

void TaskScheduler::addPeriodicTask(const std::string& name,
                                   std::function<void()> task,
                                   std::chrono::milliseconds period,
                                   int priority) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    
    Task newTask;
    newTask.name = name;
    newTask.function = task;
    newTask.period = period;
    newTask.priority = priority;
    newTask.isPeriodic = true;
    newTask.nextExecution = std::chrono::steady_clock::now() + period;
    
    taskQueue_.push(newTask);
    LOG_INFO("Periodic task added: " + name + " (period: " + 
            std::to_string(period.count()) + "ms)");
    
    condition_.notify_one();
}

void TaskScheduler::addOneShotTask(const std::string& name,
                                  std::function<void()> task,
                                  std::chrono::milliseconds delay,
                                  int priority) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    
    Task newTask;
    newTask.name = name;
    newTask.function = task;
    newTask.period = std::chrono::milliseconds(0);
    newTask.priority = priority;
    newTask.isPeriodic = false;
    newTask.nextExecution = std::chrono::steady_clock::now() + delay;
    
    taskQueue_.push(newTask);
    LOG_INFO("One-shot task added: " + name + " (delay: " + 
            std::to_string(delay.count()) + "ms)");
    
    condition_.notify_one();
}

void TaskScheduler::start() {
    if (running_) {
        return;
    }
    
    running_ = true;
    schedulerThread_ = std::thread(&TaskScheduler::schedulerLoop, this);
    LOG_INFO("TaskScheduler started");
}

void TaskScheduler::stop() {
    if (running_) {
        running_ = false;
        condition_.notify_all();
        if (schedulerThread_.joinable()) {
            schedulerThread_.join();
        }
        LOG_INFO("TaskScheduler stopped");
    }
}

void TaskScheduler::removeTask(const std::string& name) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    
    // Priority queue'yu yeniden oluştur (silme işlemi için)
    std::priority_queue<Task> newQueue;
    bool removed = false;
    
    while (!taskQueue_.empty()) {
        Task task = taskQueue_.top();
        taskQueue_.pop();
        if (task.name != name) {
            newQueue.push(task);
        } else {
            removed = true;
        }
    }
    
    taskQueue_ = newQueue;
    
    if (removed) {
        LOG_INFO("Task removed: " + name);
    }
}

void TaskScheduler::clear() {
    std::lock_guard<std::mutex> lock(queueMutex_);
    while (!taskQueue_.empty()) {
        taskQueue_.pop();
    }
    LOG_INFO("All tasks cleared");
}

size_t TaskScheduler::getTaskCount() const {
    std::lock_guard<std::mutex> lock(queueMutex_);
    return taskQueue_.size();
}

void TaskScheduler::schedulerLoop() {
    while (running_) {
        std::unique_lock<std::mutex> lock(queueMutex_);
        
        if (taskQueue_.empty()) {
            condition_.wait(lock, [this] { return !running_ || !taskQueue_.empty(); });
            continue;
        }
        
        Task nextTask = taskQueue_.top();
        auto now = std::chrono::steady_clock::now();
        
        if (nextTask.nextExecution <= now) {
            taskQueue_.pop();
            lock.unlock();
            
            // Görevi çalıştır
            executeTask(nextTask);
            
            // Periyodik görevleri tekrar ekle
            if (nextTask.isPeriodic) {
                lock.lock();
                nextTask.nextExecution = now + nextTask.period;
                taskQueue_.push(nextTask);
                lock.unlock();
            }
        } else {
            // Bir sonraki görevin zamanına kadar bekle
            condition_.wait_until(lock, nextTask.nextExecution, 
                                [this] { return !running_; });
        }
    }
}

void TaskScheduler::executeTask(const Task& task) {
    try {
        task.function();
    } catch (const std::exception& e) {
        LOG_ERROR("Task execution error in " + task.name + ": " + e.what());
    } catch (...) {
        LOG_ERROR("Unknown error in task: " + task.name);
    }
}

