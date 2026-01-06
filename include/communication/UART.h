#ifndef UART_H
#define UART_H

#include <string>
#include <vector>
#include <queue>
#include <mutex>
#include <thread>
#include <atomic>
#include <functional>

class UART {
public:
    UART(const std::string& portName, int baudRate = 9600);
    ~UART();
    
    bool initialize();
    void close();
    
    // Veri gönderme/alma
    bool send(const std::vector<uint8_t>& data);
    bool send(const std::string& data);
    std::vector<uint8_t> receive(size_t maxBytes = 256);
    std::string receiveString(size_t maxBytes = 256);
    
    // Asenkron işlemler
    void startAsyncReceive();
    void stopAsyncReceive();
    void setReceiveCallback(std::function<void(const std::vector<uint8_t>&)> callback);
    
    // Durum
    bool isOpen() const { return isOpen_; }
    int getBaudRate() const { return baudRate_; }
    size_t getAvailableBytes() const;
    
    // Simülasyon modu
    void setSimulationMode(bool enable);
    void simulateReceive(const std::vector<uint8_t>& data);
    
private:
    std::string portName_;
    int baudRate_;
    std::atomic<bool> isOpen_;
    std::atomic<bool> asyncReceiveRunning_;
    
    std::queue<std::vector<uint8_t>> receiveBuffer_;
    std::mutex bufferMutex_;
    
    std::thread receiveThread_;
    std::function<void(const std::vector<uint8_t>&)> receiveCallback_;
    
    bool simulationMode_;
    
    void receiveLoop();
    void processReceivedData(const std::vector<uint8_t>& data);
};

#endif // UART_H

