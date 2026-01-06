#include "communication/UART.h"
#include "utils/Logger.h"
#include <chrono>
#include <algorithm>

UART::UART(const std::string& portName, int baudRate)
    : portName_(portName), baudRate_(baudRate), 
      isOpen_(false), asyncReceiveRunning_(false),
      simulationMode_(true) {
}

UART::~UART() {
    close();
}

bool UART::initialize() {
    // Gerçek uygulamada seri port açılır
    // Burada simülasyon modunda çalışıyoruz
    isOpen_ = true;
    LOG_INFO("UART initialized on port: " + portName_ + 
            " at " + std::to_string(baudRate_) + " baud");
    return true;
}

void UART::close() {
    stopAsyncReceive();
    isOpen_ = false;
    LOG_INFO("UART closed");
}

bool UART::send(const std::vector<uint8_t>& data) {
    if (!isOpen_) {
        return false;
    }
    
    // Simülasyon: veriyi logla
    if (simulationMode_) {
        std::string hexData;
        for (uint8_t byte : data) {
            char hex[4];
            sprintf(hex, "%02X ", byte);
            hexData += hex;
        }
        LOG_DEBUG("UART TX: " + hexData);
    }
    
    return true;
}

bool UART::send(const std::string& data) {
    std::vector<uint8_t> bytes(data.begin(), data.end());
    return send(bytes);
}

std::vector<uint8_t> UART::receive(size_t maxBytes) {
    std::lock_guard<std::mutex> lock(bufferMutex_);
    
    if (receiveBuffer_.empty()) {
        return {};
    }
    
    std::vector<uint8_t> data = receiveBuffer_.front();
    receiveBuffer_.pop();
    
    if (data.size() > maxBytes) {
        data.resize(maxBytes);
    }
    
    return data;
}

std::string UART::receiveString(size_t maxBytes) {
    std::vector<uint8_t> data = receive(maxBytes);
    return std::string(data.begin(), data.end());
}

void UART::startAsyncReceive() {
    if (asyncReceiveRunning_ || !isOpen_) {
        return;
    }
    
    asyncReceiveRunning_ = true;
    receiveThread_ = std::thread(&UART::receiveLoop, this);
    LOG_INFO("UART async receive started");
}

void UART::stopAsyncReceive() {
    if (asyncReceiveRunning_) {
        asyncReceiveRunning_ = false;
        if (receiveThread_.joinable()) {
            receiveThread_.join();
        }
        LOG_INFO("UART async receive stopped");
    }
}

void UART::setReceiveCallback(std::function<void(const std::vector<uint8_t>&)> callback) {
    receiveCallback_ = callback;
}

size_t UART::getAvailableBytes() const {
    std::lock_guard<std::mutex> lock(bufferMutex_);
    size_t total = 0;
    std::queue<std::vector<uint8_t>> tempQueue = receiveBuffer_;
    while (!tempQueue.empty()) {
        total += tempQueue.front().size();
        tempQueue.pop();
    }
    return total;
}

void UART::setSimulationMode(bool enable) {
    simulationMode_ = enable;
}

void UART::simulateReceive(const std::vector<uint8_t>& data) {
    if (simulationMode_) {
        processReceivedData(data);
    }
}

void UART::receiveLoop() {
    while (asyncReceiveRunning_ && isOpen_) {
        // Gerçek uygulamada seri porttan okuma yapılır
        // Simülasyon modunda manuel olarak veri eklenir
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void UART::processReceivedData(const std::vector<uint8_t>& data) {
    {
        std::lock_guard<std::mutex> lock(bufferMutex_);
        receiveBuffer_.push(data);
    }
    
    if (receiveCallback_) {
        receiveCallback_(data);
    }
    
    if (simulationMode_) {
        std::string hexData;
        for (uint8_t byte : data) {
            char hex[4];
            sprintf(hex, "%02X ", byte);
            hexData += hex;
        }
        LOG_DEBUG("UART RX: " + hexData);
    }
}

