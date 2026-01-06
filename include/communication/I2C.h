#ifndef I2C_H
#define I2C_H

#include <cstdint>
#include <vector>
#include <mutex>
#include <unordered_map>
#include <atomic>

class I2C {
public:
    I2C(int busNumber = 1);
    ~I2C();
    
    bool initialize();
    void close();
    
    // Temel I2C işlemleri
    bool writeByte(uint8_t deviceAddress, uint8_t registerAddress, uint8_t data);
    bool writeBytes(uint8_t deviceAddress, uint8_t registerAddress, 
                   const std::vector<uint8_t>& data);
    uint8_t readByte(uint8_t deviceAddress, uint8_t registerAddress);
    std::vector<uint8_t> readBytes(uint8_t deviceAddress, 
                                  uint8_t registerAddress, 
                                  size_t count);
    
    // Durum
    bool isOpen() const { return isOpen_; }
    int getBusNumber() const { return busNumber_; }
    
    // Simülasyon
    void setSimulationMode(bool enable);
    void simulateDeviceResponse(uint8_t deviceAddress, 
                               uint8_t registerAddress,
                               const std::vector<uint8_t>& response);
    
private:
    int busNumber_;
    std::atomic<bool> isOpen_;
    std::mutex i2cMutex_;
    bool simulationMode_;
    
    // Simülasyon için cihaz verileri
    struct DeviceData {
        std::vector<uint8_t> registers;
    };
    std::unordered_map<uint8_t, DeviceData> simulatedDevices_;
    
    bool openBus();
    void closeBus();
};

#endif // I2C_H

