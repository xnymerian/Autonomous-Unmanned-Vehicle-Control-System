#include "communication/I2C.h"
#include "utils/Logger.h"
#include <unordered_map>

I2C::I2C(int busNumber)
    : busNumber_(busNumber), isOpen_(false), simulationMode_(true) {
}

I2C::~I2C() {
    close();
}

bool I2C::initialize() {
    if (simulationMode_) {
        isOpen_ = true;
        LOG_INFO("I2C bus " + std::to_string(busNumber_) + " initialized (simulation)");
        return true;
    }
    
    return openBus();
}

void I2C::close() {
    if (isOpen_) {
        if (!simulationMode_) {
            closeBus();
        }
        isOpen_ = false;
        LOG_INFO("I2C bus " + std::to_string(busNumber_) + " closed");
    }
}

bool I2C::writeByte(uint8_t deviceAddress, uint8_t registerAddress, uint8_t data) {
    if (!isOpen_) {
        return false;
    }
    
    std::lock_guard<std::mutex> lock(i2cMutex_);
    
    if (simulationMode_) {
        simulatedDevices_[deviceAddress].registers[registerAddress] = data;
        LOG_DEBUG("I2C Write: Device 0x" + 
                 std::to_string(deviceAddress) + 
                 ", Reg 0x" + std::to_string(registerAddress) + 
                 ", Data 0x" + std::to_string(data));
        return true;
    }
    
    // Gerçek I2C yazma işlemi
    return false;
}

bool I2C::writeBytes(uint8_t deviceAddress, uint8_t registerAddress, 
                     const std::vector<uint8_t>& data) {
    if (!isOpen_) {
        return false;
    }
    
    std::lock_guard<std::mutex> lock(i2cMutex_);
    
    if (simulationMode_) {
        auto& device = simulatedDevices_[deviceAddress];
        for (size_t i = 0; i < data.size(); ++i) {
            device.registers[registerAddress + i] = data[i];
        }
        return true;
    }
    
    return false;
}

uint8_t I2C::readByte(uint8_t deviceAddress, uint8_t registerAddress) {
    if (!isOpen_) {
        return 0;
    }
    
    std::lock_guard<std::mutex> lock(i2cMutex_);
    
    if (simulationMode_) {
        auto it = simulatedDevices_.find(deviceAddress);
        if (it != simulatedDevices_.end()) {
            auto regIt = it->second.registers.find(registerAddress);
            if (regIt != it->second.registers.end()) {
                return regIt->second;
            }
        }
        return 0;
    }
    
    return 0;
}

std::vector<uint8_t> I2C::readBytes(uint8_t deviceAddress, 
                                    uint8_t registerAddress, 
                                    size_t count) {
    std::vector<uint8_t> data;
    
    if (!isOpen_) {
        return data;
    }
    
    std::lock_guard<std::mutex> lock(i2cMutex_);
    
    if (simulationMode_) {
        auto it = simulatedDevices_.find(deviceAddress);
        if (it != simulatedDevices_.end()) {
            for (size_t i = 0; i < count; ++i) {
                auto regIt = it->second.registers.find(registerAddress + i);
                if (regIt != it->second.registers.end()) {
                    data.push_back(regIt->second);
                } else {
                    data.push_back(0);
                }
            }
        } else {
            data.resize(count, 0);
        }
    }
    
    return data;
}

void I2C::setSimulationMode(bool enable) {
    simulationMode_ = enable;
}

void I2C::simulateDeviceResponse(uint8_t deviceAddress, 
                                uint8_t registerAddress,
                                const std::vector<uint8_t>& response) {
    std::lock_guard<std::mutex> lock(i2cMutex_);
    auto& device = simulatedDevices_[deviceAddress];
    for (size_t i = 0; i < response.size(); ++i) {
        device.registers[registerAddress + i] = response[i];
    }
}

bool I2C::openBus() {
    // Gerçek I2C bus açma işlemi
    // Linux'ta: open("/dev/i2c-1", O_RDWR)
    return false;
}

void I2C::closeBus() {
    // Gerçek I2C bus kapatma işlemi
}

