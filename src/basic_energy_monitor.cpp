#include "basic_energy_monitor.h"

#include <esp_log.h>

static constexpr float CurrentLsbMa = 25e-3f;
static constexpr uint8_t Addresses[] = {0x40, 0x41, 0x44, 0x45};
static constexpr uint16_t Ina226DieId = 0x2260;
static constexpr const char* LogTag = EnergyMonitorSensor::LogTag;

BasicEnergyMonitor::BasicEnergyMonitor(uint8_t address, TwoWire& wire)
    : _wire(wire),
      _sensor(address, &wire) {}

static bool isIna226(INA226& sensor) {
    if (sensor.begin()) {
        const uint16_t dieId = sensor.getDieID();
        if (dieId == Ina226DieId) {
            return true;
        } else {
            ESP_LOGW(LogTag, "Device at address 0x%02X is not an INA226: die ID=0x%04X", sensor.getAddress(), dieId);
            return false;
        }
    } else {
        ESP_LOGD(LogTag, "No device at address 0x%02X", sensor.getAddress());
        return false;
    }
}

bool BasicEnergyMonitor::findSensor() {
    if (isIna226(this->_sensor)) {
        ESP_LOGI(LogTag, "INA226 found at address 0x%02X", this->_sensor.getAddress());
        return true;
    }

    for (uint8_t address : Addresses) {
        INA226 candidate(address, &this->_wire);
        if (isIna226(candidate)) {
            this->_sensor = candidate;
            ESP_LOGI(LogTag, "INA226 found at address 0x%02X", address);
            return true;
        }
    }

    ESP_LOGE(
        LogTag, "INA226 not found at addresses 0x%02X, 0x%02X, 0x%02X and 0x%02X",
        Addresses[0], Addresses[1], Addresses[2], Addresses[3]
    );
    return false;
}

bool BasicEnergyMonitor::begin() {
    if (!this->findSensor()) {
        return false;
    }

    const int configureError = this->_sensor.configure(ShuntResistanceOhm, CurrentLsbMa);
    if (configureError != INA226_ERR_NONE) {
        ESP_LOGE(LogTag, "Failed to configure INA226: error=0x%04X", configureError);
        return false;
    }

    if (!this->applyConversion()) {
        return false;
    }

    if (!this->_sensor.setModeShuntBusContinuous()) {
        ESP_LOGE(LogTag, "Failed to set INA226 continuous mode");
        return false;
    }

    return true;
}

bool BasicEnergyMonitor::applyConversion() {
    const uint8_t conversionTime = this->_conversionTime == EnergyMonitor::SensorConversionTime
        ? static_cast<uint8_t>(INA226_588_us)
        : this->_conversionTime;

    if (!this->_sensor.setBusVoltageConversionTime(conversionTime)) {
        ESP_LOGE(LogTag, "Failed to set INA226 bus voltage conversion time");
        return false;
    }

    if (!this->_sensor.setShuntVoltageConversionTime(conversionTime)) {
        ESP_LOGE(LogTag, "Failed to set INA226 shunt voltage conversion time");
        return false;
    }

    if (!this->_sensor.setAverage(this->_average)) {
        ESP_LOGE(LogTag, "Failed to set INA226 averaging");
        return false;
    }

    return true;
}

bool BasicEnergyMonitor::readSample(double& currentA, double& voltageV) {
    if (!this->_sensor.isConversionReady()) {
        return false;
    }

    currentA = this->_sensor.getCurrent();
    voltageV = this->_sensor.getBusVoltage();
    return true;
}

bool BasicEnergyMonitor::powerDown() {
    if (this->_sensor.shutDown()) {
        return true;
    } else {
        ESP_LOGE(LogTag, "Failed to set INA226 shutdown mode");
        return false;
    }
}
