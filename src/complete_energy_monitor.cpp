#include "complete_energy_monitor.h"

#include <cmath>
#include <esp_log.h>
#include <esp_system.h>
#if __has_include(<esp_rtc_time.h>)
#include <esp_rtc_time.h>
#else
#include "esp32/rtc.h"
#endif

static constexpr float Ina228ShuntResistanceOhm = 0.015f; // Shunt R015 do módulo INA228 (clone do Adafruit 5832)
static constexpr float MaxCurrentA = 0.04096f / Ina228ShuntResistanceOhm; // Fundo de escala com ADCRANGE 1: 40,96 mV / 15 mΩ ≈ 2,73 A
static constexpr uint8_t Addresses[] = {0x40, 0x41, 0x44, 0x45};
static constexpr uint16_t Ina228DieId = 0x228;
static constexpr const char* LogTag = EnergyMonitorSensor::LogTag;

RTC_DATA_ATTR CompleteEnergyMonitor::SleepSnapshot CompleteEnergyMonitor::sleepSnapshot = {};

CompleteEnergyMonitor::CompleteEnergyMonitor(uint8_t address, TwoWire& wire)
    : _wire(wire),
      _sensor(address, &wire) {}

static bool isIna228(INA228& sensor) {
    if (sensor.begin()) {
        const uint16_t dieId = sensor.getDieID();
        if (dieId == Ina228DieId) {
            return true;
        } else {
            ESP_LOGW(LogTag, "Device at address 0x%02X is not an INA228: die ID=0x%03X", sensor.getAddress(), dieId);
            return false;
        }
    } else {
        ESP_LOGD(LogTag, "No device at address 0x%02X", sensor.getAddress());
        return false;
    }
}

bool CompleteEnergyMonitor::findSensor() {
    if (isIna228(this->_sensor)) {
        ESP_LOGI(LogTag, "INA228 found at address 0x%02X", this->_sensor.getAddress());
        return true;
    }

    for (uint8_t address : Addresses) {
        INA228 candidate(address, &this->_wire);
        if (isIna228(candidate)) {
            this->_sensor = candidate;
            ESP_LOGI(LogTag, "INA228 found at address 0x%02X", address);
            return true;
        }
    }

    ESP_LOGE(
        LogTag, "INA228 not found at addresses 0x%02X, 0x%02X, 0x%02X and 0x%02X",
        Addresses[0], Addresses[1], Addresses[2], Addresses[3]
    );
    return false;
}

bool CompleteEnergyMonitor::begin() {
    if (!this->findSensor()) {
        return false;
    }

    if (!this->_sensor.setADCRange(true)) {
        ESP_LOGE(LogTag, "Failed to set INA228 ADC range");
        return false;
    }

    if (this->_sensor.setMaxCurrentShunt(MaxCurrentA, Ina228ShuntResistanceOhm) != 0) {
        ESP_LOGE(LogTag, "Failed to configure INA228 shunt calibration");
        return false;
    }

    if (!this->_sleepConsumptionComputed) {
        this->computeSleepConsumption();
    }

    // O datasheet não garante que RSTACC volte a 0 sozinho, então é limpo em seguida
    if (!this->_sensor.setAccumulation(1) || !this->_sensor.setAccumulation(0)) {
        ESP_LOGE(LogTag, "Failed to clear INA228 energy and charge accumulators");
        return false;
    }

    // O chip guarda o CONVDLY enquanto tiver alimentação: zera o que uma configuração anterior tenha deixado
    this->_sensor.setConversionDelay(0);

    if (!this->applyConversion()) {
        return false;
    }

    if (!this->_sensor.setMode(INA228_MODE_CONT_BUS_SHUNT)) {
        ESP_LOGE(LogTag, "Failed to set INA228 continuous mode");
        return false;
    }

    sleepSnapshot.energyJ = this->_sensor.getEnergy();
    sleepSnapshot.chargeC = this->_sensor.getCharge();
    sleepSnapshot.rtcTimeUs = esp_rtc_get_time_us();
    sleepSnapshot.magic = SleepSnapshotMagic;
    return true;
}

void CompleteEnergyMonitor::computeSleepConsumption() {
    this->_sleepConsumptionComputed = true;
    this->_sleepConsumptionValid = false;

    const esp_reset_reason_t resetReason = esp_reset_reason();

    if (resetReason == ESP_RST_DEEPSLEEP) {
        if (sleepSnapshot.magic != SleepSnapshotMagic) {
            ESP_LOGW(LogTag, "INA228 sleep snapshot is not available");
            return;
        }
        
        const uint64_t rtcNowUs = esp_rtc_get_time_us();
        const uint64_t dTimeUs = rtcNowUs > sleepSnapshot.rtcTimeUs ? rtcNowUs - sleepSnapshot.rtcTimeUs : 0;
        
        const double dEnergyJ = this->_sensor.getEnergy() - sleepSnapshot.energyJ;
        const double dChargeC = this->_sensor.getCharge() - sleepSnapshot.chargeC;
        
        if (dEnergyJ < 0.0) {
            ESP_LOGW(LogTag, "INA228 sleep energy is negative: energy=%.6f J", dEnergyJ);
            return;
        }

        if (dChargeC < 0.0) {
            ESP_LOGW(LogTag, "INA228 sleep charge is negative: charge=%.6f C", dChargeC);
            return;
        }

        if (dTimeUs == 0) {
            ESP_LOGW(LogTag, "INA228 sleep elapsed time is zero");
            return;
        }

        this->_sleepConsumption.elapsedTime = dTimeUs > UINT32_MAX * 1000ULL
            ? UINT32_MAX
            : static_cast<uint32_t>(dTimeUs / 1000ULL);

        this->_sleepConsumption.energy = dEnergyJ;
        this->_sleepConsumption.accumulatedCharge = dChargeC * 1e3 / SecondsPerHour;
        this->_sleepConsumption.averageCurrent = dChargeC * 1e3 / (dTimeUs * 1e-6);
        this->_sleepConsumption.averageVoltage = dChargeC > 0.0 ? dEnergyJ / dChargeC : NAN;

        this->_sleepConsumptionValid = true;
    } else {
        ESP_LOGI(LogTag, "No INA228 sleep consumption on reset reason %d", static_cast<int>(resetReason));
    }
}

bool CompleteEnergyMonitor::applyConversion() {
    const uint8_t conversionTime = this->_conversionTime == EnergyMonitor::SensorConversionTime
        ? static_cast<uint8_t>(INA228_540_us)
        : this->_conversionTime;

    if (!this->_sensor.setBusVoltageConversionTime(conversionTime)) {
        ESP_LOGE(LogTag, "Failed to set INA228 bus voltage conversion time");
        return false;
    }

    if (!this->_sensor.setShuntVoltageConversionTime(conversionTime)) {
        ESP_LOGE(LogTag, "Failed to set INA228 shunt voltage conversion time");
        return false;
    }

    if (!this->_sensor.setAverage(this->_average)) {
        ESP_LOGE(LogTag, "Failed to set INA228 averaging");
        return false;
    }

    return true;
}

bool CompleteEnergyMonitor::readSample(double& currentA, double& voltageV) {
    if (this->_sensor.getDiagnoseAlertBit(INA228_DIAG_CONVERT_COMPLETE) == 0) {
        return false;
    }

    currentA = this->_sensor.getCurrent();
    voltageV = this->_sensor.getBusVoltage();
    return true;
}

void CompleteEnergyMonitor::onSample() {
    sleepSnapshot.energyJ = this->_sensor.getEnergy();
    sleepSnapshot.chargeC = this->_sensor.getCharge();
    sleepSnapshot.rtcTimeUs = esp_rtc_get_time_us();
    sleepSnapshot.magic = SleepSnapshotMagic;
}

bool CompleteEnergyMonitor::powerDown() {
    // Acumuladores parados no sono: sem snapshot, o wake não reporta um sono falso
    sleepSnapshot.magic = 0;

    if (this->_sensor.setMode(INA228_MODE_SHUTDOWN)) {
        return true;
    } else {
        ESP_LOGE(LogTag, "Failed to set INA228 shutdown mode");
        return false;
    }
}

bool CompleteEnergyMonitor::getSleepConsumption(EnergyMonitorData& consumption) {
    if (!this->_sleepConsumptionValid) {
        return false;
    }

    consumption = this->_sleepConsumption;
    return true;
}
