#pragma once

/**
 * @file basic_energy_monitor.h
 * @brief Sensor INA226 do monitor de energia, sem medida de sono.
 */
#include "energy_monitor_sensor.h"
#include <INA226.h>

/**
 * @brief Implementação INA226, criada por EnergyMonitor com EnergyMonitorModel::INA226.
 *
 * Configura shunt de 0,1 Ω, LSB de 25 µA e modo contínuo corrente + tensão. Por padrão,
 * conversões de 588 µs e média de 4 amostras, trocadas por EnergyMonitor::configure().
 */
class BasicEnergyMonitor : public EnergyMonitorSensor {
  public:
    /**
     * @brief Constrói o sensor INA226.
     * @param address Primeiro endereço I2C tentado; depois são tentados 0x40, 0x41, 0x44 e 0x45.
     * @param wire Barramento I2C.
     */
    BasicEnergyMonitor(uint8_t address, TwoWire& wire);

    bool begin() override;
    bool applyConversion() override;
    bool readSample(double& currentA, double& voltageV) override;
    bool powerDown() override;

  private:
    bool findSensor();

    TwoWire& _wire;
    INA226 _sensor;
};
