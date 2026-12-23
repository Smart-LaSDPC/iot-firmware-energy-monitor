#pragma once

/**
 * @file energy_monitor_sensor.h
 * @brief Interface do sensor usado internamente por EnergyMonitor.
 */
#include "energy_monitor.h"

/**
 * @brief Sensor de corrente e tensão amostrado pela task de EnergyMonitor.
 *
 * Não é usado diretamente pelo firmware: EnergyMonitor cria a implementação
 * conforme o argumento model do construtor.
 */
class EnergyMonitorSensor {
  public:
    virtual ~EnergyMonitorSensor() = default;

    /** @brief Configura o sensor após o barramento I2C já estar iniciado. */
    virtual bool begin() = 0;

    /**
     * @brief Guarda a média e o tempo de conversão, escritos no sensor por begin() ou applyConversion().
     * @param average Índice da média, de 0 a EnergyMonitor::MaxConversionIndex.
     * @param conversionTime Índice do tempo de conversão, ou EnergyMonitor::SensorConversionTime para o padrão do sensor.
     */
    void setConversion(uint8_t average, uint8_t conversionTime) {
        _average = average;
        _conversionTime = conversionTime;
    }

    /**
     * @brief Escreve no sensor a média e o tempo de conversão guardados; os acumuladores não mudam.
     * @return true se as escritas foram aceitas pelo sensor.
     */
    virtual bool applyConversion() = 0;

    /**
     * @brief Lê uma amostra nova do sensor.
     * @param currentA Corrente em A.
     * @param voltageV Tensão de barramento em V.
     * @return true se havia conversão nova e a amostra foi lida; false para não integrar nada.
     */
    virtual bool readSample(double& currentA, double& voltageV) = 0;

    /**
     * @brief Coloca o sensor em modo shutdown; begin() volta ao modo contínuo.
     * @return true se o modo shutdown foi escrito no sensor.
     */
    virtual bool powerDown() = 0;

    /** @brief Chamado após integrar uma amostra, sob o mutex da task. */
    virtual void onSample() {}

    /**
     * @brief Lê a medida do último deep sleep.
     * @param consumption Recebe as medidas da janela de sono.
     * @return false quando o sensor não mede o sono.
     */
    virtual bool getSleepConsumption(EnergyMonitorData& consumption) {
        (void)consumption;
        return false;
    }

    static constexpr const char* LogTag = "Energy";        ///< Tag de log do monitor.
    static constexpr float ShuntResistanceOhm = 0.1f;      ///< Resistência do shunt do módulo INA226, em Ω (o INA228 usa 15 mΩ).
    static constexpr double SecondsPerHour = 3600.0;       ///< Conversão de A·s para A·h.

  protected:
    uint8_t _average = EnergyMonitor::DefaultAverage;
    uint8_t _conversionTime = EnergyMonitor::SensorConversionTime;
};
