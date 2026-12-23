#pragma once

/**
 * @file energy_monitor.h
 * @brief Infraestrutura independente do sensor para integração de energia.
 */
#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <memory>

class EnergyMonitorSensor;

/** @brief Modelo do sensor instanciado pelo monitor. */
enum class EnergyMonitorModel : uint8_t {
    INA226,     ///< BasicEnergyMonitor; não mede o deep sleep.
    INA228      ///< CompleteEnergyMonitor; mede o deep sleep se monitoringInSleep for true.
};

/** @brief Consumo de uma janela. */
struct EnergyMonitorData {
    float energy;               ///< Energia consumida, em J.
    float averageCurrent;       ///< Corrente média, em mA. NaN se a janela não tem amostras.
    float averageVoltage;       ///< Tensão média do barramento, em V. NaN se a janela não tem amostras.
    float accumulatedCharge;    ///< Corrente acumulada, em mAh.
    uint32_t elapsedTime;       ///< Duração da janela, em ms.
};

/**
 * @brief Monitor que amostra periodicamente um sensor e acumula as medidas
 * da janela atual, que vai do último reset até a leitura.
 *
 * O sensor é escolhido no construtor pelo argumento model e pode ser trocado por configure():
 * INA226 (BasicEnergyMonitor) ou INA228 (CompleteEnergyMonitor). A medida do último deep sleep é
 * ligada por monitoringInSleep e só existe com o INA228; com o INA226 o argumento é ignorado.
 *
 * Os acumuladores ficam na memória RTC, então a janela sobrevive ao deep sleep. Por
 * isso só uma instância deve existir: todas compartilham os mesmos acumuladores.
 * Uma segunda janela, a do wake, é integrada pela mesma task, guardada por saveWakeUpConsumption()
 * antes do deep sleep e lida no wake seguinte por getWakeUpConsumption().
 */
class EnergyMonitor {
  public:
    static constexpr uint8_t DefaultAverage = 1;             ///< Índice da média padrão: 4 amostras.
    static constexpr uint8_t MaxConversionIndex = 7;         ///< Maior índice de média e de tempo de conversão dos sensores.
    static constexpr uint8_t SensorConversionTime = 0xFF;    ///< Tempo de conversão padrão de cada sensor: 588 µs no INA226 e 540 µs no INA228.

    /**
     * @brief Define os pinos, o barramento I2C e o sensor usados pelo monitor.
     * @param pinSda Pino SDA do barramento I2C.
     * @param pinScl Pino SCL do barramento I2C.
     * @param monitorResolutionMs Intervalo de amostragem, em milissegundos.
     * @param model Sensor instanciado: EnergyMonitorModel::INA226 ou EnergyMonitorModel::INA228.
     * @param monitoringInSleep true para medir o deep sleep; só tem efeito com o INA228.
     * @param address Endereço I2C do sensor; se o sensor não responder nele, são tentados 0x40, 0x41, 0x44 e 0x45.
     * @param wire Barramento I2C usado pelo sensor.
     */
    EnergyMonitor(
        int pinSda,
        int pinScl,
        unsigned long monitorResolutionMs = 10,
        EnergyMonitorModel model = EnergyMonitorModel::INA226,
        bool monitoringInSleep = false,
        uint8_t address = 0x40,
        TwoWire& wire = Wire
    );

    /** @brief Encerra a task de medição, libera o mutex e o sensor. */
    ~EnergyMonitor();

    EnergyMonitor(const EnergyMonitor&) = delete;
    EnergyMonitor& operator=(const EnergyMonitor&) = delete;

    /**
     * @brief Inicia o barramento I2C, configura o sensor e cria o mutex e a task de medição.
     *
     * Pode ser chamado de novo após uma falha: o que já foi criado é reaproveitado.
     * Sempre coloca o sensor em modo contínuo, inclusive se ele ficou em shutdown por powerDown().
     *
     * @return true se a inicialização foi concluída; false se o barramento ou o sensor
     * não responderam, se o chip encontrado não é o modelo escolhido, ou se faltou memória
     * para o sensor, o mutex ou a task.
     */
    bool begin();

    /**
     * @brief Troca o sensor, o intervalo de amostragem e a medida de sono em tempo de execução.
     *
     * Antes de begin(), só guarda os valores. Depois, o intervalo e a medida de sono mudam sem parar o
     * monitor; o intervalo novo vale após a amostra em curso. Trocar o modelo põe o sensor antigo em
     * shutdown, zera as janelas de consumo (medidas com o sensor errado) e chama begin() para o novo.
     * A média e o tempo de conversão também mudam sem parar o monitor nem zerar as janelas.
     *
     * Uma amostra nova só existe a cada média × tempo de conversão × 2 (corrente e tensão); se isso passar do
     * tempo acordado, a janela do wake fica sem amostras.
     *
     * @param model Sensor a usar.
     * @param monitorResolutionMs Intervalo de amostragem, em ms; mínimo 1.
     * @param monitoringInSleep true para medir o deep sleep; ignorado com o INA226.
     * @param average Índice da média, de 0 a 7: 1, 4, 16, 64, 128, 256, 512 ou 1024 amostras.
     * @param conversionTime Índice do tempo de conversão, de 0 a 7, ou SensorConversionTime. INA226: 140, 204, 332, 588,
     * 1100, 2116, 4156 ou 8244 µs. INA228: 50, 84, 150, 280, 540, 1052, 2074 ou 4120 µs.
     * @return true se a configuração está em vigor; false se o intervalo é 0, se um índice está fora da faixa (nada muda),
     * se faltou memória, se o sensor recusou a média ou o tempo de conversão, ou se o novo sensor não iniciou
     * (begin() pode ser chamado de novo).
     */
    bool configure(
        EnergyMonitorModel model,
        unsigned long monitorResolutionMs,
        bool monitoringInSleep,
        uint8_t average = DefaultAverage,
        uint8_t conversionTime = SensorConversionTime
    );

    /**
     * @brief Lê as medidas da janela atual.
     *
     * Com a medida de sono ligada (INA228 e monitoringInSleep), a janela também inclui o
     * consumo dos deep sleeps desde o último reset dela: begin() soma a medida do último sono
     * uma vez por boot. A janela do wake
     * (saveWakeUpConsumption()) não inclui o sono.
     *
     * @param consumption Recebe as medidas da janela.
     * @param resetWindow Se true, zera os acumuladores e inicia uma nova janela.
     * @return true se as medidas foram lidas; false se begin() não foi concluído.
     */
    bool getConsumption(EnergyMonitorData& consumption, bool resetWindow = true);

    /**
     * @brief Lê e zera a janela do wake, independente da janela de getConsumption(), e guarda o
     * resultado na memória RTC. Chamar antes do deep sleep: no wake seguinte,
     * getWakeUpConsumption() devolve esse valor.
     *
     * @return true se o consumo foi guardado; false se begin() não foi concluído ou se a janela
     * não tem amostras (nada é guardado e o valor anterior é descartado).
     */
    bool saveWakeUpConsumption();

    /**
     * @brief Lê o consumo do wake anterior, guardado por saveWakeUpConsumption() antes do deep sleep.
     *
     * @param consumption Recebe as medidas do wake anterior.
     * @return true se há um consumo guardado; false após power-on/reset, até o primeiro
     * saveWakeUpConsumption() com amostras.
     */
    bool getWakeUpConsumption(EnergyMonitorData& consumption);

    /**
     * @brief Lê o que o INA228 acumulou no último deep sleep.
     *
     * @param consumption Recebe as medidas da janela de sono.
     * @return true somente com a medida de sono ligada, após begin() e em um wake válido de deep sleep;
     * false com o INA226 ou com monitoringInSleep false.
     */
    bool getSleepConsumption(EnergyMonitorData& consumption);

    /**
     * @brief Para a task de medição e coloca o sensor em modo shutdown, para economizar
     * bateria no deep sleep.
     *
     * Os acumuladores das janelas são preservados na memória RTC. Depois desta chamada o
     * monitor fica parado: as leituras retornam false até um novo begin(), que reconfigura
     * o sensor em modo contínuo e recria a task. No wake do deep sleep o ESP32 reinicia e
     * o begin() do firmware já faz isso. Chame saveWakeUpConsumption() antes.
     *
     * Com o INA228, o shutdown para os acumuladores de energia e carga do
     * sensor: o sono seguinte não é medido e getSleepConsumption() retorna false no wake.
     *
     * @return true se o sensor entrou em shutdown; false se begin() não foi concluído ou se
     * a escrita no sensor falhou (a task fica parada mesmo assim).
     */
    bool powerDown();

    /** @brief true se o monitor mede o deep sleep (INA228 com monitoringInSleep). */
    bool isMonitoringInSleep() const;

    /** @brief Sensor instanciado pelo monitor. */
    EnergyMonitorModel getModel() const;

    /** @brief Nome do sensor ("INA226" ou "INA228"), para logs. */
    const char* getModelName() const;

    /** @brief Energia consumida na janela atual, em J, sem iniciar uma nova janela. */
    float getEnergy();

    /** @brief Corrente média da janela atual, em mA, sem iniciar uma nova janela. */
    float getAverageCurrent();

    /** @brief Tensão média da janela atual, em V, sem iniciar uma nova janela. */
    float getAverageVoltage();

    /** @brief Corrente acumulada na janela atual, em mAh, sem iniciar uma nova janela. */
    float getAccumulatedCharge();

    /** @brief Zera os acumuladores e inicia uma nova janela. */
    void resetConsumption();

    /**
     * @brief Task que, a cada período, lê corrente e tensão do sensor quando há
     * uma conversão pronta e integra as amostras no tempo decorrido desde a anterior.
     *
     * @param pvParameters Instância de EnergyMonitor que criou a task.
     */
    static void vTaskMeasureLoop(void* pvParameters);

  private:
    void stop();
    bool updateConversion(uint8_t average, uint8_t conversionTime);

    static constexpr uint32_t I2cFrequency = 400000;
    static constexpr uint32_t MeasureTaskStackSize = configMINIMAL_STACK_SIZE + 1024 * 2;
    static constexpr UBaseType_t MeasureTaskPriority = 1;

    TwoWire& _wire;
    const uint8_t _address;
    EnergyMonitorModel _model;
    volatile bool _monitoringInSleep;
    volatile unsigned long _monitorResolutionMs;
    std::unique_ptr<EnergyMonitorSensor> _sensor;
    uint8_t _average = DefaultAverage;
    uint8_t _conversionTime = SensorConversionTime;
    bool _conversionFailed = false;
    bool _beginCalled = false;

    /** @brief Integrais da janela atual. */
    struct MeasureAccumulators {
        double energy;          ///< ∫ V·I dt, em J.
        double charge;          ///< ∫ I dt, em A·s.
        double voltageTime;     ///< ∫ V dt, em V·s.
        double time;            ///< ∫ dt, em s.
    };

    static MeasureAccumulators _accumulators;          ///< Janela atual; fica na memória RTC para sobreviver ao deep sleep.
    static MeasureAccumulators _wakeUpAccumulators;    ///< Janela do wake, também na memória RTC.
    static EnergyMonitorData _savedWakeUpConsumption;  ///< Wake guardado por saveWakeUpConsumption() (RTC).
    static bool _hasSavedWakeUpConsumption;            ///< _savedWakeUpConsumption tem valor (RTC).

    bool readConsumption(MeasureAccumulators& accumulators, EnergyMonitorData& consumption, bool resetWindow);

    /**
     * @brief Soma em _accumulators a medida do último deep sleep do sensor, quando houver uma válida.
     * Não mexe em _wakeUpAccumulators. Chamado por begin() uma única vez por boot.
     */
    void addSleepToWindow();

    /** @brief true depois que addSleepToWindow() rodou neste boot, para o sono não ser somado de novo. */
    bool _sleepAddedToWindow = false;

    /** @brief true se monitoringInSleep foi pedido com o INA226, que não mede o sono. */
    bool _sleepRequestIgnored = false;

    int _pinSda = 0;
    int _pinScl = 0;

    TaskHandle_t _measureTaskHandle = nullptr;
    SemaphoreHandle_t _measureMutex = nullptr;
};
