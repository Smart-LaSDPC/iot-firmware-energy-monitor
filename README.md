# iot-firmware-energy-monitor

Monitor de energia para firmwares ESP32 com sensores INA226 ou INA228. Uma task interna, de prioridade 1 e fixada no `PRO_CPU`, lê corrente e tensão no intervalo configurado (10 ms por padrão) e integra as amostras no tempo. A cada leitura, o monitor entrega as medidas da janela, que vai do último reset até a leitura:

| Medida | Unidade | Cálculo |
| --- | --- | --- |
| `energy` | J | ∫ V·I dt |
| `averageCurrent` | mA | ∫ I dt / T |
| `averageVoltage` | V | ∫ V dt / T |
| `accumulatedCharge` | mAh | ∫ I dt / 3600 |
| `elapsedTime` | ms | T |

As médias são ponderadas pelo tempo: uma amostra que demorou mais pesa mais. Sem amostras na janela, as médias valem `NaN`.

Os acumuladores ficam na memória RTC, então a janela sobrevive ao deep sleep (o tempo dormindo não entra na janela). Por isso só uma instância deve existir.

## Escolha do sensor

O firmware sempre instancia `EnergyMonitor`. O argumento `model` do construtor (enum `EnergyMonitorModel`) escolhe o sensor:

- `EnergyMonitorModel::INA226` (padrão): `BasicEnergyMonitor`, com a configuração anterior desta biblioteca. Não mede o deep sleep.
- `EnergyMonitorModel::INA228`: `CompleteEnergyMonitor`.

O argumento seguinte, `monitoringInSleep`, liga a medida do último deep sleep pelos acumuladores do sensor. Só tem efeito com o INA228: com o INA226 é ignorado, com um aviso no `begin()`. O INA228 com `monitoringInSleep` false mede só o tempo acordado, como o INA226.

`EnergyMonitor` contém a task, o mutex e as janelas, e cria o sensor no construtor. `BasicEnergyMonitor` e `CompleteEnergyMonitor` implementam a interface interna `EnergyMonitorSensor` e não são usados diretamente.

## Uso básico

```cpp
#include "energy_monitor.h"

static EnergyMonitor Monitor(21, 22);   // SDA, SCL; 10 ms, INA226, endereço 0x40 (tenta também 0x41, 0x44 e 0x45) e Wire por padrão

// O intervalo de amostragem (em ms) é o terceiro argumento:
// static EnergyMonitor Monitor(21, 22, 20);

void setup() {
    Serial.begin(115200);
    if (!Monitor.begin()) {
        ESP_LOGE("App", "Failed to start energy monitor");
    }
}

void loop() {
    EnergyMonitorData consumption;

    vTaskDelay(pdMS_TO_TICKS(10000));
    Monitor.getConsumption(consumption);        // lê a janela e inicia uma nova
}
```

- `getConsumption(consumption, resetWindow = true)`: lê todas as medidas; com `resetWindow`, zera os acumuladores.
- `getEnergy()`, `getAverageCurrent()`, `getAverageVoltage()`, `getAccumulatedCharge()`: leem uma medida sem iniciar nova janela. Retornam `NaN` antes de `begin()`.
- `resetConsumption()`: inicia uma nova janela sem ler.
- `saveWakeUpConsumption()`: lê e zera a janela do wake (independente da janela de `getConsumption()`) e guarda o resultado na memória RTC. Chame antes do deep sleep.
- `getWakeUpConsumption(consumption)`: lê o consumo do wake anterior, guardado por `saveWakeUpConsumption()`. Retorna `false` após power-on/reset, até o primeiro save com amostras.
- `getSleepConsumption(consumption)`: lê o que o INA228 acumulou no último deep sleep (ver abaixo). Sem a medida de sono (INA226, ou `monitoringInSleep` false), sempre retorna `false`.
- `isMonitoringInSleep()`: `true` quando o monitor mede o deep sleep (INA228 com `monitoringInSleep`).
- `getModel()` e `getModelName()`: sensor instanciado, como `EnergyMonitorModel` e como texto (`"INA226"` ou `"INA228"`).
- `configure(model, monitorResolutionMs, monitoringInSleep, average, conversionTime)`: troca o sensor, o intervalo, a medida de sono, a média e o tempo de conversão em execução. Trocar o modelo zera as janelas de consumo e reinicia o monitor; os outros mudam sem parar nem zerar as janelas, e o intervalo novo vale após a amostra em curso.
  - `average`: índice de 0 a 7 para 1, 4, 16, 64, 128, 256, 512 ou 1024 amostras. Padrão: 1 (4 amostras).
  - `conversionTime`: índice de 0 a 7. INA226: 140, 204, 332, 588, 1100, 2116, 4156 ou 8244 µs. INA228: 50, 84, 150, 280, 540, 1052, 2074 ou 4120 µs. Padrão: `EnergyMonitor::SensorConversionTime`, o de cada sensor.
  - O sensor entrega uma amostra a cada média × tempo de conversão × 2 (corrente e tensão). Com 1024 amostras e 8244 µs são 16,9 s: um wake mais curto que isso fica sem medida.
- `begin()` confere o die ID do chip (INA226 `0x2260`, INA228 `0x228`): os dois usam os mesmos endereços I2C, e um chip diferente do modelo escolhido não é iniciado.
- `powerDown()`: para a task de medição e coloca o sensor em shutdown (ver abaixo). Retorna `false`, com log de erro, antes de `begin()` ou se a escrita no sensor falhar.

Para o INA228, passe o modelo depois do intervalo: `EnergyMonitor Monitor(21, 22, 10, EnergyMonitorModel::INA228);`. Para medir também o sono: `EnergyMonitor Monitor(21, 22, 10, EnergyMonitorModel::INA228, true);`. O resto da API é igual.

## Desligamento do sensor

Em modo contínuo o sensor segue convertendo enquanto o ESP32 dorme (o INA226 consome cerca de 330 µA). `powerDown()` evita esse consumo:

```cpp
Monitor.saveWakeUpConsumption();    // antes: depois do powerDown as leituras retornam false
Monitor.powerDown();
esp_deep_sleep_start();
```

- Pega o mutex, apaga a task de medição e escreve o modo shutdown no sensor. Os acumuladores das janelas ficam intactos na memória RTC.
- Depois disso o monitor fica parado: as leituras retornam `false` até um novo `begin()`.
- No wake do deep sleep o ESP32 reinicia e `begin()` sempre coloca o sensor em modo contínuo de novo, então nenhuma chamada extra é necessária.
- **INA228:** em shutdown os acumuladores de energia e carga do sensor param. O sono seguinte não é medido e `getSleepConsumption()` retorna `false` no wake. Não use `powerDown()` se precisar da medida de sono.

## Configuração do INA226

`BasicEnergyMonitor` usa a configuração de [src/basic_energy_monitor.cpp](src/basic_energy_monitor.cpp), igual à do `EnergySensor` de `iot-firmware-sensors`:

- shunt de 0,1 Ω e LSB de corrente de 25 µA;
- por padrão, conversão de 588 µs para tensão e corrente, com média de 4 amostras;
- I2C a 400 kHz.

## Configuração do INA228

`CompleteEnergyMonitor` usa o shunt de 15 mΩ (R015) do módulo INA228 (clone do Adafruit 5832), ADCRANGE 1 (±40,96 mV), corrente máxima de ≈ 2,73 A, LSB de corrente de ≈ 5,21 µA, de potência de ≈ 16,7 µW e de energia de ≈ 267 µJ, por padrão conversões de 540 µs para barramento e shunt e média de 4 amostras, e modo contínuo de barramento + shunt.

Com o INA228 e `monitoringInSleep` true, `getSleepConsumption(consumption)` lê a energia e a carga acumuladas pelo hardware enquanto o ESP32 esteve em deep sleep. Ela só é válida após wake de deep sleep quando o INA228 permaneceu alimentado e fora de shutdown (sem `powerDown()`), os acumuladores não foram reiniciados e o snapshot anterior pode ser confirmado.

A janela de sono vai da última amostra anterior ao sono até `begin()` após o wake. Pode incluir até um período de 10 ms antes do sono e o tempo de inicialização até `begin()`. O INA228 consome aproximadamente 0,64 mA em operação contínua durante o sono. O clock lento RTC pode afetar `elapsedTime` e a corrente média calculada. O primeiro boot após power-on não tem medida de sono.

A duração do sono vem do relógio RTC (`esp_rtc_get_time_us()`), convertida de µs para ms, e não é alterada por sincronização de hora. Nenhuma chamada é necessária antes de dormir: a task atualiza o snapshot dos acumuladores a cada amostra.

## Dependências

- [robtillaart/INA226](https://github.com/RobTillaart/INA226) `^0.6.6`
- [robtillaart/INA228](https://github.com/RobTillaart/INA228) `^0.4.1`

Exemplos: [examples/basic](examples/basic/basic.cpp) e [examples/complete](examples/complete/complete.cpp). A documentação Doxygen está em <https://smart-lasdpc.github.io/iot-firmware-energy-monitor/>, publicada pelo workflow `Doxygen` a cada push na `main`. Para gerar localmente, rode `doxygen Doxyfile` na raiz da biblioteca; as páginas ficam em `doxygen/html`, que é versionada.
