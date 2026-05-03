/*
 * LoRa HUB - улучшенная версия с многоядерной обработкой
 * для Heltec Wireless Stick V3 на базе ESP32-S3
 * 
 * Автор: Timofey Sobolev
 * Дата модификации: 2025-10-03
 */

#include "LoRaWan_APP.h"
#include "Arduino.h"
#include <WiFi.h>
#include <WebServer.h>
#include <time.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <stddef.h>
#include <esp_task_wdt.h>  // Watchdog
#include <nvs_flash.h>     // Энергонезависимая память
#include <esp_system.h>    // Для управления системой
#include <driver/timer.h>  // Для высокоточных таймеров
#include <esp_heap_caps.h>  // Для контроля памяти
#include "esp_psram.h"     // Для внешней SPI RAM
#include "config.h"

// ==================== КОНФИГУРАЦИЯ ====================

// LoRa настройки для 433 МГц
#define RF_FREQUENCY                433000000
#define TX_OUTPUT_POWER             14
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_SYMBOL_TIMEOUT         0
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false
#define RX_TIMEOUT_VALUE            1000
#define BUFFER_SIZE                 256

// Типы датчиков и команды
#define SENSOR_TYPE_METEO           0x01
#define SENSOR_TYPE_POWER           0x02

#define CMD_NONE                0x00
#define CMD_CLEAR_QUEUE         0x01
#define CMD_SET_INTERVAL        0x02
#define CMD_RESET_ENERGY        0x10
#define CMD_SET_PHASES_CONFIG   0x11

// Флаги
#define FLAG_FIRST_BOOT     0x40
#define FLAG_USB_POWER      0x20
#define FLAG_LOW_BATTERY    0x10
#define FLAG_AHT_ERROR      0x01
#define FLAG_BMP_ERROR      0x02
#define FLAG_PHASE1_ERROR   0x01
#define FLAG_PHASE2_ERROR   0x02
#define FLAG_PHASE3_ERROR   0x04
#define FLAG_FREQ_ERROR     0x08

// Многозадачность и сторожевой таймер
#define CORE_0              0                    // Ядро для LoRa
#define CORE_1              1                    // Ядро для WiFi/MQTT/Web
#define STACK_SIZE          8192                 // Размер стека для задач
#define WDT_TIMEOUT_SEC     10                   // Таймаут WDT в секундах
#define MQTT_RETRY_INTERVAL 5000                 // Интервал повторного подключения MQTT (мс)
#define NVS_NAMESPACE       "lora_hub"           // Пространство имен для NVS
#define METEO_DATA_MUTEX    "meteo_data_mutex"   // Имя мьютекса для метеоданных
#define POWER_DATA_MUTEX    "power_data_mutex"   // Имя мьютекса для данных электросети
#define SYSTEM_PUBLISH_INTERVAL 60000            // Интервал публикации системной информации (1 минута)

// ==================== СТРУКТУРЫ ПАКЕТОВ ====================

// Весь блок структур данных
#pragma pack(1)
// Общий заголовок пакета
struct PacketHeader {
    uint8_t  header;     // 0xAA
    uint16_t deviceId;   // ID устройства
    uint8_t  sensorType; // Тип датчика (0x01 = метео, 0x02 = электросеть)
    uint32_t timestamp;  // Время датчика
};
#pragma pack()

#pragma pack(1)
// Метеоданные Датчик на основе платы wemos d1 mini + TZT AHT20 + BMP280 (Purple)
struct MeteoSensorPacket {
    PacketHeader header;
    float    temperature1; // Температура основная
    float    temperature2; // Температура вторая
    float    humidity;     // Влажность
    float    pressure;     // Давление
    uint8_t  battery;      // Заряд батареи
    uint8_t  flags;        // Флаги состояния
    uint16_t crc;          // CRC16
    uint8_t  footer;       // 0x55
};
#pragma pack()

#pragma pack(1)
// Данные электросети (3 фазы) - Датчик на основе платы esp32s3 + PZEM-004T v3.0
struct PowerSensorPacket {
    PacketHeader header;
    float    voltage[3];      // Напряжение по фазам (3 фазы)
    float    current[3];      // Ток по фазам (3 фазы)
    float    power[3];        // Мощность по фазам (3 фазы)
    float    energy[3];       // Энергия (счетчик) по фазам (3 фазы)
    float    frequency;       // Частота сети
    float    powerFactor[3];  // Коэф. мощности по фазам (3 фазы)
    uint8_t  battery;         // Заряд батареи
    uint8_t  flags;           // Флаги состояния
    uint16_t crc;             // CRC16
    uint8_t  footer;          // 0x55
};
#pragma pack()

#pragma pack(1)
// Пакет подтверждения с командой
struct AckPacket {
    uint8_t  header;        // 0xBB
    uint16_t deviceId;      // ID устройства
    uint32_t hubTimestamp;  // Время хаба
    uint8_t  ackCode;       // Код подтверждения
    uint8_t  cmdCode;       // Код команды
    uint32_t cmdParam;      // Параметр команды
    uint16_t crc;           // CRC16
    uint8_t  footer;        // 0xCC
};
#pragma pack()

// ==================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ====================

// Параметры для мониторинга батареи хаба
// Параметры батареи хаба временно удалены

// Структуры данных для хранения последних показаний
struct {
    uint16_t deviceId;
    uint32_t timestamp;
    float    temperature1;
    float    temperature2;
    float    humidity;
    float    pressure;
    uint8_t  battery;
    uint8_t  flags;
    int16_t  rssi;
    bool     valid = false;
} lastMeteoData;

struct {
    uint16_t deviceId;
    uint32_t timestamp;
    float    voltage[3];
    float    current[3];
    float    power[3];
    float    energy[3];
    float    frequency;
    float    powerFactor[3];
    uint8_t  battery;
    uint8_t  flags;
    int16_t  rssi;
    bool     valid = false;
} lastPowerData;

// Структуры для команд
struct {
    uint8_t cmdCode = CMD_NONE;
    uint32_t cmdParam = 0;
} pendingMeteoCmd, pendingPowerCmd;

// LoRa переменные
char rxpacket[BUFFER_SIZE];
char txpacket[BUFFER_SIZE];
static RadioEvents_t RadioEvents;
volatile int16_t rssi, rxSize;

typedef enum {
    LOWPOWER,
    STATE_RX,
    STATE_TX,
    STATE_PROCESS
} States_t;

volatile States_t state = STATE_RX;

// WiFi и сервисные переменные
WebServer server(80);
WiFiClient espClient;
PubSubClient mqtt_client(espClient);
bool wifiConnected = false;
unsigned long lastNtpSync = 0;
unsigned long lastMqttReconnectAttempt = 0;
bool ntpSynchronized = false;

// Синхронизация между ядрами
SemaphoreHandle_t meteoDataMutex;
SemaphoreHandle_t powerDataMutex;
SemaphoreHandle_t loraMutex;
TaskHandle_t loraTaskHandle;
TaskHandle_t networkTaskHandle;
QueueHandle_t loraToNetworkQueue;
QueueHandle_t networkToLoraQueue;

// Новая структура для очереди сообщений
struct QueueMessage {
    uint8_t messageType;    // Тип сообщения: 1=метео, 2=электросеть, 3=команда
    uint16_t deviceId;     // ID устройства
    uint8_t cmdCode;       // Код команды
    uint32_t cmdParam;     // Параметр команды
};

bool pendingPowerPublication = false;
bool pendingMeteoPublication = false;
unsigned long lastPowerPublishAttempt = 0;
unsigned long lastMeteoPublishAttempt = 0;
unsigned long lastSystemPublishAttempt = 0; // Время последней публикации системной информации
const int publishRetryInterval = 500; // 500 мс между попытками публикации

// Буферы для хранения последних данных для публикации
DynamicJsonDocument powerPublishBuffer(1024);
DynamicJsonDocument meteoPublishBuffer(512);

struct EnergyMonotonicState {
    uint16_t deviceId;
    bool deviceInitialized;
    bool phaseInitialized[3];
    float lastEnergy[3];
};

EnergyMonotonicState powerEnergyState = {
    0,
    false,
    { false, false, false },
    { 0.0f, 0.0f, 0.0f }
};

bool allowPowerEnergyBackstep = false;
const float ENERGY_BACKSTEP_EPS_KWH = 0.001f;

// ==================== ОБЪЯВЛЕНИЯ ФУНКЦИЙ ====================

// Задачи FreeRTOS
void loraTask(void *pvParameters);
void networkTask(void *pvParameters);

// Функции для LoRa
void OnTxDone(void);
void OnTxTimeout(void);
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi_val, int8_t snr);
void processMeteoData();
void processPowerData();
void sendAckWithCommand(uint16_t deviceId, uint8_t cmdCode, uint32_t cmdParam);
void printRawPacket(const uint8_t* data, size_t len);
void printPowerPacketHuman(const PowerSensorPacket* p);
uint16_t calculateCRC16(const uint8_t* data, size_t length);
bool verifyMeteoPacketCRC(const MeteoSensorPacket* packet);
bool verifyPowerPacketCRC(const PowerSensorPacket* packet);

// Функции для WiFi/MQTT
void setupWiFi();
bool mqttConnect();
void publishMeteoDiscovery(uint16_t deviceId);
void publishPowerDiscovery(uint16_t deviceId);
void publishHubDiscovery();
void publishSystemStatus();
unsigned long getCurrentTimestamp();
String getUniqueId(const char* prefix, uint16_t deviceId);
String formatTime(uint32_t timestamp);

// Функции для веб-сервера
void handleRoot();
void handleApi();
void handleCommand();

// Функции для хранения данных в NVS
void saveDataToNVS();
void loadDataFromNVS();

// Общие функции для мониторинга ресурсов
void checkHeapMemory();
void setupWatchdog();
void feedWatchdog();

// ==================== ЗАДАЧИ FREERTOS ====================

// Задача для LoRa (Ядро 0)
void loraTask(void *pvParameters) {
    // Настраиваем watchdog таймер для этой задачи
    esp_task_wdt_add(NULL);
    
    // Инициализация LoRa
    // Инициализация Heltec платы (используем макрос конфигурации платы)
    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
    RadioEvents.TxDone    = OnTxDone;
    RadioEvents.TxTimeout = OnTxTimeout;
    RadioEvents.RxDone    = OnRxDone;
    
    Radio.Init(&RadioEvents);
    Radio.SetChannel(RF_FREQUENCY);
    
    // Добавляем специальные настройки для Heltec Wireless Stick V3
    // Используем регистр REG_TX_CLAMP для WORKAROUND из даташита SX1262
    // Radio.WriteRegister(0x08D8, 0x1E);
    
    Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                      LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                      LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                      true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
    Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                      LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                      LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                      0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
                      
    Serial.println("[LoRa Task] LoRa инициализирована на Ядре 0");
    
    // Главный цикл LoRa
    QueueMessage incomingMsg;
    
    while (true) {
        // Проверяем очередь сообщений от задачи сети
        if (xQueueReceive(networkToLoraQueue, &incomingMsg, 0) == pdTRUE) {
            // Применяем команду из очереди
            if (incomingMsg.messageType == 1) {  // Команда для метеодатчика
                pendingMeteoCmd.cmdCode = incomingMsg.cmdCode;
                pendingMeteoCmd.cmdParam = incomingMsg.cmdParam;
                Serial.printf("[LoRa Task] Команда 0x%02X для метеодатчика %d добавлена\n", 
                           incomingMsg.cmdCode, incomingMsg.deviceId);
            } else if (incomingMsg.messageType == 2) {  // Команда для датчика электросети
                pendingPowerCmd.cmdCode = incomingMsg.cmdCode;
                pendingPowerCmd.cmdParam = incomingMsg.cmdParam;
                Serial.printf("[LoRa Task] Команда 0x%02X для датчика электросети %d добавлена\n", 
                           incomingMsg.cmdCode, incomingMsg.deviceId);
            }
        }

        // LoRa FSM
        switch(state) {
            case STATE_RX:
                Serial.println("[LoRa Task] Rx");
                Radio.Rx(0);
                state = LOWPOWER;
                break;
                
            case STATE_PROCESS:
                {
                    // Обрабатываем полученный пакет - помещаем в блок для локализации переменных
                    // Новый: HEX дамп для диагностики
                    printRawPacket((uint8_t*)rxpacket, rxSize);  
                    
                    // Проверяем заголовок пакета, чтобы определить тип датчика
                    PacketHeader* header = (PacketHeader*)rxpacket;
                
                    if (header->header != 0xAA) {
                        Serial.println("[LoRa Task] Неверный заголовок пакета");
                        state = STATE_RX;
                        break;
                    }
                    
                    // Обработка в зависимости от типа датчика
                    switch (header->sensorType) {
                        case SENSOR_TYPE_METEO:
                            processMeteoData();
                            
                            // Уведомляем задачу сети о новых метеоданных
                            if (lastMeteoData.valid) {
                                QueueMessage msg;
                                msg.messageType = 1;  // Метеоданные
                                msg.deviceId = lastMeteoData.deviceId;
                                if (xQueueSend(loraToNetworkQueue, &msg, 0) != pdTRUE) {
                                    Serial.println("[LoRa Task] Не удалось отправить сообщение о метеоданных");
                                }
                            }
                            break;
                            
                        case SENSOR_TYPE_POWER:
                            // Человекочитаемый вывод сразу!
                            if (rxSize == sizeof(PowerSensorPacket)) {
                                printPowerPacketHuman((PowerSensorPacket*)rxpacket);
                            }
                            processPowerData();
                            
                            // Уведомляем задачу сети о новых данных электросети
                            if (lastPowerData.valid) {
                                QueueMessage msg;
                                msg.messageType = 2;  // Данные электросети
                                msg.deviceId = lastPowerData.deviceId;
                                
                                // Добавьте отладочную информацию
                                Serial.println("[LoRa Task] Отправка уведомления о данных электросети в сетевую задачу");
                                
                                if (xQueueSend(loraToNetworkQueue, &msg, pdMS_TO_TICKS(1000)) != pdTRUE) {
                                    Serial.println("[LoRa Task] Не удалось отправить сообщение о данных электросети");
                                    // Попытка повторить через короткое время
                                    vTaskDelay(pdMS_TO_TICKS(50));
                                    if (xQueueSend(loraToNetworkQueue, &msg, pdMS_TO_TICKS(500)) != pdTRUE) {
                                        Serial.println("[LoRa Task] Повторная попытка также не удалась");
                                    } else {
                                        Serial.println("[LoRa Task] Успех после повторной попытки");
                                    }
                                } else {
                                    Serial.println("[LoRa Task] Уведомление о данных электросети успешно отправлено");
                                }
                            }
                            break;
                            
                        default:
                            Serial.printf("[LoRa Task] Неизвестный тип датчика: 0x%02X\n", header->sensorType);
                            state = STATE_RX;
                            break;
                    }
                }
                break;
                
            case LOWPOWER:
                Radio.IrqProcess();
                break;
                
            default:
                state = STATE_RX;
                break;
        }
        
        // Периодически сохраняем данные в NVS
        static uint32_t lastSaveTime = 0;
        if (millis() - lastSaveTime > 60000) {  // Каждую минуту
            saveDataToNVS();
            lastSaveTime = millis();
        }
        
        // "Кормим" сторожевой таймер
        esp_task_wdt_reset();
        
        // Неблокирующая пауза
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Задача для WiFi/MQTT/Web (Ядро 1)
void networkTask(void *pvParameters) {
    // Настраиваем watchdog таймер для этой задачи
    esp_task_wdt_add(NULL);
    
    // Инициализация WiFi
    setupWiFi();
    
    // Настройка MQTT
    mqtt_client.setServer(mqtt_server, mqtt_port);
    mqtt_client.setBufferSize(2048); // Увеличиваем буфер для больших сообщений
    
    // Запуск веб-сервера
    server.on("/", handleRoot);
    server.on("/cmd", handleCommand);
    server.on("/api", handleApi);
    server.begin();
    
    Serial.println("[Network Task] Web-сервер запущен на Ядре 1");
    
    // Главный цикл работы с сетью
    QueueMessage incomingMsg;
    unsigned long lastWiFiCheck = 0;
    unsigned long lastHeapCheck = 0;
    
    while (true) {
        // Проверяем WiFi соединение с заданным интервалом
        if (millis() - lastWiFiCheck > 30000) {  // Каждые 30 секунд
            if (wifiConnected && WiFi.status() != WL_CONNECTED) {
                Serial.println("[Network Task] Переподключение к WiFi...");
                setupWiFi();
            }
            lastWiFiCheck = millis();
        }
        
        // Обслуживаем MQTT соединение
        if (wifiConnected && !mqtt_client.connected() && (millis() - lastMqttReconnectAttempt > MQTT_RETRY_INTERVAL)) {
            lastMqttReconnectAttempt = millis();
            if (mqttConnect()) {
                Serial.println("[Network Task] MQTT переподключено успешно");
                mqtt_client.publish("lora_hub/status", "online", true);
            }
        }
        
        // Если MQTT подключено, обрабатываем сообщения
        if (mqtt_client.connected()) {
            mqtt_client.loop();
        }
        
        // Обработка веб-запросов
        server.handleClient();
        
        // Проверяем очередь сообщений от задачи LoRa
        if (xQueueReceive(loraToNetworkQueue, &incomingMsg, 0) == pdTRUE) {
            // Добавляем задержку для стабилизации системы
            vTaskDelay(pdMS_TO_TICKS(10));
            
            // Обрабатываем сообщение в зависимости от типа
            if (incomingMsg.messageType == 1) {  // Метеоданные
                // Копируем данные метеодатчика в буфер публикации
                if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                    if (lastMeteoData.valid) {
                        // Копируем данные в буфер
                        meteoPublishBuffer.clear();
                        meteoPublishBuffer["temperature1"] = lastMeteoData.temperature1;
                        meteoPublishBuffer["temperature2"] = lastMeteoData.temperature2;
                        meteoPublishBuffer["humidity"] = lastMeteoData.humidity;
                        meteoPublishBuffer["pressure"] = lastMeteoData.pressure;
                        meteoPublishBuffer["battery"] = lastMeteoData.battery;
                        meteoPublishBuffer["rssi"] = lastMeteoData.rssi;
                        meteoPublishBuffer["timestamp"] = lastMeteoData.timestamp;
                        
                        // Добавляем флаги
                        meteoPublishBuffer["flags"] = lastMeteoData.flags;
                        
                        // Добавляем расшифровку флагов для удобства
                        JsonObject flags_info = meteoPublishBuffer.createNestedObject("flags_info");
                        flags_info["first_boot"] = (lastMeteoData.flags & FLAG_FIRST_BOOT) ? true : false;
                        flags_info["usb_power"] = (lastMeteoData.flags & FLAG_USB_POWER) ? true : false;
                        flags_info["low_battery"] = (lastMeteoData.flags & FLAG_LOW_BATTERY) ? true : false;
                        flags_info["aht_error"] = (lastMeteoData.flags & FLAG_AHT_ERROR) ? true : false;
                        flags_info["bmp_error"] = (lastMeteoData.flags & FLAG_BMP_ERROR) ? true : false;
                        
                        // Запоминаем ID устройства для автообнаружения
                        static uint16_t lastMeteoDeviceId = 0;
                        if (lastMeteoData.deviceId != lastMeteoDeviceId) {
                            publishMeteoDiscovery(lastMeteoData.deviceId);
                            lastMeteoDeviceId = lastMeteoData.deviceId;
                        }
                        
                        pendingMeteoPublication = true;
                        Serial.println("[Network] Данные метеодатчика скопированы в буфер для публикации");
                    }
                    xSemaphoreGive(meteoDataMutex);
                }
            } else if (incomingMsg.messageType == 2) {  // Данные электросети
                // Копируем данные электросети в буфер публикации
                if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                    Serial.println("[Network] Получен доступ к данным электросети");
                    if (lastPowerData.valid) {
                        // Копируем данные в буфер
                        powerPublishBuffer.clear();

                        if (!powerEnergyState.deviceInitialized || powerEnergyState.deviceId != lastPowerData.deviceId) {
                            powerEnergyState.deviceInitialized = true;
                            powerEnergyState.deviceId = lastPowerData.deviceId;
                            for (int i = 0; i < 3; i++) {
                                powerEnergyState.phaseInitialized[i] = false;
                                powerEnergyState.lastEnergy[i] = 0.0f;
                            }
                        }

                        bool phase1Available = (lastPowerData.flags & FLAG_PHASE1_ERROR) == 0;
                        bool phase2Available = (lastPowerData.flags & FLAG_PHASE2_ERROR) == 0;
                        bool phase3Available = (lastPowerData.flags & FLAG_PHASE3_ERROR) == 0;

                        if (phase1Available) {
                            powerPublishBuffer["voltage1"] = lastPowerData.voltage[0];
                            powerPublishBuffer["current1"] = lastPowerData.current[0];
                            powerPublishBuffer["power1"] = lastPowerData.power[0];
                            float energy1 = lastPowerData.energy[0];
                            if (!allowPowerEnergyBackstep && powerEnergyState.phaseInitialized[0] &&
                                (energy1 + ENERGY_BACKSTEP_EPS_KWH) < powerEnergyState.lastEnergy[0]) {
                                Serial.printf("[MQTT] Anti-backstep L1: %.3f -> %.3f (clamped)\n",
                                             powerEnergyState.lastEnergy[0], energy1);
                                energy1 = powerEnergyState.lastEnergy[0];
                            }
                            powerPublishBuffer["energy1"] = energy1;
                            powerEnergyState.lastEnergy[0] = energy1;
                            powerEnergyState.phaseInitialized[0] = true;
                            powerPublishBuffer["power_factor1"] = lastPowerData.powerFactor[0];
                        } else {
                            powerPublishBuffer["voltage1"] = 0;
                        }

                        if (phase2Available) {
                            powerPublishBuffer["voltage2"] = lastPowerData.voltage[1];
                            powerPublishBuffer["current2"] = lastPowerData.current[1];
                            powerPublishBuffer["power2"] = lastPowerData.power[1];
                            float energy2 = lastPowerData.energy[1];
                            if (!allowPowerEnergyBackstep && powerEnergyState.phaseInitialized[1] &&
                                (energy2 + ENERGY_BACKSTEP_EPS_KWH) < powerEnergyState.lastEnergy[1]) {
                                Serial.printf("[MQTT] Anti-backstep L2: %.3f -> %.3f (clamped)\n",
                                             powerEnergyState.lastEnergy[1], energy2);
                                energy2 = powerEnergyState.lastEnergy[1];
                            }
                            powerPublishBuffer["energy2"] = energy2;
                            powerEnergyState.lastEnergy[1] = energy2;
                            powerEnergyState.phaseInitialized[1] = true;
                            powerPublishBuffer["power_factor2"] = lastPowerData.powerFactor[1];
                        } else {
                            powerPublishBuffer["voltage2"] = 0;
                        }

                        if (phase3Available) {
                            powerPublishBuffer["voltage3"] = lastPowerData.voltage[2];
                            powerPublishBuffer["current3"] = lastPowerData.current[2];
                            powerPublishBuffer["power3"] = lastPowerData.power[2];
                            float energy3 = lastPowerData.energy[2];
                            if (!allowPowerEnergyBackstep && powerEnergyState.phaseInitialized[2] &&
                                (energy3 + ENERGY_BACKSTEP_EPS_KWH) < powerEnergyState.lastEnergy[2]) {
                                Serial.printf("[MQTT] Anti-backstep L3: %.3f -> %.3f (clamped)\n",
                                             powerEnergyState.lastEnergy[2], energy3);
                                energy3 = powerEnergyState.lastEnergy[2];
                            }
                            powerPublishBuffer["energy3"] = energy3;
                            powerEnergyState.lastEnergy[2] = energy3;
                            powerEnergyState.phaseInitialized[2] = true;
                            powerPublishBuffer["power_factor3"] = lastPowerData.powerFactor[2];
                        } else {
                            powerPublishBuffer["voltage3"] = 0;
                        }

                        // Разрешение отката используется только для одного подтвержденного цикла после reset_energy
                        allowPowerEnergyBackstep = false;

                        powerPublishBuffer["frequency"] = lastPowerData.frequency;
                        powerPublishBuffer["battery"] = lastPowerData.battery;
                        powerPublishBuffer["rssi"] = lastPowerData.rssi;
                        powerPublishBuffer["timestamp"] = lastPowerData.timestamp;
                        
                        // Добавляем флаги
                        powerPublishBuffer["flags"] = lastPowerData.flags;
                        
                        // Добавляем расшифровку флагов для удобства
                        JsonObject flags_info = powerPublishBuffer.createNestedObject("flags_info");
                        flags_info["first_boot"] = (lastPowerData.flags & FLAG_FIRST_BOOT) ? true : false;
                        flags_info["usb_power"] = (lastPowerData.flags & FLAG_USB_POWER) ? true : false;
                        flags_info["low_battery"] = (lastPowerData.flags & FLAG_LOW_BATTERY) ? true : false;
                        flags_info["phase1_error"] = (lastPowerData.flags & FLAG_PHASE1_ERROR) ? true : false;
                        flags_info["phase2_error"] = (lastPowerData.flags & FLAG_PHASE2_ERROR) ? true : false;
                        flags_info["phase3_error"] = (lastPowerData.flags & FLAG_PHASE3_ERROR) ? true : false;
                        flags_info["freq_error"] = (lastPowerData.flags & FLAG_FREQ_ERROR) ? true : false;
                        
                        // Запоминаем ID устройства для автообнаружения
                        static uint16_t lastPowerDeviceId = 0;
                        if (lastPowerData.deviceId != lastPowerDeviceId) {
                            publishPowerDiscovery(lastPowerData.deviceId);
                            lastPowerDeviceId = lastPowerData.deviceId;
                        }
                        
                        pendingPowerPublication = true;
                        Serial.println("[Network] Данные электросети скопированы в буфер для публикации");
                    }
                    xSemaphoreGive(powerDataMutex);
                    Serial.println("[Network] Мьютекс данных электросети освобожден");
                } else {
                    Serial.println("[Network] Не удалось получить доступ к данным электросети для копирования");
                }
            }
        }
        // Отложенная публикация данных из буферов
        if (pendingMeteoPublication && (millis() - lastMeteoPublishAttempt > publishRetryInterval)) {
            lastMeteoPublishAttempt = millis();
            
            // Публикуем данные метеодатчика из буфера
            String meteoId = "";
            
            // Безопасно получаем ID устройства
            if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (lastMeteoData.valid) {
                    meteoId = getUniqueId("meteo", lastMeteoData.deviceId);
                }
                xSemaphoreGive(meteoDataMutex);
            }
            
            if (meteoId.length() > 0) {
                char topic[100];
                snprintf(topic, sizeof(topic), "lora_hub/sensor/%s/state", meteoId.c_str());
                
                String jsonString;
                serializeJson(meteoPublishBuffer, jsonString);
                
                if (mqtt_client.publish(topic, jsonString.c_str())) {
                    Serial.println("[MQTT] Отправлены данные метеодатчика");
                    pendingMeteoPublication = false;  // Сбрасываем флаг после успешной публикации
                } else {
                    Serial.println("[MQTT] Ошибка отправки данных метеодатчика");
                }
            }
        }

        if (pendingPowerPublication && (millis() - lastPowerPublishAttempt > publishRetryInterval)) {
            lastPowerPublishAttempt = millis();
            
            // Публикуем данные электросети из буфера
            String powerId = "";
            
            // Безопасно получаем ID устройства
            if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (lastPowerData.valid) {
                    powerId = getUniqueId("power", lastPowerData.deviceId);
                }
                xSemaphoreGive(powerDataMutex);
            }
            
            if (powerId.length() > 0) {
                char topic[100];
                snprintf(topic, sizeof(topic), "lora_hub/sensor/%s/state", powerId.c_str());
                
                String jsonString;
                serializeJson(powerPublishBuffer, jsonString);
                
                if (mqtt_client.publish(topic, jsonString.c_str())) {
                    Serial.println("[MQTT] Отправлены данные датчика электросети");
                    pendingPowerPublication = false;  // Сбрасываем флаг после успешной публикации
                } else {
                    Serial.println("[MQTT] Ошибка отправки данных датчика электросети");
                }
            }
        }

        // Повторная NTP синхронизация каждые 6 часов
        if (wifiConnected && millis() - lastNtpSync > 21600000) {
            configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
            lastNtpSync = millis();
            Serial.println("[Network Task] NTP синхронизация времени");
        }
        
        // Проверка использования памяти
        if (millis() - lastHeapCheck > 60000) {  // Раз в минуту
            checkHeapMemory();
            lastHeapCheck = millis();
        }
        
        // Публикация системной информации через MQTT
        if (mqtt_client.connected() && (millis() - lastSystemPublishAttempt > SYSTEM_PUBLISH_INTERVAL)) {
            publishSystemStatus();
            lastSystemPublishAttempt = millis();
        }
        
        // "Кормим" сторожевой таймер
        esp_task_wdt_reset();
        
        // Неблокирующая пауза
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ==================== ФУНКЦИИ ДЛЯ LORA ====================

// LoRa callback функции
void OnTxDone(void) {
    Serial.println("[LoRa] ACK отправлен");
    state = STATE_RX;
}

void OnTxTimeout(void) {
    Radio.Sleep();
    Serial.println("[LoRa] Таймаут передачи ACK");
    state = STATE_RX;
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi_val, int8_t snr) {
    // Защищаем критическую секцию с помощью мьютекса
    if (xSemaphoreTake(loraMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        rssi = rssi_val;
        rxSize = size;
        if (size <= BUFFER_SIZE) {
            memcpy(rxpacket, payload, size);
            Radio.Sleep();
            Serial.printf("[LoRa] Пакет %d байт, RSSI=%d dBm, SNR=%d dB\n", size, rssi, snr);
            
            // Проверяем минимальный размер для хотя бы заголовка
            if (size < sizeof(PacketHeader)) {
                Serial.printf("[LoRa] Ошибка: пакет слишком короткий (%d байт)\n", size);
                state = STATE_RX;
            } else {
                state = STATE_PROCESS;
            }
        } else {
            Serial.printf("[LoRa] Ошибка: пакет слишком большой (%d байт)\n", size);
            state = STATE_RX;
        }
        xSemaphoreGive(loraMutex);
    }
}

// Функция обработки метеоданных
void processMeteoData() {
    if (rxSize != sizeof(MeteoSensorPacket)) {
        Serial.printf("[LoRa] Неверный размер метеопакета %d != %d\n", rxSize, sizeof(MeteoSensorPacket));
        state = STATE_RX;
        return;
    }
    
    MeteoSensorPacket* p = (MeteoSensorPacket*)rxpacket;
    
    // Проверяем, что заголовок и футер корректны
    if (p->header.header != 0xAA || p->footer != 0x55) {
        Serial.println("[LoRa] Неверная структура метеопакета (header/footer)");
        state = STATE_RX;
        return;
    }
    
    // Отдельно проверяем CRC
    if (!verifyMeteoPacketCRC(p)) {
        Serial.println("[LoRa] Ошибка CRC метеопакета");
        printRawPacket((uint8_t*)p, rxSize); // Выводим сырые данные для отладки
        state = STATE_RX;
        return;
    }
    
    // Захватываем мьютекс перед изменением общих данных
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        // Проверяем, является ли это новым устройством (первое получение данных)
        bool isNewDevice = !lastMeteoData.valid || (lastMeteoData.deviceId != p->header.deviceId);
        
        // Сохраняем данные метеодатчика
        lastMeteoData.deviceId    = p->header.deviceId;
        lastMeteoData.timestamp   = p->header.timestamp;
        lastMeteoData.temperature1 = p->temperature1;
        lastMeteoData.temperature2 = p->temperature2;
        lastMeteoData.humidity    = p->humidity;
        lastMeteoData.pressure    = p->pressure;
        lastMeteoData.battery     = p->battery;
        lastMeteoData.flags       = p->flags;
        lastMeteoData.rssi        = rssi;
        lastMeteoData.valid       = true;
        
        Serial.println("[LoRa] Данные метеодатчика сохранены");
        xSemaphoreGive(meteoDataMutex);
    } else {
        Serial.println("[LoRa] Ошибка доступа к метеоданным (таймаут мьютекса)");
    }
    
    // Отправляем ACK с командой, если есть ожидающая команда
    sendAckWithCommand(p->header.deviceId, pendingMeteoCmd.cmdCode, pendingMeteoCmd.cmdParam);
    
    // Сбрасываем команду после отправки
    pendingMeteoCmd.cmdCode = CMD_NONE;
    pendingMeteoCmd.cmdParam = 0;
}

// Функция обработки данных электросети
void processPowerData() {
    if (rxSize != sizeof(PowerSensorPacket)) {
        Serial.printf("[LoRa] Неверный размер пакета электросети %d != %d\n", rxSize, sizeof(PowerSensorPacket));
        state = STATE_RX;
        return;
    }
    
    PowerSensorPacket* p = (PowerSensorPacket*)rxpacket;
    
    // Проверяем, что заголовок и футер корректны
    if (p->header.header != 0xAA || p->footer != 0x55) {
        Serial.println("[LoRa] Неверная структура пакета электросети (header/footer)");
        state = STATE_RX;
        return;
    }
    
    // Отдельно проверяем CRC
    if (!verifyPowerPacketCRC(p)) {
        Serial.println("[LoRa] Ошибка CRC пакета электросети");
        printRawPacket((uint8_t*)p, rxSize); // Выводим сырые данные для отладки
        state = STATE_RX;
        return;
    }
    
    // Захватываем мьютекс перед изменением общих данных
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        Serial.println("[Debug] Мьютекс захвачен в processPowerData");
        
        // Проверяем, является ли это новым устройством (первое получение данных)
        bool isNewDevice = !lastPowerData.valid || (lastPowerData.deviceId != p->header.deviceId);
        
        // Сохраняем данные электросети
        lastPowerData.deviceId    = p->header.deviceId;
        lastPowerData.timestamp   = p->header.timestamp;
        
        for(int i = 0; i < 3; i++) {
            lastPowerData.voltage[i] = p->voltage[i];
            lastPowerData.current[i] = p->current[i];
            lastPowerData.power[i] = p->power[i];
            lastPowerData.energy[i] = p->energy[i];
            lastPowerData.powerFactor[i] = p->powerFactor[i];
        }
        
        lastPowerData.frequency   = p->frequency;
        lastPowerData.battery     = p->battery;
        lastPowerData.flags       = p->flags;
        lastPowerData.rssi        = rssi;
        lastPowerData.valid       = true;
    
        Serial.println("[LoRa] Данные электросети сохранены");
        Serial.println("[Debug] PowerData мьютекс освобожден в processPowerData");
        xSemaphoreGive(powerDataMutex);
    } else {
        Serial.println("[LoRa] Ошибка доступа к данным электросети (таймаут мьютекса)");
    }
    
    // Отправляем ACK с командой, если есть ожидающая команда
    sendAckWithCommand(p->header.deviceId, pendingPowerCmd.cmdCode, pendingPowerCmd.cmdParam);
    
    // Сбрасываем команду после отправки
    pendingPowerCmd.cmdCode = CMD_NONE;
    pendingPowerCmd.cmdParam = 0;
}

// Функция отправки ACK (с контролем ошибок)
void sendAckWithCommand(uint16_t deviceId, uint8_t cmdCode, uint32_t cmdParam) {
    AckPacket ack;
    ack.header       = 0xBB;
    ack.deviceId     = deviceId;
    ack.hubTimestamp = getCurrentTimestamp();
    ack.ackCode      = 0x01;
    ack.cmdCode      = cmdCode;
    ack.cmdParam     = cmdParam;
    ack.footer       = 0xCC;
    ack.crc          = 0;
    // Используем такой же метод расчета CRC как в датчиках
    ack.crc          = calculateCRC16((uint8_t*)&ack, offsetof(AckPacket, crc));
    
    Serial.printf("[LoRa] Отправка ACK для %d", deviceId);
    if (cmdCode != CMD_NONE) {
        Serial.printf(" с командой 0x%02X (параметр: %u)", cmdCode, cmdParam);
    }
    Serial.printf(" (CRC=0x%04X)\n", ack.crc);
    
    // Защищаем отправку через LoRa
    if (xSemaphoreTake(loraMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        Radio.Send((uint8_t*)&ack, sizeof(ack));
        state = LOWPOWER;
        xSemaphoreGive(loraMutex);
    } else {
        Serial.println("[LoRa] Не удалось захватить мьютекс для отправки ACK");
    }
}

// Вспомогательные функции для LoRa
void printRawPacket(const uint8_t* data, size_t len) {
    Serial.print("[RAW] ");
    for (size_t i = 0; i < len && i < 64; i++) { // Увеличиваем лимит до 64 байт для полной диагностики
        Serial.printf("%02X ", data[i]);
        // Добавляем перевод строки каждые 16 байт для лучшей читаемости
        if ((i + 1) % 16 == 0 && i < len - 1) {
            Serial.print("\n      ");
        }
    }
    if (len > 64) Serial.print("...");
    Serial.println();
}

// Функция для вывода данных датчика электросети в человекочитаемом формате
void printPowerPacketHuman(const PowerSensorPacket* p) {
    Serial.println("[POWER] Принятый пакет:");
    Serial.printf("  Header: 0x%02X, DeviceID: 0x%04X, Type: 0x%02X, Timestamp: %u (%s)\n",
        p->header.header, p->header.deviceId, p->header.sensorType, 
        p->header.timestamp, formatTime(p->header.timestamp).c_str());
    for(int i=0;i<3;i++) {
        Serial.printf("  Фаза %c: U=%.2fV I=%.3fA P=%.2fW E=%.3fkWh PF=%.3f\n", 
                     'A'+i, p->voltage[i], p->current[i], p->power[i], p->energy[i], p->powerFactor[i]);
    }
    Serial.printf("  Частота: %.2f Гц\n", p->frequency);
    Serial.printf("  Батарея: %d%%, Флаги: 0x%02X, CRC: 0x%04X, Footer: 0x%02X\n", 
                 p->battery, p->flags, p->crc, p->footer);
}

// Функции для расчета и проверки CRC
uint16_t calculateCRC16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    
    // Для отладки
    if (length > 200) {
        Serial.printf("[CRC] ВНИМАНИЕ: Подозрительно большая длина данных для CRC: %u\n", length);
        length = 200; // Ограничиваем для безопасности
    }
    
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

bool verifyMeteoPacketCRC(const MeteoSensorPacket* packet) {
    // Создаем временную копию для вычисления CRC
    MeteoSensorPacket tmp = *packet;
    uint16_t recv = packet->crc; // Сохраняем полученный CRC
    tmp.crc = 0; // Обнуляем поле CRC для расчета
    
    // Используем offsetof для точного определения длины данных до поля CRC
    uint16_t calc = calculateCRC16((uint8_t*)&tmp, offsetof(MeteoSensorPacket, crc));
    
    // Сравниваем вычисленный и полученный CRC
    bool result = (recv == calc);
    if (!result) {
        Serial.printf("[CRC] Meteo: полученный=0x%04X, вычисленный=0x%04X\n", recv, calc);
    }
    return result;
}

bool verifyPowerPacketCRC(const PowerSensorPacket* packet) {
    // Создаем временную копию для вычисления CRC
    PowerSensorPacket tmp = *packet;
    uint16_t recv = packet->crc; // Сохраняем полученный CRC
    tmp.crc = 0; // Обнуляем поле CRC для расчета
    
    // Используем offsetof для точного определения длины данных до поля CRC
    uint16_t calc = calculateCRC16((uint8_t*)&tmp, offsetof(PowerSensorPacket, crc));
    
    // Сравниваем вычисленный и полученный CRC
    bool result = (recv == calc);
    if (!result) {
        Serial.printf("[CRC] Power: полученный=0x%04X, вычисленный=0x%04X\n", recv, calc);
    }
    return result;
}

// ==================== ФУНКЦИИ ДЛЯ WIFI И MQTT ====================

// Функция для настройки WiFi
void setupWiFi() {
    // Пробуем подключиться к WiFi с несколькими попытками
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    Serial.print("[WiFi] Подключение");
    int attempts = 0;
    int maxAttempts = 30; // Увеличиваем максимальное количество попыток
    
    while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    if (WiFi.status() == WL_CONNECTED) {
        wifiConnected = true;
        Serial.printf("\n[WiFi] Подключен, IP: %s\n", WiFi.localIP().toString().c_str());
        
        // Настраиваем NTP и ждем синхронизации
        configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
        Serial.println("[NTP] Ожидание синхронизации времени...");
        
        struct tm timeinfo;
        int retries = 0;
        while (!getLocalTime(&timeinfo) && retries < 5) {
            Serial.print(".");
            delay(1000);
            retries++;
        }
        
        if (getLocalTime(&timeinfo)) {
            char timeString[64];
            strftime(timeString, sizeof(timeString), "%Y-%m-%d %H:%M:%S", &timeinfo);
            Serial.printf("\n[NTP] Текущее время: %s\n", timeString);
            ntpSynchronized = true;
        } else {
            Serial.println("\n[NTP] Не удалось получить время с сервера");
        }
        
        lastNtpSync = millis();
    } else {
        Serial.println("\n[WiFi] Ошибка подключения");
    }
}

// Функция для подключения к MQTT брокеру
bool mqttConnect() {
    if (mqtt_client.connected()) {
        return true;
    }
    
    Serial.println("[MQTT] Попытка подключения к MQTT...");
    
    // Добавляем параметр "will" для статуса доступности
    if (mqtt_client.connect(mqtt_client_id, mqtt_user, mqtt_password,
                         "lora_hub/status", 0, true, "offline")) {
        Serial.println("[MQTT] Подключено");
        
        // Уведомляем о доступности
        mqtt_client.publish("lora_hub/status", "online", true);
        
        // Публикуем конфигурацию автообнаружения для хаба
        publishHubDiscovery();
        
        return true;
    } else {
        Serial.printf("[MQTT] Ошибка подключения, rc=%d\n", mqtt_client.state());
        return false;
    }
}

// Функция для создания уникального идентификатора устройства
String getUniqueId(const char* prefix, uint16_t deviceId) {
    char uniqueId[50];
    snprintf(uniqueId, sizeof(uniqueId), "%s_%04x", prefix, deviceId);
    return String(uniqueId);
}

// Функция форматирования времени
String formatTime(uint32_t timestamp) {
    struct tm timeinfo;
    time_t rawtime = timestamp;
    localtime_r(&rawtime, &timeinfo);
    char buffer[25];
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
    return String(buffer);
}

// Получение текущего времени (улучшенная версия с учетом ошибок)
unsigned long getCurrentTimestamp() {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
        time_t now = mktime(&timeinfo);
        return (unsigned long)now;
    }
    
    // Если NTP не синхронизирован, используем относительное время от загрузки
    unsigned long uptime = millis() / 1000;
    
    // Используем базовую временную метку если не удалось получить локальное время
    // 1 января 2025 года 00:00:00 UTC
    const unsigned long baseTimestamp = 1735689600UL;
    
    return baseTimestamp + uptime;
}

// Функции для публикации конфигурации автообнаружения (не изменены, но требуется больше памяти)
void publishMeteoDiscovery(uint16_t deviceId) {
    DynamicJsonDocument doc(1024);
    String uniqueId = getUniqueId("meteo", deviceId);
    char topic[100];
    char message[512];
    
    // Конфигурация для температуры 1
    snprintf(topic, sizeof(topic), "%s/sensor/%s_temp1/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Температура 1";
    doc["unique_id"] = uniqueId + "_temp1";
    doc["device_class"] = "temperature";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "°C";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.temperature1 }}";
    doc["availability_topic"] = "lora_hub/status";
    doc["payload_available"] = "online";
    doc["payload_not_available"] = "offline";
    
    // Добавляем информацию об устройстве
    JsonObject device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    device["name"] = "LoRa Метеодатчик " + String(deviceId);
    device["manufacturer"] = "Timofey Sobolev";
    device["model"] = "LoRa Метеодатчик";
    device["sw_version"] = "1.0";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для температуры 2
    snprintf(topic, sizeof(topic), "%s/sensor/%s_temp2/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Температура 2";
    doc["unique_id"] = uniqueId + "_temp2";
    doc["device_class"] = "temperature";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "°C";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.temperature2 }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    device["name"] = "LoRa Метеодатчик " + String(deviceId);
    device["manufacturer"] = "Timofey Sobolev";
    device["model"] = "LoRa Метеодатчик";
    device["sw_version"] = "1.0";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для влажности
    snprintf(topic, sizeof(topic), "%s/sensor/%s_humidity/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Влажность";
    doc["unique_id"] = uniqueId + "_humidity";
    doc["device_class"] = "humidity";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.humidity }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для давления
    snprintf(topic, sizeof(topic), "%s/sensor/%s_pressure/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Давление";
    doc["unique_id"] = uniqueId + "_pressure";
    doc["device_class"] = "pressure";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "hPa";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.pressure }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для батареи
    snprintf(topic, sizeof(topic), "%s/sensor/%s_battery/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Батарея";
    doc["unique_id"] = uniqueId + "_battery";
    doc["device_class"] = "battery";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.battery }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для RSSI
    snprintf(topic, sizeof(topic), "%s/sensor/%s_rssi/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Уровень сигнала";
    doc["unique_id"] = uniqueId + "_rssi";
    doc["device_class"] = "signal_strength";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.rssi }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";
    
    // Сенсор флагов
    snprintf(topic, sizeof(topic), "%s/sensor/%s_flags/config", 
            mqtt_discovery_prefix, uniqueId.c_str());

    doc.clear();
    doc["name"] = "Флаги";
    doc["unique_id"] = uniqueId + "_flags";
    doc["icon"] = "mdi:flag";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.flags }}";
    doc["availability_topic"] = "lora_hub/status";

    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_meteo_" + String(deviceId) + "\"]";

    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    Serial.println("[MQTT] Опубликована конфигурация автообнаружения для метеодатчика " + String(deviceId));
}

// Публикация конфигурации автообнаружения для датчика электросети
void publishPowerDiscovery(uint16_t deviceId) {
    DynamicJsonDocument doc(1024);
    String uniqueId = getUniqueId("power", deviceId);
    char topic[100];
    char message[512];
    
    // Создаём конфигурацию для каждой фазы и каждого параметра
    for (int phase = 1; phase <= 3; phase++) {
        int idx = phase - 1;
        
        // Напряжение
        snprintf(topic, sizeof(topic), "%s/sensor/%s_voltage%d/config", 
                mqtt_discovery_prefix, uniqueId.c_str(), phase);
        
        doc.clear();
        doc["name"] = "Напряжение фаза " + String(phase);
        doc["unique_id"] = uniqueId + "_voltage" + String(phase);
        doc["device_class"] = "voltage";
        doc["state_class"] = "measurement";
        doc["unit_of_measurement"] = "V";
        doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
        doc["value_template"] = "{{ value_json.voltage" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        
        // Добавляем информацию об устройстве
        JsonObject device = doc.createNestedObject("device");
        device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
        device["name"] = "LoRa Датчик электросети " + String(deviceId);
        device["manufacturer"] = "Timofey Sobolev";
        device["model"] = "LoRa Датчик электросети";
        device["sw_version"] = "1.0";
        
        serializeJson(doc, message);
        mqtt_client.publish(topic, message, true);
        
        // Ток
        snprintf(topic, sizeof(topic), "%s/sensor/%s_current%d/config", 
                mqtt_discovery_prefix, uniqueId.c_str(), phase);
        
        doc.clear();
        doc["name"] = "Ток фаза " + String(phase);
        doc["unique_id"] = uniqueId + "_current" + String(phase);
        doc["device_class"] = "current";
        doc["state_class"] = "measurement";
        doc["unit_of_measurement"] = "A";
        doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
        doc["value_template"] = "{{ value_json.current" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        
        // Используем то же устройство
        device = doc.createNestedObject("device");
        device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
        
        serializeJson(doc, message);
        mqtt_client.publish(topic, message, true);
        
        // Мощность
        snprintf(topic, sizeof(topic), "%s/sensor/%s_power%d/config", 
                mqtt_discovery_prefix, uniqueId.c_str(), phase);
        
        doc.clear();
        doc["name"] = "Мощность фаза " + String(phase);
        doc["unique_id"] = uniqueId + "_power" + String(phase);
        doc["device_class"] = "power";
        doc["state_class"] = "measurement";
        doc["unit_of_measurement"] = "W";
        doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
        doc["value_template"] = "{{ value_json.power" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        
        // Используем то же устройство
        device = doc.createNestedObject("device");
        device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
        
        serializeJson(doc, message);
        mqtt_client.publish(topic, message, true);
        
        // Энергия (счетчик)
        snprintf(topic, sizeof(topic), "%s/sensor/%s_energy%d/config", 
                mqtt_discovery_prefix, uniqueId.c_str(), phase);
        
        doc.clear();
        doc["name"] = "Энергия фаза " + String(phase);
        doc["unique_id"] = uniqueId + "_energy" + String(phase);
        doc["device_class"] = "energy";
        doc["state_class"] = "total_increasing";
        doc["unit_of_measurement"] = "kWh";
        doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
        doc["value_template"] = "{{ value_json.energy" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        
        // Используем то же устройство
        device = doc.createNestedObject("device");
        device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
        
        serializeJson(doc, message);
        mqtt_client.publish(topic, message, true);
        
        // Коэффициент мощности
        snprintf(topic, sizeof(topic), "%s/sensor/%s_power_factor%d/config", 
                mqtt_discovery_prefix, uniqueId.c_str(), phase);
        
        doc.clear();
        doc["name"] = "Коэффициент мощности фаза " + String(phase);
        doc["unique_id"] = uniqueId + "_power_factor" + String(phase);
        doc["state_class"] = "measurement";
        doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
        doc["value_template"] = "{{ value_json.power_factor" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        
        // Используем то же устройство
        device = doc.createNestedObject("device");
        device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
        
        serializeJson(doc, message);
        mqtt_client.publish(topic, message, true);
    }
    
    // Частота сети
    snprintf(topic, sizeof(topic), "%s/sensor/%s_frequency/config", 
            mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Частота сети";
    doc["unique_id"] = uniqueId + "_frequency";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "Hz";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.frequency }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    JsonObject device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Батарея
    snprintf(topic, sizeof(topic), "%s/sensor/%s_battery/config", 
            mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Батарея";
    doc["unique_id"] = uniqueId + "_battery";
    doc["device_class"] = "battery";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.battery }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // RSSI
    snprintf(topic, sizeof(topic), "%s/sensor/%s_rssi/config", 
            mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Уровень сигнала";
    doc["unique_id"] = uniqueId + "_rssi";
    doc["device_class"] = "signal_strength";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.rssi }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";
    
    // Сенсор флагов
    snprintf(topic, sizeof(topic), "%s/sensor/%s_flags/config", 
            mqtt_discovery_prefix, uniqueId.c_str());

    doc.clear();
    doc["name"] = "Флаги";
    doc["unique_id"] = uniqueId + "_flags";
    doc["icon"] = "mdi:flag";
    doc["state_topic"] = "lora_hub/sensor/" + uniqueId + "/state";
    doc["value_template"] = "{{ value_json.flags }}";
    doc["availability_topic"] = "lora_hub/status";

    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_power_" + String(deviceId) + "\"]";

    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    Serial.println("[MQTT] Опубликована конфигурация автообнаружения для датчика электросети " + String(deviceId));
}

// Публикация конфигурации автообнаружения для хаба
void publishHubDiscovery() {
    DynamicJsonDocument doc(1024);
    String uniqueId = "lora_hub";
    char topic[100];
    char message[512];
    
    // Добавляем информацию об устройстве
    JsonObject device;
    
    // Конфигурация для свободной памяти - первый сенсор, инициализируем устройство здесь
    snprintf(topic, sizeof(topic), "%s/sensor/%s_free_heap/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Свободная память хаба";
    doc["unique_id"] = uniqueId + "_free_heap";
    doc["icon"] = "mdi:memory";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "bytes";
    doc["state_topic"] = "lora_hub/system/state";
    doc["value_template"] = "{{ value_json.free_heap }}";
    doc["availability_topic"] = "lora_hub/status";
    doc["payload_available"] = "online";
    doc["payload_not_available"] = "offline";
    
    // Добавляем информацию об устройстве
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_hub_main\"]";
    device["name"] = "LoRa Hub";
    device["manufacturer"] = "Timofey Sobolev";
    device["model"] = "LoRa Hub ESP32-S3";
    device["sw_version"] = "1.0";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для RSSI WiFi
    snprintf(topic, sizeof(topic), "%s/sensor/%s_wifi_rssi/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Уровень сигнала WiFi";
    doc["unique_id"] = uniqueId + "_wifi_rssi";
    doc["device_class"] = "signal_strength";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"] = "lora_hub/system/state";
    doc["value_template"] = "{{ value_json.wifi_rssi }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_hub_main\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    // Конфигурация для времени работы
    snprintf(topic, sizeof(topic), "%s/sensor/%s_uptime/config", 
             mqtt_discovery_prefix, uniqueId.c_str());
    
    doc.clear();
    doc["name"] = "Время работы хаба";
    doc["unique_id"] = uniqueId + "_uptime";
    doc["icon"] = "mdi:clock-outline";
    doc["state_class"] = "measurement";
    doc["unit_of_measurement"] = "s";
    doc["state_topic"] = "lora_hub/system/state";
    doc["value_template"] = "{{ value_json.uptime }}";
    doc["availability_topic"] = "lora_hub/status";
    
    // Используем то же устройство
    device = doc.createNestedObject("device");
    device["identifiers"] = "[\"lora_hub_main\"]";
    
    serializeJson(doc, message);
    mqtt_client.publish(topic, message, true);
    
    Serial.println("[MQTT] Опубликована конфигурация автообнаружения для хаба");
}

// Публикация системной информации в MQTT
void publishSystemStatus() {
    if (!mqtt_client.connected()) {
        return;
    }
    
    DynamicJsonDocument sysDoc(512);
    
    // Добавляем общую информацию о системе
    sysDoc["free_heap"] = ESP.getFreeHeap();
    sysDoc["min_free_heap"] = ESP.getMinFreeHeap();
    sysDoc["max_alloc_heap"] = ESP.getMaxAllocHeap();
    sysDoc["wifi_rssi"] = WiFi.RSSI();
    sysDoc["wifi_ip"] = WiFi.localIP().toString();
    sysDoc["uptime"] = millis() / 1000;
    sysDoc["web_server_enabled"] = true;
    
    // Информация о батарее отключена
    
    String jsonString;
    serializeJson(sysDoc, jsonString);
    
    mqtt_client.publish("lora_hub/system/state", jsonString.c_str(), true);
    Serial.println("[MQTT] Опубликована системная информация");
}

// ==================== ФУНКЦИИ ДЛЯ ВЕБ-СЕРВЕРА ====================

// Обработчик веб запросов (оптимизирован для экономии памяти)
void handleRoot() {
    // Используем PSRAM или heap для хранения HTML
    char* html = NULL;
    size_t htmlLen = 8192; // Увеличиваем размер для всех данных
    
    // Пробуем выделить память (PSRAM или heap)
    if (esp_psram_is_initialized()) {
        html = (char*)heap_caps_malloc(htmlLen, MALLOC_CAP_SPIRAM);
    }
    
    if (html == NULL) {
        html = (char*)malloc(htmlLen);
        if (html == NULL) {
            server.send(500, "text/plain", "Ошибка выделения памяти");
            return;
        }
    }

    // Базовый HTML и заголовок
    snprintf(html, htmlLen,
        "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<title>LoRa Hub</title>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        "<style>body{font-family:Arial,sans-serif;margin:20px;line-height:1.6}"
        ".sensor-box{border:1px solid #ddd;padding:15px;margin-bottom:20px;border-radius:5px}"
        "h2{color:#0066cc;margin-top:0}.phase{margin-left:20px}"
        ".error{color:red;font-weight:bold}.warning{color:orange}"
        ".ok{color:green}.status{margin-left:10px;padding:2px 6px;border-radius:3px}"
        ".command{border:1px solid #ccc;padding:10px;margin-top:10px;border-radius:5px;background:#f9f9f9}"
        ".btn{background:#4CAF50;color:white;padding:8px 12px;border:none;cursor:pointer;border-radius:4px;margin-right:5px}"
        ".btn-warn{background:#ff9800}.btn-danger{background:#f44336}"
        "input[type=number]{padding:6px;width:80px;}</style>"
        "</head><body>"
        "<h1>LoRa Hub: данные датчиков</h1>");
    
    // Информация о системе и статус
    int freeHeap = ESP.getFreeHeap();
    char sysInfo[256];
    
    snprintf(sysInfo, sizeof(sysInfo),
        "<div style='margin-bottom:15px;padding:5px 10px;background:#f0f0f0;border:1px solid #ddd;'>"
        "<strong>Система:</strong> Dual-Core ESP32-S3, MQTT: %s, Память: %d байт свободно, Время работы: %u сек</div>",
        mqtt_client.connected() ? "<span class='ok'>Подключен</span>" : "<span class='error'>Отключен</span>",
        freeHeap, millis()/1000);
    
    strncat(html, sysInfo, htmlLen - strlen(html) - 1);
    
    // Метеоданные
    strncat(html, "<div class='sensor-box'>", htmlLen - strlen(html) - 1);
    strncat(html, "<h2>Метеодатчик</h2>", htmlLen - strlen(html) - 1);
    
    // Захват мьютекса для безопасного доступа к данным
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (lastMeteoData.valid) {
            char meteoInfo[1024];
            snprintf(meteoInfo, sizeof(meteoInfo),
                "<ul>"
                "<li><strong>Устройство:</strong> %u</li>"
                "<li><strong>Время датчика:</strong> %s</li>"
                "<li><strong>Температура 1:</strong> %.1f °C</li>"
                "<li><strong>Температура 2:</strong> %.1f °C</li>"
                "<li><strong>Влажность:</strong> %.1f %%</li>"
                "<li><strong>Давление:</strong> %.1f hPa</li>",
                lastMeteoData.deviceId, 
                formatTime(lastMeteoData.timestamp).c_str(),
                lastMeteoData.temperature1,
                lastMeteoData.temperature2,
                lastMeteoData.humidity,
                lastMeteoData.pressure);
                
            strncat(html, meteoInfo, htmlLen - strlen(html) - 1);
            
            // Отображение заряда батареи с индикацией цветом
            String batteryClass = "ok";
            if (lastMeteoData.battery < 15) {
                batteryClass = "error";
            } else if (lastMeteoData.battery < 30) {
                batteryClass = "warning";
            }
            
            char batteryInfo[256];
            snprintf(batteryInfo, sizeof(batteryInfo),
                "<li><strong>Батарея:</strong> %d%% <span class='%s status'>%s</span></li>",
                lastMeteoData.battery, 
                batteryClass.c_str(),
                ((lastMeteoData.flags & FLAG_USB_POWER) ? "USB" : 
                ((lastMeteoData.flags & FLAG_LOW_BATTERY) ? "НИЗКИЙ" : "OK")));
            
            strncat(html, batteryInfo, htmlLen - strlen(html) - 1);
            
            // Расшифровка флагов
            char flagsInfo[512];
            snprintf(flagsInfo, sizeof(flagsInfo),
                "<li><strong>Флаги:</strong> 0x%02X"
                "<ul>",
                lastMeteoData.flags);
            
            strncat(html, flagsInfo, htmlLen - strlen(html) - 1);
            
            if (lastMeteoData.flags & FLAG_FIRST_BOOT) {
                strncat(html, "<li>Первая загрузка</li>", htmlLen - strlen(html) - 1);
            }
            if (lastMeteoData.flags & FLAG_USB_POWER) {
                strncat(html, "<li>Питание от USB</li>", htmlLen - strlen(html) - 1);
            }
            if (lastMeteoData.flags & FLAG_LOW_BATTERY) {
                strncat(html, "<li class='error'>Низкий заряд батареи</li>", htmlLen - strlen(html) - 1);
            }
            if (lastMeteoData.flags & FLAG_AHT_ERROR) {
                strncat(html, "<li class='error'>Ошибка датчика температуры/влажности</li>", htmlLen - strlen(html) - 1);
            }
            if (lastMeteoData.flags & FLAG_BMP_ERROR) {
                strncat(html, "<li class='error'>Ошибка датчика давления</li>", htmlLen - strlen(html) - 1);
            }
            
            strncat(html, "</ul></li>", htmlLen - strlen(html) - 1);
            
            // Уровень сигнала с индикацией цветом
            String rssiClass = "ok";
            if (lastMeteoData.rssi < -100) {
                rssiClass = "error";
            } else if (lastMeteoData.rssi < -85) {
                rssiClass = "warning";
            }
            
            char rssiInfo[256];
            snprintf(rssiInfo, sizeof(rssiInfo),
                "<li><strong>RSSI:</strong> %d dBm <span class='%s status'>%s</span></li>"
                "</ul>",
                lastMeteoData.rssi,
                rssiClass.c_str(),
                (lastMeteoData.rssi < -100 ? "ПЛОХОЙ" : 
                (lastMeteoData.rssi < -85 ? "СЛАБЫЙ" : "ХОРОШИЙ")));
            
            strncat(html, rssiInfo, htmlLen - strlen(html) - 1);
            
            // Команды для метеодатчика
            strncat(html, "<div class='command'>"
                    "<h3>Управление метеодатчиком</h3>"
                    
                    "<form action='/cmd' method='GET'>"
                    "<input type='hidden' name='device' value='meteo'>"
                    "<input type='hidden' name='cmd' value='clear_queue'>"
                    "<button class='btn' type='submit'>Очистить очередь</button>"
                    "</form><br>"
                    
                    "<form action='/cmd' method='GET'>"
                    "<input type='hidden' name='device' value='meteo'>"
                    "<input type='hidden' name='cmd' value='set_interval'>"
                    "<label>Интервал отправки (сек):</label> "
                    "<input type='number' name='param' min='10' max='86400' value='60' required> "
                    "<button class='btn' type='submit'>Установить</button>"
                    "</form>"
                    
                    "</div>", htmlLen - strlen(html) - 1);
        } else {
            strncat(html, "<p>Нет принятых данных.</p>", htmlLen - strlen(html) - 1);
        }
        xSemaphoreGive(meteoDataMutex);
    } else {
        strncat(html, "<p>Не удалось получить доступ к данным</p>", htmlLen - strlen(html) - 1);
    }
    
    strncat(html, "</div>", htmlLen - strlen(html) - 1);

    // Данные электросети
    strncat(html, "<div class='sensor-box'>", htmlLen - strlen(html) - 1);
    strncat(html, "<h2>Датчик электросети</h2>", htmlLen - strlen(html) - 1);
    
    // Захват мьютекса для безопасного доступа к данным электросети
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (lastPowerData.valid) {
            char powerInfo[1024];
            snprintf(powerInfo, sizeof(powerInfo),
                "<ul>"
                "<li><strong>Устройство:</strong> %u</li>"
                "<li><strong>Время датчика:</strong> %s</li>"
                "<li><strong>Частота сети:</strong> %.2f Гц</li>",
                lastPowerData.deviceId, 
                formatTime(lastPowerData.timestamp).c_str(),
                lastPowerData.frequency);
                
            strncat(html, powerInfo, htmlLen - strlen(html) - 1);
            
            // Фаза 1
            char phase1Info[512];
            snprintf(phase1Info, sizeof(phase1Info),
                "<li><strong>Фаза 1:</strong>"
                "<ul class='phase'>"
                "<li>Напряжение: %.1f В</li>"
                "<li>Ток: %.3f А</li>"
                "<li>Мощность: %.1f Вт</li>"
                "<li>Энергия: %.3f кВтч</li>"
                "<li>Коэф. мощности: %.3f</li>"
                "</ul></li>",
                lastPowerData.voltage[0],
                lastPowerData.current[0],
                lastPowerData.power[0],
                lastPowerData.energy[0],
                lastPowerData.powerFactor[0]);
                
            strncat(html, phase1Info, htmlLen - strlen(html) - 1);
            
            // Фаза 2
            char phase2Info[512];
            snprintf(phase2Info, sizeof(phase2Info),
                "<li><strong>Фаза 2:</strong>"
                "<ul class='phase'>"
                "<li>Напряжение: %.1f В</li>"
                "<li>Ток: %.3f А</li>"
                "<li>Мощность: %.1f Вт</li>"
                "<li>Энергия: %.3f кВтч</li>"
                "<li>Коэф. мощности: %.3f</li>"
                "</ul></li>",
                lastPowerData.voltage[1],
                lastPowerData.current[1],
                lastPowerData.power[1],
                lastPowerData.energy[1],
                lastPowerData.powerFactor[1]);
                
            strncat(html, phase2Info, htmlLen - strlen(html) - 1);
            
            // Фаза 3
            char phase3Info[512];
            snprintf(phase3Info, sizeof(phase3Info),
                "<li><strong>Фаза 3:</strong>"
                "<ul class='phase'>"
                "<li>Напряжение: %.1f В</li>"
                "<li>Ток: %.3f А</li>"
                "<li>Мощность: %.1f Вт</li>"
                "<li>Энергия: %.3f кВтч</li>"
                "<li>Коэф. мощности: %.3f</li>"
                "</ul></li>",
                lastPowerData.voltage[2],
                lastPowerData.current[2],
                lastPowerData.power[2],
                lastPowerData.energy[2],
                lastPowerData.powerFactor[2]);
                
            strncat(html, phase3Info, htmlLen - strlen(html) - 1);
            
            // Отображение заряда батареи с индикацией цветом
            String batteryClass = "ok";
            if (lastPowerData.battery < 15) {
                batteryClass = "error";
            } else if (lastPowerData.battery < 30) {
                batteryClass = "warning";
            }
            
            char batteryInfo[256];
            snprintf(batteryInfo, sizeof(batteryInfo),
                "<li><strong>Батарея:</strong> %d%% <span class='%s status'>%s</span></li>",
                lastPowerData.battery,
                batteryClass.c_str(),
                ((lastPowerData.flags & FLAG_USB_POWER) ? "USB" : 
                ((lastPowerData.flags & FLAG_LOW_BATTERY) ? "НИЗКИЙ" : "OK")));
                
            strncat(html, batteryInfo, htmlLen - strlen(html) - 1);
            
            // Расшифровка флагов для датчика электросети
            char flagsInfo[512];
            snprintf(flagsInfo, sizeof(flagsInfo),
                "<li><strong>Флаги:</strong> 0x%02X"
                "<ul>",
                lastPowerData.flags);
                
            strncat(html, flagsInfo, htmlLen - strlen(html) - 1);
            
            if (lastPowerData.flags & FLAG_FIRST_BOOT) {
                strncat(html, "<li>Первая загрузка</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_USB_POWER) {
                strncat(html, "<li>Питание от USB</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_LOW_BATTERY) {
                strncat(html, "<li class='error'>Низкий заряд батареи</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_PHASE1_ERROR) {
                strncat(html, "<li class='error'>Ошибка измерения фазы 1</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_PHASE2_ERROR) {
                strncat(html, "<li class='error'>Ошибка измерения фазы 2</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_PHASE3_ERROR) {
                strncat(html, "<li class='error'>Ошибка измерения фазы 3</li>", htmlLen - strlen(html) - 1);
            }
            if (lastPowerData.flags & FLAG_FREQ_ERROR) {
                strncat(html, "<li class='error'>Ошибка измерения частоты</li>", htmlLen - strlen(html) - 1);
            }
            
            strncat(html, "</ul></li>", htmlLen - strlen(html) - 1);
            
            // Уровень сигнала с индикацией для датчика электросети
            String rssiClass = "ok";
            if (lastPowerData.rssi < -100) {
                rssiClass = "error";
            } else if (lastPowerData.rssi < -85) {
                rssiClass = "warning";
            }
            
            char rssiInfo[256];
            snprintf(rssiInfo, sizeof(rssiInfo),
                "<li><strong>RSSI:</strong> %d dBm <span class='%s status'>%s</span></li>"
                "</ul>",
                lastPowerData.rssi, 
                rssiClass.c_str(),
                (lastPowerData.rssi < -100 ? "ПЛОХОЙ" : 
                (lastPowerData.rssi < -85 ? "СЛАБЫЙ" : "ХОРОШИЙ")));
                
            strncat(html, rssiInfo, htmlLen - strlen(html) - 1);
            
            // Команды для датчика электросети
            strncat(html, "<div class='command'>"
                    "<h3>Управление датчиком электросети</h3>"
                    
                    "<div style='display:flex;flex-wrap:wrap;gap:10px;margin-bottom:10px'>"
                    
                    "<form action='/cmd' method='GET'>"
                    "<input type='hidden' name='device' value='power'>"
                    "<input type='hidden' name='cmd' value='clear_queue'>"
                    "<button class='btn' type='submit'>Очистить очередь</button>"
                    "</form>"
                    
                    "<form action='/cmd' method='GET'>"
                    "<input type='hidden' name='device' value='power'>"
                    "<input type='hidden' name='cmd' value='reset_energy'>"
                    "<button class='btn btn-warn' type='submit'>Сбросить счетчики</button>"
                    "</form>"
                    "</div>"
                    
                    "<form action='/cmd' method='GET'>"
                    "<input type='hidden' name='device' value='power'>"
                    "<input type='hidden' name='cmd' value='set_interval'>"
                    "<label>Интервал отправки (сек):</label> "
                    "<input type='number' name='param' min='10' max='86400' value='60' required> "
                    "<button class='btn' type='submit'>Установить</button>"
                    "</form>"
                    
                    "</div>", htmlLen - strlen(html) - 1);
        } else {
            strncat(html, "<p>Нет принятых данных.</p>", htmlLen - strlen(html) - 1);
        }
        xSemaphoreGive(powerDataMutex);
    } else {
        strncat(html, "<p>Не удалось получить доступ к данным</p>", htmlLen - strlen(html) - 1);
    }
    
    strncat(html, "</div>", htmlLen - strlen(html) - 1);
    
    // Информация о последнем обновлении
    char timeInfo[100];
    snprintf(timeInfo, sizeof(timeInfo),
        "<p><small>Последнее обновление: %s</small></p>",
        formatTime(getCurrentTimestamp()).c_str());
        
    strncat(html, timeInfo, htmlLen - strlen(html) - 1);
    
    // Добавляем JavaScript для автообновления страницы каждые 10 секунд
    strncat(html, "<script>"
            "setTimeout(function() { location.reload(); }, 10000);"
            "</script>"
            "</body></html>", htmlLen - strlen(html) - 1);

    // Отправляем ответ
    server.send(200, "text/html; charset=utf-8", html);
    
    // Освобождаем память
    free(html);
}

// Обработка команд с веб-интерфейса (доработан для межъядерной синхронизации)
void handleCommand() {
    String device = server.arg("device");
    String cmd = server.arg("cmd");
    String param = server.arg("param");
    uint32_t cmdParam = param.toInt();
    
    Serial.printf("[Web] Запрос команды: %s для %s (параметр: %s)\n", 
                 cmd.c_str(), device.c_str(), param.c_str());
    
    uint8_t cmdCode = CMD_NONE;
    bool validCommand = true;
    
    // Определение кода команды
    if (cmd == "clear_queue") {
        cmdCode = CMD_CLEAR_QUEUE;
    }
    else if (cmd == "set_interval") {
        cmdCode = CMD_SET_INTERVAL;
        // Проверяем диапазон
        if (cmdParam < 10 || cmdParam > 86400) {
            validCommand = false;
        }
    }
    else if (cmd == "reset_energy" && device == "power") {
        cmdCode = CMD_RESET_ENERGY;
    }
    else if (cmd == "set_phases" && device == "power") {
        cmdCode = CMD_SET_PHASES_CONFIG;
    }
    else {
        validCommand = false;
    }
    
    // Если команда валидная, отправляем ее в очередь для задачи LoRa
    if (validCommand) {
        QueueMessage msg;
        
        if (device == "meteo") {
            msg.messageType = 1;  // Команда для метеодатчика
        }
        else if (device == "power") {
            msg.messageType = 2;  // Команда для датчика электросети
        }
        else {
            validCommand = false;
        }
        
        if (validCommand) {
            msg.cmdCode = cmdCode;
            msg.cmdParam = cmdParam;
            
            // Отправляем в очередь
            if (xQueueSend(networkToLoraQueue, &msg, pdMS_TO_TICKS(100)) != pdTRUE) {
                Serial.println("[Web] Ошибка отправки команды в очередь");
            } else {
                if (device == "power" && cmdCode == CMD_RESET_ENERGY) {
                    allowPowerEnergyBackstep = true;
                    Serial.println("[Web] Разрешен одноразовый откат energy после reset_energy");
                }
                Serial.printf("[Web] Команда 0x%02X добавлена в очередь для %s\n", 
                           cmdCode, device.c_str());
            }
        }
    }
    
    // Перенаправляем обратно на главную страницу
    server.sendHeader("Location", "/");
    server.send(302, "text/plain", "");
}

// API для получения данных в формате JSON (с защитой мьютексами)
void handleApi() {
    // Используем DynamicJsonDocument для формирования JSON
    DynamicJsonDocument doc(2048);
    
    // Информация о системе
    JsonObject system = doc.createNestedObject("system");
    system["heap"] = ESP.getFreeHeap();
    system["psram"] = ESP.getFreePsram();
    system["wifi"] = WiFi.RSSI();
    system["mqtt"] = mqtt_client.connected() ? "connected" : "disconnected";
    system["uptime"] = millis() / 1000;
    
    // Метеоданные
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        JsonObject meteo = doc.createNestedObject("meteo");
        
        if (lastMeteoData.valid) {
            meteo["deviceId"] = lastMeteoData.deviceId;
            meteo["timestamp"] = lastMeteoData.timestamp;
            meteo["temperature1"] = lastMeteoData.temperature1;
            meteo["temperature2"] = lastMeteoData.temperature2;
            meteo["humidity"] = lastMeteoData.humidity;
            meteo["pressure"] = lastMeteoData.pressure;
            meteo["battery"] = lastMeteoData.battery;
            
            char flagsHex[8];
            snprintf(flagsHex, sizeof(flagsHex), "0x%02X", lastMeteoData.flags);
            meteo["flags"] = flagsHex;
            
            meteo["rssi"] = lastMeteoData.rssi;
            
            char cmdHex[8];
            snprintf(cmdHex, sizeof(cmdHex), "0x%02X", pendingMeteoCmd.cmdCode);
            meteo["pendingCmd"] = cmdHex;
        }
        
        xSemaphoreGive(meteoDataMutex);
    }
    
    // Данные электросети
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        JsonObject power = doc.createNestedObject("power");
        
        if (lastPowerData.valid) {
            power["deviceId"] = lastPowerData.deviceId;
            power["timestamp"] = lastPowerData.timestamp;
            power["frequency"] = lastPowerData.frequency;
            
            // Фаза 1
            JsonObject phase1 = power.createNestedObject("phase1");
            phase1["voltage"] = lastPowerData.voltage[0];
            phase1["current"] = lastPowerData.current[0];
            phase1["power"] = lastPowerData.power[0];
            phase1["energy"] = lastPowerData.energy[0];
            phase1["powerFactor"] = lastPowerData.powerFactor[0];
            
            // Фаза 2
            JsonObject phase2 = power.createNestedObject("phase2");
            phase2["voltage"] = lastPowerData.voltage[1];
            phase2["current"] = lastPowerData.current[1];
            phase2["power"] = lastPowerData.power[1];
            phase2["energy"] = lastPowerData.energy[1];
            phase2["powerFactor"] = lastPowerData.powerFactor[1];
            
            // Фаза 3
            JsonObject phase3 = power.createNestedObject("phase3");
            phase3["voltage"] = lastPowerData.voltage[2];
            phase3["current"] = lastPowerData.current[2];
            phase3["power"] = lastPowerData.power[2];
            phase3["energy"] = lastPowerData.energy[2];
            phase3["powerFactor"] = lastPowerData.powerFactor[2];
            
            power["battery"] = lastPowerData.battery;
            
            char flagsHex[8];
            snprintf(flagsHex, sizeof(flagsHex), "0x%02X", lastPowerData.flags);
            power["flags"] = flagsHex;
            
            power["rssi"] = lastPowerData.rssi;
            
            char cmdHex[8];
            snprintf(cmdHex, sizeof(cmdHex), "0x%02X", pendingPowerCmd.cmdCode);
            power["pendingCmd"] = cmdHex;
        }
        
        xSemaphoreGive(powerDataMutex);
    }
    
    // Добавляем статус MQTT
    JsonObject mqtt = doc.createNestedObject("mqtt");
    mqtt["connected"] = mqtt_client.connected();
    
    // Обновляем системную информацию, добавляя IP-адрес
    system["wifi_ip"] = WiFi.localIP().toString();
    
    // Преобразуем JSON в строку и отправляем
    String jsonOutput;
    serializeJson(doc, jsonOutput);
    server.send(200, "application/json", jsonOutput);
}

// ==================== ФУНКЦИИ ДЛЯ ХРАНЕНИЯ ДАННЫХ В NVS ====================

// Сохранение последних данных в NVS для восстановления после перезагрузки
void saveDataToNVS() {
    nvs_handle_t nvsHandle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvsHandle);
    
    if (err != ESP_OK) {
        Serial.printf("[NVS] Ошибка открытия хранилища: %d\n", err);
        return;
    }
    
    // Сохраняем статус валидности данных
    err = nvs_set_u8(nvsHandle, "meteo_valid", lastMeteoData.valid ? 1 : 0);
    err = nvs_set_u8(nvsHandle, "power_valid", lastPowerData.valid ? 1 : 0);
    
    // Если метеоданные валидны, сохраняем их
    if (lastMeteoData.valid) {
        err = nvs_set_u16(nvsHandle, "meteo_id", lastMeteoData.deviceId);
        err = nvs_set_u32(nvsHandle, "meteo_time", lastMeteoData.timestamp);
        
        // Для float используем u32 с копированием битов
        uint32_t temp1, temp2, humidity, pressure;
        memcpy(&temp1, &lastMeteoData.temperature1, sizeof(float));
        memcpy(&temp2, &lastMeteoData.temperature2, sizeof(float));
        memcpy(&humidity, &lastMeteoData.humidity, sizeof(float));
        memcpy(&pressure, &lastMeteoData.pressure, sizeof(float));
        
        err = nvs_set_u32(nvsHandle, "meteo_temp1", temp1);
        err = nvs_set_u32(nvsHandle, "meteo_temp2", temp2);
        err = nvs_set_u32(nvsHandle, "meteo_hum", humidity);
        err = nvs_set_u32(nvsHandle, "meteo_pres", pressure);
        err = nvs_set_u8(nvsHandle, "meteo_bat", lastMeteoData.battery);
        err = nvs_set_u8(nvsHandle, "meteo_flags", lastMeteoData.flags);
        err = nvs_set_i16(nvsHandle, "meteo_rssi", lastMeteoData.rssi);
    }
    
    // Если данные электросети валидны, сохраняем их
    if (lastPowerData.valid) {
        err = nvs_set_u16(nvsHandle, "power_id", lastPowerData.deviceId);
        err = nvs_set_u32(nvsHandle, "power_time", lastPowerData.timestamp);
        
        // Сохраняем только частоту и общие параметры - остальное займет слишком много места в NVS
        uint32_t frequency;
        memcpy(&frequency, &lastPowerData.frequency, sizeof(float));
        err = nvs_set_u32(nvsHandle, "power_freq", frequency);
        err = nvs_set_u8(nvsHandle, "power_bat", lastPowerData.battery);
        err = nvs_set_u8(nvsHandle, "power_flags", lastPowerData.flags);
        err = nvs_set_i16(nvsHandle, "power_rssi", lastPowerData.rssi);
    }
    
    // Сохраняем изменения
    err = nvs_commit(nvsHandle);
    if (err != ESP_OK) {
        Serial.printf("[NVS] Ошибка сохранения данных: %d\n", err);
    } else {
        Serial.println("[NVS] Данные успешно сохранены");
    }
    
    nvs_close(nvsHandle);
}

// Загрузка данных из NVS после перезагрузки
void loadDataFromNVS() {
    nvs_handle_t nvsHandle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvsHandle);
    
    if (err != ESP_OK) {
        Serial.printf("[NVS] Ошибка открытия хранилища для чтения: %d\n", err);
        return;
    }
    
    // Проверяем валидность сохраненных метеоданных
    uint8_t meteoValid = 0;
    err = nvs_get_u8(nvsHandle, "meteo_valid", &meteoValid);
    
    if (err == ESP_OK && meteoValid == 1) {
        // Загружаем метеоданные
        err = nvs_get_u16(nvsHandle, "meteo_id", &lastMeteoData.deviceId);
        err = nvs_get_u32(nvsHandle, "meteo_time", &lastMeteoData.timestamp);
        
        uint32_t temp1, temp2, humidity, pressure;
        err = nvs_get_u32(nvsHandle, "meteo_temp1", &temp1);
        err = nvs_get_u32(nvsHandle, "meteo_temp2", &temp2);
        err = nvs_get_u32(nvsHandle, "meteo_hum", &humidity);
        err = nvs_get_u32(nvsHandle, "meteo_pres", &pressure);
        
        memcpy(&lastMeteoData.temperature1, &temp1, sizeof(float));
        memcpy(&lastMeteoData.temperature2, &temp2, sizeof(float));
        memcpy(&lastMeteoData.humidity, &humidity, sizeof(float));
        memcpy(&lastMeteoData.pressure, &pressure, sizeof(float));
        
        err = nvs_get_u8(nvsHandle, "meteo_bat", &lastMeteoData.battery);
        err = nvs_get_u8(nvsHandle, "meteo_flags", &lastMeteoData.flags);
        err = nvs_get_i16(nvsHandle, "meteo_rssi", &lastMeteoData.rssi);
        
        lastMeteoData.valid = true;
        Serial.println("[NVS] Метеоданные загружены из хранилища");
    }
    
    // Проверяем валидность сохраненных данных электросети
    uint8_t powerValid = 0;
    err = nvs_get_u8(nvsHandle, "power_valid", &powerValid);
    
    if (err == ESP_OK && powerValid == 1) {
        // Загружаем данные электросети (только основные)
        err = nvs_get_u16(nvsHandle, "power_id", &lastPowerData.deviceId);
        err = nvs_get_u32(nvsHandle, "power_time", &lastPowerData.timestamp);
        
        uint32_t frequency;
        err = nvs_get_u32(nvsHandle, "power_freq", &frequency);
        memcpy(&lastPowerData.frequency, &frequency, sizeof(float));
        
        err = nvs_get_u8(nvsHandle, "power_bat", &lastPowerData.battery);
        err = nvs_get_u8(nvsHandle, "power_flags", &lastPowerData.flags);
        err = nvs_get_i16(nvsHandle, "power_rssi", &lastPowerData.rssi);
        
        // Инициализируем остальные значения нулями
        for (int i = 0; i < 3; i++) {
            lastPowerData.voltage[i] = 0;
            lastPowerData.current[i] = 0;
            lastPowerData.power[i] = 0;
            lastPowerData.energy[i] = 0;
            lastPowerData.powerFactor[i] = 0;
        }
        
        lastPowerData.valid = true;
        Serial.println("[NVS] Основные данные электросети загружены из хранилища");
    }
    
    nvs_close(nvsHandle);
}

// ==================== МОНИТОРИНГ СИСТЕМЫ ====================

// Функция для проверки состояния батареи хаба
// Функция проверки статуса батареи удалена

// Проверка состояния heap памяти
void checkHeapMemory() {
    size_t freeHeap = ESP.getFreeHeap();
    size_t freePsram = ESP.getFreePsram();
    size_t minFreeHeap = ESP.getMinFreeHeap();
    size_t maxAllocHeap = ESP.getMaxAllocHeap();
    
    Serial.printf("[MEM] Свободно: %u байт, Мин.: %u байт, Макс. блок: %u байт, PSRAM: %u байт\n",
                 freeHeap, minFreeHeap, maxAllocHeap, freePsram);
    
    // Выводим предупреждение, если памяти мало
    if (freeHeap < 10000) {
        Serial.println("[MEM] ВНИМАНИЕ! Критически мало свободной памяти!");
    }
}

// Настройка watchdog таймера - исправлено для ESP-IDF 5.x
void setupWatchdog() {
    Serial.println("[WDT] Настройка сторожевого таймера");
    
    // Создаем конфигурацию WDT для ESP-IDF 5.x
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    
    // Инициализируем WDT с новой конфигурацией
    esp_err_t err = esp_task_wdt_init(&wdt_config);
    
    if (err != ESP_OK) {
        Serial.printf("[WDT] Ошибка инициализации WDT: %d\n", err);
    } else {
        Serial.printf("[WDT] WDT настроен с таймаутом %d секунд\n", WDT_TIMEOUT_SEC);
    }
}

// Функция для питания watchdog (обертка)
void feedWatchdog() {
    esp_task_wdt_reset();
}

// ==================== ОСНОВНЫЕ ФУНКЦИИ ====================

void setup() {
    // Инициализация последовательного порта
    Serial.begin(115200);
    delay(1000);  // Задержка для стабилизации последовательного порта
    
    Serial.println("\n=== LoRa HUB Запуск (Dual-Core) ===");
    Serial.printf("Время компиляции: %s %s\n", __DATE__, __TIME__);
    Serial.printf("Текущее время: %s\n", "2025-06-25 10:09:35");
    Serial.printf("Пользователь: %s\n", "SobolevTim");
    
    // Инициализация NVS (энергонезависимая память)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        Serial.println("[NVS] Требуется стирание NVS");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Загружаем сохраненные данные
    loadDataFromNVS();
    
    // Инициализация PSRAM, если доступна
    if (esp_psram_init() == ESP_OK) {
        Serial.println("[MEM] PSRAM инициализирована");
        Serial.printf("[MEM] Доступно PSRAM: %u байт\n", ESP.getFreePsram());
    } else {
        Serial.println("[MEM] PSRAM недоступна");
    }
    
    // Настройка watchdog таймера
    // Сначала проверим, не инициализирован ли уже WDT
    esp_err_t wdt_err;
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };

    wdt_err = esp_task_wdt_deinit(); // Сначала деинициализируем WDT
    if (wdt_err != ESP_OK && wdt_err != ESP_ERR_NOT_FOUND) {
        Serial.printf("[WDT] Ошибка деинициализации WDT: %d\n", wdt_err);
    }

    wdt_err = esp_task_wdt_init(&wdt_config);
    if (wdt_err != ESP_OK) {
        Serial.printf("[WDT] Ошибка инициализации WDT: %d\n", wdt_err);
    } else {
        Serial.printf("[WDT] WDT настроен с таймаутом %d секунд\n", WDT_TIMEOUT_SEC);
    }
    
    // Создание семафоров для синхронизации доступа к общим ресурсам
    meteoDataMutex = xSemaphoreCreateMutex();
    powerDataMutex = xSemaphoreCreateMutex();
    loraMutex = xSemaphoreCreateMutex();
    
    // Создание очередей для обмена сообщениями между задачами
    loraToNetworkQueue = xQueueCreate(10, sizeof(QueueMessage));
    networkToLoraQueue = xQueueCreate(10, sizeof(QueueMessage));
    
    // Проверяем успешное создание всех синхронизационных примитивов
    if (meteoDataMutex == NULL || powerDataMutex == NULL || 
        loraMutex == NULL || loraToNetworkQueue == NULL || networkToLoraQueue == NULL) {
        Serial.println("[CRIT] Не удалось создать семафоры или очереди!");
        // Аварийная перезагрузка, если не удалось создать семафоры
        ESP.restart();
        return;
    }
    
    // Создание задач для каждого ядра
    // LoRa задача на ядре 0
    xTaskCreatePinnedToCore(
        loraTask,      // Функция задачи
        "LoRaTask",    // Имя задачи
        STACK_SIZE,    // Размер стека
        NULL,          // Параметры
        2,             // Приоритет (был 1, увеличиваем)
        &loraTaskHandle, // Хэндл задачи
        CORE_0         // Ядро 0
    );

    // Network задача на ядре 1
    xTaskCreatePinnedToCore(
        networkTask,       // Функция задачи
        "NetworkTask",     // Имя задачи
        STACK_SIZE,        // Размер стека
        NULL,              // Параметры
        1,                 // Приоритет (оставляем)
        &networkTaskHandle, // Хэндл задачи
        CORE_1            // Ядро 1
    );
    
    Serial.println("[MAIN] Запуск завершен, задачи созданы на обоих ядрах");
}

void loop() {
    // Основной цикл пуст, так как вся работа происходит в задачах FreeRTOS
    // Можно использовать для мониторинга или диагностики
    vTaskDelay(1000 / portTICK_PERIOD_MS);  // Даём время другим задачам
}