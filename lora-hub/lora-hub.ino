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

// Максимальное количество одновременно подключённых устройств каждого типа
#define MAX_METEO_DEVICES 4
#define MAX_POWER_DEVICES 4

// Интервал повторной публикации при неудаче (мс)
#define PUBLISH_RETRY_MS  500

// Слот хранения данных одного метеодатчика.
// Поля делятся на три группы по владельцу:
//   [mutex]  — защищены meteoDataMutex, читаются/пишутся с обоих ядер.
//   [core0]  — только loraTask (Core 0), мьютекс не нужен.
//   [core1]  — только networkTask (Core 1), мьютекс не нужен.
struct MeteoDeviceSlot {
    // [mutex]
    uint16_t deviceId;
    uint32_t timestamp;
    float    temperature1, temperature2, humidity, pressure;
    uint8_t  battery, flags;
    int16_t  rssi;
    bool     valid;
    // [core0] ожидающая команда для отправки с ACK
    uint8_t  pendingCmdCode;
    uint32_t pendingCmdParam;
    // [core1] флаги отложенной публикации и auto-discovery
    bool     pendingPublication;
    uint32_t lastPublishAttempt;
    bool     discoveryPublished;
};

// Слот хранения данных одного датчика электросети.
struct PowerDeviceSlot {
    // [mutex]
    uint16_t deviceId;
    uint32_t timestamp;
    float    voltage[3], current[3], power[3], energy[3];
    float    frequency, powerFactor[3];
    uint8_t  battery, flags;
    int16_t  rssi;
    bool     valid;
    // [core0]
    uint8_t  pendingCmdCode;
    uint32_t pendingCmdParam;
    // [core1]
    bool     pendingPublication;
    uint32_t lastPublishAttempt;
    bool     discoveryPublished;
    // [core1] состояние монотонного счётчика энергии
    bool     phaseEnergyInit[3];
    float    lastEnergy[3];   // последнее опубликованное значение (после backstep-проверки)
    bool     allowEnergyBackstep;
};

// Глобальные массивы слотов (zero-init гарантирует valid=false для всех)
static MeteoDeviceSlot meteoDevices[MAX_METEO_DEVICES];
static PowerDeviceSlot powerDevices[MAX_POWER_DEVICES];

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

unsigned long lastSystemPublishAttempt = 0;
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

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ СЛОТОВ ====================

// Находит слот по deviceId или выделяет первый свободный.
// Вызывается под meteoDataMutex (Core 1) или без него (Core 0).
// Возвращает индекс [0, MAX_METEO_DEVICES) или -1 если все слоты заняты.
int findOrAllocMeteoSlot(uint16_t deviceId) {
    int freeSlot = -1;
    for (int i = 0; i < MAX_METEO_DEVICES; i++) {
        if (meteoDevices[i].valid && meteoDevices[i].deviceId == deviceId) return i;
        if (!meteoDevices[i].valid && freeSlot < 0) freeSlot = i;
    }
    if (freeSlot >= 0) {
        memset(&meteoDevices[freeSlot], 0, sizeof(MeteoDeviceSlot));
        meteoDevices[freeSlot].deviceId = deviceId;
    }
    return freeSlot;
}

int findOrAllocPowerSlot(uint16_t deviceId) {
    int freeSlot = -1;
    for (int i = 0; i < MAX_POWER_DEVICES; i++) {
        if (powerDevices[i].valid && powerDevices[i].deviceId == deviceId) return i;
        if (!powerDevices[i].valid && freeSlot < 0) freeSlot = i;
    }
    if (freeSlot >= 0) {
        memset(&powerDevices[freeSlot], 0, sizeof(PowerDeviceSlot));
        powerDevices[freeSlot].deviceId = deviceId;
    }
    return freeSlot;
}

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
            if (incomingMsg.messageType == 1) {  // Команда для метеодатчика
                // Ставим команду в слот нужного устройства (Core 0 only, мьютекс не нужен)
                uint16_t targetId = incomingMsg.deviceId;
                for (int i = 0; i < MAX_METEO_DEVICES; i++) {
                    if (meteoDevices[i].valid &&
                        (targetId == 0 || meteoDevices[i].deviceId == targetId)) {
                        meteoDevices[i].pendingCmdCode  = incomingMsg.cmdCode;
                        meteoDevices[i].pendingCmdParam = incomingMsg.cmdParam;
                        Serial.printf("[LoRa] Команда 0x%02X -> метеодатчик 0x%04X\n",
                                      incomingMsg.cmdCode, meteoDevices[i].deviceId);
                    }
                }
            } else if (incomingMsg.messageType == 2) {  // Команда для датчика электросети
                uint16_t targetId = incomingMsg.deviceId;
                for (int i = 0; i < MAX_POWER_DEVICES; i++) {
                    if (powerDevices[i].valid &&
                        (targetId == 0 || powerDevices[i].deviceId == targetId)) {
                        powerDevices[i].pendingCmdCode  = incomingMsg.cmdCode;
                        powerDevices[i].pendingCmdParam = incomingMsg.cmdParam;
                        Serial.printf("[LoRa] Команда 0x%02X -> датчик сети 0x%04X\n",
                                      incomingMsg.cmdCode, powerDevices[i].deviceId);
                    }
                }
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
                            {
                                // Уведомляем networkTask. deviceId берём из пакета напрямую —
                                // он уже верифицирован в processMeteoData.
                                PacketHeader* h = (PacketHeader*)rxpacket;
                                QueueMessage msg = {};
                                msg.messageType = 1;
                                msg.deviceId    = h->deviceId;
                                if (xQueueSend(loraToNetworkQueue, &msg, 0) != pdTRUE) {
                                    Serial.println("[LoRa] Очередь loraToNetwork заполнена (meteo)");
                                }
                            }
                            break;

                        case SENSOR_TYPE_POWER:
                            if (rxSize == sizeof(PowerSensorPacket)) {
                                printPowerPacketHuman((PowerSensorPacket*)rxpacket);
                            }
                            processPowerData();
                            {
                                PacketHeader* h = (PacketHeader*)rxpacket;
                                QueueMessage msg = {};
                                msg.messageType = 2;
                                msg.deviceId    = h->deviceId;
                                if (xQueueSend(loraToNetworkQueue, &msg, pdMS_TO_TICKS(1000)) != pdTRUE) {
                                    Serial.println("[LoRa] Очередь loraToNetwork заполнена (power)");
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
        
        // ── Входящие пакеты от loraTask ──────────────────────────────────────
        if (xQueueReceive(loraToNetworkQueue, &incomingMsg, 0) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(10));

            if (incomingMsg.messageType == 1) {
                // ── Метеоданные ──
                uint16_t devId = incomingMsg.deviceId;

                // Auto-discovery (вне мьютекса — нужен только deviceId, он уже известен)
                for (int i = 0; i < MAX_METEO_DEVICES; i++) {
                    if (meteoDevices[i].valid && meteoDevices[i].deviceId == devId &&
                        !meteoDevices[i].discoveryPublished) {
                        publishMeteoDiscovery(devId);
                        meteoDevices[i].discoveryPublished = true;
                        break;
                    }
                }

                // Помечаем слот на публикацию (под мьютексом)
                if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                    for (int i = 0; i < MAX_METEO_DEVICES; i++) {
                        if (meteoDevices[i].valid && meteoDevices[i].deviceId == devId) {
                            meteoDevices[i].pendingPublication = true;
                            break;
                        }
                    }
                    xSemaphoreGive(meteoDataMutex);
                }

            } else if (incomingMsg.messageType == 2) {
                // ── Данные электросети ──
                uint16_t devId = incomingMsg.deviceId;

                // Находим слот (valid гарантируется — processPowerData уже отработал)
                int slot = -1;
                for (int i = 0; i < MAX_POWER_DEVICES; i++) {
                    if (powerDevices[i].valid && powerDevices[i].deviceId == devId) {
                        slot = i; break;
                    }
                }

                if (slot >= 0) {
                    PowerDeviceSlot& d = powerDevices[slot];

                    // Читаем сырые данные энергии под мьютексом
                    float rawE[3]; uint8_t flags;
                    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                        for (int i = 0; i < 3; i++) rawE[i] = d.energy[i];
                        flags = d.flags;
                        xSemaphoreGive(powerDataMutex);

                        // Backstep-обработка (Core 1 only — без мьютекса)
                        const float PZEM_MAX = 9999.0f;
                        bool backstepObserved = false;
                        for (int ph = 0; ph < 3; ph++) {
                            float e = rawE[ph];
                            if (d.phaseEnergyInit[ph] &&
                                (e + ENERGY_BACKSTEP_EPS_KWH) < d.lastEnergy[ph]) {
                                bool allowed = d.allowEnergyBackstep ||
                                               (d.lastEnergy[ph] > PZEM_MAX - 5.0f && e < 5.0f);
                                if (allowed) {
                                    Serial.printf("[MQTT] Backstep L%d allowed: %.3f->%.3f\n",
                                                  ph+1, d.lastEnergy[ph], e);
                                    d.phaseEnergyInit[ph] = false;
                                    backstepObserved = true;
                                } else {
                                    Serial.printf("[MQTT] Anti-backstep L%d: clamped %.3f\n",
                                                  ph+1, d.lastEnergy[ph]);
                                    e = d.lastEnergy[ph];
                                }
                            }
                            d.lastEnergy[ph]      = e;
                            d.phaseEnergyInit[ph] = true;
                        }
                        if (d.allowEnergyBackstep && backstepObserved) {
                            d.allowEnergyBackstep = false;
                            Serial.println("[MQTT] Energy reset confirmed, anti-backstep re-enabled");
                        }
                    }

                    // Auto-discovery
                    if (!d.discoveryPublished) {
                        publishPowerDiscovery(devId);
                        d.discoveryPublished = true;
                    }

                    // Помечаем на публикацию
                    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                        d.pendingPublication = true;
                        xSemaphoreGive(powerDataMutex);
                    }
                }
            }
        }

        // ── Отложенная публикация: перебираем все слоты ──────────────────────
        if (mqtt_client.connected()) {

            // -- Метеодатчики --
            for (int si = 0; si < MAX_METEO_DEVICES; si++) {
                MeteoDeviceSlot& md = meteoDevices[si];
                if (!md.valid || !md.pendingPublication) continue;
                if (millis() - md.lastPublishAttempt <= PUBLISH_RETRY_MS) continue;

                md.lastPublishAttempt = millis();

                // Снимок данных под мьютексом
                MeteoDeviceSlot snap;
                bool gotMutex = false;
                if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    snap = md;   // полная копия структуры
                    gotMutex = true;
                    xSemaphoreGive(meteoDataMutex);
                }
                if (!gotMutex) continue;

                // Строим JSON
                DynamicJsonDocument doc(512);
                bool ahtErr = (snap.flags & FLAG_AHT_ERROR) != 0;
                bool bmpErr = (snap.flags & FLAG_BMP_ERROR) != 0;

                if (!ahtErr) {
                    doc["temperature1"] = snap.temperature1;
                    doc["humidity"]     = snap.humidity;
                } else {
                    doc["temperature1"] = (snap.temperature1 > -998.0f) ?
                                          snap.temperature1 : (float)nullptr;
                    if (snap.temperature1 <= -998.0f) doc["temperature1"] = nullptr;
                    doc["humidity"] = nullptr;
                }
                if (!bmpErr) {
                    doc["temperature2"] = snap.temperature2;
                    doc["pressure"]     = snap.pressure;
                } else {
                    doc["temperature2"] = nullptr;
                    doc["pressure"]     = nullptr;
                }
                doc["battery"]   = snap.battery;
                doc["rssi"]      = snap.rssi;
                doc["timestamp"] = snap.timestamp;
                doc["flags"]     = snap.flags;
                JsonObject fi = doc.createNestedObject("flags_info");
                fi["first_boot"]  = (bool)(snap.flags & FLAG_FIRST_BOOT);
                fi["usb_power"]   = (bool)(snap.flags & FLAG_USB_POWER);
                fi["low_battery"] = (bool)(snap.flags & FLAG_LOW_BATTERY);
                fi["aht_error"]   = ahtErr;
                fi["bmp_error"]   = bmpErr;

                String topic = "lora_hub/sensor/" + getUniqueId("meteo", snap.deviceId) + "/state";
                String json; serializeJson(doc, json);

                if (mqtt_client.publish(topic.c_str(), json.c_str())) {
                    md.pendingPublication = false;
                    Serial.printf("[MQTT] Метеодатчик 0x%04X опубликован\n", snap.deviceId);
                }
            }

            // -- Датчики электросети --
            for (int si = 0; si < MAX_POWER_DEVICES; si++) {
                PowerDeviceSlot& pd = powerDevices[si];
                if (!pd.valid || !pd.pendingPublication) continue;
                if (millis() - pd.lastPublishAttempt <= PUBLISH_RETRY_MS) continue;

                pd.lastPublishAttempt = millis();

                // Снимок под мьютексом
                PowerDeviceSlot snap;
                bool gotMutex = false;
                if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    snap = pd;
                    gotMutex = true;
                    xSemaphoreGive(powerDataMutex);
                }
                if (!gotMutex) continue;

                DynamicJsonDocument doc(1024);
                bool ph1 = (snap.flags & FLAG_PHASE1_ERROR) == 0;
                bool ph2 = (snap.flags & FLAG_PHASE2_ERROR) == 0;
                bool ph3 = (snap.flags & FLAG_PHASE3_ERROR) == 0;

                if (ph1) {
                    doc["voltage1"]      = snap.voltage[0];
                    doc["current1"]      = snap.current[0];
                    doc["power1"]        = snap.power[0];
                    doc["power_factor1"] = snap.powerFactor[0];
                    doc["energy1"]       = snap.lastEnergy[0]; // обработанное значение
                } else {
                    doc["voltage1"] = 0; doc["current1"] = 0;
                    doc["power1"]   = 0; doc["power_factor1"] = 0;
                }
                if (ph2) {
                    doc["voltage2"]      = snap.voltage[1];
                    doc["current2"]      = snap.current[1];
                    doc["power2"]        = snap.power[1];
                    doc["power_factor2"] = snap.powerFactor[1];
                    doc["energy2"]       = snap.lastEnergy[1];
                } else {
                    doc["voltage2"] = 0; doc["current2"] = 0;
                    doc["power2"]   = 0; doc["power_factor2"] = 0;
                }
                if (ph3) {
                    doc["voltage3"]      = snap.voltage[2];
                    doc["current3"]      = snap.current[2];
                    doc["power3"]        = snap.power[2];
                    doc["power_factor3"] = snap.powerFactor[2];
                    doc["energy3"]       = snap.lastEnergy[2];
                } else {
                    doc["voltage3"] = 0; doc["current3"] = 0;
                    doc["power3"]   = 0; doc["power_factor3"] = 0;
                }
                doc["frequency"] = snap.frequency;
                doc["battery"]   = snap.battery;
                doc["rssi"]      = snap.rssi;
                doc["timestamp"] = snap.timestamp;
                doc["flags"]     = snap.flags;
                JsonObject fi = doc.createNestedObject("flags_info");
                fi["first_boot"]  = (bool)(snap.flags & FLAG_FIRST_BOOT);
                fi["usb_power"]   = (bool)(snap.flags & FLAG_USB_POWER);
                fi["low_battery"] = (bool)(snap.flags & FLAG_LOW_BATTERY);
                fi["phase1_error"]= !ph1;
                fi["phase2_error"]= !ph2;
                fi["phase3_error"]= !ph3;
                fi["freq_error"]  = (bool)(snap.flags & FLAG_FREQ_ERROR);

                String topic = "lora_hub/sensor/" + getUniqueId("power", snap.deviceId) + "/state";
                String json; serializeJson(doc, json);

                if (mqtt_client.publish(topic.c_str(), json.c_str())) {
                    pd.pendingPublication = false;
                    Serial.printf("[MQTT] Датчик сети 0x%04X опубликован\n", snap.deviceId);
                }
            }
        } // mqtt_client.connected()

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
    
    // Сохраняем данные в слот (под мьютексом — общий доступ Core 0 + Core 1)
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        int slot = findOrAllocMeteoSlot(p->header.deviceId);
        if (slot >= 0) {
            MeteoDeviceSlot& d = meteoDevices[slot];
            d.deviceId     = p->header.deviceId;
            d.timestamp    = p->header.timestamp;
            d.temperature1 = p->temperature1;
            d.temperature2 = p->temperature2;
            d.humidity     = p->humidity;
            d.pressure     = p->pressure;
            d.battery      = p->battery;
            d.flags        = p->flags;
            d.rssi         = rssi;
            d.valid        = true;
            Serial.printf("[LoRa] Метеоданные сохранены в слот %d (ID=0x%04X)\n", slot, d.deviceId);
        } else {
            Serial.println("[LoRa] Нет свободного слота для метеодатчика!");
        }
        xSemaphoreGive(meteoDataMutex);
    } else {
        Serial.println("[LoRa] Таймаут мьютекса в processMeteoData");
    }

    // Команды хранятся в слоте — поле Core 0 only, мьютекс не нужен
    uint8_t  cmd   = CMD_NONE;
    uint32_t param = 0;
    for (int i = 0; i < MAX_METEO_DEVICES; i++) {
        if (meteoDevices[i].valid && meteoDevices[i].deviceId == p->header.deviceId) {
            cmd   = meteoDevices[i].pendingCmdCode;
            param = meteoDevices[i].pendingCmdParam;
            meteoDevices[i].pendingCmdCode  = CMD_NONE;
            meteoDevices[i].pendingCmdParam = 0;
            break;
        }
    }
    sendAckWithCommand(p->header.deviceId, cmd, param);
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
    
    // Сохраняем данные в слот
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        int slot = findOrAllocPowerSlot(p->header.deviceId);
        if (slot >= 0) {
            PowerDeviceSlot& d = powerDevices[slot];
            d.deviceId  = p->header.deviceId;
            d.timestamp = p->header.timestamp;
            for (int i = 0; i < 3; i++) {
                d.voltage[i]     = p->voltage[i];
                d.current[i]     = p->current[i];
                d.power[i]       = p->power[i];
                d.energy[i]      = p->energy[i];
                d.powerFactor[i] = p->powerFactor[i];
            }
            d.frequency = p->frequency;
            d.battery   = p->battery;
            d.flags     = p->flags;
            d.rssi      = rssi;
            d.valid     = true;
            Serial.printf("[LoRa] Данные электросети сохранены в слот %d (ID=0x%04X)\n", slot, d.deviceId);
        } else {
            Serial.println("[LoRa] Нет свободного слота для датчика электросети!");
        }
        xSemaphoreGive(powerDataMutex);
    } else {
        Serial.println("[LoRa] Таймаут мьютекса в processPowerData");
    }

    // ACK с командой (Core 0 only, без мьютекса)
    uint8_t  cmd   = CMD_NONE;
    uint32_t param = 0;
    for (int i = 0; i < MAX_POWER_DEVICES; i++) {
        if (powerDevices[i].valid && powerDevices[i].deviceId == p->header.deviceId) {
            cmd   = powerDevices[i].pendingCmdCode;
            param = powerDevices[i].pendingCmdParam;
            powerDevices[i].pendingCmdCode  = CMD_NONE;
            powerDevices[i].pendingCmdParam = 0;
            break;
        }
    }
    sendAckWithCommand(p->header.deviceId, cmd, param);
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

void publishMeteoDiscovery(uint16_t deviceId) {
    // Буфер 1024 байт: первый сенсор содержит payload_available + полный блок device,
    // что с UTF-8 именами превышает 512 байт (старый размер).
    DynamicJsonDocument doc(1536);
    String uniqueId = getUniqueId("meteo", deviceId);
    String stateTopic = "lora_hub/sensor/" + uniqueId + "/state";
    char topic[100];
    char message[1024];

    // Вспомогательная лямбда: добавляет device.identifiers как JSON-массив.
    // HA требует именно массив; строка "[\"...\"]" не работает корректно.
    auto addDevice = [&](bool fullInfo) {
        JsonObject dev = doc.createNestedObject("device");
        JsonArray ids = dev.createNestedArray("identifiers");
        ids.add("lora_meteo_" + String(deviceId));
        if (fullInfo) {
            dev["name"]         = "LoRa Метеодатчик " + String(deviceId);
            dev["manufacturer"] = "Timofey Sobolev";
            dev["model"]        = "LoRa Метеодатчик";
            dev["sw_version"]   = "1.0";
        }
    };

    // ── Температура 1 (AHT20) ──────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_temp1/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                  = "Температура 1";
    doc["unique_id"]             = uniqueId + "_temp1";
    doc["device_class"]          = "temperature";
    doc["state_class"]           = "measurement";
    doc["unit_of_measurement"]   = "°C";
    doc["state_topic"]           = stateTopic;
    doc["value_template"]        = "{{ value_json.temperature1 }}";
    doc["availability_topic"]    = "lora_hub/status";
    doc["payload_available"]     = "online";
    doc["payload_not_available"] = "offline";
    addDevice(true);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Температура 2 (BMP280) ─────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_temp2/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Температура 2";
    doc["unique_id"]           = uniqueId + "_temp2";
    doc["device_class"]        = "temperature";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "°C";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.temperature2 }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Влажность (AHT20) ─────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_humidity/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Влажность";
    doc["unique_id"]           = uniqueId + "_humidity";
    doc["device_class"]        = "humidity";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.humidity }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Давление (BMP280) ─────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_pressure/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Давление";
    doc["unique_id"]           = uniqueId + "_pressure";
    doc["device_class"]        = "pressure";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "hPa";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.pressure }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Батарея ────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_battery/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Батарея";
    doc["unique_id"]           = uniqueId + "_battery";
    doc["device_class"]        = "battery";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.battery }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── RSSI ───────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_rssi/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Уровень сигнала";
    doc["unique_id"]           = uniqueId + "_rssi";
    doc["device_class"]        = "signal_strength";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.rssi }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));   // ← был пропущен publish!
    mqtt_client.publish(topic, message, true);

    // ── Флаги ──────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_flags/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]               = "Флаги";
    doc["unique_id"]          = uniqueId + "_flags";
    doc["icon"]               = "mdi:flag";
    doc["state_topic"]        = stateTopic;
    doc["value_template"]     = "{{ value_json.flags }}";
    doc["availability_topic"] = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    Serial.println("[MQTT] Опубликована конфигурация автообнаружения для метеодатчика " + String(deviceId));
}

// Публикация конфигурации автообнаружения для датчика электросети
void publishPowerDiscovery(uint16_t deviceId) {
    DynamicJsonDocument doc(1536);
    String uniqueId = getUniqueId("power", deviceId);
    String stateTopic = "lora_hub/sensor/" + uniqueId + "/state";
    char topic[100];
    char message[1024];

    // Добавляет device.identifiers как JSON-массив (HA требует массив, не строку).
    auto addDevice = [&](bool fullInfo) {
        JsonObject dev = doc.createNestedObject("device");
        JsonArray ids = dev.createNestedArray("identifiers");
        ids.add("lora_power_" + String(deviceId));
        if (fullInfo) {
            dev["name"]         = "LoRa Датчик электросети " + String(deviceId);
            dev["manufacturer"] = "Timofey Sobolev";
            dev["model"]        = "LoRa Датчик электросети";
            dev["sw_version"]   = "1.0";
        }
    };

    // ── Данные по каждой фазе (3 итерации) ────────────────────────────────
    for (int phase = 1; phase <= 3; phase++) {
        // Напряжение — в первой фазе публикуем полный device-блок
        snprintf(topic, sizeof(topic), "%s/sensor/%s_voltage%d/config",
                 mqtt_discovery_prefix, uniqueId.c_str(), phase);
        doc.clear();
        doc["name"]                  = "Напряжение фаза " + String(phase);
        doc["unique_id"]             = uniqueId + "_voltage" + String(phase);
        doc["device_class"]          = "voltage";
        doc["state_class"]           = "measurement";
        doc["unit_of_measurement"]   = "V";
        doc["state_topic"]           = stateTopic;
        doc["value_template"]        = "{{ value_json.voltage" + String(phase) + " }}";
        doc["availability_topic"]    = "lora_hub/status";
        doc["payload_available"]     = "online";
        doc["payload_not_available"] = "offline";
        addDevice(phase == 1);
        serializeJson(doc, message, sizeof(message));
        mqtt_client.publish(topic, message, true);

        // Ток
        snprintf(topic, sizeof(topic), "%s/sensor/%s_current%d/config",
                 mqtt_discovery_prefix, uniqueId.c_str(), phase);
        doc.clear();
        doc["name"]                = "Ток фаза " + String(phase);
        doc["unique_id"]           = uniqueId + "_current" + String(phase);
        doc["device_class"]        = "current";
        doc["state_class"]         = "measurement";
        doc["unit_of_measurement"] = "A";
        doc["state_topic"]         = stateTopic;
        doc["value_template"]      = "{{ value_json.current" + String(phase) + " }}";
        doc["availability_topic"]  = "lora_hub/status";
        addDevice(false);
        serializeJson(doc, message, sizeof(message));
        mqtt_client.publish(topic, message, true);

        // Мощность
        snprintf(topic, sizeof(topic), "%s/sensor/%s_power%d/config",
                 mqtt_discovery_prefix, uniqueId.c_str(), phase);
        doc.clear();
        doc["name"]                = "Мощность фаза " + String(phase);
        doc["unique_id"]           = uniqueId + "_power" + String(phase);
        doc["device_class"]        = "power";
        doc["state_class"]         = "measurement";
        doc["unit_of_measurement"] = "W";
        doc["state_topic"]         = stateTopic;
        doc["value_template"]      = "{{ value_json.power" + String(phase) + " }}";
        doc["availability_topic"]  = "lora_hub/status";
        addDevice(false);
        serializeJson(doc, message, sizeof(message));
        mqtt_client.publish(topic, message, true);

        // Энергия
        snprintf(topic, sizeof(topic), "%s/sensor/%s_energy%d/config",
                 mqtt_discovery_prefix, uniqueId.c_str(), phase);
        doc.clear();
        doc["name"]                = "Энергия фаза " + String(phase);
        doc["unique_id"]           = uniqueId + "_energy" + String(phase);
        doc["device_class"]        = "energy";
        doc["state_class"]         = "total_increasing";
        doc["unit_of_measurement"] = "kWh";
        doc["state_topic"]         = stateTopic;
        doc["value_template"]      = "{{ value_json.energy" + String(phase) + " }}";
        doc["availability_topic"]  = "lora_hub/status";
        addDevice(false);
        serializeJson(doc, message, sizeof(message));
        mqtt_client.publish(topic, message, true);

        // Коэффициент мощности
        snprintf(topic, sizeof(topic), "%s/sensor/%s_power_factor%d/config",
                 mqtt_discovery_prefix, uniqueId.c_str(), phase);
        doc.clear();
        doc["name"]               = "Коэффициент мощности фаза " + String(phase);
        doc["unique_id"]          = uniqueId + "_power_factor" + String(phase);
        doc["state_class"]        = "measurement";
        doc["state_topic"]        = stateTopic;
        doc["value_template"]     = "{{ value_json.power_factor" + String(phase) + " }}";
        doc["availability_topic"] = "lora_hub/status";
        addDevice(false);
        serializeJson(doc, message, sizeof(message));
        mqtt_client.publish(topic, message, true);
    }

    // ── Частота сети ───────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_frequency/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Частота сети";
    doc["unique_id"]           = uniqueId + "_frequency";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "Hz";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.frequency }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Батарея ────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_battery/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Батарея";
    doc["unique_id"]           = uniqueId + "_battery";
    doc["device_class"]        = "battery";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "%";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.battery }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── RSSI ───────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_rssi/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Уровень сигнала";
    doc["unique_id"]           = uniqueId + "_rssi";
    doc["device_class"]        = "signal_strength";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"]         = stateTopic;
    doc["value_template"]      = "{{ value_json.rssi }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));   // ← был пропущен publish!
    mqtt_client.publish(topic, message, true);

    // ── Флаги ──────────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_flags/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]               = "Флаги";
    doc["unique_id"]          = uniqueId + "_flags";
    doc["icon"]               = "mdi:flag";
    doc["state_topic"]        = stateTopic;
    doc["value_template"]     = "{{ value_json.flags }}";
    doc["availability_topic"] = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    Serial.println("[MQTT] Опубликована конфигурация автообнаружения для датчика электросети " + String(deviceId));
}

void publishHubDiscovery() {
    DynamicJsonDocument doc(1536);
    String uniqueId = "lora_hub";
    char topic[100];
    char message[1024];

    auto addDevice = [&](bool fullInfo) {
        JsonObject dev = doc.createNestedObject("device");
        JsonArray ids = dev.createNestedArray("identifiers");
        ids.add("lora_hub_main");
        if (fullInfo) {
            dev["name"]         = "LoRa Hub";
            dev["manufacturer"] = "Timofey Sobolev";
            dev["model"]        = "LoRa Hub ESP32-S3";
            dev["sw_version"]   = "1.0";
        }
    };

    // ── Свободная память ───────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_free_heap/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                  = "Свободная память хаба";
    doc["unique_id"]             = uniqueId + "_free_heap";
    doc["icon"]                  = "mdi:memory";
    doc["state_class"]           = "measurement";
    doc["unit_of_measurement"]   = "bytes";
    doc["state_topic"]           = "lora_hub/system/state";
    doc["value_template"]        = "{{ value_json.free_heap }}";
    doc["availability_topic"]    = "lora_hub/status";
    doc["payload_available"]     = "online";
    doc["payload_not_available"] = "offline";
    addDevice(true);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── WiFi RSSI ─────────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_wifi_rssi/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Уровень сигнала WiFi";
    doc["unique_id"]           = uniqueId + "_wifi_rssi";
    doc["device_class"]        = "signal_strength";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "dBm";
    doc["state_topic"]         = "lora_hub/system/state";
    doc["value_template"]      = "{{ value_json.wifi_rssi }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
    mqtt_client.publish(topic, message, true);

    // ── Время работы ──────────────────────────────────────────────────────
    snprintf(topic, sizeof(topic), "%s/sensor/%s_uptime/config",
             mqtt_discovery_prefix, uniqueId.c_str());
    doc.clear();
    doc["name"]                = "Время работы хаба";
    doc["unique_id"]           = uniqueId + "_uptime";
    doc["icon"]                = "mdi:clock-outline";
    doc["state_class"]         = "measurement";
    doc["unit_of_measurement"] = "s";
    doc["state_topic"]         = "lora_hub/system/state";
    doc["value_template"]      = "{{ value_json.uptime }}";
    doc["availability_topic"]  = "lora_hub/status";
    addDevice(false);
    serializeJson(doc, message, sizeof(message));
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
    
    // ── Метеодатчики (по одному блоку на каждый активный слот) ──────────────
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        bool anyMeteo = false;
        for (int si = 0; si < MAX_METEO_DEVICES; si++) {
            if (!meteoDevices[si].valid) continue;
            anyMeteo = true;
            MeteoDeviceSlot& d = meteoDevices[si];

            char hdr[128];
            snprintf(hdr, sizeof(hdr),
                "<div class='sensor-box'><h2>Метеодатчик 0x%04X</h2><ul>", d.deviceId);
            strncat(html, hdr, htmlLen - strlen(html) - 1);

            char info[512];
            snprintf(info, sizeof(info),
                "<li><strong>Время:</strong> %s</li>"
                "<li><strong>Темп 1:</strong> %.1f °C</li>"
                "<li><strong>Темп 2:</strong> %.1f °C</li>"
                "<li><strong>Влажность:</strong> %.1f %%</li>"
                "<li><strong>Давление:</strong> %.1f hPa</li>",
                formatTime(d.timestamp).c_str(),
                d.temperature1, d.temperature2, d.humidity, d.pressure);
            strncat(html, info, htmlLen - strlen(html) - 1);

            const char* batClass = (d.battery < 15) ? "error" : (d.battery < 30) ? "warning" : "ok";
            const char* batLabel = (d.flags & FLAG_USB_POWER) ? "USB" :
                                   (d.flags & FLAG_LOW_BATTERY) ? "НИЗКИЙ" : "OK";
            char bat[128];
            snprintf(bat, sizeof(bat),
                "<li><strong>Батарея:</strong> %d%% <span class='%s status'>%s</span></li>",
                d.battery, batClass, batLabel);
            strncat(html, bat, htmlLen - strlen(html) - 1);

            const char* rssiClass = (d.rssi < -100) ? "error" : (d.rssi < -85) ? "warning" : "ok";
            const char* rssiLabel = (d.rssi < -100) ? "ПЛОХОЙ" : (d.rssi < -85) ? "СЛАБЫЙ" : "ХОРОШИЙ";
            char rssi[128];
            snprintf(rssi, sizeof(rssi),
                "<li><strong>RSSI:</strong> %d dBm <span class='%s status'>%s</span></li></ul>",
                d.rssi, rssiClass, rssiLabel);
            strncat(html, rssi, htmlLen - strlen(html) - 1);

            // Команды (deviceId передаётся как hex)
            char cmds[512];
            snprintf(cmds, sizeof(cmds),
                "<div class='command'><h3>Управление</h3>"
                "<form action='/cmd' method='GET'>"
                "<input type='hidden' name='device' value='meteo'>"
                "<input type='hidden' name='deviceId' value='%04X'>"
                "<input type='hidden' name='cmd' value='clear_queue'>"
                "<button class='btn' type='submit'>Очистить очередь</button></form><br>"
                "<form action='/cmd' method='GET'>"
                "<input type='hidden' name='device' value='meteo'>"
                "<input type='hidden' name='deviceId' value='%04X'>"
                "<input type='hidden' name='cmd' value='set_interval'>"
                "<label>Интервал (сек):</label> "
                "<input type='number' name='param' min='10' max='86400' value='60' required> "
                "<button class='btn' type='submit'>Установить</button></form></div>",
                d.deviceId, d.deviceId);
            strncat(html, cmds, htmlLen - strlen(html) - 1);
            strncat(html, "</div>", htmlLen - strlen(html) - 1);
        }
        if (!anyMeteo) {
            strncat(html, "<div class='sensor-box'><h2>Метеодатчик</h2><p>Нет данных</p></div>",
                    htmlLen - strlen(html) - 1);
        }
        xSemaphoreGive(meteoDataMutex);
    } else {
        strncat(html, "<div class='sensor-box'><p>Ошибка доступа к данным</p></div>",
                htmlLen - strlen(html) - 1);
    }

    // ── Датчики электросети ──────────────────────────────────────────────────
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        bool anyPower = false;
        for (int si = 0; si < MAX_POWER_DEVICES; si++) {
            if (!powerDevices[si].valid) continue;
            anyPower = true;
            PowerDeviceSlot& d = powerDevices[si];

            char hdr[128];
            snprintf(hdr, sizeof(hdr),
                "<div class='sensor-box'><h2>Датчик эл.сети 0x%04X</h2><ul>"
                "<li><strong>Время:</strong> %s</li>"
                "<li><strong>Частота:</strong> %.2f Гц</li>",
                d.deviceId, formatTime(d.timestamp).c_str(), d.frequency);
            strncat(html, hdr, htmlLen - strlen(html) - 1);

            for (int ph = 0; ph < 3; ph++) {
                char phInfo[256];
                snprintf(phInfo, sizeof(phInfo),
                    "<li><strong>Фаза %d:</strong><ul class='phase'>"
                    "<li>Напряжение: %.1f В</li>"
                    "<li>Ток: %.3f А</li>"
                    "<li>Мощность: %.1f Вт</li>"
                    "<li>Энергия: %.3f кВтч</li>"
                    "<li>КМ: %.3f</li></ul></li>",
                    ph+1, d.voltage[ph], d.current[ph],
                    d.power[ph], d.energy[ph], d.powerFactor[ph]);
                strncat(html, phInfo, htmlLen - strlen(html) - 1);
            }

            const char* batClass = (d.battery < 15) ? "error" : (d.battery < 30) ? "warning" : "ok";
            const char* rssiClass = (d.rssi < -100) ? "error" : (d.rssi < -85) ? "warning" : "ok";
            char tail[256];
            snprintf(tail, sizeof(tail),
                "<li><strong>Батарея:</strong> %d%%</li>"
                "<li><strong>RSSI:</strong> %d dBm <span class='%s status'>%s</span></li></ul>",
                d.battery, d.rssi, rssiClass,
                (d.rssi < -100) ? "ПЛОХОЙ" : (d.rssi < -85) ? "СЛАБЫЙ" : "ХОРОШИЙ");
            strncat(html, tail, htmlLen - strlen(html) - 1);

            char cmds[768];
            snprintf(cmds, sizeof(cmds),
                "<div class='command'><h3>Управление</h3>"
                "<div style='display:flex;flex-wrap:wrap;gap:10px;margin-bottom:10px'>"
                "<form action='/cmd' method='GET'>"
                "<input type='hidden' name='device' value='power'>"
                "<input type='hidden' name='deviceId' value='%04X'>"
                "<input type='hidden' name='cmd' value='clear_queue'>"
                "<button class='btn' type='submit'>Очистить очередь</button></form>"
                "<form action='/cmd' method='GET'>"
                "<input type='hidden' name='device' value='power'>"
                "<input type='hidden' name='deviceId' value='%04X'>"
                "<input type='hidden' name='cmd' value='reset_energy'>"
                "<button class='btn btn-warn' type='submit'>Сбросить счётчики</button></form>"
                "</div>"
                "<form action='/cmd' method='GET'>"
                "<input type='hidden' name='device' value='power'>"
                "<input type='hidden' name='deviceId' value='%04X'>"
                "<input type='hidden' name='cmd' value='set_interval'>"
                "<label>Интервал (сек):</label> "
                "<input type='number' name='param' min='10' max='86400' value='60' required> "
                "<button class='btn' type='submit'>Установить</button></form></div>",
                d.deviceId, d.deviceId, d.deviceId);
            strncat(html, cmds, htmlLen - strlen(html) - 1);
            strncat(html, "</div>", htmlLen - strlen(html) - 1);
        }
        if (!anyPower) {
            strncat(html, "<div class='sensor-box'><h2>Датчик электросети</h2><p>Нет данных</p></div>",
                    htmlLen - strlen(html) - 1);
        }
        xSemaphoreGive(powerDataMutex);
    } else {
        strncat(html, "<div class='sensor-box'><p>Ошибка доступа к данным</p></div>",
                htmlLen - strlen(html) - 1);
    }
    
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
    String device  = server.arg("device");
    String cmd     = server.arg("cmd");
    String param   = server.arg("param");
    String devIdS  = server.arg("deviceId");   // целевое устройство (0 = все данного типа)
    uint32_t cmdParam  = param.toInt();
    uint16_t targetId  = (uint16_t)strtoul(devIdS.c_str(), nullptr, 16); // hex-строка "1001"

    Serial.printf("[Web] Cmd: %s dev: %s id: 0x%04X param: %s\n",
                  cmd.c_str(), device.c_str(), targetId, param.c_str());

    uint8_t cmdCode = CMD_NONE;
    bool valid = true;

    if      (cmd == "clear_queue")  { cmdCode = CMD_CLEAR_QUEUE; }
    else if (cmd == "set_interval") {
        cmdCode = CMD_SET_INTERVAL;
        if (cmdParam < 10 || cmdParam > 86400) valid = false;
    }
    else if (cmd == "reset_energy"  && device == "power") { cmdCode = CMD_RESET_ENERGY; }
    else if (cmd == "set_phases"    && device == "power") { cmdCode = CMD_SET_PHASES_CONFIG; }
    else { valid = false; }

    if (valid) {
        QueueMessage msg = {};
        if      (device == "meteo") msg.messageType = 1;
        else if (device == "power") msg.messageType = 2;
        else valid = false;

        if (valid) {
            msg.deviceId  = targetId;
            msg.cmdCode   = cmdCode;
            msg.cmdParam  = cmdParam;

            if (xQueueSend(networkToLoraQueue, &msg, pdMS_TO_TICKS(100)) != pdTRUE) {
                Serial.println("[Web] Ошибка отправки команды в очередь");
            } else {
                // Для reset_energy — разрешаем backstep на конкретном устройстве
                if (device == "power" && cmdCode == CMD_RESET_ENERGY) {
                    for (int i = 0; i < MAX_POWER_DEVICES; i++) {
                        if (powerDevices[i].valid &&
                            (targetId == 0 || powerDevices[i].deviceId == targetId)) {
                            powerDevices[i].allowEnergyBackstep = true;
                            Serial.printf("[Web] allowEnergyBackstep=true для 0x%04X\n",
                                          powerDevices[i].deviceId);
                        }
                    }
                }
                Serial.printf("[Web] Команда 0x%02X -> очередь (%s 0x%04X)\n",
                              cmdCode, device.c_str(), targetId);
            }
        }
    }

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
    
    // Метеодатчики (массив)
    JsonArray meteoArr = doc.createNestedArray("meteo");
    if (xSemaphoreTake(meteoDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        for (int i = 0; i < MAX_METEO_DEVICES; i++) {
            if (!meteoDevices[i].valid) continue;
            MeteoDeviceSlot& d = meteoDevices[i];
            JsonObject m = meteoArr.createNestedObject();
            char hex[8]; snprintf(hex, sizeof(hex), "0x%04X", d.deviceId);
            m["deviceId"]     = hex;
            m["timestamp"]    = d.timestamp;
            m["temperature1"] = d.temperature1;
            m["temperature2"] = d.temperature2;
            m["humidity"]     = d.humidity;
            m["pressure"]     = d.pressure;
            m["battery"]      = d.battery;
            m["rssi"]         = d.rssi;
            char fh[8]; snprintf(fh, sizeof(fh), "0x%02X", d.flags);
            m["flags"]        = fh;
        }
        xSemaphoreGive(meteoDataMutex);
    }

    // Датчики электросети (массив)
    JsonArray powerArr = doc.createNestedArray("power");
    if (xSemaphoreTake(powerDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        for (int i = 0; i < MAX_POWER_DEVICES; i++) {
            if (!powerDevices[i].valid) continue;
            PowerDeviceSlot& d = powerDevices[i];
            JsonObject pw = powerArr.createNestedObject();
            char hex[8]; snprintf(hex, sizeof(hex), "0x%04X", d.deviceId);
            pw["deviceId"]   = hex;
            pw["timestamp"]  = d.timestamp;
            pw["frequency"]  = d.frequency;
            pw["battery"]    = d.battery;
            pw["rssi"]       = d.rssi;
            char fh[8]; snprintf(fh, sizeof(fh), "0x%02X", d.flags);
            pw["flags"]      = fh;
            const char* phName[3] = {"phase1","phase2","phase3"};
            for (int ph = 0; ph < 3; ph++) {
                JsonObject p = pw.createNestedObject(phName[ph]);
                p["voltage"]     = d.voltage[ph];
                p["current"]     = d.current[ph];
                p["power"]       = d.power[ph];
                p["energy"]      = d.energy[ph];
                p["powerFactor"] = d.powerFactor[ph];
            }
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

// Сохранение данных в NVS (все слоты, ключи ≤15 символов)
void saveDataToNVS() {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        Serial.println("[NVS] Ошибка открытия для записи");
        return;
    }
    char key[16];
    // Метеодатчики
    for (int i = 0; i < MAX_METEO_DEVICES; i++) {
        MeteoDeviceSlot& d = meteoDevices[i];
        snprintf(key, sizeof(key), "mt%d_v", i);  nvs_set_u8(h, key, d.valid ? 1 : 0);
        if (!d.valid) continue;
        uint32_t t1, t2, hum, prs;
        memcpy(&t1, &d.temperature1, 4); memcpy(&t2, &d.temperature2, 4);
        memcpy(&hum, &d.humidity, 4);    memcpy(&prs, &d.pressure, 4);
        snprintf(key, sizeof(key), "mt%d_id", i);   nvs_set_u16(h, key, d.deviceId);
        snprintf(key, sizeof(key), "mt%d_ts", i);   nvs_set_u32(h, key, d.timestamp);
        snprintf(key, sizeof(key), "mt%d_t1", i);   nvs_set_u32(h, key, t1);
        snprintf(key, sizeof(key), "mt%d_t2", i);   nvs_set_u32(h, key, t2);
        snprintf(key, sizeof(key), "mt%d_hum", i);  nvs_set_u32(h, key, hum);
        snprintf(key, sizeof(key), "mt%d_prs", i);  nvs_set_u32(h, key, prs);
        snprintf(key, sizeof(key), "mt%d_bat", i);  nvs_set_u8(h,  key, d.battery);
        snprintf(key, sizeof(key), "mt%d_flg", i);  nvs_set_u8(h,  key, d.flags);
        snprintf(key, sizeof(key), "mt%d_rss", i);  nvs_set_i16(h, key, d.rssi);
    }
    // Датчики электросети
    for (int i = 0; i < MAX_POWER_DEVICES; i++) {
        PowerDeviceSlot& d = powerDevices[i];
        snprintf(key, sizeof(key), "pw%d_v", i);   nvs_set_u8(h, key, d.valid ? 1 : 0);
        if (!d.valid) continue;
        uint32_t freq;
        memcpy(&freq, &d.frequency, 4);
        snprintf(key, sizeof(key), "pw%d_id", i);   nvs_set_u16(h, key, d.deviceId);
        snprintf(key, sizeof(key), "pw%d_ts", i);   nvs_set_u32(h, key, d.timestamp);
        snprintf(key, sizeof(key), "pw%d_frq", i);  nvs_set_u32(h, key, freq);
        snprintf(key, sizeof(key), "pw%d_bat", i);  nvs_set_u8(h,  key, d.battery);
        snprintf(key, sizeof(key), "pw%d_flg", i);  nvs_set_u8(h,  key, d.flags);
        snprintf(key, sizeof(key), "pw%d_rss", i);  nvs_set_i16(h, key, d.rssi);
    }
    if (nvs_commit(h) == ESP_OK) Serial.println("[NVS] Данные сохранены");
    else Serial.println("[NVS] Ошибка commit");
    nvs_close(h);
}

// Загрузка данных из NVS после перезагрузки
void loadDataFromNVS() {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        Serial.println("[NVS] Нет сохранённых данных");
        return;
    }
    char key[16];
    // Метеодатчики
    for (int i = 0; i < MAX_METEO_DEVICES; i++) {
        uint8_t v = 0;
        snprintf(key, sizeof(key), "mt%d_v", i);
        if (nvs_get_u8(h, key, &v) != ESP_OK || v == 0) continue;
        MeteoDeviceSlot& d = meteoDevices[i];
        memset(&d, 0, sizeof(MeteoDeviceSlot));
        snprintf(key, sizeof(key), "mt%d_id", i);   nvs_get_u16(h, key, &d.deviceId);
        snprintf(key, sizeof(key), "mt%d_ts", i);   nvs_get_u32(h, key, &d.timestamp);
        uint32_t t1=0,t2=0,hum=0,prs=0;
        snprintf(key, sizeof(key), "mt%d_t1", i);   nvs_get_u32(h, key, &t1);
        snprintf(key, sizeof(key), "mt%d_t2", i);   nvs_get_u32(h, key, &t2);
        snprintf(key, sizeof(key), "mt%d_hum", i);  nvs_get_u32(h, key, &hum);
        snprintf(key, sizeof(key), "mt%d_prs", i);  nvs_get_u32(h, key, &prs);
        memcpy(&d.temperature1, &t1, 4); memcpy(&d.temperature2, &t2, 4);
        memcpy(&d.humidity, &hum, 4);    memcpy(&d.pressure, &prs, 4);
        snprintf(key, sizeof(key), "mt%d_bat", i);  nvs_get_u8(h,  key, &d.battery);
        snprintf(key, sizeof(key), "mt%d_flg", i);  nvs_get_u8(h,  key, &d.flags);
        snprintf(key, sizeof(key), "mt%d_rss", i);  nvs_get_i16(h, key, &d.rssi);
        d.valid = true;
        Serial.printf("[NVS] Метеодатчик %d (0x%04X) загружен\n", i, d.deviceId);
    }
    // Датчики электросети
    for (int i = 0; i < MAX_POWER_DEVICES; i++) {
        uint8_t v = 0;
        snprintf(key, sizeof(key), "pw%d_v", i);
        if (nvs_get_u8(h, key, &v) != ESP_OK || v == 0) continue;
        PowerDeviceSlot& d = powerDevices[i];
        memset(&d, 0, sizeof(PowerDeviceSlot));
        snprintf(key, sizeof(key), "pw%d_id", i);   nvs_get_u16(h, key, &d.deviceId);
        snprintf(key, sizeof(key), "pw%d_ts", i);   nvs_get_u32(h, key, &d.timestamp);
        uint32_t freq = 0;
        snprintf(key, sizeof(key), "pw%d_frq", i);  nvs_get_u32(h, key, &freq);
        memcpy(&d.frequency, &freq, 4);
        snprintf(key, sizeof(key), "pw%d_bat", i);  nvs_get_u8(h,  key, &d.battery);
        snprintf(key, sizeof(key), "pw%d_flg", i);  nvs_get_u8(h,  key, &d.flags);
        snprintf(key, sizeof(key), "pw%d_rss", i);  nvs_get_i16(h, key, &d.rssi);
        d.valid = true;
        Serial.printf("[NVS] Датчик сети %d (0x%04X) загружен\n", i, d.deviceId);
    }
    nvs_close(h);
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