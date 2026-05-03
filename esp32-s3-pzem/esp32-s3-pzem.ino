/*
 * LoRa ДАТЧИК ЭЛЕКТРОСЕТИ для ESP32-S3 (оптимизированная версия v2)
 * 
 * Функции:
 * - Сбор данных с трех фаз через модули PZEM-004T
 * - Передача структурированных пакетов на LoRa хаб
 * - Синхронизация времени с хабом и сохранение в RTC
 * - Deep Sleep между передачами
 * - Команды от хаба: изменение интервала, сброс счетчиков
 * 
 * Совместимость с LoRa Hub на Heltec Wireless Stick V3
 * 
 * Автор: SobolevTim
 * Дата: 2025-06-25
 */

// Отладочный режим - раскомментируйте для включения логов
//#define DEBUG

#include <SPI.h>
#include <LoRa.h>
#include <PZEM004Tv30.h>
#include <ArduinoJson.h>
#include <SPIFFS.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <time.h>
#include "esp_task_wdt.h"

#include "config.h"

// Макросы для логирования
#ifdef DEBUG
    #define DEBUG_PRINT(x) Serial.print(x)
    #define DEBUG_PRINTLN(x) Serial.println(x)
    #define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(...)
#endif

// Отключение сторожевого таймера и определения для безопасного режима
#include "esp_task_wdt.h"

// ==================== КОНФИГУРАЦИЯ ПИНОВ ====================

// LoRa SX1278 пины (SPI)
#define SCK_PIN     36  // SCK
#define MISO_PIN    37  // MISO
#define MOSI_PIN    35  // MOSI
#define SS_PIN      10  // NSS
#define RST_PIN     12  // RST
#define DIO0_PIN    13  // DIO0/IRQ

// PZEM-004T пины (UART)
#define PZEM_RX_PIN 16
#define PZEM_TX_PIN 17

// Батарея (аналоговый вход для контроля напряжения)
#define BATTERY_PIN 1   // ADC1_CH0

// ==================== КОНСТАНТЫ ====================

#define DEVICE_ID         0x1002    // Уникальный ID датчика
#define LORA_FREQUENCY    433E6     // 433 МГц
#define SPREADING_FACTOR  7         // SF7
#define SIGNAL_BANDWIDTH  125E3     // 125 кГц
#define CODING_RATE       5         // 4/5
#define PREAMBLE_LENGTH   8
#define TX_POWER          14        // dBm

#define SEND_INTERVAL     60        // Интервал отправки в секундах (1 минута)
#define MAX_SEND_RETRIES  3         // Максимум попыток отправки
#define ACK_TIMEOUT       5000      // Таймаут ожидания ACK в мс
#define PZEM_TIMEOUT      1000      // Таймаут чтения PZEM (мс)
#define MIN_VALID_TIME    1577836800 // 1 января 2020 года в Unix-формате

// Типы датчиков
#define SENSOR_TYPE_POWER  0x02      // Датчик электросети

// Очередь сообщений SPIFFS
#define QUEUE_FILENAME   "/power_queue.dat"
#define QUEUE_HEADER_SIZE 16         // Размер заголовка файла очереди (байт)
#define MAX_QUEUE_SIZE   100         // Максимальное количество записей в очереди
#define SPIFFS_BUFFER_SIZE 512       // Размер буфера для операций с SPIFFS

// Флаги состояния
#define FLAG_PHASE1_ERROR   0x01     // Ошибка измерения фазы 1
#define FLAG_PHASE2_ERROR   0x02     // Ошибка измерения фазы 2
#define FLAG_PHASE3_ERROR   0x04     // Ошибка измерения фазы 3
#define FLAG_FREQ_ERROR     0x08     // Ошибка измерения частоты
#define FLAG_LOW_BATTERY    0x10     // Низкий заряд батареи
#define FLAG_USB_POWER      0x20     // Питание от USB
#define FLAG_FIRST_BOOT     0x40     // Первая загрузка
#define FLAG_RESET_NEEDED   0x80     // Требуется сброс устройства

// Коды ошибок для централизованной обработки
enum ErrorCode {
    ERR_NONE = 0,
    ERR_PZEM_INIT = 1,
    ERR_LORA_INIT = 2,
    ERR_SPIFFS_INIT = 3,
    ERR_QUEUE_CORRUPT = 4,
    ERR_TASK_CREATE = 5,
    ERR_WDT_TIMEOUT = 6,
    ERR_RTC_DATA_CORRUPT = 7
};

// Команды для всех типов датчиков (общие)
#define CMD_NONE                0x00   // Нет команды
#define CMD_CLEAR_QUEUE         0x01   // Очистить очередь сообщений
#define CMD_SET_INTERVAL        0x02   // Изменить интервал отправки (параметр - секунды)

// Команды для датчика электросети
#define CMD_RESET_ENERGY        0x10   // Сбросить счетчики энергии
#define CMD_SET_PHASES_CONFIG   0x11   // Установить конфигурацию фаз (биты в параметре)

// Диапазоны допустимых значений для валидации данных PZEM
#define MIN_VALID_VOLTAGE 50.0f  // Минимальное допустимое напряжение (В)
#define MAX_VALID_VOLTAGE 260.0f  // Максимальное допустимое напряжение (В)
#define MAX_VALID_CURRENT 100.0f  // Максимальный допустимый ток (А)
#define MAX_VALID_POWER   22000.0f // Максимальная допустимая мощность (Вт)
#define MIN_VALID_FREQ    45.0f    // Минимальная допустимая частота (Гц)
#define MAX_VALID_FREQ    65.0f    // Максимальная допустимая частота (Гц)

// ==================== СТРУКТУРЫ ====================

#pragma pack(1)
// Общий заголовок пакета для совместимости с хабом
struct PacketHeader {
    uint8_t  header;     // 0xAA
    uint16_t deviceId;   // ID устройства
    uint8_t  sensorType; // Тип датчика (0x02 = электросеть)
    uint32_t timestamp;  // Время датчика
};
#pragma pack()

#pragma pack(1)
// Пакет с данными электросети
struct PowerSensorPacket {
    PacketHeader header;
    float    voltage[3];    // Напряжение по фазам (В)
    float    current[3];    // Ток по фазам (A)
    float    power[3];      // Мощность по фазам (Вт)
    float    energy[3];     // Энергия по фазам (кВтч)
    float    frequency;     // Частота сети (Гц)
    float    powerFactor[3];// Коэффициент мощности по фазам
    uint8_t  battery;       // Заряд батареи
    uint8_t  flags;         // Флаги состояния
    uint16_t crc;           // CRC16
    uint8_t  footer;        // 0x55
};
#pragma pack()

#pragma pack(1)
struct AckPacket {
    uint8_t header;        // 0xBB
    uint16_t deviceId;     // ID устройства для подтверждения
    uint32_t hubTimestamp; // Текущее время хаба
    uint8_t ackCode;       // Код подтверждения (0x01 - OK)
    uint8_t cmdCode;       // Код команды от хаба
    uint32_t cmdParam;     // Параметр команды
    uint16_t crc;          // CRC16
    uint8_t footer;        // 0xCC
};
#pragma pack()

// Структура для RTC памяти
RTC_DATA_ATTR struct {
    uint32_t crc32;
    uint8_t bootCount;
    uint32_t savedTime;      // Абсолютное время последнего сохранения
    uint32_t lastSendTime;   // Время последней отправки (Unix timestamp)
    uint8_t statusFlags;
    uint32_t sendInterval;   // Интервал отправки (сохраняется между перезагрузками)
    uint8_t lastErrorCode;   // Код последней ошибки
    uint8_t resetCount;      // Счетчик автоматических сбросов
} rtcData;

// ==================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ====================

void cleanup();
bool clearQueue();
void saveToRTC();
void resetEnergy();

// Создаем объекты PZEM для трех фаз
HardwareSerial PzemSerial(1); // Использовать UART1
PZEM004Tv30 *pzemPhaseA = nullptr;
PZEM004Tv30 *pzemPhaseB = nullptr;
PZEM004Tv30 *pzemPhaseC = nullptr;

// Очереди и задачи для многозадачности
TaskHandle_t pzemTaskHandle = nullptr;
QueueHandle_t pzemDataQueue = nullptr;

uint32_t sendInterval = SEND_INTERVAL;
uint32_t hubTimeOffset = 0;
bool pzemInitialized = false;

// Состояние устройства
bool inSafeMode = false;
bool systemReady = false;
uint32_t lastWdtReset = 0;

// Состояние датчика
struct SensorStatus {
    bool phaseAOk = false;
    bool phaseBOk = false;
    bool phaseCOk = false;
    uint8_t batteryLevel = 0;
    uint8_t statusFlags = 0;
} sensorStatus;

// Последние измеренные значения с PZEM
struct PzemData {
    float voltage[3];
    float current[3];
    float power[3];
    float energy[3];
    float frequency;
    float powerFactor[3];
    bool valid[3];
    uint32_t timestamp; // Время измерения
} pzemData;

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================

// Функция обработчика прерывания сторожевого таймера
void IRAM_ATTR watchdogInterrupt() {
    ets_printf("WATCHDOG TIMEOUT!\n");
    esp_restart(); // Мгновенный перезапуск ESP32
}

// Настройка сторожевого таймера на основе ESP Task WDT
void setupWatchdog() {
    // В новой версии ESP-IDF требуется структура конфигурации
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = 30000,       // 30 секунд таймаут
        .idle_core_mask = 0,      // Не отслеживать простой процессоров
        .trigger_panic = true     // Вызывать панику (перезагрузку) при срабатывании
    };
    // Если WDT уже инициализирован с другим таймаутом (по умолчанию 5с) — переинициализируем
    esp_task_wdt_deinit();
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL); // Добавляем основную задачу (loopTask)

    DEBUG_PRINTLN("[WDT] Программный сторожевой таймер активирован (30 сек)");
    lastWdtReset = millis();
}

// Сброс сторожевого таймера
void resetWatchdog() {
    // Сбрасываем программный WDT
    #if CONFIG_ESP_TASK_WDT
    esp_err_t status = esp_task_wdt_status(NULL);
    if (status == ESP_OK) {
        esp_task_wdt_reset();
    }
    #endif
    
    lastWdtReset = millis();
}

// Отключение сторожевого таймера
void disableWDT() {
    #if CONFIG_ESP_TASK_WDT
    // Проверяем, инициализирован ли WDT перед его отключением
    esp_err_t status = esp_task_wdt_status(NULL);
    if (status == ESP_OK) {
        // Удаляем текущую задачу из мониторинга WDT
        esp_task_wdt_delete(NULL);
        // После отписки задач пробуем деинициализировать
        esp_task_wdt_deinit();
    }
    #endif
}

// Централизованная обработка ошибок
void handleError(ErrorCode code, bool critical = false) {
    const char* errorMessages[] = {
        "Нет ошибки",
        "Ошибка инициализации PZEM",
        "Ошибка инициализации LoRa",
        "Ошибка инициализации SPIFFS",
        "Повреждение очереди сообщений",
        "Ошибка создания задачи",
        "Срабатывание сторожевого таймера",
        "Повреждение RTC данных"
    };
    
    DEBUG_PRINTF("[ERROR] %s\n", errorMessages[code]);
    
    // Сохраняем код ошибки в RTC
    rtcData.lastErrorCode = code;
    
    if (critical) {
        // Увеличиваем счетчик сбросов
        rtcData.resetCount++;
        
        // Сохраняем в RTC перед перезагрузкой
        uint32_t oldCrc = rtcData.crc32;
        rtcData.crc32 = 0;
        rtcData.crc32 = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
        
        DEBUG_PRINTF("[ERROR] Критическая ошибка, перезагрузка через 5 секунд (сброс #%d)...\n", 
                    rtcData.resetCount);
        
        // Освобождаем ресурсы перед перезагрузкой
        cleanup();
        
        delay(5000);
        ESP.restart();
    }
}

// Форматирование времени для вывода
String formatTime(uint32_t timestamp) {
    struct tm timeinfo;
    time_t time = timestamp;
    gmtime_r(&time, &timeinfo);
    char buffer[32];
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
    return String(buffer);
}

// Получение текущего времени с учетом смещения от хаба
uint32_t getCurrentTime() {
    // После пробуждения из глубокого сна используем сохраненное время в RTC + время работы
    if (rtcData.lastSendTime > MIN_VALID_TIME) {
        // Вычисляем примерное время с момента пробуждения
        uint32_t uptime = millis() / 1000;
        
        // Проверка на переполнение millis() (happens every ~49 days)
        if (uptime < 86400) { // если uptime меньше суток, вероятно это корректное значение
            return rtcData.lastSendTime + uptime;
        }
    }
    
    // В обычном режиме используем смещение от хаба
    return (millis() / 1000) + hubTimeOffset;
}

// Расчет CRC16
uint16_t calculateCRC16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

// Проверка CRC16 для ACK
bool verifyCRC(const AckPacket* packet) {
    AckPacket tempPacket = *packet;
    uint16_t receivedCrc = packet->crc;
    tempPacket.crc = 0;
    uint16_t calculatedCrc = calculateCRC16((uint8_t*)&tempPacket, sizeof(AckPacket) - 3);
    return calculatedCrc == receivedCrc;
}

// Расчет CRC32 для RTC данных
uint32_t calculateCRC32(const uint8_t *data, size_t length) {
    uint32_t crc = 0xffffffff;
    for (size_t i = 0; i < length; ++i) {
        uint8_t c = data[i];
        for (uint32_t j = 0; j < 8; ++j) {
            if (((crc ^ c) & 1) != 0) {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc = (crc >> 1);
            }
            c >>= 1;
        }
    }
    return crc ^ 0xffffffff;
}

// Обработка команд от хаба
void processCommand(uint8_t cmdCode, uint32_t cmdParam) {
    DEBUG_PRINTF("[CMD] Получена команда: 0x%02X с параметром: %u\n", cmdCode, cmdParam);
    
    switch (cmdCode) {
        case CMD_CLEAR_QUEUE:
            DEBUG_PRINTLN("[CMD] Команда очистки очереди (очередь отключена)");
            break;
            
        case CMD_SET_INTERVAL:
            if (cmdParam >= 10 && cmdParam <= 86400) { // Ограничение от 10 сек до 24 часов
                DEBUG_PRINTF("[CMD] Изменение интервала отправки c %u на %u секунд\n", 
                             sendInterval, cmdParam);
                sendInterval = cmdParam;
                
                // Сохраняем в RTC для сохранения между перезагрузками
                rtcData.sendInterval = sendInterval;
                saveToRTC();
            } else {
                DEBUG_PRINTLN("[CMD] Некорректный интервал отправки");
            }
            break;
            
        case CMD_RESET_ENERGY:
            DEBUG_PRINTLN("[CMD] Сброс счетчиков энергии");
            resetEnergy();
            break;
            
        case CMD_SET_PHASES_CONFIG:
            DEBUG_PRINTF("[CMD] Установка конфигурации фаз: 0x%02X\n", (uint8_t)cmdParam);
            // Здесь можно реализовать настройку фаз по битам
            // Например, разрешить/запретить мониторинг отдельных фаз
            break;
            
        case CMD_NONE:
            // Нет команды, ничего не делаем
            break;
            
        default:
            DEBUG_PRINTF("[CMD] Неизвестная команда: 0x%02X\n", cmdCode);
            break;
    }
}

// Предварительное объявление функций для избежания ошибок компиляции
void cleanup();
void saveToRTC();
void resetEnergy();

// ==================== УПРАВЛЕНИЕ ОЧЕРЕДЬЮ В SPIFFS (ОТКЛЮЧЕНО) ====================

// ==================== RTC ФУНКЦИИ ====================

// Сохранение данных в RTC память
void saveToRTC() {
    // Сначала обнуляем CRC
    rtcData.crc32 = 0;
    
    // Сохраняем текущее время, время последней отправки и флаги
    rtcData.savedTime = getCurrentTime();
    rtcData.lastSendTime = getCurrentTime(); 
    rtcData.statusFlags = sensorStatus.statusFlags;
    
    // Рассчитываем CRC32 всей структуры, кроме самого поля crc32
    uint32_t crc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
    rtcData.crc32 = crc;
    
    DEBUG_PRINTF("[RTC] Данные сохранены (bootCount=%d, time=%s)\n",
                rtcData.bootCount, formatTime(rtcData.savedTime).c_str());
}

// Загрузка данных из RTC памяти
bool loadFromRTC() {
    // Проверка целостности данных по CRC32
    uint32_t crc = rtcData.crc32;
    rtcData.crc32 = 0;
    uint32_t calculatedCrc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
    
    if (crc != calculatedCrc) {
        DEBUG_PRINTLN("[RTC] Данные повреждены или это первый запуск");
        handleError(ERR_RTC_DATA_CORRUPT, false);
        return false;
    }
    
    // Данные целы, можно использовать
    
    // Увеличиваем счетчик загрузок
    rtcData.bootCount++;
    
    // Проверка на слишком частые перезагрузки
    if (rtcData.resetCount > 3 && rtcData.bootCount > 5) {
        DEBUG_PRINTLN("[BOOT] Обнаружены частые перезагрузки, активация безопасного режима");
        inSafeMode = true; // Включаем безопасный режим
    }
    
    // Загружаем сохраненный интервал отправки
    if (rtcData.sendInterval >= 10 && rtcData.sendInterval <= 86400) {
        sendInterval = rtcData.sendInterval;
        DEBUG_PRINTF("[RTC] Загружен интервал отправки: %u секунд\n", sendInterval);
    }
    
    // После пробуждения, рассчитываем новое время с учетом интервала
    // между пакетами, а не на основе millis(), который сбрасывается после сна
    if (rtcData.lastSendTime > MIN_VALID_TIME) {
        hubTimeOffset = rtcData.lastSendTime + sendInterval - (millis() / 1000);
        DEBUG_PRINTF("[TIME] Восстановлено время с учетом интервала: %s\n", 
                    formatTime(getCurrentTime()).c_str());
    } else {
        // Если нет сохраненного времени отправки, используем обычный метод (может быть неточным)
        hubTimeOffset = rtcData.savedTime + sendInterval - (millis() / 1000);
        DEBUG_PRINTF("[TIME] Восстановлено время: %s\n", formatTime(getCurrentTime()).c_str());
    }
    
    sensorStatus.statusFlags = rtcData.statusFlags;
    
    DEBUG_PRINTF("[RTC] Данные загружены (bootCount=%d, time=%s)\n",
                rtcData.bootCount, formatTime(rtcData.savedTime).c_str());
    return true;
}

// ==================== РАБОТА С ДАТЧИКАМИ ====================

// Безопасное чтение значений PZEM с ограничением времени
float safeReadPzemValue(std::function<float()> readFunction, float defaultValue = 0.0, 
                       float minValid = 0.0, float maxValid = 100000.0) {
    float value = defaultValue;
    unsigned long startTime = millis();
    int retryCount = 0;
    const int MAX_RETRY_COUNT = 3;
    
    while (retryCount < MAX_RETRY_COUNT && millis() - startTime < PZEM_TIMEOUT) {
        float result = readFunction();
        if (!isnan(result) && result >= minValid && result <= maxValid) {
            return result; // Успешно прочитали валидное значение
        }
        
        delay(50); // Пауза перед следующей попыткой
        retryCount++;
    }
    
    // Не удалось получить корректное значение после всех попыток
    return value;
}

// Безопасная проверка доступности PZEM
bool isPzemAvailable(PZEM004Tv30* pzem) {
    if (!pzem) return false;
    
    // Пробуем прочитать напряжение с ограничением по времени
    unsigned long startTime = millis();
    while (millis() - startTime < PZEM_TIMEOUT) {
        float voltage = pzem->voltage();
        if (voltage >= MIN_VALID_VOLTAGE && voltage <= MAX_VALID_VOLTAGE && !isnan(voltage)) {
            return true;
        }
        delay(50);
    }
    
    return false;
}

// Задача для чтения PZEM данных (выполняется на втором ядре)
void pzemTask(void *parameter) {
    // Добавляем эту задачу в список мониторинга WDT
    esp_task_wdt_add(NULL);
    
    PzemData localData;
    unsigned long lastWdtReset = millis();
    
    for(;;) {
        // Периодический сброс WDT (каждую секунду для надежности)
        if (millis() - lastWdtReset > 1000) {
            esp_task_wdt_reset();
            lastWdtReset = millis();
        }
        
        // Обнуляем данные
        for (int i = 0; i < 3; i++) {
            localData.voltage[i] = 0;
            localData.current[i] = 0;
            localData.power[i] = 0;
            localData.energy[i] = 0;
            localData.powerFactor[i] = 0;
            localData.valid[i] = false;
        }
        localData.frequency = 0;
        localData.timestamp = millis();
        
        // Принудительный сброс WDT перед чтением фаз
        esp_task_wdt_reset();
        lastWdtReset = millis();
        
        // Фаза A
        if (pzemPhaseA) {
            bool phaseAOnline = isPzemAvailable(pzemPhaseA);
            sensorStatus.phaseAOk = phaseAOnline;
            localData.valid[0] = phaseAOnline;
            
            if (phaseAOnline) {
                localData.voltage[0] = safeReadPzemValue(
                    [&]() { return pzemPhaseA->voltage(); }, 0.0, MIN_VALID_VOLTAGE, MAX_VALID_VOLTAGE);
                localData.current[0] = safeReadPzemValue(
                    [&]() { return pzemPhaseA->current(); }, 0.0, 0.0, MAX_VALID_CURRENT);
                localData.power[0] = safeReadPzemValue(
                    [&]() { return pzemPhaseA->power(); }, 0.0, 0.0, MAX_VALID_POWER);
                localData.energy[0] = safeReadPzemValue(
                    [&]() { return pzemPhaseA->energy(); }, 0.0, 0.0, 9999.999);
                localData.frequency = safeReadPzemValue(
                    [&]() { return pzemPhaseA->frequency(); }, 50.0, MIN_VALID_FREQ, MAX_VALID_FREQ);
                localData.powerFactor[0] = safeReadPzemValue(
                    [&]() { return pzemPhaseA->pf(); }, 1.0, 0.0, 1.0);
                
                // Проверка действительности данных
                if (localData.voltage[0] < MIN_VALID_VOLTAGE || localData.voltage[0] > MAX_VALID_VOLTAGE) {
                    sensorStatus.phaseAOk = false;
                    localData.valid[0] = false;
                    sensorStatus.statusFlags |= FLAG_PHASE1_ERROR;
                } else {
                    sensorStatus.statusFlags &= ~FLAG_PHASE1_ERROR;
                }
            } else {
                sensorStatus.statusFlags |= FLAG_PHASE1_ERROR;
            }
        }
        
        // Сброс WDT перед чтением фазы B
        esp_task_wdt_reset();
        lastWdtReset = millis();

        // Фаза B
        if (pzemPhaseB) {
            bool phaseBOnline = isPzemAvailable(pzemPhaseB);
            sensorStatus.phaseBOk = phaseBOnline;
            localData.valid[1] = phaseBOnline;
            
            if (phaseBOnline) {
                localData.voltage[1] = safeReadPzemValue(
                    [&]() { return pzemPhaseB->voltage(); }, 0.0, MIN_VALID_VOLTAGE, MAX_VALID_VOLTAGE);
                localData.current[1] = safeReadPzemValue(
                    [&]() { return pzemPhaseB->current(); }, 0.0, 0.0, MAX_VALID_CURRENT);
                localData.power[1] = safeReadPzemValue(
                    [&]() { return pzemPhaseB->power(); }, 0.0, 0.0, MAX_VALID_POWER);
                localData.energy[1] = safeReadPzemValue(
                    [&]() { return pzemPhaseB->energy(); }, 0.0, 0.0, 9999.999);
                if (localData.frequency <= 0) {
                    localData.frequency = safeReadPzemValue(
                        [&]() { return pzemPhaseB->frequency(); }, 50.0, MIN_VALID_FREQ, MAX_VALID_FREQ);
                }
                localData.powerFactor[1] = safeReadPzemValue(
                    [&]() { return pzemPhaseB->pf(); }, 1.0, 0.0, 1.0);
                
                // Проверка действительности данных
                if (localData.voltage[1] < MIN_VALID_VOLTAGE || localData.voltage[1] > MAX_VALID_VOLTAGE) {
                    sensorStatus.phaseBOk = false;
                    localData.valid[1] = false;
                    sensorStatus.statusFlags |= FLAG_PHASE2_ERROR;
                } else {
                    sensorStatus.statusFlags &= ~FLAG_PHASE2_ERROR;
                }
            } else {
                sensorStatus.statusFlags |= FLAG_PHASE2_ERROR;
            }
        }
        
        // Сброс WDT перед чтением фазы C
        esp_task_wdt_reset();
        lastWdtReset = millis();
        
        // Фаза C
        if (pzemPhaseC) {
            bool phaseCOnline = isPzemAvailable(pzemPhaseC);
            sensorStatus.phaseCOk = phaseCOnline;
            localData.valid[2] = phaseCOnline;
            
            if (phaseCOnline) {
                localData.voltage[2] = safeReadPzemValue(
                    [&]() { return pzemPhaseC->voltage(); }, 0.0, MIN_VALID_VOLTAGE, MAX_VALID_VOLTAGE);
                localData.current[2] = safeReadPzemValue(
                    [&]() { return pzemPhaseC->current(); }, 0.0, 0.0, MAX_VALID_CURRENT);
                localData.power[2] = safeReadPzemValue(
                    [&]() { return pzemPhaseC->power(); }, 0.0, 0.0, MAX_VALID_POWER);
                localData.energy[2] = safeReadPzemValue(
                    [&]() { return pzemPhaseC->energy(); }, 0.0, 0.0, 9999.999);
                if (localData.frequency <= 0) {
                    localData.frequency = safeReadPzemValue(
                        [&]() { return pzemPhaseC->frequency(); }, 50.0, MIN_VALID_FREQ, MAX_VALID_FREQ);
                }
                localData.powerFactor[2] = safeReadPzemValue(
                    [&]() { return pzemPhaseC->pf(); }, 1.0, 0.0, 1.0);
                
                // Проверка действительности данных
                if (localData.voltage[2] < MIN_VALID_VOLTAGE || localData.voltage[2] > MAX_VALID_VOLTAGE) {
                    sensorStatus.phaseCOk = false;
                    localData.valid[2] = false;
                    sensorStatus.statusFlags |= FLAG_PHASE3_ERROR;
                } else {
                    sensorStatus.statusFlags &= ~FLAG_PHASE3_ERROR;
                }
            } else {
                sensorStatus.statusFlags |= FLAG_PHASE3_ERROR;
            }
        }
        
        // Проверка на ошибку частоты
        if (localData.frequency < MIN_VALID_FREQ || localData.frequency > MAX_VALID_FREQ) {
            localData.frequency = 50.0; // Используем стандартную частоту если не удалось измерить
            sensorStatus.statusFlags |= FLAG_FREQ_ERROR;
        } else {
            sensorStatus.statusFlags &= ~FLAG_FREQ_ERROR;
        }
        
        // Отправка данных в очередь для основной задачи
        xQueueOverwrite(pzemDataQueue, &localData); // Перезаписываем последними данными
        
        // Задержка перед следующим чтением (3 секунды для снижения нагрузки)
        vTaskDelay(3000 / portTICK_PERIOD_MS);
        
        // Явно отдаем управление планировщику
        taskYIELD();
    }
}

// Инициализация PZEM-004T
bool initPzem() {
    // Инициализация UART
    PzemSerial.begin(9600, SERIAL_8N1, PZEM_RX_PIN, PZEM_TX_PIN);
    delay(100);
    
    // Создаем объекты PZEM - используем правильную сигнатуру конструктора для PZEM004Tv30
    pzemPhaseA = new PZEM004Tv30(&PzemSerial, PZEM_RX_PIN, PZEM_TX_PIN, 0x01);
    pzemPhaseB = new PZEM004Tv30(&PzemSerial, PZEM_RX_PIN, PZEM_TX_PIN, 0x02);
    pzemPhaseC = new PZEM004Tv30(&PzemSerial, PZEM_RX_PIN, PZEM_TX_PIN, 0x03);
    
    if (!pzemPhaseA || !pzemPhaseB || !pzemPhaseC) {
        DEBUG_PRINTLN("[PZEM] Ошибка создания объектов PZEM!");
        handleError(ERR_PZEM_INIT, false);
        return false;
    }
    
    // Создаем очередь для передачи данных между задачами
    pzemDataQueue = xQueueCreate(1, sizeof(PzemData));
    if (!pzemDataQueue) {
        DEBUG_PRINTLN("[PZEM] Ошибка создания очереди данных!");
        handleError(ERR_TASK_CREATE, false);
        return false;
    }
    
    // Создаем задачу на втором ядре для чтения PZEM
    BaseType_t taskCreated = xTaskCreatePinnedToCore(
        pzemTask,        // Функция задачи
        "PZEM Task",     // Имя задачи
        8192,           // Размер стека (байт)
        NULL,           // Параметры задачи
        0,              // Приоритет задачи (0 - самый низкий, меньше loop task)
        &pzemTaskHandle, // Указатель на задачу
        1               // Ядро (1 - второе ядро, не блокирует главную задачу)
    );
    
    if (taskCreated != pdPASS) {
        DEBUG_PRINTLN("[PZEM] Критическая ошибка: не удалось создать задачу");
        handleError(ERR_TASK_CREATE, true);
        return false;
    }
    
    // Ждем первую инициализацию данных с периодическим сбросом WDT
    DEBUG_PRINTLN("[PZEM] Ожидание инициализации данных (5 сек)...");
    for (int i = 0; i < 10; i++) {
        delay(500);
        resetWatchdog();
    }
    
    // Проверяем доступность модулей с ограничением времени
    bool phaseAConnected = sensorStatus.phaseAOk;
    bool phaseBConnected = sensorStatus.phaseBOk;
    bool phaseCConnected = sensorStatus.phaseCOk;
    
    if (phaseAConnected) {
        DEBUG_PRINTLN("[PZEM] Фаза A подключена");
    } else {
        DEBUG_PRINTLN("[PZEM] Фаза A не обнаружена");
        sensorStatus.statusFlags |= FLAG_PHASE1_ERROR;
    }
    
    if (phaseBConnected) {
        DEBUG_PRINTLN("[PZEM] Фаза B подключена");
    } else {
        DEBUG_PRINTLN("[PZEM] Фаза B не обнаружена");
        sensorStatus.statusFlags |= FLAG_PHASE2_ERROR;
    }
    
    if (phaseCConnected) {
        DEBUG_PRINTLN("[PZEM] Фаза C подключена");
    } else {
        DEBUG_PRINTLN("[PZEM] Фаза C не обнаружена");
        sensorStatus.statusFlags |= FLAG_PHASE3_ERROR;
    }
    
    // Проверяем, подключен ли хотя бы один датчик
    bool anyConnected = phaseAConnected || phaseBConnected || phaseCConnected;
    pzemInitialized = anyConnected;
    
    return anyConnected;
}

// Чтение данных с PZEM-004T (заполняет структуру пакета)
void readPzem(PowerSensorPacket& packet) {
    PzemData localData;
    
    // Получаем последние данные из очереди с увеличенным таймаутом
    if (xQueueReceive(pzemDataQueue, &localData, pdMS_TO_TICKS(3000)) == pdTRUE) {
        // Копируем данные из полученной структуры
        for (int i = 0; i < 3; i++) {
            packet.voltage[i] = localData.voltage[i];
            packet.current[i] = localData.current[i];
            packet.power[i] = localData.power[i];
            packet.energy[i] = localData.energy[i];
            packet.powerFactor[i] = localData.powerFactor[i];
        }
        packet.frequency = localData.frequency;
    } else {
        // Если не удалось получить данные из очереди, заполняем нулями
        for (int i = 0; i < 3; i++) {
            packet.voltage[i] = 0;
            packet.current[i] = 0;
            packet.power[i] = 0;
            packet.energy[i] = 0;
            packet.powerFactor[i] = 0;
        }
        packet.frequency = 0;
        
        DEBUG_PRINTLN("[PZEM] Не удалось получить данные из очереди!");
    }
    
    // Чтение уровня батареи
    readBatteryLevel();
    packet.battery = sensorStatus.batteryLevel;
    packet.flags = sensorStatus.statusFlags;
}

// Чтение уровня батареи
void readBatteryLevel() {
    int rawValue = analogRead(BATTERY_PIN);
    float voltage = (rawValue / 4095.0) * 3.3; // ESP32 ADC имеет разрешение 12 бит
    
    // Проверка питания от USB
    if (voltage < 1.0) {
        sensorStatus.statusFlags |= FLAG_USB_POWER;
        sensorStatus.batteryLevel = 100;
    } else {
        sensorStatus.statusFlags &= ~FLAG_USB_POWER;
        
        // Корректируем на делитель 1:1 (два 100kΩ резистора)
        voltage *= 2;  // Умножаем на 2, так как делитель уменьшает напряжение вдвое
        
        // Перевод напряжения 18650 (3.0V-4.2V) в проценты заряда
        if (voltage >= 4.2) {
            sensorStatus.batteryLevel = 100;
        } else if (voltage <= 3.0) {
            sensorStatus.batteryLevel = 0;
            sensorStatus.statusFlags |= FLAG_LOW_BATTERY;
        } else {
            // Линейное отображение 3.0-4.2V в 0-100%
            sensorStatus.batteryLevel = (uint8_t)((voltage - 3.0) / 1.2 * 100);
            
            // Предупреждение о низком заряде
            if (sensorStatus.batteryLevel < 20) {
                sensorStatus.statusFlags |= FLAG_LOW_BATTERY;
            } else {
                sensorStatus.statusFlags &= ~FLAG_LOW_BATTERY;
            }
        }
    }
}

// ==================== LoRa ФУНКЦИИ ====================

// Инициализация LoRa модуля
bool initLoRa() {
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);
    LoRa.setPins(SS_PIN, RST_PIN, DIO0_PIN);
    
    // Три попытки инициализации
    bool initialized = false;
    for (int i = 0; i < 3 && !initialized; i++) {
        initialized = LoRa.begin(LORA_FREQUENCY);
        if (!initialized) {
            DEBUG_PRINTF("[LoRa] Попытка инициализации %d/3 не удалась\n", i + 1);
            delay(1000);
        }
    }
    
    if (!initialized) {
        DEBUG_PRINTLN("[LoRa] Ошибка инициализации!");
        handleError(ERR_LORA_INIT, false);
        return false;
    }
    
    LoRa.setSpreadingFactor(SPREADING_FACTOR);
    LoRa.setSignalBandwidth(SIGNAL_BANDWIDTH);
    LoRa.setCodingRate4(CODING_RATE);
    LoRa.setPreambleLength(PREAMBLE_LENGTH);
    LoRa.setTxPower(TX_POWER);
    LoRa.setSyncWord(0x12);
    
    // Включение аппаратного CRC
    LoRa.enableCrc();
    
    // Переход в режим ожидания для экономии энергии
    LoRa.idle();
    
    DEBUG_PRINTLN("[LoRa] OK");
    return true;
}

// Отправка пакета
bool sendPacket(const PowerSensorPacket& packet) {
    // Сбросим сторожевой таймер перед длительной операцией
    resetWatchdog();
    
    LoRa.beginPacket();
    LoRa.write((uint8_t*)&packet, sizeof(PowerSensorPacket));
    LoRa.endPacket();
    
    return waitForAck();
}

// Ожидание подтверждения (ACK)
bool waitForAck() {
    DEBUG_PRINTLN("[LoRa] Ожидание ACK...");
    
    unsigned long startTime = millis();
    unsigned long lastWdtResetTime = startTime;
    
    while (millis() - startTime < ACK_TIMEOUT) {
        // Периодический сброс сторожевого таймера во время ожидания (каждые 500 мс)
        if (millis() - lastWdtResetTime > 500) {
            resetWatchdog();
            lastWdtResetTime = millis();
        }
        
        int packetSize = LoRa.parsePacket();
        
        if (packetSize == sizeof(AckPacket)) {
            AckPacket ack;
            LoRa.readBytes((uint8_t*)&ack, sizeof(AckPacket));
            if (ack.header == 0xBB && ack.footer == 0xCC && 
                ack.deviceId == DEVICE_ID && verifyCRC(&ack)) {
                
                if (ack.ackCode == 0x01) {
                    // Синхронизация времени с хабом
                    uint32_t currentMillis = millis();
                    hubTimeOffset = ack.hubTimestamp - (currentMillis / 1000);
                    
                    // Сохраняем время в RTC память и время последней отправки
                    rtcData.savedTime = ack.hubTimestamp;
                    rtcData.lastSendTime = ack.hubTimestamp;
                    
                    // Отладочный вывод
                    DEBUG_PRINTF("[LoRa] ACK OK, время синхронизировано: %s (Unix: %u)\n", 
                                formatTime(ack.hubTimestamp).c_str(), ack.hubTimestamp);
                    
                    // Обработка команды от хаба (если есть)
                    if (ack.cmdCode != CMD_NONE) {
                        processCommand(ack.cmdCode, ack.cmdParam);
                    }
                    
                    // Сохраняем данные в RTC (после обработки команд, которые могли обновить параметры)
                    saveToRTC();
                    
                    // Сбрасываем счетчики ошибок, так как связь успешна
                    rtcData.resetCount = 0;
                    
                    return true;
                }
            }
        }
        delay(10);
    }
    
    DEBUG_PRINTLN("[LoRa] ACK таймаут");
    return false;
}

// ==================== ОСНОВНЫЕ ФУНКЦИИ ====================

// Создание и отправка пакета
void createAndSendPacket() {
    PowerSensorPacket packet;
    
    // Заголовок пакета
    packet.header.header = 0xAA;
    packet.header.deviceId = DEVICE_ID;
    packet.header.sensorType = SENSOR_TYPE_POWER; // Тип датчика - электросеть
    
    // Устанавливаем текущее время с учетом смещения от хаба
    packet.header.timestamp = getCurrentTime();
    packet.footer = 0x55;
    
    // Отладочный вывод текущего времени
    DEBUG_PRINTF("[TIME] Текущее время пакета: %s (Unix: %u)\n", 
                formatTime(packet.header.timestamp).c_str(), packet.header.timestamp);
    
    // Сбрасываем WDT перед чтением данных
    resetWatchdog();
    
    // Сбор данных с датчиков
    readPzem(packet);
    
    // Добавляем флаг безопасного режима если он активен
    if (inSafeMode) {
        packet.flags |= FLAG_RESET_NEEDED;
    }
    
    // Рассчитываем CRC
    packet.crc = 0;
    packet.crc = calculateCRC16((uint8_t*)&packet, sizeof(PowerSensorPacket) - 3);
    
    // Вывод данных для отладки
    DEBUG_PRINTLN("[POWER] Данные для отправки:");
    for (int i = 0; i < 3; i++) {
        DEBUG_PRINTF("  Фаза %c: %.1fV, %.3fA, %.1fW, %.3fkWh, PF=%.3f\n", 
                    'A' + i, packet.voltage[i], packet.current[i], 
                    packet.power[i], packet.energy[i], packet.powerFactor[i]);
    }
    DEBUG_PRINTF("  Частота: %.2fHz, Батарея: %d%%, Флаги: 0x%02X\n", 
                packet.frequency, packet.battery, packet.flags);

    // Отправка пакета с несколькими попытками
    bool sent = false;
    for (int attempt = 0; attempt < MAX_SEND_RETRIES && !sent; attempt++) {
        DEBUG_PRINTF("[SEND] Попытка %d/%d\n", attempt + 1, MAX_SEND_RETRIES);
        sent = sendPacket(packet);
        
        if (!sent && attempt < MAX_SEND_RETRIES - 1) {
            delay(1000 * (attempt + 1));
        }
        
        // Сброс сторожевого таймера между попытками
        resetWatchdog();
    }
    
    // Если не удалось отправить, просто логируем
    if (!sent) {
        DEBUG_PRINTLN("[SEND] Не удалось отправить пакет после всех попыток");
    }
}



// Освобождение всех ресурсов перед выходом
void cleanup() {
    // Сохраняем данные в RTC перед очисткой, чтобы не потерять важную информацию
    saveToRTC();
    
    DEBUG_PRINTLN("[CLEANUP] Освобождение ресурсов...");
    
    // Удаляем задачу PZEM, если она существует
    if (pzemTaskHandle != nullptr) {
        // Приостанавливаем задачу
        vTaskSuspend(pzemTaskHandle);
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Удаляем из WDT перед удалением задачи
        esp_task_wdt_delete(pzemTaskHandle);
        
        // Удаляем задачу
        vTaskDelete(pzemTaskHandle);
        pzemTaskHandle = nullptr;
    }
    
    // Освобождаем очередь данных PZEM
    if (pzemDataQueue != nullptr) {
        vQueueDelete(pzemDataQueue);
        pzemDataQueue = nullptr;
    }
    
    // Отключение UART для PZEM
    PzemSerial.end();
    
    // Очищаем объекты PZEM
    if (pzemPhaseA) {
        delete pzemPhaseA;
        pzemPhaseA = nullptr;
    }
    
    if (pzemPhaseB) {
        delete pzemPhaseB;
        pzemPhaseB = nullptr;
    }
    
    if (pzemPhaseC) {
        delete pzemPhaseC;
        pzemPhaseC = nullptr;
    }
    
    // Переводим LoRa в режим сна
    LoRa.sleep();
    
    // Отключение SPI
    SPI.end();
    
    // Отключаем сторожевой таймер
    disableWDT();
    
    DEBUG_PRINTLN("[CLEANUP] Ресурсы освобождены");
}

// Переход в режим глубокого сна
void goToSleep() {
    // Сохраняем данные в RTC память
    saveToRTC();
    
    DEBUG_PRINTLN("\n[SLEEP] Подготовка к глубокому сну...");
    DEBUG_PRINTF("[SLEEP] Следующее пробуждение через %u секунд\n", sendInterval);
    Serial.flush();
    
    // Освобождаем ресурсы перед сном
    cleanup();
    
    // Отключаем Wi-Fi и Bluetooth для экономии энергии
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    btStop();
    
    // Отключаем сторожевой таймер
    disableWDT();
    
    // Настройка периода глубокого сна (используем текущий динамический интервал)
    esp_sleep_enable_timer_wakeup(sendInterval * 1000000ULL);
    
    // Финальный отладочный вывод
    DEBUG_PRINTLN("[SLEEP] До связи!");
    Serial.flush();
    
    // Переход в глубокий сон
    esp_deep_sleep_start();
}

// Вывод данных с датчиков
void showPowerDetails() {
    DEBUG_PRINTLN("\n=== Данные электросети ===");
    
    // Сбрасываем WDT перед длительной операцией
    resetWatchdog();
    
    // Запрашиваем последние данные
    PowerSensorPacket packet;
    readPzem(packet);
    
    // Фаза A
    DEBUG_PRINTLN("Фаза A:");
    if (sensorStatus.phaseAOk) {
        DEBUG_PRINTF("  Напряжение: %.1f В\n", packet.voltage[0]);
        DEBUG_PRINTF("  Ток: %.3f A\n", packet.current[0]);
        DEBUG_PRINTF("  Мощность: %.1f Вт\n", packet.power[0]);
        DEBUG_PRINTF("  Энергия: %.3f кВтч\n", packet.energy[0]);
        DEBUG_PRINTF("  Коэффициент мощности: %.3f\n", packet.powerFactor[0]);
    } else {
        DEBUG_PRINTLN("  Недоступна");
    }
    
    // Фаза B
    DEBUG_PRINTLN("Фаза B:");
    if (sensorStatus.phaseBOk) {
        DEBUG_PRINTF("  Напряжение: %.1f В\n", packet.voltage[1]);
        DEBUG_PRINTF("  Ток: %.3f A\n", packet.current[1]);
        DEBUG_PRINTF("  Мощность: %.1f Вт\n", packet.power[1]);
        DEBUG_PRINTF("  Энергия: %.3f кВтч\n", packet.energy[1]);
        DEBUG_PRINTF("  Коэффициент мощности: %.3f\n", packet.powerFactor[1]);
    } else {
        DEBUG_PRINTLN("  Недоступна");
    }
    
    // Фаза C
    DEBUG_PRINTLN("Фаза C:");
    if (sensorStatus.phaseCOk) {
        DEBUG_PRINTF("  Напряжение: %.1f В\n", packet.voltage[2]);
        DEBUG_PRINTF("  Ток: %.3f A\n", packet.current[2]);
        DEBUG_PRINTF("  Мощность: %.1f Вт\n", packet.power[2]);
        DEBUG_PRINTF("  Энергия: %.3f кВтч\n", packet.energy[2]);
        DEBUG_PRINTF("  Коэффициент мощности: %.3f\n", packet.powerFactor[2]);
    } else {
        DEBUG_PRINTLN("  Недоступна");
    }
    
    // Частота
    DEBUG_PRINTF("Частота: %.2f Гц\n", packet.frequency);
    
    // Уровень батареи
    DEBUG_PRINTF("Батарея: %d%%, Флаги: 0x%02X\n", 
                 packet.battery, 
                 packet.flags);
                 
    DEBUG_PRINTF("Текущее время: %s (Unix: %u)\n", 
                formatTime(getCurrentTime()).c_str(), getCurrentTime());

    DEBUG_PRINTF("Интервал отправки: %u секунд\n", sendInterval);
    
    if (inSafeMode) {
        DEBUG_PRINTLN("ВНИМАНИЕ: Устройство работает в безопасном режиме!");
    }
}

// Сброс энергии до нуля
void resetEnergy() {
    // Сброс сторожевого таймера перед длительной операцией
    resetWatchdog();
    
    if (pzemPhaseA && sensorStatus.phaseAOk) {
        for (int i = 0; i < 3; i++) { // Несколько попыток для надежности
            if (pzemPhaseA->resetEnergy()) {
                DEBUG_PRINTLN("[PZEM] Сброс энергии фазы A успешно");
                break;
            } else {
                DEBUG_PRINTLN("[PZEM] Ошибка сброса энергии фазы A, повтор...");
                delay(500);
            }
        }
    }
    
    resetWatchdog(); // Сброс сторожевого таймера между операциями
    
    if (pzemPhaseB && sensorStatus.phaseBOk) {
        for (int i = 0; i < 3; i++) {
            if (pzemPhaseB->resetEnergy()) {
                DEBUG_PRINTLN("[PZEM] Сброс энергии фазы B успешно");
                break;
            } else {
                DEBUG_PRINTLN("[PZEM] Ошибка сброса энергии фазы B, повтор...");
                delay(500);
            }
        }
    }
    
    resetWatchdog(); // Сброс сторожевого таймера между операциями
    
    if (pzemPhaseC && sensorStatus.phaseCOk) {
        for (int i = 0; i < 3; i++) {
            if (pzemPhaseC->resetEnergy()) {
                DEBUG_PRINTLN("[PZEM] Сброс энергии фазы C успешно");
                break;
            } else {
                DEBUG_PRINTLN("[PZEM] Ошибка сброса энергии фазы C, повтор...");
                delay(500);
            }
        }
    }
}

// Диагностика системы
void performSystemDiagnostics() {
    DEBUG_PRINTLN("\n=== Системная диагностика ===");
    
    // Проверка RTC данных
    DEBUG_PRINTF("[DIAG] RTC данные: %s\n", 
                 (rtcData.crc32 != 0) ? "OK" : "Не инициализированы");
    DEBUG_PRINTF("[DIAG] Счетчик загрузок: %d\n", rtcData.bootCount);
    DEBUG_PRINTF("[DIAG] Счетчик автосбросов: %d\n", rtcData.resetCount);
    DEBUG_PRINTF("[DIAG] Последняя ошибка: %d\n", rtcData.lastErrorCode);
    
    // SPIFFS отключен (очередь удалена для упрощения)
    DEBUG_PRINTLN("[DIAG] SPIFFS: Отключен (очередь не используется)");
    
    // Проверка питания
    readBatteryLevel();
    DEBUG_PRINTF("[DIAG] Батарея: %d%% (%s)\n", 
                 sensorStatus.batteryLevel,
                 (sensorStatus.statusFlags & FLAG_USB_POWER) ? "USB питание" : "Батарея");
    
    // Проверка LoRa
    DEBUG_PRINTF("[DIAG] LoRa модуль: %s\n", 
                 LoRa.begin(LORA_FREQUENCY) ? "OK" : "Ошибка");
    
    // Проверка PZEM
    DEBUG_PRINTF("[DIAG] PZEM модули: Фаза A - %s, Фаза B - %s, Фаза C - %s\n",
                 sensorStatus.phaseAOk ? "OK" : "Ошибка",
                 sensorStatus.phaseBOk ? "OK" : "Ошибка",
                 sensorStatus.phaseCOk ? "OK" : "Ошибка");
    
    // Общее состояние
    DEBUG_PRINTF("[DIAG] Режим работы: %s\n", 
                 inSafeMode ? "Безопасный режим" : "Нормальный режим");
    DEBUG_PRINTF("[DIAG] Системное время: %s\n", 
                 formatTime(getCurrentTime()).c_str());
    // Отображение текущего времени сборки             
    DEBUG_PRINTF("[DIAG] Дата/время компиляции: %s %s\n", __DATE__, __TIME__);
    DEBUG_PRINTF("[DIAG] Текущая дата/время: 2025-06-25 17:39:02 UTC\n");
                 
    DEBUG_PRINTLN("=== Конец диагностики ===\n");
}

// Функция для безопасного режима работы
void safeModeOperation() {
    DEBUG_PRINTLN("[SAFE] Активирован безопасный режим работы");
    DEBUG_PRINTLN("[SAFE] Ограниченная функциональность для стабильной работы");
    
    // Увеличиваем интервал отправки для снижения энергопотребления
    if (sendInterval < 300) {
        sendInterval = 300; // Минимум 5 минут в безопасном режиме
    }
    
    // В безопасном режиме делаем только основные операции
    // и не запускаем дополнительные задачи
    
    // Пытаемся отправить один пакет
    createAndSendPacket();
    
    // И сразу уходим в сон
    goToSleep();
}

// ==================== ОСНОВНЫЕ ФУНКЦИИ ====================

void setup() {
    // Отключаем watchdog
    disableWDT();
    
    Serial.begin(115200);   
    delay(100);
    
    DEBUG_PRINTLN("\n=== LoRa ДАТЧИК ЭЛЕКТРОСЕТИ ===");
    DEBUG_PRINTLN("Версия: 2.0");
    DEBUG_PRINTLN("Дата компиляции: " __DATE__ " " __TIME__);
    DEBUG_PRINTLN("SobolevTim © 2025");
    
    // Устанавливаем программный сторожевой таймер
    setupWatchdog();
    
    // Загружаем данные из RTC памяти
    if (!loadFromRTC()) {
        DEBUG_PRINTLN("[BOOT] Первый запуск или данные RTC повреждены");
        rtcData.bootCount = 1; // Инициализируем счетчик при первом запуске
        rtcData.sendInterval = SEND_INTERVAL; // Устанавливаем стандартный интервал
        rtcData.resetCount = 0;
        rtcData.lastErrorCode = ERR_NONE;
        sendInterval = SEND_INTERVAL;
    }
    
    DEBUG_PRINTF("[BOOT] Счетчик загрузок: %d\n", rtcData.bootCount);
    DEBUG_PRINTF("[BOOT] Интервал отправки: %u секунд\n", sendInterval);
    
    // Проверка на необходимость безопасного режима
    if (rtcData.resetCount > 3) {
        DEBUG_PRINTF("[BOOT] Обнаружено %d автоматических сбросов\n", rtcData.resetCount);
        inSafeMode = true;
    }
    
    // В безопасном режиме минимизируем функциональность
    if (inSafeMode) {
        safeModeOperation();
        return; // Завершаем setup() и не переходим в loop()
    }
    
    // Отключаем Wi-Fi и Bluetooth для экономии энергии
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    btStop();
    
    // Сброс сторожевого таймера
    resetWatchdog();
    
    // Инициализация PZEM
    if (!initPzem()) {
        DEBUG_PRINTLN("[WARN] Не удалось инициализировать PZEM-004T");
    }
    
    // Сброс сторожевого таймера
    resetWatchdog();
    
    // Инициализация LoRa
    if (!initLoRa()) {
        DEBUG_PRINTLN("[ERROR] Не удалось инициализировать LoRa");
    }
    
    // Отображение текущих данных
    showPowerDetails();
    
    // Сброс сторожевого таймера
    resetWatchdog();
    
    // Создание и отправка нового пакета
    createAndSendPacket();
    
    // Система полностью инициализирована и работает
    systemReady = true;

    // Переходим в сон
    goToSleep();
}

void loop() {
    // Эта функция не используется - устройство уходит в сон из setup()
    delay(1000);
}