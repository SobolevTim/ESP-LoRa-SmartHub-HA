/*
 * LoRa МЕТЕОДАТЧИК для Wemos D1 Mini (оптимизированная версия)
 * 
 * Функции:
 * - Сбор данных с AHT20 и BMP280
 * - Передача структурированных пакетов на LoRa хаб
 * - Расширенная очередь сообщений в EEPROM
 * - Синхронизация времени с хабом и сохранение в RTC и EEPROM
 * - Deep Sleep между передачами
 * 
 * Совместимость с LoRa Hub на Heltec Wireless Stick V3
 * 
 * Автор: SobolevTim
 * Дата: 2025-06-22
 */

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <user_interface.h> // Для доступа к RTC памяти ESP8266
#include <Ticker.h> // Для watchdog timer
#include "config.h"

// ==================== КОНСТАНТЫ ====================

#define DEVICE_ID           0x1001    // Уникальный ID датчика
#define LORA_FREQUENCY      433E6     // 433 МГц
#define SPREADING_FACTOR    7         // SF7
#define SIGNAL_BANDWIDTH    125E3     // 125 кГц
#define CODING_RATE         5         // 4/5
#define PREAMBLE_LENGTH     8
#define TX_POWER           14        // dBm

#define SEND_INTERVAL       60        // Интервал отправки в секундах
#define MAX_RETRIES         3         // Максимум попыток отправки
#define ACK_TIMEOUT         5000      // Таймаут ожидания ACK в мс

// RTC память для сохранения времени между циклами сна
struct {
  uint32_t crc32;
  uint8_t bootCount;
  uint32_t savedTime;
} rtcData;

#define MIN_VALID_TIME      1577836800 // 1 января 2020 года в Unix-формате

// Типы датчиков
#define SENSOR_TYPE_METEO   0x01      // Метеодатчик
#define SENSOR_TYPE_POWER   0x02      // Датчик мощности

// Команды
#define CMD_NONE                0x00
#define CMD_CLEAR_QUEUE         0x01
#define CMD_SET_INTERVAL        0x02
#define CMD_RESET_ENERGY        0x10
#define CMD_SET_PHASES_CONFIG   0x11

// Флаги состояния
#define FLAG_AHT_ERROR      0x01
#define FLAG_BMP_ERROR      0x02
#define FLAG_PHASE1_ERROR   0x01
#define FLAG_PHASE2_ERROR   0x02
#define FLAG_PHASE3_ERROR   0x04
#define FLAG_FREQ_ERROR     0x08
#define FLAG_LOW_BATTERY    0x10
#define FLAG_USB_POWER      0x20
#define FLAG_FIRST_BOOT     0x40
#define AT24C256_I2C_ADDR   0x50      // Адрес AT24C256
#define AT24C256_PAGE_SIZE  64        // Размер страницы
#define AT24C256_SIZE       32768     // Общий размер памяти (32KB)
#define AT24C256_WRITE_TIME 5         // Время записи страницы (мс)

// Разметка памяти AT24C256 - оптимизированная для очереди
#define HEADER_ADDR         0         // Адрес заголовка (64 байта)
#define TIME_BACKUP_ADDR    64        // Резервное время (4 байта)
#define QUEUE_START         128       // Начало очереди сообщений 
#define QUEUE_SIZE          100       // Увеличенный размер очереди (было 10)
#define WEAR_BLOCKS         32        // Количество блоков для распределения износа

// Структура заголовка EEPROM
struct EEPROMHeader {
    uint8_t  signature[2];    // 0xAA, 0x55
    uint16_t queueStart;      // Начало очереди
    uint16_t queueEnd;        // Конец очереди
    uint16_t queueCount;      // Количество записей в очереди
    uint16_t wearBlock;       // Текущий блок для записи (0-31)
    uint32_t lastSyncTime;    // Последнее синхронизированное время
    uint16_t crc;             // CRC заголовка
};

// AT24C256 константы и layout памяти

// ==================== СТРУКТУРЫ ====================

#pragma pack(1)
// Общий заголовок пакета для совместимости с хабом
struct PacketHeader {
    uint8_t  header;     // 0xAA
    uint16_t deviceId;   // ID устройства
    uint8_t  sensorType; // Тип датчика (0x01 = метео)
    uint32_t timestamp;  // Время датчика
};
#pragma pack()

#pragma pack(1)
// Новый формат метеопакета, совместимый с обновленным хабом
struct MeteoSensorPacket {
    PacketHeader header;
    float    temperature1; // Температура основная
    float    temperature2; // Температура вторая (от BMP280)
    float    humidity;     // Влажность
    float    pressure;     // Давление
    uint8_t  battery;      // Заряд батареи
    uint8_t  flags;        // Флаги состояния
    uint16_t crc;          // CRC16
    uint8_t  footer;       // 0x55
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

uint16_t calculateCRC16(const uint8_t* data, size_t length);

static_assert(sizeof(MeteoSensorPacket) <= AT24C256_PAGE_SIZE, "MeteoSensorPacket too large");
static_assert(sizeof(EEPROMHeader) <= AT24C256_PAGE_SIZE, "EEPROMHeader too large");

// ==================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ====================

Adafruit_AHTX0 aht;
Adafruit_BMP280 bmp;

uint32_t sendInterval = SEND_INTERVAL;
uint32_t hubTimeOffset = 0;
uint8_t bootCount = 0;
bool sensorsInitialized = false;

// Watchdog timer
Ticker watchdogTicker;

// Состояние датчиков
struct SensorStatus {
    bool ahtOk = false;
    bool bmpOk = false;
    uint8_t batteryLevel = 0;
    uint8_t statusFlags = 0;
} sensorStatus;

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================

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
    return (millis() / 1000) + hubTimeOffset;
}

// Watchdog функции
void ICACHE_RAM_ATTR watchdogISR() {
    ESP.restart();
}

void setupWatchdog() {
    watchdogTicker.once(30, watchdogISR); // Перезагрузка через 30 секунд если зависнет
}

void feedWatchdog() {
    watchdogTicker.detach();
    watchdogTicker.once(30, watchdogISR);
}

// Оптимизация энергопотребления
void optimizePowerConsumption() {
    // Отключаем WiFi полностью
    WiFi.mode(WIFI_OFF);
    WiFi.forceSleepBegin();
    
    // Снижаем частоту CPU для экономии энергии
    system_update_cpu_freq(80); // 80 МГц вместо 160 МГц
    
    // Отключаем ненужные периферийные устройства
    pinMode(LED_BUILTIN, INPUT); // Отключаем встроенный светодиод
}

// ==================== AT24C256 КЛАСС ====================

class AT24C256Storage {
private:
    EEPROMHeader header;

    bool readBytes(uint16_t addr, uint8_t* data, uint16_t length) {
        Wire.beginTransmission(AT24C256_I2C_ADDR);
        Wire.write((uint8_t)(addr >> 8));
        Wire.write((uint8_t)(addr & 0xFF));
        if (Wire.endTransmission() != 0) {
            return false;
        }
        
        Wire.requestFrom(AT24C256_I2C_ADDR, length);
        if (Wire.available() < length) {
            return false;
        }
        
        for (uint16_t i = 0; i < length; i++) {
            data[i] = Wire.read();
        }
        return true;
    }
    
    bool writeBytes(uint16_t addr, const uint8_t* data, uint16_t length) {
        uint16_t pos = 0;
        while (pos < length) {
            uint16_t pageOffset = (addr + pos) % AT24C256_PAGE_SIZE;
            uint16_t pageRemaining = AT24C256_PAGE_SIZE - pageOffset;
            uint16_t writeSize = (pageRemaining < (length - pos)) ? pageRemaining : (length - pos);
            
            Wire.beginTransmission(AT24C256_I2C_ADDR);
            Wire.write((uint8_t)((addr + pos) >> 8));
            Wire.write((uint8_t)((addr + pos) & 0xFF));
            
            for (uint16_t i = 0; i < writeSize; i++) {
                Wire.write(data[pos + i]);
            }
            
            if (Wire.endTransmission() != 0) {
                return false;
            }
            
            delay(AT24C256_WRITE_TIME);
            pos += writeSize;
        }
        return true;
    }
    
    // Вычисление адреса с учетом распределения износа
    uint16_t getPhysicalAddress(uint16_t logicalAddr) {
        uint16_t blockSize = AT24C256_SIZE / WEAR_BLOCKS;
        uint16_t offset = logicalAddr % blockSize;
        uint16_t block = (header.wearBlock + (logicalAddr / blockSize)) % WEAR_BLOCKS;
        return block * blockSize + offset;
    }
    
    // Сохранение заголовка
    bool saveHeader() {
        header.crc = 0;
        header.crc = calculateCRC16((uint8_t*)&header, offsetof(EEPROMHeader, crc));
        return writeBytes(HEADER_ADDR, (uint8_t*)&header, sizeof(EEPROMHeader));
    }
    
    // Переключение на следующий блок износа
    void nextWearBlock() {
        header.wearBlock = (header.wearBlock + 1) % WEAR_BLOCKS;
        saveHeader();
    }

public: 
    bool begin() {
        // Проверяем доступность устройства
        Wire.beginTransmission(AT24C256_I2C_ADDR);
        if (Wire.endTransmission() != 0) {
            Serial.println("[STORAGE] AT24C256 не найден!");
            return false;
        }

        // Пытаемся прочитать заголовок
        if (!readBytes(HEADER_ADDR, (uint8_t*)&header, sizeof(EEPROMHeader))) {
            Serial.println("[STORAGE] Ошибка чтения!");
            return false;
        }

        // Проверяем сигнатуру
        if (header.signature[0] != 0xAA || header.signature[1] != 0x55) {
            Serial.println("[STORAGE] Первый запуск, инициализация...");
            
            // Инициализация заголовка
            header.signature[0] = 0xAA;
            header.signature[1] = 0x55;
            header.queueStart = 0;
            header.queueEnd = 0;
            header.queueCount = 0;
            header.wearBlock = 0;
            header.lastSyncTime = 0;
            
            // Сохраняем заголовок
            if (!saveHeader()) {
                Serial.println("[STORAGE] Ошибка инициализации!");
                return false;
            }
            
            Serial.println("[STORAGE] Инициализация выполнена");
            return true;
        }

        // Проверяем CRC только если это не первый запуск
        uint16_t savedCrc = header.crc;
        header.crc = 0;
        uint16_t calculatedCrc = calculateCRC16((uint8_t*)&header, offsetof(EEPROMHeader, crc));
        
        if (calculatedCrc != savedCrc) {
            Serial.println("[STORAGE] CRC ошибка, переинициализация...");
            
            // Переинициализация при ошибке CRC
            header.signature[0] = 0xAA;
            header.signature[1] = 0x55;
            header.queueStart = 0;
            header.queueEnd = 0;
            header.queueCount = 0;
            header.wearBlock = 0;
            header.lastSyncTime = 0;
            
            if (!saveHeader()) {
                Serial.println("[STORAGE] Ошибка переинициализации!");
                return false;
            }
            
            Serial.println("[STORAGE] Переинициализация выполнена");
            return true;
        }

        // Проверяем сохраненное время
        if (header.lastSyncTime > MIN_VALID_TIME) {
            // Можно использовать время из EEPROM как запасной вариант, если RTC сбросился
            Serial.printf("[STORAGE] Найдено сохранённое время: %s\n", 
                        formatTime(header.lastSyncTime).c_str());
        }

        Serial.printf("[STORAGE] Готов (Очередь: %d сообщений)\n", header.queueCount);
        return true;
    }
    
    // Сохранение синхронизированного времени
    bool saveTime(uint32_t timestamp) {
        header.lastSyncTime = timestamp;
        return saveHeader();
    }
    
    // Получение последнего сохраненного времени
    uint32_t getLastSyncTime() {
        return header.lastSyncTime;
    }
    
    // Сохранение пакета в очередь
    bool saveToQueue(const MeteoSensorPacket& packet) {
        if (header.queueCount >= QUEUE_SIZE) {
            Serial.println("[QUEUE] Очередь переполнена! Старые данные будут перезаписаны.");
            // При переполнении сдвигаем начало очереди
            header.queueStart = (header.queueStart + 1) % QUEUE_SIZE;
            header.queueCount--;
        }
        
        uint16_t addr = QUEUE_START + (header.queueEnd * sizeof(MeteoSensorPacket));
        addr = getPhysicalAddress(addr);
        
        if (!writeBytes(addr, (uint8_t*)&packet, sizeof(MeteoSensorPacket))) {
            return false;
        }
        
        header.queueEnd = (header.queueEnd + 1) % QUEUE_SIZE;
        header.queueCount++;
        
        if (header.queueEnd == 0) {
            nextWearBlock(); // Чтобы избежать износа памяти
        }
        
        return saveHeader();
    }
    
    // Загрузка пакета из очереди
    bool loadFromQueue(MeteoSensorPacket& packet) {
        if (header.queueCount == 0) {
            return false; // Очередь пуста
        }
        
        uint16_t addr = QUEUE_START + (header.queueStart * sizeof(MeteoSensorPacket));
        addr = getPhysicalAddress(addr);
        
        if (!readBytes(addr, (uint8_t*)&packet, sizeof(MeteoSensorPacket))) {
            return false;
        }
        
        header.queueStart = (header.queueStart + 1) % QUEUE_SIZE;
        header.queueCount--;
        
        return saveHeader();
    }
    
    // Пик следующего пакета из очереди без удаления
    bool peekQueue(MeteoSensorPacket& packet) {
        if (header.queueCount == 0) {
            return false; // Очередь пуста
        }
        
        uint16_t addr = QUEUE_START + (header.queueStart * sizeof(MeteoSensorPacket));
        addr = getPhysicalAddress(addr);
        
        return readBytes(addr, (uint8_t*)&packet, sizeof(MeteoSensorPacket));
    }
    
    // Очистка всей очереди
    bool clearQueue() {
        header.queueStart = 0;
        header.queueEnd = 0;
        header.queueCount = 0;
        return saveHeader();
    }
    
    // Проверка наличия пакетов в очереди
    bool hasQueuedPackets() {
        return header.queueCount > 0;
    }

    // Получение количества пакетов в очереди
    uint16_t getQueueSize() {
        return header.queueCount;
    }
    
    // Получение максимального размера очереди
    uint16_t getMaxQueueSize() {
        return QUEUE_SIZE;
    }
};

// Создаем глобальный объект
AT24C256Storage storage;

// ==================== CRC ФУНКЦИИ ====================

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

bool verifyCRC(const AckPacket* packet) {
    AckPacket tempPacket = *packet;
    uint16_t receivedCrc = packet->crc;
    tempPacket.crc = 0;
    uint16_t calculatedCrc = calculateCRC16((uint8_t*)&tempPacket, offsetof(AckPacket, crc));
    return calculatedCrc == receivedCrc;
}

// Обработка команд от хаба
void processCommand(uint8_t cmdCode, uint32_t cmdParam) {
    Serial.printf("[CMD] Получена команда: 0x%02X, параметр: %u\n", cmdCode, cmdParam);
    
    switch (cmdCode) {
        case CMD_CLEAR_QUEUE:
            storage.clearQueue();
            Serial.println("[CMD] Очередь очищена");
            break;
            
        case CMD_SET_INTERVAL:
            if (cmdParam >= 10 && cmdParam <= 3600) { // От 10 секунд до 1 часа
                sendInterval = cmdParam;
                Serial.printf("[CMD] Интервал установлен: %u секунд\n", sendInterval);
            } else {
                Serial.printf("[CMD] Неверный интервал: %u\n", cmdParam);
            }
            break;
            
        case CMD_NONE:
            // Команды нет, ничего не делаем
            break;
            
        default:
            Serial.printf("[CMD] Неизвестная команда: 0x%02X\n", cmdCode);
            break;
    }
}

// ==================== РАБОТА С ДАТЧИКАМИ ====================

bool initSensorsWithRetry() {
    const int maxRetries = 3;
    
    for (int attempt = 0; attempt < maxRetries; attempt++) {
        Serial.printf("[INIT] Попытка инициализации датчиков %d/%d\n", attempt + 1, maxRetries);
        
        Wire.begin(SDA_PIN, SCL_PIN);
        delay(100);
        
        bool success = false;
        
        // Пробуем инициализировать AHT20
        for (int i = 0; i < 3; i++) {
            if (aht.begin()) {
                sensorStatus.ahtOk = true;
                Serial.println("[AHT20] OK");
                success = true;
                break;
            }
            delay(100);
        }
        
        // Пробуем инициализировать BMP280
        for (int i = 0; i < 3; i++) {
            if (bmp.begin(0x77) || bmp.begin(0x76)) { // Два возможных адреса
                sensorStatus.bmpOk = true;
                bmp.setSampling(Adafruit_BMP280::MODE_FORCED,
                               Adafruit_BMP280::SAMPLING_X2,
                               Adafruit_BMP280::SAMPLING_X16,
                               Adafruit_BMP280::FILTER_X16,
                               Adafruit_BMP280::STANDBY_MS_500);
                Serial.println("[BMP280] OK");
                success = true;
                break;
            }
            delay(100);
        }
        
        if (success) {
            sensorsInitialized = true;
            return true;
        }
        
        if (attempt < maxRetries - 1) {
            Serial.println("[INIT] Повторная попытка через 1 секунду...");
            delay(1000);
        }
    }
    
    Serial.println("[INIT] Не удалось инициализировать датчики!");
    sensorStatus.statusFlags |= (FLAG_AHT_ERROR | FLAG_BMP_ERROR);
    return false;
}

// Оставляем старую функцию для совместимости
bool initSensors() {
    return initSensorsWithRetry();
}

void readSensors(MeteoSensorPacket& packet) {
    // Инициализация значений данных по умолчанию
    packet.temperature1 = -999.0;  // Температура от AHT20
    packet.temperature2 = -999.0;  // Температура от BMP280
    packet.humidity = -999.0;      // Влажность
    packet.pressure = -999.0;      // Давление
    
    // Чтение AHT20
    if (sensorStatus.ahtOk) {
        sensors_event_t humidity, temperature;
        if (aht.getEvent(&humidity, &temperature)) {
            packet.temperature1 = temperature.temperature;
            packet.humidity = humidity.relative_humidity;
        } else {
            sensorStatus.statusFlags |= FLAG_AHT_ERROR;
        }
    }
    
    // Чтение BMP280
    if (sensorStatus.bmpOk) {
        if (bmp.takeForcedMeasurement()) {
            packet.pressure = bmp.readPressure() / 100.0;
            packet.temperature2 = bmp.readTemperature();
            
            // Если AHT20 недоступен, используем температуру с BMP280 как основную
            if (packet.temperature1 == -999.0) {
                packet.temperature1 = packet.temperature2;
            }
        } else {
            sensorStatus.statusFlags |= FLAG_BMP_ERROR;
        }
    }
    
    // Чтение уровня батареи
    readBatteryLevel();
    packet.battery = sensorStatus.batteryLevel;
    packet.flags = sensorStatus.statusFlags;
}

void readBatteryLevel() {
    int rawValue = analogRead(BATTERY_PIN);
    float voltage = (rawValue / 1024.0) * 3.3;
    
    // Если напряжение очень низкое или очень высокое - это USB питание
    if (voltage < 0.5 || voltage > 4.5) {
        sensorStatus.statusFlags |= FLAG_USB_POWER;
        sensorStatus.batteryLevel = 100;
        return;
    }
    
    sensorStatus.statusFlags &= ~FLAG_USB_POWER;
    
    // Корректируем на делитель напряжения (если используется)
    voltage *= 2;
    
    // Нелинейная таблица для 18650 (более точная)
    uint8_t batteryPercent;
    if (voltage >= 4.1) {
        batteryPercent = 100;
    } else if (voltage >= 4.0) {
        batteryPercent = 90 + (voltage - 4.0) * 100;  // 90-100%
    } else if (voltage >= 3.9) {
        batteryPercent = 75 + (voltage - 3.9) * 150;  // 75-90%
    } else if (voltage >= 3.8) {
        batteryPercent = 50 + (voltage - 3.8) * 250;  // 50-75%
    } else if (voltage >= 3.7) {
        batteryPercent = 25 + (voltage - 3.7) * 250;  // 25-50%
    } else if (voltage >= 3.6) {
        batteryPercent = 10 + (voltage - 3.6) * 150;  // 10-25%
    } else if (voltage >= 3.4) {
        batteryPercent = 3 + (voltage - 3.4) * 35;    // 3-10%
    } else if (voltage >= 3.2) {
        batteryPercent = 1 + (voltage - 3.2) * 10;    // 1-3%
    } else if (voltage >= 3.0) {
        batteryPercent = (voltage - 3.0) * 5;         // 0-1%
    } else {
        batteryPercent = 0;
        sensorStatus.statusFlags |= FLAG_LOW_BATTERY;
    }
    
    sensorStatus.batteryLevel = batteryPercent;
    
    // Предупреждение о низком заряде
    if (batteryPercent <= 10) {
        sensorStatus.statusFlags |= FLAG_LOW_BATTERY;
    }
    
    Serial.printf("[BATTERY] Напряжение: %.2fV, Заряд: %d%%\n", voltage, batteryPercent);
}

// Защита от глубокого разряда батареи
void checkBatteryProtection() {
    readBatteryLevel();
    
    // Критически низкий заряд - увеличиваем интервал отправки
    if (sensorStatus.batteryLevel <= 5 && !(sensorStatus.statusFlags & FLAG_USB_POWER)) {
        sendInterval = max(sendInterval * 2, 3600U); // Максимум 1 час
        Serial.printf("[BATTERY] Критический заряд! Интервал увеличен до %u сек\n", sendInterval);
    }
    
    // Совсем низкий заряд - экстренный сон
    if (sensorStatus.batteryLevel <= 1 && !(sensorStatus.statusFlags & FLAG_USB_POWER)) {
        Serial.println("[BATTERY] Экстренное отключение для защиты батареи!");
        ESP.deepSleep(24 * 3600 * 1000000UL); // Сон на 24 часа
    }
}

// ==================== LoRa ФУНКЦИИ ====================

void initLoRa() {
    SPI.begin();
    LoRa.setPins(SS_PIN, RST_PIN, DIO0_PIN);
    
    if (!LoRa.begin(LORA_FREQUENCY)) {
        Serial.println("[LoRa] Ошибка инициализации!");
        while (1);
    }
    
    LoRa.setSpreadingFactor(SPREADING_FACTOR);
    LoRa.setSignalBandwidth(SIGNAL_BANDWIDTH);
    LoRa.setCodingRate4(CODING_RATE);
    LoRa.setPreambleLength(PREAMBLE_LENGTH);
    LoRa.setTxPower(TX_POWER);
    LoRa.setSyncWord(0x12);
    
    Serial.println("[LoRa] OK");
}

bool sendPacket(const MeteoSensorPacket& packet) {
    LoRa.beginPacket();
    LoRa.write((uint8_t*)&packet, sizeof(MeteoSensorPacket));
    LoRa.endPacket();
    
    return waitForAck();
}

bool waitForAck() {
    Serial.println("[LoRa] Ожидание ACK...");
    
    unsigned long startTime = millis();
    
    while (millis() - startTime < ACK_TIMEOUT) {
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
                    
                    // Сохраняем время в RTC память для быстрого доступа
                    uint32_t currentTime = ack.hubTimestamp;
                    rtcData.savedTime = currentTime;
                    saveToRTC();
                    
                    // И дублируем в EEPROM для долгосрочного хранения
                    storage.saveTime(currentTime);
                    
                    // Обрабатываем команду от хаба
                    processCommand(ack.cmdCode, ack.cmdParam);
                    
                    // Отладочный вывод
                    Serial.printf("[LoRa] ACK OK, время синхронизировано: %s (Unix: %u)\n", 
                                formatTime(currentTime).c_str(), currentTime);
                    return true;
                }
            }
        }
        delay(10);
    }
    
    Serial.println("[LoRa] ACK таймаут");
    return false;
}

// ==================== ОСНОВНЫЕ ФУНКЦИИ ====================

void saveToRTC() {
  // Сначала обнуляем CRC
  rtcData.crc32 = 0;
  
  // Сохраняем необходимые данные
  rtcData.bootCount = bootCount;
  rtcData.savedTime = getCurrentTime();
  
  // Рассчитываем CRC32 всей структуры, кроме самого поля crc32
  uint32_t crc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
  rtcData.crc32 = crc;
  
  // Записываем в RTC память
  if (!system_rtc_mem_write(64, &rtcData, sizeof(rtcData))) {
    Serial.println("[RTC] Ошибка сохранения в RTC память");
  } else {
    Serial.printf("[RTC] Сохранено: bootCount=%d, time=%s\n", 
                 bootCount, formatTime(rtcData.savedTime).c_str());
  }
  
  // Также сохраняем время в EEPROM для долгосрочного хранения
  storage.saveTime(rtcData.savedTime);
}

bool loadFromRTC() {
  // Читаем структуру из RTC памяти
  if (!system_rtc_mem_read(64, &rtcData, sizeof(rtcData))) {
    Serial.println("[RTC] Ошибка чтения RTC памяти");
    return false;
  }
  
  // Проверка целостности данных по CRC32
  uint32_t crc = rtcData.crc32;
  rtcData.crc32 = 0;
  uint32_t calculatedCrc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
  
  if (crc != calculatedCrc) {
    Serial.println("[RTC] Данные повреждены или это первый запуск");
    // Пробуем восстановить время из EEPROM
    uint32_t savedTime = storage.getLastSyncTime();
    if (savedTime > MIN_VALID_TIME) {
      hubTimeOffset = savedTime + sendInterval - (millis() / 1000);
      Serial.printf("[STORAGE] Восстановлено время: %s\n", formatTime(getCurrentTime()).c_str());
    }
    return false;
  }
  
  // Данные целы, можно использовать
  bootCount = rtcData.bootCount;    // Рассчитываем смещение времени, чтобы получить текущее время
    hubTimeOffset = rtcData.savedTime + sendInterval - (millis() / 1000);
  
  Serial.printf("[RTC] Загружено: bootCount=%d, time=%s\n", 
               bootCount, formatTime(getCurrentTime()).c_str());
  return true;
}

void createAndSendPacket() {
    MeteoSensorPacket packet;
    
    // Заголовок пакета
    packet.header.header = 0xAA;
    packet.header.deviceId = DEVICE_ID;
    packet.header.sensorType = SENSOR_TYPE_METEO; // Задаем тип датчика - метео
    
    // Устанавливаем текущее время с учетом смещения от хаба
    packet.header.timestamp = getCurrentTime();
    packet.footer = 0x55;
    
    // Отладочный вывод текущего времени
    Serial.printf("[TIME] Текущее время пакета: %s (Unix: %u)\n", 
                formatTime(packet.header.timestamp).c_str(), packet.header.timestamp);
    
    // Сбор данных с датчиков
    readSensors(packet);
    
    // Проверяем, действительно ли это первая загрузка после прошивки
    if (bootCount == 0) {
    packet.flags |= FLAG_FIRST_BOOT;
    Serial.println("[BOOT] Первая загрузка!");
    }

    // Увеличиваем счетчик загрузок только при первой загрузке
    if (bootCount == 0) {
      bootCount = 1; // Устанавливаем в 1 при первой загрузке
    }
    
    // Рассчитываем CRC
    packet.crc = 0;
    packet.crc = calculateCRC16((uint8_t*)&packet, offsetof(MeteoSensorPacket, crc));
    
    // Отправка пакета с несколькими попытками
    bool sent = false;
    for (int attempt = 0; attempt < MAX_RETRIES && !sent; attempt++) {
        Serial.printf("[SEND] Попытка %d/%d\n", attempt + 1, MAX_RETRIES);
        sent = sendPacket(packet);
        
        if (!sent && attempt < MAX_RETRIES - 1) {
            delay(1000 * (attempt + 1));
        }
    }
    
    // Если не удалось отправить, сохраняем в очередь
    if (!sent) {
        Serial.println("[SEND] Сохраняем в очередь");
        if (!storage.saveToQueue(packet)) {
            Serial.println("[QUEUE] Ошибка сохранения в очередь!");
        }
    }
}

void sendQueuedPackets() {
    MeteoSensorPacket packet;
    int sent = 0;
    int maxSend = 10; // Ограничиваем количество отправляемых пакетов за один сеанс
    
    Serial.printf("[QUEUE] Начало отправки очереди (%d пакетов)\n", storage.getQueueSize());
    
    while (storage.peekQueue(packet) && sent < maxSend) {
        // Обновляем время в сохраненном пакете
        packet.header.timestamp = getCurrentTime();
        packet.crc = 0;
        packet.crc = calculateCRC16((uint8_t*)&packet, offsetof(MeteoSensorPacket, crc));
        
        Serial.printf("[QUEUE] Отправка пакета #%d, время: %s\n", 
                    sent+1, formatTime(packet.header.timestamp).c_str());
        
        if (sendPacket(packet)) {
            // Удаляем пакет из очереди только после успешной отправки
            storage.loadFromQueue(packet);
            sent++;
            Serial.printf("[QUEUE] OK (%d/%d)\n", sent, storage.getQueueSize() + sent);
        } else {
            Serial.println("[QUEUE] Ошибка отправки, прерываем");
            break;
        }
    }
    
    Serial.printf("[QUEUE] Отправлено %d пакетов, осталось %d\n", sent, storage.getQueueSize());
}

void showSensorDetails() {
    Serial.println("\n=== Данные датчиков ===");
    
    if (sensorStatus.ahtOk) {
        sensors_event_t humidity, temperature;
        aht.getEvent(&humidity, &temperature);
        Serial.printf("AHT20: %.2f°C, %.2f%%\n", temperature.temperature, humidity.relative_humidity);
    } else {
        Serial.println("AHT20: Недоступен");
    }
    
    if (sensorStatus.bmpOk) {
        if (bmp.takeForcedMeasurement()) {
            Serial.printf("BMP280: %.2f°C, %.2f гПа\n", 
                          bmp.readTemperature(), 
                          bmp.readPressure() / 100.0);
        } else {
            Serial.println("BMP280: Ошибка измерения");
        }
    } else {
        Serial.println("BMP280: Недоступен");
    }
    
    readBatteryLevel();
    Serial.printf("Батарея: %d%%, Флаги: 0x%02X\n", 
                 sensorStatus.batteryLevel, 
                 sensorStatus.statusFlags);
                 
    Serial.printf("Текущее время: %s (Unix: %u)\n", 
                formatTime(getCurrentTime()).c_str(), getCurrentTime());
}

void goToSleep() {
  feedWatchdog();
  
  // Сохраняем данные в RTC-память
  saveToRTC();
  
  Serial.println("\n[SLEEP] До связи!");
  Serial.flush();

  ESP.deepSleep(sendInterval * 1000000UL);
}

void setup() {
    // Оптимизация энергопотребления
    optimizePowerConsumption();
    
    // Настройка watchdog
    setupWatchdog();
    
    Serial.begin(115200);
    delay(100);
    
    Serial.println("\n=== LoRa МЕТЕОДАТЧИК V2 ===");
    Serial.println("Дата компиляции: " __DATE__ " " __TIME__);
    
    feedWatchdog();
    
    // Загружаем данные из RTC памяти
    if (!loadFromRTC()) {
      Serial.println("[BOOT] Первый запуск или данные RTC повреждены");
      bootCount = 0; // Сбрасываем счетчик при первом запуске
    }
    
    Serial.printf("[BOOT] Счетчик загрузок: %d\n", bootCount);
    
    feedWatchdog();
    
    // Проверка состояния батареи
    checkBatteryProtection();
    
    // Инициализация I2C для всех устройств
    Wire.begin(SDA_PIN, SCL_PIN);
    delay(100);  // Даем время на инициализацию I2C
    
    // Инициализация хранилища
    if (!storage.begin()) {
        Serial.println("[ERROR] Критическая ошибка AT24C256!");
        Serial.println("Перезагрузка через 60 секунд...");
        delay(60000);
        ESP.restart();
        return;
    }
    
    feedWatchdog();
    
    // Инициализация датчиков
    if (!initSensors()) {
        Serial.println("[ERROR] Критическая ошибка датчиков!");
        Serial.println("Переход в сон на 60 секунд...");
        ESP.deepSleep(60e6);
        return;
    }
    
    feedWatchdog();
    
    // Инициализация LoRa
    initLoRa();
    
    feedWatchdog();
    
    // Отображение текущих данных с датчиков
    showSensorDetails();
    
    // Отправка сохраненных пакетов из очереди
    if (storage.hasQueuedPackets()) {
        Serial.printf("[QUEUE] Найдено %d пакетов (%d%% заполнения)\n", 
                    storage.getQueueSize(),
                    (storage.getQueueSize() * 100) / storage.getMaxQueueSize());
        sendQueuedPackets();
    }
    
    // Создание и отправка нового пакета
    createAndSendPacket();
    
    // Обработка команд консоли
    unsigned long startCommandWait = millis();
    bool waitingForCommands = true;
    
    Serial.println("\n[CMD] Ожидание команд (5 сек)... HELP для списка команд");
    
    while (waitingForCommands && (millis() - startCommandWait < 5000)) {
        if (Serial.available()) {
            String command = Serial.readStringUntil('\n');
            command.trim();
            
            if (command == "CLEAR") {
                storage.clearQueue();
                Serial.println("Очередь очищена");
            } 
            else if (command == "QUEUE") {
                Serial.printf("В очереди: %d пакетов (%d%% заполнения)\n", 
                            storage.getQueueSize(),
                            (storage.getQueueSize() * 100) / storage.getMaxQueueSize());
            }
            else if (command == "STATUS") {
                Serial.printf("Очередь: %d/%d пакетов\n", 
                            storage.getQueueSize(), storage.getMaxQueueSize());
                Serial.printf("Датчики: AHT20=%s, BMP280=%s\n",
                             sensorStatus.ahtOk ? "OK" : "ERROR",
                             sensorStatus.bmpOk ? "OK" : "ERROR");
                Serial.printf("Батарея: %d%%, Флаги: 0x%02X\n",
                             sensorStatus.batteryLevel,
                             sensorStatus.statusFlags);
                Serial.printf("Текущее время: %s\n", formatTime(getCurrentTime()).c_str());
                Serial.printf("Интервал отправки: %u секунд\n", sendInterval);
            }
            else if (command == "TIME") {
                Serial.printf("Текущее время: %s (Unix: %u)\n", 
                            formatTime(getCurrentTime()).c_str(), getCurrentTime());
                Serial.printf("Смещение времени: %d секунд\n", hubTimeOffset);
                Serial.printf("Последнее сохранённое в EEPROM: %s\n", 
                            formatTime(storage.getLastSyncTime()).c_str());
            }
            else if (command == "SEND") {
                Serial.println("Ручная отправка данных");
                createAndSendPacket();
            }
            else if (command == "SENDQ") {
                if (storage.hasQueuedPackets()) {
                    Serial.println("Отправка очереди");
                    sendQueuedPackets();
                } else {
                    Serial.println("Очередь пуста");
                }
            }
            else if (command.startsWith("INTERVAL ")) {
                uint32_t newInterval = command.substring(9).toInt();
                if (newInterval >= 10 && newInterval <= 3600) {
                    sendInterval = newInterval;
                    Serial.printf("Интервал установлен: %u секунд\n", sendInterval);
                } else {
                    Serial.println("Неверный интервал (10-3600 секунд)");
                }
            }
            else if (command == "NOSLEEP") {
                Serial.println("Режим без сна активирован");
                return; // Выход в loop() без перехода в сон
            }
            else if (command == "HELP") {
                Serial.println("Доступные команды:");
                Serial.println("  CLEAR  - Очистить очередь");
                Serial.println("  QUEUE  - Показать статистику очереди");
                Serial.println("  STATUS - Статус устройства");
                Serial.println("  TIME   - Информация о времени");
                Serial.println("  SEND   - Отправить новый пакет");
                Serial.println("  SENDQ  - Отправить очередь");
                Serial.println("  INTERVAL <сек> - Установить интервал (10-3600)");
                Serial.println("  NOSLEEP - Не уходить в сон");
                Serial.println("  HELP   - Эта справка");
            }
            
            startCommandWait = millis(); // Сбрасываем таймер при вводе команды
        }
    }
    
    // Переходим в сон
    goToSleep();
}

void loop() {
    // Эта функция будет выполняться только если была введена команда NOSLEEP
    static unsigned long lastCheck = 0;
    
    if (millis() - lastCheck > 5000) { // Проверка каждые 5 секунд
        lastCheck = millis();
        Serial.println("\n[ACTIVE] Датчик в активном режиме (SLEEP для перехода в режим сна)");
        Serial.printf("Время: %s, Очередь: %d/%d\n", 
                    formatTime(getCurrentTime()).c_str(),
                    storage.getQueueSize(), storage.getMaxQueueSize());
    }
    
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        command.trim();
        
        if (command == "SLEEP") {
            Serial.println("[MANUAL] Переход в режим сна...");
            goToSleep();
        }
        else if (command == "SEND") {
            Serial.println("[MANUAL] Ручная отправка данных...");
            createAndSendPacket();
        }
        else if (command == "READ") {
            showSensorDetails();
        }
        else if (command == "TIME") {
            Serial.printf("Текущее время: %s (Unix: %u)\n", 
                        formatTime(getCurrentTime()).c_str(), getCurrentTime());
            Serial.printf("Смещение времени: %d секунд\n", hubTimeOffset);
        }
        else if (command == "CLEAR") {
            storage.clearQueue();
            Serial.println("Очередь очищена");
        }
        else if (command == "QUEUE") {
            Serial.printf("В очереди: %d пакетов (%d%% заполнения)\n", 
                        storage.getQueueSize(),
                        (storage.getQueueSize() * 100) / storage.getMaxQueueSize());
        }
        else if (command == "SENDQ") {
            if (storage.hasQueuedPackets()) {
                Serial.println("Отправка очереди");
                sendQueuedPackets();
            } else {
                Serial.println("Очередь пуста");
            }
        }
        else if (command.startsWith("INTERVAL ")) {
            uint32_t newInterval = command.substring(9).toInt();
            if (newInterval >= 10 && newInterval <= 3600) {
                sendInterval = newInterval;
                Serial.printf("Интервал установлен: %u секунд\n", sendInterval);
            } else {
                Serial.println("Неверный интервал (10-3600 секунд)");
            }
        }
        else if (command == "HELP") {
            Serial.println("Доступные команды:");
            Serial.println("  SLEEP  - Переход s режим сна");
            Serial.println("  SEND   - Отправить новый пакет");
            Serial.println("  READ   - Показать показания датчиков");
            Serial.println("  TIME   - Информация о времени");
            Serial.println("  CLEAR  - Очистить очередь");
            Serial.println("  QUEUE  - Показать статистику очереди");
            Serial.println("  SENDQ  - Отправить очередь");
            Serial.println("  INTERVAL <сек> - Установить интервал (10-3600)");
            Serial.println("  HELP   - Эта справка");
        }
    }
    
    delay(100);
}