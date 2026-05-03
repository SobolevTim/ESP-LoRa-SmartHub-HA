/*
 * LoRa HUB - упрощенная версия для приема и печати данных
 * для Heltec Wireless Tracker на базе ESP32-S3
 * 
 * Автор: Timofey Sobolev
 * Дата модификации: 2026-01-01
 */

#include "LoRaWan_APP.h"
#include "Arduino.h"
#include <stddef.h>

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

// ==================== СТРУКТУРЫ ПАКЕТОВ ====================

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
// Метеоданные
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
// Данные электросети (3 фазы)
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

// LoRa переменные
char rxpacket[BUFFER_SIZE];
static RadioEvents_t RadioEvents;
volatile int16_t rssi, rxSize;

typedef enum {
    LOWPOWER,
    STATE_RX,
    STATE_TX,
    STATE_PROCESS
} States_t;

volatile States_t state = STATE_RX;

// ==================== ОБЪЯВЛЕНИЯ ФУНКЦИЙ ====================

void OnTxDone(void);
void OnTxTimeout(void);
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi_val, int8_t snr);
void processMeteoData();
void processPowerData();
void sendAck(uint16_t deviceId);
void printRawPacket(const uint8_t* data, size_t len);
void printMeteoPacketHuman(const MeteoSensorPacket* p);
void printPowerPacketHuman(const PowerSensorPacket* p);
uint16_t calculateCRC16(const uint8_t* data, size_t length);
bool verifyMeteoPacketCRC(const MeteoSensorPacket* packet);
bool verifyPowerPacketCRC(const PowerSensorPacket* packet);
String formatTime(uint32_t timestamp);

// ==================== SETUP ====================

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("========================================");
    Serial.println("LoRa HUB - Heltec Wireless Tracker");
    Serial.println("========================================");
    
    // Инициализация Heltec платы
    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
    
    // Настройка LoRa callbacks
    RadioEvents.TxDone    = OnTxDone;
    RadioEvents.TxTimeout = OnTxTimeout;
    RadioEvents.RxDone    = OnRxDone;
    
    Radio.Init(&RadioEvents);
    Radio.SetChannel(RF_FREQUENCY);
    
    Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                      LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                      LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                      true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
                      
    Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                      LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                      LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                      0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
    
    Serial.println("[INIT] LoRa инициализирована");
    Serial.printf("[INIT] Частота: %d МГц\n", RF_FREQUENCY / 1000000);
    Serial.printf("[INIT] Мощность передачи: %d dBm\n", TX_OUTPUT_POWER);
    Serial.printf("[INIT] Spreading Factor: %d\n", LORA_SPREADING_FACTOR);
    Serial.println("========================================");
    Serial.println("[READY] Ожидание LoRa пакетов...");
    Serial.println();
    
    // Переходим в режим приема
    state = STATE_RX;
}

// ==================== MAIN LOOP ====================

void loop() {
    switch(state) {
        case STATE_RX:
            Radio.Rx(0);
            state = LOWPOWER;
            break;
            
        case STATE_PROCESS:
            {
                // Выводим сырые данные пакета
                printRawPacket((uint8_t*)rxpacket, rxSize);
                
                // Проверяем заголовок пакета
                PacketHeader* header = (PacketHeader*)rxpacket;
                
                if (header->header != 0xAA) {
                    Serial.println("[ERROR] Неверный заголовок пакета");
                    state = STATE_RX;
                    break;
                }
                
                // Обработка в зависимости от типа датчика
                switch (header->sensorType) {
                    case SENSOR_TYPE_METEO:
                        processMeteoData();
                        break;
                        
                    case SENSOR_TYPE_POWER:
                        processPowerData();
                        break;
                        
                    default:
                        Serial.printf("[ERROR] Неизвестный тип датчика: 0x%02X\n", header->sensorType);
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
    
    delay(1);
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
    rssi = rssi_val;
    rxSize = size;
    if (size <= BUFFER_SIZE) {
        memcpy(rxpacket, payload, size);
        Radio.Sleep();
        Serial.printf("\n[LoRa] Получен пакет: %d байт, RSSI=%d dBm, SNR=%d dB\n", size, rssi, snr);
        
        // Проверяем минимальный размер для хотя бы заголовка
        if (size < sizeof(PacketHeader)) {
            Serial.println("[ERROR] Пакет слишком мал");
            state = STATE_RX;
        } else {
            state = STATE_PROCESS;
        }
    } else {
        Serial.printf("[ERROR] Пакет слишком большой (%d байт)\n", size);
        state = STATE_RX;
    }
}

// Функция обработки метеоданных
void processMeteoData() {
    if (rxSize != sizeof(MeteoSensorPacket)) {
        Serial.printf("[ERROR] Неверный размер метеопакета %d != %d\n", rxSize, sizeof(MeteoSensorPacket));
        state = STATE_RX;
        return;
    }
    
    MeteoSensorPacket* p = (MeteoSensorPacket*)rxpacket;
    
    // Проверяем, что заголовок и футер корректны
    if (p->header.header != 0xAA || p->footer != 0x55) {
        Serial.println("[ERROR] Неверная структура метеопакета (header/footer)");
        state = STATE_RX;
        return;
    }
    
    // Проверяем CRC
    if (!verifyMeteoPacketCRC(p)) {
        Serial.println("[ERROR] Ошибка CRC метеопакета");
        state = STATE_RX;
        return;
    }
    
    // Выводим данные в читаемом виде
    printMeteoPacketHuman(p);
    
    // Отправляем ACK
    sendAck(p->header.deviceId);
}

// Функция обработки данных электросети
void processPowerData() {
    if (rxSize != sizeof(PowerSensorPacket)) {
        Serial.printf("[ERROR] Неверный размер пакета электросети %d != %d\n", rxSize, sizeof(PowerSensorPacket));
        state = STATE_RX;
        return;
    }
    
    PowerSensorPacket* p = (PowerSensorPacket*)rxpacket;
    
    // Проверяем, что заголовок и футер корректны
    if (p->header.header != 0xAA || p->footer != 0x55) {
        Serial.println("[ERROR] Неверная структура пакета электросети (header/footer)");
        state = STATE_RX;
        return;
    }
    
    // Проверяем CRC
    if (!verifyPowerPacketCRC(p)) {
        Serial.println("[ERROR] Ошибка CRC пакета электросети");
        state = STATE_RX;
        return;
    }
    
    // Выводим данные в читаемом виде
    printPowerPacketHuman(p);
    
    // Отправляем ACK
    sendAck(p->header.deviceId);
}

// Функция отправки ACK
void sendAck(uint16_t deviceId) {
    AckPacket ack;
    ack.header       = 0xBB;
    ack.deviceId     = deviceId;
    ack.hubTimestamp = millis() / 1000; // Простой timestamp в секундах
    ack.ackCode      = 0x01;
    ack.cmdCode      = CMD_NONE;
    ack.cmdParam     = 0;
    ack.footer       = 0xCC;
    ack.crc          = 0;
    ack.crc          = calculateCRC16((uint8_t*)&ack, offsetof(AckPacket, crc));
    
    Serial.printf("[LoRa] Отправка ACK для устройства %d (CRC=0x%04X)\n", deviceId, ack.crc);
    
    Radio.Send((uint8_t*)&ack, sizeof(ack));
    state = LOWPOWER;
}

// ==================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ====================

// Вывод сырых данных пакета
void printRawPacket(const uint8_t* data, size_t len) {
    Serial.print("[RAW] ");
    for (size_t i = 0; i < len && i < 64; i++) {
        if (i > 0 && i % 16 == 0) {
            Serial.print("\n      ");
        }
        Serial.printf("%02X ", data[i]);
    }
    if (len > 64) Serial.print("...");
    Serial.println();
}

// Функция для вывода метеоданных в человекочитаемом формате
void printMeteoPacketHuman(const MeteoSensorPacket* p) {
    Serial.println("\n╔═══════════════════════════════════════════════════════╗");
    Serial.println("║             МЕТЕОРОЛОГИЧЕСКИЕ ДАННЫЕ                  ║");
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    Serial.printf("║ Устройство:     0x%04X                               ║\n", p->header.deviceId);
    Serial.printf("║ Время:          %s                    ║\n", formatTime(p->header.timestamp).c_str());
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    Serial.printf("║ Температура 1:  %.2f °C                             ║\n", p->temperature1);
    Serial.printf("║ Температура 2:  %.2f °C                             ║\n", p->temperature2);
    Serial.printf("║ Влажность:      %.2f %%                              ║\n", p->humidity);
    Serial.printf("║ Давление:       %.2f мм.рт.ст.                      ║\n", p->pressure);
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    Serial.printf("║ Батарея:        %d%%                                  ║\n", p->battery);
    Serial.printf("║ RSSI:           %d dBm                               ║\n", rssi);
    Serial.printf("║ Флаги:          0x%02X                                 ║\n", p->flags);
    if (p->flags & FLAG_FIRST_BOOT) Serial.println("║   └─ Первая загрузка                                  ║");
    if (p->flags & FLAG_USB_POWER) Serial.println("║   └─ Питание от USB                                   ║");
    if (p->flags & FLAG_LOW_BATTERY) Serial.println("║   └─ Низкий заряд батареи                             ║");
    if (p->flags & FLAG_AHT_ERROR) Serial.println("║   └─ Ошибка датчика AHT                               ║");
    if (p->flags & FLAG_BMP_ERROR) Serial.println("║   └─ Ошибка датчика BMP                               ║");
    Serial.println("╚═══════════════════════════════════════════════════════╝\n");
}

// Функция для вывода данных электросети в человекочитаемом формате
void printPowerPacketHuman(const PowerSensorPacket* p) {
    Serial.println("\n╔═══════════════════════════════════════════════════════╗");
    Serial.println("║              ДАННЫЕ ЭЛЕКТРОСЕТИ                       ║");
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    Serial.printf("║ Устройство:     0x%04X                               ║\n", p->header.deviceId);
    Serial.printf("║ Время:          %s                    ║\n", formatTime(p->header.timestamp).c_str());
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    
    for(int i = 0; i < 3; i++) {
        Serial.printf("║ Фаза %d:                                              ║\n", i+1);
        Serial.printf("║   Напряжение:   %.2f В                             ║\n", p->voltage[i]);
        Serial.printf("║   Ток:          %.2f А                             ║\n", p->current[i]);
        Serial.printf("║   Мощность:     %.2f Вт                            ║\n", p->power[i]);
        Serial.printf("║   Энергия:      %.2f кВт⋅ч                         ║\n", p->energy[i]);
        Serial.printf("║   Коэфф. мощн.: %.2f                               ║\n", p->powerFactor[i]);
        if (i < 2) Serial.println("╟───────────────────────────────────────────────────────╢");
    }
    
    Serial.println("╠═══════════════════════════════════════════════════════╣");
    Serial.printf("║ Частота:        %.2f Гц                              ║\n", p->frequency);
    Serial.printf("║ Батарея:        %d%%                                  ║\n", p->battery);
    Serial.printf("║ RSSI:           %d dBm                               ║\n", rssi);
    Serial.printf("║ Флаги:          0x%02X                                 ║\n", p->flags);
    if (p->flags & FLAG_PHASE1_ERROR) Serial.println("║   └─ Ошибка фазы 1                                    ║");
    if (p->flags & FLAG_PHASE2_ERROR) Serial.println("║   └─ Ошибка фазы 2                                    ║");
    if (p->flags & FLAG_PHASE3_ERROR) Serial.println("║   └─ Ошибка фазы 3                                    ║");
    if (p->flags & FLAG_FREQ_ERROR) Serial.println("║   └─ Ошибка частоты                                   ║");
    Serial.println("╚═══════════════════════════════════════════════════════╝\n");
}

// Функция расчета CRC16
uint16_t calculateCRC16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i];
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

// Проверка CRC метеопакета
bool verifyMeteoPacketCRC(const MeteoSensorPacket* packet) {
    MeteoSensorPacket tmp = *packet;
    uint16_t recv = packet->crc;
    tmp.crc = 0;
    
    uint16_t calc = calculateCRC16((uint8_t*)&tmp, offsetof(MeteoSensorPacket, crc));
    
    bool result = (recv == calc);
    if (!result) {
        Serial.printf("[CRC] Ошибка: получен 0x%04X, вычислен 0x%04X\n", recv, calc);
    }
    return result;
}

// Проверка CRC пакета электросети
bool verifyPowerPacketCRC(const PowerSensorPacket* packet) {
    PowerSensorPacket tmp = *packet;
    uint16_t recv = packet->crc;
    tmp.crc = 0;
    
    uint16_t calc = calculateCRC16((uint8_t*)&tmp, offsetof(PowerSensorPacket, crc));
    
    bool result = (recv == calc);
    if (!result) {
        Serial.printf("[CRC] Ошибка: получен 0x%04X, вычислен 0x%04X\n", recv, calc);
    }
    return result;
}

// Функция форматирования времени
String formatTime(uint32_t timestamp) {
    uint32_t days = timestamp / 86400;
    uint32_t hours = (timestamp % 86400) / 3600;
    uint32_t minutes = (timestamp % 3600) / 60;
    uint32_t seconds = timestamp % 60;
    
    char buf[32];
    snprintf(buf, sizeof(buf), "%dd %02d:%02d:%02d", days, hours, minutes, seconds);
    return String(buf);
}
