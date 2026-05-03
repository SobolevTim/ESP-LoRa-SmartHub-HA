/*
 * LoRa METEO sensor for Wemos D1 Mini
 *
 * Features:
 * - Collect data from AHT20 and BMP280
 * - Send structured packets to LoRa hub
 * - Validate sensor values by ranges from config.h
 * - Time sync with hub and backup in RTC memory
 * - Deep Sleep between send cycles
 *
 * Compatible with LoRa Hub on Heltec Wireless Stick V3
 */

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>
#include <Ticker.h>
#include "config.h"

// ==================== CONSTANTS ====================

#define LORA_FREQUENCY      433E6
#define SPREADING_FACTOR    7
#define SIGNAL_BANDWIDTH    125E3
#define CODING_RATE         5
#define PREAMBLE_LENGTH     8
#define TX_POWER            14

#define SEND_INTERVAL       60
#define MAX_RETRIES         3
#define ACK_TIMEOUT         5000

#define MIN_VALID_TIME      1577836800UL  // 2020-01-01
#define MAX_VALID_TIME      4102444800UL  // 2100-01-01

#define SENSOR_TYPE_METEO   0x01

#define CMD_NONE            0x00
#define CMD_SET_INTERVAL    0x02

#define FLAG_AHT_ERROR      0x01
#define FLAG_BMP_ERROR      0x02
#define FLAG_FREQ_ERROR     0x08
#define FLAG_LOW_BATTERY    0x10
#define FLAG_USB_POWER      0x20
#define FLAG_FIRST_BOOT     0x40
#define FLAG_TIME_ERROR     0x80

#define WATCHDOG_TIMEOUT_S  30

#ifndef METEO_DEVICE_ID
#define METEO_DEVICE_ID      0x1001
#endif

#ifndef METEO_HAS_BATTERY
#define METEO_HAS_BATTERY    1
#endif

// ==================== RTC STRUCT ====================

struct {
  uint32_t crc32;
  uint8_t bootCount;
  uint32_t savedTime;
} rtcData;

// ==================== PACKETS ====================

#pragma pack(1)
struct PacketHeader {
  uint8_t header;
  uint16_t deviceId;
  uint8_t sensorType;
  uint32_t timestamp;
};
#pragma pack()

#pragma pack(1)
struct MeteoSensorPacket {
  PacketHeader header;
  float temperature1;
  float temperature2;
  float humidity;
  float pressure;
  uint8_t battery;
  uint8_t flags;
  uint16_t crc;
  uint8_t footer;
};
#pragma pack()

#pragma pack(1)
struct AckPacket {
  uint8_t header;
  uint16_t deviceId;
  uint32_t hubTimestamp;
  uint8_t ackCode;
  uint8_t cmdCode;
  uint32_t cmdParam;
  uint16_t crc;
  uint8_t footer;
};
#pragma pack()

uint16_t calculateCRC16(const uint8_t* data, size_t length);

// ==================== GLOBALS ====================

Adafruit_AHTX0 aht;
Adafruit_BMP280 bmp;

uint32_t sendInterval = SEND_INTERVAL;
int32_t hubTimeOffsetSec = 0;
uint8_t bootCount = 0;
bool sensorsInitialized = false;
bool hasValidHubTime = false;
bool watchdogEnabled = false;
bool serialReadableOnBoot = true;
bool serialCommandsEnabled = true;

Ticker watchdogTicker;

struct SensorStatus {
  bool ahtOk = false;
  bool bmpOk = false;
  uint8_t batteryLevel = 0;
  uint8_t statusFlags = 0;
} sensorStatus;

// ==================== HELPERS ====================

String formatTime(uint32_t timestamp) {
  struct tm timeinfo;
  time_t rawTime = timestamp;
  gmtime_r(&rawTime, &timeinfo);
  char buffer[32];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

bool isValidUnixTime(uint32_t timestamp) {
  return timestamp >= MIN_VALID_TIME && timestamp <= MAX_VALID_TIME;
}

uint32_t uptimeSeconds() {
  return millis() / 1000UL;
}

bool computeCurrentTime(uint32_t& currentTime) {
  int64_t candidate = (int64_t)uptimeSeconds() + (int64_t)hubTimeOffsetSec;
  if (candidate < 0 || candidate > (int64_t)UINT32_MAX) {
    return false;
  }

  currentTime = (uint32_t)candidate;
  return isValidUnixTime(currentTime);
}

bool setHubTime(uint32_t hubTimestamp) {
  if (!isValidUnixTime(hubTimestamp)) {
    return false;
  }

  int64_t offset = (int64_t)hubTimestamp - (int64_t)uptimeSeconds();
  if (offset < (int64_t)INT32_MIN || offset > (int64_t)INT32_MAX) {
    return false;
  }

  hubTimeOffsetSec = (int32_t)offset;
  hasValidHubTime = true;
  sensorStatus.statusFlags &= ~FLAG_TIME_ERROR;
  return true;
}

void setTimeError() {
  hasValidHubTime = false;
  sensorStatus.statusFlags |= FLAG_TIME_ERROR;
}

void ICACHE_RAM_ATTR watchdogISR() {
  ESP.restart();
}

void setupWatchdog() {
  watchdogEnabled = true;
  watchdogTicker.detach();
  watchdogTicker.once(WATCHDOG_TIMEOUT_S, watchdogISR);
}

void disableWatchdog() {
  watchdogTicker.detach();
  watchdogEnabled = false;
}

void feedWatchdog() {
  if (!watchdogEnabled) {
    return;
  }

  watchdogTicker.detach();
  watchdogTicker.once(WATCHDOG_TIMEOUT_S, watchdogISR);
}

void optimizePowerConsumption() {
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();
  system_update_cpu_freq(80);
  pinMode(LED_BUILTIN, INPUT);
}

bool isSerialReadableOnBoot() {
#if defined(USBCON) || defined(ARDUINO_USB_MODE) || defined(ARDUINO_USB_CDC_ON_BOOT)
  unsigned long start = millis();
  while (!Serial && millis() - start < 300) {
    delay(10);
  }
  return (bool)Serial;
#else
  return Serial.availableForWrite() > 0;
#endif
}

bool isValidAhtData(float temperatureC, float humidityPct) {
  return temperatureC >= AHT20_TEMP_MIN_C && temperatureC <= AHT20_TEMP_MAX_C &&
         humidityPct >= AHT20_HUM_MIN_PCT && humidityPct <= AHT20_HUM_MAX_PCT;
}

bool isValidBmpData(float temperatureC, float pressureHpa) {
  return temperatureC >= BMP280_TEMP_MIN_C && temperatureC <= BMP280_TEMP_MAX_C &&
         pressureHpa >= BMP280_PRESS_MIN_HPA && pressureHpa <= BMP280_PRESS_MAX_HPA;
}

// ==================== CRC ====================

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

// ==================== HUB COMMANDS ====================

void processCommand(uint8_t cmdCode, uint32_t cmdParam) {
  Serial.printf("[CMD] Received: 0x%02X, param: %u\n", cmdCode, cmdParam);

  switch (cmdCode) {
    case CMD_SET_INTERVAL:
      if (cmdParam >= 10 && cmdParam <= 3600) {
        sendInterval = cmdParam;
        Serial.printf("[CMD] Send interval set: %u sec\n", sendInterval);
      } else {
        Serial.printf("[CMD] Invalid interval: %u\n", cmdParam);
      }
      break;

    case CMD_NONE:
      break;

    default:
      Serial.printf("[CMD] Unknown command: 0x%02X\n", cmdCode);
      break;
  }
}

// ==================== SENSORS ====================

bool initSensorsWithRetry() {
  const int maxRetries = 3;

  sensorStatus.ahtOk = false;
  sensorStatus.bmpOk = false;

  for (int attempt = 0; attempt < maxRetries; attempt++) {
    Serial.printf("[INIT] Sensor init attempt %d/%d\n", attempt + 1, maxRetries);

    Wire.begin(SDA_PIN, SCL_PIN);
    delay(100);
    feedWatchdog();

    if (!sensorStatus.ahtOk) {
      for (int i = 0; i < 3; i++) {
        if (aht.begin()) {
          sensorStatus.ahtOk = true;
          Serial.println("[AHT20] OK");
          break;
        }
        delay(100);
        feedWatchdog();
      }
    }

    if (!sensorStatus.bmpOk) {
      for (int i = 0; i < 3; i++) {
        if (bmp.begin(0x77) || bmp.begin(0x76)) {
          sensorStatus.bmpOk = true;
          bmp.setSampling(Adafruit_BMP280::MODE_FORCED,
                          Adafruit_BMP280::SAMPLING_X2,
                          Adafruit_BMP280::SAMPLING_X16,
                          Adafruit_BMP280::FILTER_X16,
                          Adafruit_BMP280::STANDBY_MS_500);
          Serial.println("[BMP280] OK");
          break;
        }
        delay(100);
        feedWatchdog();
      }
    }

    if (sensorStatus.ahtOk && sensorStatus.bmpOk) {
      Serial.println("[INIT] All sensors initialized");
      sensorsInitialized = true;
      return true;
    }

    if (attempt < maxRetries - 1) {
      Serial.println("[INIT] Retry in 1 second...");
      delay(1000);
      feedWatchdog();
    }
  }

  if (sensorStatus.ahtOk || sensorStatus.bmpOk) {
    if (!sensorStatus.ahtOk) {
      sensorStatus.statusFlags |= FLAG_AHT_ERROR;
      Serial.println("[INIT] AHT20 unavailable, humidity may be invalid");
    }
    if (!sensorStatus.bmpOk) {
      sensorStatus.statusFlags |= FLAG_BMP_ERROR;
      Serial.println("[INIT] BMP280 unavailable, pressure may be invalid");
    }
    sensorsInitialized = true;
    return true;
  }

  Serial.println("[INIT] Failed to initialize sensors");
  sensorStatus.statusFlags |= (FLAG_AHT_ERROR | FLAG_BMP_ERROR);
  return false;
}

bool initSensors() {
  return initSensorsWithRetry();
}

void readBatteryLevel() {
#if METEO_HAS_BATTERY
  int rawValue = analogRead(BATTERY_PIN);
  rawValue = constrain(rawValue, 0, 1023);

  float adcVoltage = ((float)rawValue / 1023.0f) * BATTERY_ADC_REF_V;
  float batteryVoltage = adcVoltage * BATTERY_DIVIDER_RATIO;

  if (batteryVoltage >= BATTERY_USB_DETECT_V) {
    sensorStatus.statusFlags |= FLAG_USB_POWER;
    sensorStatus.statusFlags &= ~FLAG_LOW_BATTERY;
    sensorStatus.batteryLevel = 100;
    Serial.printf("[BATTERY] USB power detected (%.2fV)\n", batteryVoltage);
    return;
  }

  sensorStatus.statusFlags &= ~FLAG_USB_POWER;

  uint8_t batteryPercent;
  if (batteryVoltage >= 4.10f) {
    batteryPercent = 100;
  } else if (batteryVoltage >= 4.00f) {
    batteryPercent = 90 + (uint8_t)((batteryVoltage - 4.00f) * 100.0f);
  } else if (batteryVoltage >= 3.90f) {
    batteryPercent = 75 + (uint8_t)((batteryVoltage - 3.90f) * 150.0f);
  } else if (batteryVoltage >= 3.80f) {
    batteryPercent = 50 + (uint8_t)((batteryVoltage - 3.80f) * 250.0f);
  } else if (batteryVoltage >= 3.70f) {
    batteryPercent = 25 + (uint8_t)((batteryVoltage - 3.70f) * 250.0f);
  } else if (batteryVoltage >= 3.60f) {
    batteryPercent = 10 + (uint8_t)((batteryVoltage - 3.60f) * 150.0f);
  } else if (batteryVoltage >= 3.40f) {
    batteryPercent = 3 + (uint8_t)((batteryVoltage - 3.40f) * 35.0f);
  } else if (batteryVoltage >= 3.20f) {
    batteryPercent = 1 + (uint8_t)((batteryVoltage - 3.20f) * 10.0f);
  } else if (batteryVoltage >= 3.00f) {
    batteryPercent = (uint8_t)((batteryVoltage - 3.00f) * 5.0f);
  } else {
    batteryPercent = 0;
  }

  sensorStatus.batteryLevel = batteryPercent;

  if (batteryPercent <= 10) {
    sensorStatus.statusFlags |= FLAG_LOW_BATTERY;
  } else {
    sensorStatus.statusFlags &= ~FLAG_LOW_BATTERY;
  }

  Serial.printf("[BATTERY] Voltage: %.2fV, Charge: %u%%\n", batteryVoltage, batteryPercent);
#else
  sensorStatus.statusFlags |= FLAG_USB_POWER;
  sensorStatus.statusFlags &= ~FLAG_LOW_BATTERY;
  sensorStatus.batteryLevel = 100;
#endif
}

void readSensors(MeteoSensorPacket& packet) {
  packet.temperature1 = -999.0f;
  packet.temperature2 = -999.0f;
  packet.humidity = -999.0f;
  packet.pressure = -999.0f;

  sensorStatus.statusFlags &= ~(FLAG_AHT_ERROR | FLAG_BMP_ERROR);

  if (sensorStatus.ahtOk) {
    sensors_event_t humidity, temperature;
    if (aht.getEvent(&humidity, &temperature)) {
      bool ahtTempValid = temperature.temperature >= AHT20_TEMP_MIN_C && temperature.temperature <= AHT20_TEMP_MAX_C;
      bool ahtHumidityValid = humidity.relative_humidity >= AHT20_HUM_MIN_PCT && humidity.relative_humidity <= AHT20_HUM_MAX_PCT;

      if (ahtTempValid) {
        packet.temperature1 = temperature.temperature;
      }

      if (ahtHumidityValid) {
        packet.humidity = humidity.relative_humidity;
      }

      if (!ahtTempValid || !ahtHumidityValid) {
        sensorStatus.statusFlags |= FLAG_AHT_ERROR;
        Serial.printf("[AHT20] Invalid read: temp=%.2f, hum=%.2f\n",
                      temperature.temperature,
                      humidity.relative_humidity);
      }
    } else {
      sensorStatus.statusFlags |= FLAG_AHT_ERROR;
      Serial.println("[AHT20] Read failed");
    }
  } else {
    sensorStatus.statusFlags |= FLAG_AHT_ERROR;
  }

  if (sensorStatus.bmpOk) {
    if (bmp.takeForcedMeasurement()) {
      float bmpPressure = bmp.readPressure() / 100.0f;
      float bmpTemperature = bmp.readTemperature();

      if (isValidBmpData(bmpTemperature, bmpPressure)) {
        packet.pressure = bmpPressure;
        packet.temperature2 = bmpTemperature;

        if (packet.temperature1 <= -998.0f) {
          packet.temperature1 = packet.temperature2;
        }
      } else {
        sensorStatus.statusFlags |= FLAG_BMP_ERROR;
        Serial.printf("[BMP280] Invalid read: temp=%.2f, pressure=%.2f\n", bmpTemperature, bmpPressure);
      }
    } else {
      sensorStatus.statusFlags |= FLAG_BMP_ERROR;
      Serial.println("[BMP280] Forced measurement failed");
    }
  } else {
    sensorStatus.statusFlags |= FLAG_BMP_ERROR;
  }

  readBatteryLevel();
  packet.battery = sensorStatus.batteryLevel;
  packet.flags = sensorStatus.statusFlags;
}

void checkBatteryProtection() {
#if !METEO_HAS_BATTERY
  sensorStatus.statusFlags |= FLAG_USB_POWER;
  sensorStatus.statusFlags &= ~FLAG_LOW_BATTERY;
  sensorStatus.batteryLevel = 100;
  return;
#endif

  readBatteryLevel();

  if (sensorStatus.batteryLevel <= 5 && !(sensorStatus.statusFlags & FLAG_USB_POWER)) {
    if (sendInterval < 3600U) {
      sendInterval = min(sendInterval * 2U, 3600U);
    }
    Serial.printf("[BATTERY] Low battery, interval set to %u sec\n", sendInterval);
  }

  if (sensorStatus.batteryLevel <= 1 && !(sensorStatus.statusFlags & FLAG_USB_POWER)) {
    Serial.println("[BATTERY] Critical battery, emergency sleep");
    ESP.deepSleep(24UL * 3600UL * 1000000UL);
  }
}

// ==================== LORA ====================

void initLoRa() {
  SPI.begin();
  LoRa.setPins(SS_PIN, RST_PIN, DIO0_PIN);

  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("[LoRa] Init failed");
    while (1) {
      feedWatchdog();
      delay(100);
    }
  }

  LoRa.setSpreadingFactor(SPREADING_FACTOR);
  LoRa.setSignalBandwidth(SIGNAL_BANDWIDTH);
  LoRa.setCodingRate4(CODING_RATE);
  LoRa.setPreambleLength(PREAMBLE_LENGTH);
  LoRa.setTxPower(TX_POWER);
  LoRa.setSyncWord(0x12);

  Serial.println("[LoRa] OK");
}

bool waitForAck() {
  Serial.println("[LoRa] Waiting for ACK...");
  unsigned long startTime = millis();

  // Continuous RX so parsePacket() does not reset the radio FSM every 10 ms,
  // which would disrupt mid-preamble reception of the short (≈35 ms) ACK.
  LoRa.receive();

  while (millis() - startTime < ACK_TIMEOUT) {
    feedWatchdog();

    int packetSize = LoRa.parsePacket();
    if (packetSize > 0) {
      // parsePacket() calls idle() internally when RX_DONE is set,
      // so we must re-enter continuous RX after any packet read.

      if (packetSize < (int)sizeof(AckPacket)) {
        while (LoRa.available()) {
          LoRa.read();
        }
        Serial.printf("[LoRa] Ignore short packet: %d bytes\n", packetSize);
        LoRa.receive();
        delay(2);
        continue;
      }

      AckPacket ack;
      LoRa.readBytes((uint8_t*)&ack, sizeof(AckPacket));

      // Drain any tail if the received packet is larger than AckPacket.
      while (LoRa.available()) {
        LoRa.read();
      }

      if (ack.header == 0xBB && ack.footer == 0xCC &&
          ack.deviceId == METEO_DEVICE_ID && verifyCRC(&ack) && ack.ackCode == 0x01) {

        LoRa.idle(); // Exit RX before returning so the next send is clean.
        if (setHubTime(ack.hubTimestamp)) {
          saveToRTC();
          Serial.printf("[LoRa] ACK OK, time synced: %s (Unix: %u)\n",
                        formatTime(ack.hubTimestamp).c_str(), ack.hubTimestamp);
        } else {
          setTimeError();
          Serial.printf("[LoRa] ACK OK, but invalid hub time: %u\n", ack.hubTimestamp);
        }

        processCommand(ack.cmdCode, ack.cmdParam);
        return true;
      } else {
        Serial.printf("[LoRa] Invalid ACK: size=%d hdr=0x%02X id=0x%04X ack=%u crc=%s ftr=0x%02X\n",
                      packetSize,
                      ack.header,
                      ack.deviceId,
                      ack.ackCode,
                      verifyCRC(&ack) ? "OK" : "FAIL",
                      ack.footer);
        LoRa.receive(); // Re-enter continuous RX to keep listening.
      }
    }

    delay(10);
  }

  LoRa.idle(); // Exit continuous RX cleanly before returning so attempt 2 can TX.
  Serial.println("[LoRa] ACK timeout");
  return false;
}

bool sendPacket(const MeteoSensorPacket& packet) {
  LoRa.idle();
  if (!LoRa.beginPacket()) {
    Serial.println("[LoRa] beginPacket failed (radio busy)");
    return false;
  }

  LoRa.write((uint8_t*)&packet, sizeof(MeteoSensorPacket));
  if (LoRa.endPacket() == 0) {
    Serial.println("[LoRa] endPacket failed");
    return false;
  }

  return waitForAck();
}

// ==================== RTC TIME BACKUP ====================

void saveToRTC() {
  rtcData.crc32 = 0;
  rtcData.bootCount = bootCount;

  uint32_t currentTime;
  rtcData.savedTime = computeCurrentTime(currentTime) ? currentTime : 0;

  uint32_t crc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);
  rtcData.crc32 = crc;

  if (!system_rtc_mem_write(64, &rtcData, sizeof(rtcData))) {
    Serial.println("[RTC] Write failed");
  } else {
    if (rtcData.savedTime > 0) {
      Serial.printf("[RTC] Saved: bootCount=%u, time=%s\n",
                    bootCount, formatTime(rtcData.savedTime).c_str());
    } else {
      Serial.printf("[RTC] Saved: bootCount=%u, time=INVALID\n", bootCount);
    }
  }
}

bool loadFromRTC() {
  if (!system_rtc_mem_read(64, &rtcData, sizeof(rtcData))) {
    if (serialReadableOnBoot) {
      Serial.println("[RTC] Read failed");
    }
    setTimeError();
    return false;
  }

  uint32_t savedCrc = rtcData.crc32;
  rtcData.crc32 = 0;
  uint32_t calculatedCrc = calculateCRC32((uint8_t*)&rtcData + 4, sizeof(rtcData) - 4);

  if (savedCrc != calculatedCrc) {
    if (serialReadableOnBoot) {
      Serial.println("[RTC] CRC mismatch, first boot or corrupted data");
    }
    setTimeError();
    return false;
  }

  bootCount = rtcData.bootCount;

  if (!isValidUnixTime(rtcData.savedTime)) {
    if (serialReadableOnBoot) {
      Serial.println("[RTC] Saved time invalid");
    }
    setTimeError();
    return false;
  }

  uint64_t restoredTime64 = (uint64_t)rtcData.savedTime + (uint64_t)sendInterval;
  if (restoredTime64 > UINT32_MAX) {
    if (serialReadableOnBoot) {
      Serial.println("[RTC] Restored time overflow");
    }
    setTimeError();
    return false;
  }

  uint32_t restoredTime = (uint32_t)restoredTime64;
  if (!setHubTime(restoredTime)) {
    if (serialReadableOnBoot) {
      Serial.println("[RTC] Failed to restore time offset");
    }
    setTimeError();
    return false;
  }

  uint32_t now;
  if (computeCurrentTime(now)) {
    if (serialReadableOnBoot) {
      Serial.printf("[RTC] Restored: bootCount=%u, time=%s\n",
                    bootCount, formatTime(now).c_str());
    }
  }

  return true;
}

// ==================== MAIN LOGIC ====================

void createAndSendPacket() {
  MeteoSensorPacket packet;

  packet.header.header = 0xAA;
  packet.header.deviceId = METEO_DEVICE_ID;
  packet.header.sensorType = SENSOR_TYPE_METEO;
  packet.footer = 0x55;

  readSensors(packet);

  uint32_t packetTime;
  if (computeCurrentTime(packetTime)) {
    packet.header.timestamp = packetTime;
    packet.flags &= ~FLAG_TIME_ERROR;
  } else {
    packet.header.timestamp = 0;
    packet.flags |= FLAG_TIME_ERROR;
    setTimeError();
  }

  if (bootCount == 0) {
    packet.flags |= FLAG_FIRST_BOOT;
    Serial.println("[BOOT] First boot");
  }

  if (bootCount == 0) {
    bootCount = 1;
  }

  if (packet.header.timestamp > 0) {
    Serial.printf("[TIME] Packet time: %s (Unix: %u)\n",
                  formatTime(packet.header.timestamp).c_str(), packet.header.timestamp);
  } else {
    Serial.println("[TIME] Packet time: INVALID");
  }

  packet.crc = 0;
  packet.crc = calculateCRC16((uint8_t*)&packet, offsetof(MeteoSensorPacket, crc));

  bool sent = false;
  for (int attempt = 0; attempt < MAX_RETRIES && !sent; attempt++) {
    feedWatchdog();
    Serial.printf("[SEND] Attempt %d/%d\n", attempt + 1, MAX_RETRIES);
    sent = sendPacket(packet);

    if (!sent && attempt < MAX_RETRIES - 1) {
      // Feed the watchdog during the inter-retry wait so it doesn't fire.
      unsigned long waitMs = 1000UL * (attempt + 1);
      unsigned long t0 = millis();
      while (millis() - t0 < waitMs) {
        feedWatchdog();
        delay(100);
      }
    }
  }

  if (!sent) {
    Serial.println("[SEND] Failed to send current packet, data not buffered");
  }
}

void showSensorDetails() {
  Serial.println("\n=== Sensor data ===");

  MeteoSensorPacket packet;
  readSensors(packet);

  if (packet.temperature1 > -998.0f) {
    Serial.printf("Temp1: %.2f C\n", packet.temperature1);
  } else {
    Serial.println("Temp1: INVALID");
  }

  if (packet.temperature2 > -998.0f) {
    Serial.printf("Temp2: %.2f C\n", packet.temperature2);
  } else {
    Serial.println("Temp2: INVALID");
  }

  if (packet.humidity > -998.0f) {
    Serial.printf("Humidity: %.2f %%\n", packet.humidity);
  } else {
    Serial.println("Humidity: INVALID");
  }

  if (packet.pressure > -998.0f) {
    Serial.printf("Pressure: %.2f hPa\n", packet.pressure);
  } else {
    Serial.println("Pressure: INVALID");
  }

  Serial.printf("Battery: %u%%, Flags: 0x%02X\n", sensorStatus.batteryLevel, sensorStatus.statusFlags);

  uint32_t now;
  if (computeCurrentTime(now)) {
    Serial.printf("Current time: %s (Unix: %u)\n", formatTime(now).c_str(), now);
  } else {
    Serial.println("Current time: INVALID");
  }
}

void goToSleep() {
  feedWatchdog();
  saveToRTC();

  Serial.println("\n[SLEEP] Going to deep sleep");
  Serial.flush();

  ESP.deepSleep(sendInterval * 1000000UL);
}

void setup() {
  optimizePowerConsumption();
  setupWatchdog();

  Serial.begin(115200);
  delay(100);

  serialReadableOnBoot = isSerialReadableOnBoot();

  feedWatchdog();

  if (!loadFromRTC()) {
    if (serialReadableOnBoot) {
      Serial.println("[BOOT] RTC time not restored");
    }
    bootCount = 0;
  }

  if (bootCount == 0 && !serialReadableOnBoot) {
    serialCommandsEnabled = false;
    Serial.end();
  }

  Serial.println("\n=== LoRa METEO SENSOR V3 ===");
  Serial.println("Build: " __DATE__ " " __TIME__);

  Serial.printf("[BOOT] Boot count: %u\n", bootCount);

  feedWatchdog();
  checkBatteryProtection();

  Wire.begin(SDA_PIN, SCL_PIN);
  delay(100);

  feedWatchdog();

  if (!initSensors()) {
    Serial.println("[ERROR] Sensor init failed, sleep for 60 sec");
    ESP.deepSleep(60e6);
    return;
  }

  feedWatchdog();
  initLoRa();

  feedWatchdog();
  showSensorDetails();

  createAndSendPacket();

  if (serialCommandsEnabled) {
    unsigned long startCommandWait = millis();
    Serial.println("\n[CMD] Waiting 5 sec... HELP for commands");

    while (millis() - startCommandWait < 5000) {
      feedWatchdog();

      if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        command.trim();

        if (command == "STATUS") {
          Serial.printf("Sensors: AHT20=%s, BMP280=%s\n",
                        sensorStatus.ahtOk ? "OK" : "ERROR",
                        sensorStatus.bmpOk ? "OK" : "ERROR");
          Serial.printf("Battery: %u%%, Flags: 0x%02X\n",
                        sensorStatus.batteryLevel,
                        sensorStatus.statusFlags);
          Serial.printf("Send interval: %u sec\n", sendInterval);
        } else if (command == "TIME") {
          uint32_t now;
          if (computeCurrentTime(now)) {
            Serial.printf("Current time: %s (Unix: %u)\n", formatTime(now).c_str(), now);
          } else {
            Serial.println("Current time: INVALID");
          }
          Serial.printf("Time offset: %ld sec\n", (long)hubTimeOffsetSec);
        } else if (command == "SEND") {
          Serial.println("Manual send");
          createAndSendPacket();
        } else if (command == "READ") {
          showSensorDetails();
        } else if (command.startsWith("INTERVAL ")) {
          uint32_t newInterval = command.substring(9).toInt();
          if (newInterval >= 10 && newInterval <= 3600) {
            sendInterval = newInterval;
            Serial.printf("Interval set: %u sec\n", sendInterval);
          } else {
            Serial.println("Invalid interval (10-3600)");
          }
        } else if (command == "NOSLEEP") {
          Serial.println("NOSLEEP mode enabled, watchdog disabled");
          disableWatchdog();
          return;
        } else if (command == "HELP") {
          Serial.println("Commands:");
          Serial.println("  STATUS");
          Serial.println("  TIME");
          Serial.println("  READ");
          Serial.println("  SEND");
          Serial.println("  INTERVAL <sec>");
          Serial.println("  NOSLEEP");
          Serial.println("  HELP");
        }

        startCommandWait = millis();
      }

      delay(20);
    }
  }

  goToSleep();
}

void loop() {
  static unsigned long lastCheck = 0;

  if (watchdogEnabled) {
    feedWatchdog();
  }

  if (millis() - lastCheck > 5000) {
    lastCheck = millis();
    Serial.println("\n[ACTIVE] NOSLEEP mode");

    uint32_t now;
    if (computeCurrentTime(now)) {
      Serial.printf("Time: %s (Unix: %u)\n", formatTime(now).c_str(), now);
    } else {
      Serial.println("Time: INVALID");
    }
  }

  if (serialCommandsEnabled && Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();

    if (command == "SLEEP") {
      Serial.println("[MANUAL] Enter sleep mode...");
      if (!watchdogEnabled) {
        setupWatchdog();
      }
      goToSleep();
    } else if (command == "SEND") {
      Serial.println("[MANUAL] Send packet...");
      createAndSendPacket();
    } else if (command == "READ") {
      showSensorDetails();
    } else if (command == "TIME") {
      uint32_t now;
      if (computeCurrentTime(now)) {
        Serial.printf("Current time: %s (Unix: %u)\n", formatTime(now).c_str(), now);
      } else {
        Serial.println("Current time: INVALID");
      }
      Serial.printf("Time offset: %ld sec\n", (long)hubTimeOffsetSec);
    } else if (command == "STATUS") {
      Serial.printf("Sensors: AHT20=%s, BMP280=%s\n",
                    sensorStatus.ahtOk ? "OK" : "ERROR",
                    sensorStatus.bmpOk ? "OK" : "ERROR");
      Serial.printf("Battery: %u%%, Flags: 0x%02X\n",
                    sensorStatus.batteryLevel,
                    sensorStatus.statusFlags);
      Serial.printf("Send interval: %u sec\n", sendInterval);
    } else if (command.startsWith("INTERVAL ")) {
      uint32_t newInterval = command.substring(9).toInt();
      if (newInterval >= 10 && newInterval <= 3600) {
        sendInterval = newInterval;
        Serial.printf("Interval set: %u sec\n", sendInterval);
      } else {
        Serial.println("Invalid interval (10-3600)");
      }
    } else if (command == "HELP") {
      Serial.println("Commands:");
      Serial.println("  SLEEP");
      Serial.println("  STATUS");
      Serial.println("  TIME");
      Serial.println("  READ");
      Serial.println("  SEND");
      Serial.println("  INTERVAL <sec>");
      Serial.println("  HELP");
    }
  }

  delay(100);
}
