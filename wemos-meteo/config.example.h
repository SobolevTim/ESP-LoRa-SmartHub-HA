// Пример конфигурации для LoRa Метеодатчика

#ifndef CONFIG_H
#define CONFIG_H

// Логический ID устройства для передачи в LoRa хаб
#define METEO_DEVICE_ID  0x1001

// Наличие аккумулятора: 1 = есть, 0 = питание только от сети
#define METEO_HAS_BATTERY 1

// LoRa SX1278 пины (SPI)
#define SCK_PIN     D5  // GPIO14
#define MISO_PIN    D6  // GPIO12
#define MOSI_PIN    D7  // GPIO13
#define SS_PIN      D8  // GPIO15
#define RST_PIN     D4  // GPIO2
#define DIO0_PIN    D2  // GPIO4

// I2C пины для AHT20 и BMP280
#define SDA_PIN     D3  // GPIO0
#define SCL_PIN     D1  // GPIO5

// Пин мониторинга батареи (ESP8266: A0)
#define BATTERY_PIN A0

// Калибровка батареи
#define BATTERY_ADC_REF_V      3.30f  // Опорное напряжение ADC
#define BATTERY_DIVIDER_RATIO  2.00f  // Коэффициент делителя напряжения
#define BATTERY_USB_DETECT_V   4.55f  // Выше этого считаем питание от USB

// Допустимые диапазоны данных датчиков
#define AHT20_TEMP_MIN_C       -40.0f
#define AHT20_TEMP_MAX_C        85.0f
#define AHT20_HUM_MIN_PCT        0.0f
#define AHT20_HUM_MAX_PCT      100.0f

#define BMP280_TEMP_MIN_C      -40.0f
#define BMP280_TEMP_MAX_C       85.0f
#define BMP280_PRESS_MIN_HPA   300.0f
#define BMP280_PRESS_MAX_HPA  1100.0f

#endif // CONFIG_H