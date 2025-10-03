// Пример конфигурации для LoRa Метеодатчика

#ifndef CONFIG_H
#define CONFIG_H

// LoRa SX1278 пины (SPI)
#define SCK_PIN     D5  // GPIO14
#define MISO_PIN    D6  // GPIO12
#define MOSI_PIN    D7  // GPIO13
#define SS_PIN      D8  // GPIO15
#define RST_PIN     D4  // GPIO2
#define DIO0_PIN    D2  // GPIO4

// I2C пины для AHT20, BMP280 и AT24C256
#define SDA_PIN     D3  // GPIO0
#define SCL_PIN     D1  // GPIO5

#endif // CONFIG_H