// Пример конфигурационного файла для LoRa Hub

#ifndef CONFIG_H
#define CONFIG_H

// WiFi настройки
const char* ssid = "your-ssid"; // Укажите ваш SSID
const char* password = "your-password"; // Укажите ваш пароль

// MQTT настройки
const char* mqtt_server = "your-mqtt-server"; // IP-адрес MQTT брокера
const int mqtt_port = 1883; // Порт MQTT
const char* mqtt_user = "your-mqtt-user"; // Логин MQTT
const char* mqtt_password = "your-mqtt-password"; // Пароль MQTT
const char* mqtt_client_id = "your-client-id"; // Идентификатор клиента
const char* mqtt_discovery_prefix = "homeassistant"; // Префикс для интеграции с Home Assistant

// NTP настройки
const char* ntpServer = "pool.ntp.org"; // Сервер времени
const long gmtOffset_sec = 0; // Смещение времени (GMT)
const int daylightOffset_sec = 3600; // Летнее время

#endif