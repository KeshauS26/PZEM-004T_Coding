#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_err.h"

#include "nvs_flash.h"
#include "mqtt_client.h"

/*PZEM-004T Configuration*/
#define PZEM_UART   UART_NUM_2

#define PZEM_RX_PIN GPIO_NUM_25
#define PZEM_TX_PIN GPIO_NUM_26

#define PZEM_BAUD_RATE  9600

#define PZEM_ADDR   0x01
#define CMD_RIR     0x04

#define RESPONSE_SIZE   25
#define READ_TIMEOUT_MS 100

#define POLL_INTERVAL_MS    30000

/*Register Addresses*/
#define REG_VOLTAGE     0x0000
#define REG_CURRENT_L   0x0001
#define REG_POWER_L     0x0003
#define REG_ENERGY_L    0x0005
#define REG_FREQUENCY   0x0007
#define REG_PF          0x0008

/*WiFi Configuration*/
#define WIFI_SSID   "Airtel_FEROMITE OFFICE"
#define WIFI_PASSWORD   "Fe26@2026"

/*Thingsboard MQTT Configuration*/
#define TB_BROKER_URI   "mqtt.eu.thingsboard.cloud" 
#define MQTT_CLIENT_ID "ESP32"
#define TB_DEVICE_TOKEN "kzkc6b00eh00zfeo965c"
#define TB_TELEMETRY_TOPIC  "v1/devices/me/telemetry"

/*Event Group*/
#define WIFI_CONNECTED_BIT  BIT0
#define MQTT_CONNECTED_BIT  BIT1

/*Global Variables*/
static const char *TAG = "AC Monitor";
static EventGroupHandle_t connection_event_group;
static esp_mqtt_client_handle_t mqtt_client = NULL;

/*PZEM Data Structure*/
typedef struct 
{
    /* data */
    float voltage;
    float current;
    float power;
    float energy;
    float frequency;
    float pf;
}pzem_data_t;
/*Modbus CRC16 Calculation*/
static uint16_t modbusCRC16(const uint8_t *buf, int len)
{
    uint16_t crc = 0xFFFF;
    for(int i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for(int j = 0; j < 8; j++)
        {
            if(crc & 0x0001)
            {
                crc = (crc >> 1)^0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}
/*UART Initilization*/
static void pzem_uart_init(void)
{
    uart_config_t uart_config =
    {
        .baud_rate = PZEM_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(PZEM_UART, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PZEM_UART, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(PZEM_UART, PZEM_TX_PIN, PZEM_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "PZEM UART2 Initialized");
}
/*Read Complete UART Response*/
static bool read_uart_response(uint8_t *response, int expected_length)
{
    int received = 0;
    int64_t start_time = esp_timer_get_time();
    while(received < expected_length)
    {
        int64_t elapsed_ms = (esp_timer_get_time() - start_time)/1000;
        if(elapsed_ms >= READ_TIMEOUT_MS)
        {
            ESP_LOGE(TAG, "UART timeout. Received %d/%d bytes", received, expected_length);
            return false;
        }
        int remaining_time = READ_TIMEOUT_MS - (int)elapsed_ms;
        int bytes = uart_read_bytes(PZEM_UART, response + received, expected_length - received, pdMS_TO_TICKS(remaining_time));
        if(bytes > 0)
        {
            received += bytes;
        }
    }
    return true;
}
/*Send Modbus Read Command*/
static bool sendReadCommand(uint16_t startReg, uint16_t numRegs, uint8_t *response, uint8_t respLen)
{
    uint8_t cmd[8];
    cmd[0] = PZEM_ADDR;
    cmd[1] = CMD_RIR;

    cmd[2] = (startReg >> 8) & 0xFF;
    cmd[3] = startReg & 0xFF;

    cmd[4] = (numRegs >> 8) & 0xFF;
    cmd[5] = numRegs & 0xFF;

    uint16_t crc = modbusCRC16(cmd, 6);

    cmd[6] = crc & 0xFF;
    cmd[7] = (crc >> 8) & 0xFF;

    uart_flush_input(PZEM_UART);

    int written = uart_write_bytes(PZEM_UART, (const char *)cmd, sizeof(cmd));
    if(written != sizeof(cmd))
    {
        ESP_LOGE(TAG, "UART Transmission Failed");
        return false;
    }
    if(uart_wait_tx_done(PZEM_UART, pdMS_TO_TICKS(100)) != ESP_OK)
    {
        ESP_LOGE(TAG, "UART TX Timeout");
        return false;
    }
    if(!read_uart_response(response, respLen))
    {
        return false;
    }
    // Check slave address
    if(response[0] != PZEM_ADDR)
    {
        ESP_LOGE(TAG, "Invalid Slave Address");
        return false;
    }
    // Check function code
    if(response[1] != CMD_RIR)
    {
        ESP_LOGE(TAG, "Invalid Function Code: 0x%02X", response[1]);
        return false;
    }
    // Check byte count
    if(response[2] != 20)
    {
        ESP_LOGE(TAG, "Invalid Byte Count: %d", response[2]);
        return false;
    }
    // Verify CRC
    uint16_t received_crc = ((uint16_t)response[respLen - 1] << 8) | response[respLen - 2];
    uint16_t calculated_crc = modbusCRC16(response, respLen - 2);
    if(received_crc != calculated_crc)
    {
        ESP_LOGE(TAG, "CRC Mismatch. Received=0x%04X Calculated=0x%04x", received_crc, calculated_crc);
        return false;
    }
    return true;
}
/*Parse PZEM Response*/
static void parse_pzem_data(const uint8_t *response, pzem_data_t *data)
{
    uint16_t voltage_raw = ((uint16_t)response[3] << 8) | response[4];
    data->voltage = voltage_raw/10.0f;
    uint32_t current_raw = ((uint32_t)response[7] << 24) | ((uint32_t)response[8] << 16) | ((uint32_t)response[5] << 8) | response[6];
    data->current = current_raw/1000.0f;
    uint32_t power_raw = ((uint32_t)response[11] << 24) | ((uint32_t)response[12] << 16) | ((uint32_t)response[9] << 8) | response[10];
    data->power = power_raw/10.0f;
    uint32_t energy_raw = ((uint32_t)response[15] << 24) | ((uint32_t)response[16] << 16) | ((uint32_t)response[13] << 8) | response[14];
    data->energy = energy_raw/1000.0f;
    uint16_t frequency_raw = ((uint16_t)response[17] << 8) | response[18];
    data->frequency = frequency_raw/10.0f;
    uint16_t pf_raw = ((uint16_t)response[19] << 8) | response[20];
    data->pf = pf_raw/100.0f;
}
/* ============================================
   RESET PZEM ENERGY COUNTER
   ============================================ */
static bool pzem_reset_energy(void)
{
    uint8_t cmd[4];
    // Slave address
    cmd[0] = PZEM_ADDR;
    // Reset energy command
    cmd[1] = 0x42;
    // Calculate CRC
    uint16_t crc = modbusCRC16(cmd, 2);
    // Modbus CRC is transmitted Low byte first
    cmd[2] = crc & 0xFF;
    cmd[3] = (crc >> 8) & 0xFF;
    // Clear previous UART data
    uart_flush_input(PZEM_UART);
    ESP_LOGI(TAG, "Sending PZEM Energy Reset Command");
    ESP_LOG_BUFFER_HEX(TAG, cmd, sizeof(cmd));
    // Transmit reset command
    int written = uart_write_bytes(PZEM_UART, (const char *)cmd, sizeof(cmd));
    if (written != sizeof(cmd))
    {
        ESP_LOGE(TAG, "Energy Reset Transmission Failed");
        return false;
    }
    // Wait until transmission completes
    if (uart_wait_tx_done(PZEM_UART, pdMS_TO_TICKS(100)) != ESP_OK)
    {
        ESP_LOGE(TAG, "Energy Reset TX Timeout");
        return false;
    }
    // Read response header
    uint8_t response[5];
    int received = uart_read_bytes(PZEM_UART, response, 2, pdMS_TO_TICKS(500));
    if (received != 2)
    {
        ESP_LOGE(TAG, "No Energy Reset Response");
        return false;
    }
    // Determine response length
    int remaining = (response[1] == 0xC2) ? 3 : 2;
    received = uart_read_bytes(PZEM_UART, response + 2, remaining, pdMS_TO_TICKS(500));
    if (received != remaining)
    {
        ESP_LOGE(TAG, "Incomplete Energy Reset Response");
        return false;
    }
    int response_length = 2 + remaining;
    ESP_LOG_BUFFER_HEX(TAG, response, response_length);
    // Check slave address
    if (response[0] != PZEM_ADDR)
    {
        ESP_LOGE(TAG, "Invalid Reset Response Address");
        return false;
    }
    // Check exception response
    if (response[1] == 0xC2)
    {
        ESP_LOGE(TAG, "PZEM Energy Reset Exception: 0x%02X", response[2]);
        return false;
    }
    // Check function code
    if (response[1] != 0x42)
    {
        ESP_LOGE(TAG, "Invalid Reset Function Code: 0x%02X", response[1]);
        return false;
    }
    // Verify CRC
    uint16_t received_crc = ((uint16_t)response[3] << 8) | response[2];
    uint16_t calculated_crc = modbusCRC16(response, 2);
    if (received_crc != calculated_crc)
    {
        ESP_LOGE(TAG, "Energy Reset CRC Error");
        return false;
    }
    ESP_LOGI(TAG, "PZEM Energy Counter Reset Successfully");
    return true;
}
/*WiFi Event Handler*/
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if(event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        ESP_LOGI(TAG, "Connecting to WiFi...");
        esp_wifi_connect();
    }
    else if(event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        xEventGroupClearBits(connection_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "WiFi Disconnected. Reconnecting...");
        esp_wifi_connect();
    }
    else if(event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t*)event_data;
        ESP_LOGI(TAG, "WiFi Connected");
        ESP_LOGI(TAG, "IP Address: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(connection_event_group, WIFI_CONNECTED_BIT);
    }
}
/*Wi-Fi Intialization*/
static void wifi_init(void)
{
    connection_event_group = xEventGroupCreate();
    if(connection_event_group == NULL)
    {
        ESP_LOGE(TAG, "Event Group Creation Failed");
        abort();
    }
    esp_err_t ret = nvs_flash_init();
    if(ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));
    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid)-1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASSWORD, sizeof(wifi_config.sta.password)-1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi Initialization Completed");
}
/*MQTT Event Handler*/
static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    switch(event_id)
    {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "Connected to ThingsBoard MQTT");
            xEventGroupSetBits(connection_event_group, MQTT_CONNECTED_BIT);
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT Disconnected");
            xEventGroupClearBits(connection_event_group, MQTT_CONNECTED_BIT);
            break;
        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT Message Published. ID=%d", event->msg_id);
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGI(TAG, "MQTT Connection Error");
            break;
        default:
            break;
    }
}
/*MQTT Initialization*/
static void mqtt_init(void)
{
    esp_mqtt_client_config_t mqtt_config =
    {
        .broker.address.uri = "mqtt://mqtt.eu.thingsboard.cloud:1883",
        .credentials.username = TB_DEVICE_TOKEN,
        .credentials.client_id = MQTT_CLIENT_ID,
        .session.keepalive = 60
    };
    mqtt_client = esp_mqtt_client_init(&mqtt_config);
    if(mqtt_client == NULL)
    {
        ESP_LOGE(TAG, "MQTT Client Initialization Failed");
        abort();
    }
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(mqtt_client));
    ESP_LOGI(TAG, "MQTT Client Started");
}
/*Publish PZEM Data To ThingsBoard*/
static void publish_pzem_data(const pzem_data_t *data)
{
    EventBits_t bits = xEventGroupGetBits(connection_event_group);
    if(!(bits & MQTT_CONNECTED_BIT))
    {
        ESP_LOGW(TAG, "MQTT Not Connected. Telemetry Not Queued");
        return;
    }
    char payload[256];
    snprintf(
        payload,
        sizeof(payload),

        "{"
        "\"ac_voltage\":%.1f,"
        "\"ac_current\":%.3f,"
        "\"ac_power\":%.1f,"
        "\"ac_energy\":%.3f,"
        "\"ac_frequency\":%.1f,"
        "\"ac_power_factor\":%.2f"
        "}",

        data->voltage,
        data->current,
        data->power,
        data->energy,
        data->frequency,
        data->pf
    );
    int msg_id = esp_mqtt_client_publish(mqtt_client, TB_TELEMETRY_TOPIC, payload, 0, 1, 0);
    if(msg_id >= 0)
    {
        ESP_LOGI(TAG, "Telemetry Queued. Message ID=%d", msg_id);
        ESP_LOGI(TAG, "Payload: %s", payload);
    }
    else
    {
        ESP_LOGE(TAG, "Telemetry Publishing Failed");
    }
}
void app_main(void)
{
    uint8_t response[RESPONSE_SIZE];
    pzem_data_t pzem_data = {0};
    ESP_LOGI(TAG, "AC Voltage and Current Monitoring Started");
    pzem_uart_init();
    vTaskDelay(pdMS_TO_TICKS(500));
    ESP_LOGI(TAG, "Resetting PZEM Energy Counter...");
    if (pzem_reset_energy())
    {
        ESP_LOGI(TAG, "Energy Counter Reset Successful");
    }
    else
    {
        ESP_LOGE(TAG, "Energy Counter Reset Failed");
    }
    // Allow PZEM to settle
    vTaskDelay(pdMS_TO_TICKS(500));
    wifi_init();
    ESP_LOGI(TAG, "Waiting for WiFi Connection...");
    xEventGroupWaitBits(connection_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "WiFi Connection Successful");
    mqtt_init();
    ESP_LOGI(TAG, "Waiting for MQTT Connection...");
    xEventGroupWaitBits(connection_event_group, MQTT_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "ThingsBoard Connection Successful");
    printf("Time_s,Voltage_V,Current_A,Power_W," "Energy_kWh,Frequency_Hz,PowerFactor\n");
    int64_t start_time = esp_timer_get_time();
    TickType_t last_wake_time = xTaskGetTickCount();
    while(1)
    {
        bool status = sendReadCommand(0x0000, 0x000A, response, RESPONSE_SIZE);
        if(status)
        {
            parse_pzem_data(response, &pzem_data);
            float elapsed_time = (esp_timer_get_time() - start_time)/1000000.0f;
            printf("%.1f,%.1f,%.3f,%.1f,%.3f,%.1f,%.2f\n", elapsed_time, pzem_data.voltage, pzem_data.current, pzem_data.power, pzem_data.energy, pzem_data.frequency, pzem_data.pf);
            publish_pzem_data(&pzem_data);
        }
        else
        {
            ESP_LOGE(TAG, "Failed to Read PZEM-004T");
        }
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(POLL_INTERVAL_MS));
        //vTaskDelay(pdMS_TO_TICKS(POLL_INTERVAL_MS));
    }
}
