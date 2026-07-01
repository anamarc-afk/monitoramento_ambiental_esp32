#include <stdio.h>
#include <string.h>

#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "freertos/semphr.h"

#include "wifi.h"
#include "mqtt.h"

SemaphoreHandle_t wificonnectedSemaphore;
SemaphoreHandle_t mqttconnectedSemaphore;
MessageBufferHandle_t buffer_MQTT;

void wifiConnected(void *params)
{
    while (1)
    {
        if (xSemaphoreTake(wificonnectedSemaphore, portMAX_DELAY))
        {
            mqtt_start();
        }
    }
}

void comunicacao_broker(void *params)
{
    char msg[50];

    xSemaphoreTake(mqttconnectedSemaphore, portMAX_DELAY);

    while (1)
    {
        uint16_t temp = 20.0 + (uint16_t)(rand() % 10);
        sprintf(msg, "%d", temp);
        ESP_LOGI("ENVIO", "%s", msg);
        mqtt_publish("CEL080B/Sensores/TamanhoMedia", msg); // Trocar a letra da bancada para a letra da sua bancada

        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wificonnectedSemaphore = xSemaphoreCreateBinary();
    mqttconnectedSemaphore = xSemaphoreCreateBinary();

    buffer_MQTT = xMessageBufferCreate(100);

    wifi_start();

    xTaskCreate(wifiConnected, "Conexao MQTT", 4096, NULL, 2, NULL);
    xTaskCreate(comunicacao_broker, "Comunicacao com o Broker", 4096, NULL, 2, NULL);
}
