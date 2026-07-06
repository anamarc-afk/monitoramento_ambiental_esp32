#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "mqtt_client.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

#include "dht11.h"
#include <ssd1306.h>
#define TAG "ENV_STATION"

#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"

#define OLED_SDA_PIN GPIO_NUM_21
#define OLED_SCL_PIN GPIO_NUM_22
#define OLED_I2C_ADDR 0x3C
#define I2C_BUS_PORT 0
#define OLED_PIXEL_CLOCK_HZ (400 * 1000)

#define TEMP_LIMIT_C 30.0f
#define HUMID_LIMIT_PERCENT 80.0f
#define LDR_DARK_LIMIT 1200
#define LDR_BRIGHT_LIMIT 3000
#define SIMULATE_PIR 1

#define OLED_SDA_PIN GPIO_NUM_21
#define OLED_SCL_PIN GPIO_NUM_22
#define OLED_RST_PIN GPIO_NUM_NC // ou um GPIO real, se o módulo tiver RST separado
#define OLED_I2C_ADDR 0x3C

// ===== WIFI / MQTT DESATIVADOS POR ENQUANTO =====
#define WIFI_SSID "Label Aulas"
#define WIFI_PASS ""
#define MQTT_BROKER_URI "test.mosquitto.org"
#define MQTT_TOPIC "esp32/BancadaG/ProjetoFinal"

#define DHT11_PIN GPIO_NUM_4
#define PIR_PIN GPIO_NUM_18
#define BUZZER_PIN GPIO_NUM_19
#define LED_R_PIN GPIO_NUM_25
#define LED_G_PIN GPIO_NUM_26
#define LED_B_PIN GPIO_NUM_27

#define LDR_ADC_UNIT ADC_UNIT_1
#define LDR_ADC_CHANNEL ADC_CHANNEL_6

//===== EVENTOS DE WIFI/MQTT =====
#define WIFI_CONNECTED_BIT BIT0
#define MQTT_CONNECTED_BIT BIT1
#define DATA_READY_BIT BIT2
#define ALARM_BIT BIT3

#define WINDOW_SIZE 10

typedef struct
{
    int temp_raw;
    int humid_raw;
    int ldr_raw;
    bool presence_raw;

    float temp_avg;
    float humid_avg;

    bool temp_alarm;
    bool humid_alarm;
    bool dark_env;

    char light_state[16];
    char system_state[16];
} env_data_t;

static env_data_t g_env = {0};
static SemaphoreHandle_t g_env_mutex = NULL;
static EventGroupHandle_t g_event_group = NULL;

// ===== MQTT DESATIVADO =====
static esp_mqtt_client_handle_t g_mqtt_client = NULL;
static adc_oneshot_unit_handle_t g_adc_handle = NULL;

// =====================================================
// DISPLAY - STUB

static esp_lcd_panel_handle_t g_oled_panel = NULL;
static i2c_master_bus_handle_t g_i2c_bus = NULL;

// =====================================================
// OLED SSD1306 I2C 128x64
// =====================================================
static void oled_init_custom(void)
{
    init_ssd1306();
    ESP_LOGI(TAG, "OLED SSD1306 inicializado");
}

static void oled_clear_custom(void)
{
    // Como a lib não expõe o handle global no header,
    // a forma mais simples é sobrescrever a tela com espaços.
    ssd1306_print_str(0, 0, "                ", false);
    ssd1306_print_str(0, 16, "                ", false);
    ssd1306_print_str(0, 32, "                ", false);
    ssd1306_print_str(0, 48, "                ", false);
    ssd1306_display();
    ESP_ERROR_CHECK(ssd1306_clear());
}

static void oled_print_4lines(const char *l1, const char *l2, const char *l3, const char *l4)
{
    char line1[17], line2[17], line3[17], line4[17];

    snprintf(line1, sizeof(line1), "%-16.16s", l1);
    snprintf(line2, sizeof(line2), "%-16.16s", l2);
    snprintf(line3, sizeof(line3), "%-16.16s", l3);
    snprintf(line4, sizeof(line4), "%-16.16s", l4);

    oled_clear_custom();

    ssd1306_print_str(0, 0, line1, false);
    ssd1306_print_str(0, 16, line2, false);
    ssd1306_print_str(0, 32, line3, false);
    ssd1306_print_str(0, 48, line4, false);

    ssd1306_display();

    ESP_LOGI("OLED", "%s", line1);
    ESP_LOGI("OLED", "%s", line2);
    ESP_LOGI("OLED", "%s", line3);
    ESP_LOGI("OLED", "%s", line4);
}

// =====================================================
// LED RGB
// =====================================================
static void rgb_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_r = {
        .gpio_num = LED_R_PIN,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0};

    ledc_channel_config_t ch_g = ch_r;
    ledc_channel_config_t ch_b = ch_r;

    ch_g.gpio_num = LED_G_PIN;
    ch_g.channel = LEDC_CHANNEL_1;

    ch_b.gpio_num = LED_B_PIN;
    ch_b.channel = LEDC_CHANNEL_2;

    ESP_ERROR_CHECK(ledc_channel_config(&ch_r));
    ESP_ERROR_CHECK(ledc_channel_config(&ch_g));
    ESP_ERROR_CHECK(ledc_channel_config(&ch_b));
}

static void rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, r));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0));

    ESP_ERROR_CHECK(ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_1, g));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_1));

    ESP_ERROR_CHECK(ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_2, b));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_2));
}

// =====================================================
// BUZZER
// =====================================================
static void buzzer_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BUZZER_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    gpio_set_level(BUZZER_PIN, 0);
}

static void buzzer_beep(uint32_t time_ms)
{
    gpio_set_level(BUZZER_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(time_ms));
    gpio_set_level(BUZZER_PIN, 0);
}

// =====================================================
// PIR
// =====================================================
static void pir_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIR_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&io_conf));
}

// =====================================================
// LDR ADC
// =====================================================
static void ldr_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t adc_cfg = {
        .unit_id = LDR_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_cfg, &g_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(g_adc_handle, LDR_ADC_CHANNEL, &chan_cfg));
}

static int ldr_read(void)
{
    int raw = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(g_adc_handle, LDR_ADC_CHANNEL, &raw));
    return raw;
}

// =====================================================
// WIFI / MQTT
// =====================================================

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;
    (void)event_data;

    ESP_LOGI(TAG, "MQTT event_id=%ld", (long)event_id);

    switch (event_id)
    {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT conectado");
        xEventGroupSetBits(g_event_group, MQTT_CONNECTED_BIT);
        break;

    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT desconectado");
        xEventGroupClearBits(g_event_group, MQTT_CONNECTED_BIT);
        break;

    default:
        break;
    }
}
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;

    ESP_LOGI(TAG, "WIFI/IP event_base=%s event_id=%ld", event_base, (long)event_id);

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        ESP_LOGI(TAG, "Wi-Fi iniciado, tentando conectar...");
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        ESP_LOGW(TAG, "Wi-Fi desconectado, reconectando...");
        xEventGroupClearBits(g_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Wi-Fi conectado, IP obtido: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(g_event_group, WIFI_CONNECTED_BIT);
    }
}

static void mqtt_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.hostname = MQTT_BROKER_URI,
        .broker.address.port = 1883,
        .broker.address.transport = MQTT_TRANSPORT_OVER_TCP,
    };

    g_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(g_mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(g_mqtt_client));
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password) - 1);

    wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}
// =====================================================
// LÓGICA DE ESTADO
// =====================================================
static void classify_light(int ldr, char *out, size_t len)
{
    if (ldr < LDR_DARK_LIMIT)
        snprintf(out, len, "ESCURO");
    else if (ldr < LDR_BRIGHT_LIMIT)
        snprintf(out, len, "NORMAL");
    else
        snprintf(out, len, "CLARO");
}

static void update_system_state(env_data_t *data)
{
    data->temp_alarm = (data->temp_avg > TEMP_LIMIT_C);
    data->humid_alarm = (data->humid_avg > HUMID_LIMIT_PERCENT);
    data->dark_env = (data->ldr_raw < LDR_DARK_LIMIT);

    classify_light(data->ldr_raw, data->light_state, sizeof(data->light_state));

    if (data->temp_alarm || data->humid_alarm)
    {
        snprintf(data->system_state, sizeof(data->system_state), "CRITICO");
    }
    else if (data->presence_raw && data->dark_env)
    {
        snprintf(data->system_state, sizeof(data->system_state), "ALERTA");
    }
    else
    {
        snprintf(data->system_state, sizeof(data->system_state), "NORMAL");
    }
}

// =====================================================
// TASK SENSOR
// =====================================================
static void task_sensors(void *pvParameters)
{
    int temp_window[WINDOW_SIZE] = {0};
    int humid_window[WINDOW_SIZE] = {0};
    int idx = 0;
    int count = 0;

    while (1)
    {
        struct dht11_reading dht = DHT11_read();
        int ldr_value = ldr_read();
        bool presence = gpio_get_level(PIR_PIN);

        if (dht.status == DHT11_OK)
        {
            temp_window[idx] = dht.temperature;
            humid_window[idx] = dht.humidity;
            idx = (idx + 1) % WINDOW_SIZE;

            if (count < WINDOW_SIZE)
                count++;

            long sum_t = 0;
            long sum_h = 0;

            for (int i = 0; i < count; i++)
            {
                sum_t += temp_window[i];
                sum_h += humid_window[i];
            }

            xSemaphoreTake(g_env_mutex, portMAX_DELAY);

            g_env.temp_raw = dht.temperature;
            g_env.humid_raw = dht.humidity;
            g_env.ldr_raw = ldr_value;
            g_env.presence_raw = presence;
            g_env.temp_avg = (float)sum_t / count;
            g_env.humid_avg = (float)sum_h / count;

            update_system_state(&g_env);

            bool alarm = (strcmp(g_env.system_state, "CRITICO") == 0) ||
                         (strcmp(g_env.system_state, "ALERTA") == 0);

            xSemaphoreGive(g_env_mutex);

            xEventGroupSetBits(g_event_group, DATA_READY_BIT);

            if (alarm)
                xEventGroupSetBits(g_event_group, ALARM_BIT);
            else
                xEventGroupClearBits(g_event_group, ALARM_BIT);

            ESP_LOGI(TAG,
                     "Temp=%dC Hum=%d%% LDR=%d PIR=%d | AvgT=%.1f AvgH=%.1f | Luz=%s Estado=%s",
                     dht.temperature,
                     dht.humidity,
                     ldr_value,
                     presence,
                     g_env.temp_avg,
                     g_env.humid_avg,
                     g_env.light_state,
                     g_env.system_state);
        }
        else
        {
            ESP_LOGW(TAG, "Falha ao ler DHT11");
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// =====================================================
// TASK DISPLAY
// =====================================================
static void task_display(void *pvParameters)
{
    char l1[32], l2[32], l3[32], l4[32];
    env_data_t local;

    while (1)
    {
        xEventGroupWaitBits(g_event_group, DATA_READY_BIT, pdTRUE, pdFALSE, portMAX_DELAY);

        xSemaphoreTake(g_env_mutex, portMAX_DELAY);
        local = g_env;
        xSemaphoreGive(g_env_mutex);

        snprintf(l1, sizeof(l1), "T:%.1fC U:%.1f%%", local.temp_avg, local.humid_avg);
        snprintf(l2, sizeof(l2), "L:%s %d", local.light_state, local.ldr_raw);
        snprintf(l3, sizeof(l3), "PIR:%s", local.presence_raw ? "S" : "N");
        snprintf(l4, sizeof(l4), "ST:%s", local.system_state);

        oled_print_4lines(l1, l2, l3, l4);
    }
}

// =====================================================
// TASK ALARME
// =====================================================
static void task_alarm(void *pvParameters)
{
    env_data_t local;

    while (1)
    {
        EventBits_t bits = xEventGroupGetBits(g_event_group);

        xSemaphoreTake(g_env_mutex, portMAX_DELAY);
        local = g_env;
        xSemaphoreGive(g_env_mutex);

        if (bits & ALARM_BIT)
        {
            if (strcmp(local.system_state, "CRITICO") == 0)
            {
                rgb_set(0, 255, 255);
                buzzer_beep(250);
                vTaskDelay(pdMS_TO_TICKS(250));
            }
            else if (strcmp(local.system_state, "ALERTA") == 0)
            {
                rgb_set(0, 70, 255);
                buzzer_beep(80);
                vTaskDelay(pdMS_TO_TICKS(400));
            }
        }
        else
        {
            rgb_set(255, 0, 255);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}

// =====================================================
// TASK MQTT
// =================I====================================
static void task_mqtt_publish(void *pvParameters)
{
    char payload[256];
    env_data_t local;

    while (1)
    {
        EventBits_t bits = xEventGroupGetBits(g_event_group);

        if ((bits & WIFI_CONNECTED_BIT) && (bits & MQTT_CONNECTED_BIT))
        {
            xSemaphoreTake(g_env_mutex, portMAX_DELAY);
            local = g_env;
            xSemaphoreGive(g_env_mutex);

            snprintf(payload, sizeof(payload),
                     "{\"temperatura\":%.1f,"
                     "\"umidade\":%.1f,"
                     "\"luminosidade\":%d,"
                     "\"luz\":\"%s\","
                     "\"presenca\":%s,"
                     "\"estado\":\"%s\"}",
                     local.temp_avg,
                     local.humid_avg,
                     local.ldr_raw,
                     local.light_state,
                     local.presence_raw ? "true" : "false",
                     local.system_state);

            int msg_id = esp_mqtt_client_publish(g_mqtt_client,
                                                 MQTT_TOPIC,
                                                 payload,
                                                 0,
                                                 1,
                                                 0);

            ESP_LOGI(TAG, "MQTT publicado, msg_id=%d, payload=%s", msg_id, payload);
        }
        else
        {
            ESP_LOGW(TAG, "MQTT nao conectado ou Wi-Fi indisponivel");
        }

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void app_main(void)
{
    g_env_mutex = xSemaphoreCreateMutex();
    g_event_group = xEventGroupCreate();

    configASSERT(g_env_mutex);
    configASSERT(g_event_group);

    DHT11_init(DHT11_PIN);

    oled_init_custom();
    oled_clear_custom();

    pir_init();
    buzzer_init();
    rgb_init();
    ldr_adc_init();

    rgb_set(0, 0, 255); // boot

    // ===== WIFI / MQTT =====
    wifi_init();
    mqtt_start();

    xTaskCreate(task_sensors, "task_sensors", 4096, NULL, 5, NULL);
    xTaskCreate(task_display, "task_display", 4096, NULL, 3, NULL);
    xTaskCreate(task_alarm, "task_alarm", 3072, NULL, 3, NULL);

    // ===== TASK MQTT =====
    xTaskCreate(task_mqtt_publish, "task_mqtt_publish", 4096, NULL, 3, NULL);
}