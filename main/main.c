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
// #include "nvs_flash.h"
// #include "esp_netif.h"
// #include "esp_event.h"
// #include "esp_wifi.h"
// #include "mqtt_client.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

#include "dht11.h"

#define TAG "ENV_STATION"

#define TEMP_LIMIT_C 30.0f
#define HUMID_LIMIT_PERCENT 80.0f
#define LDR_DARK_LIMIT 1200
#define LDR_BRIGHT_LIMIT 3000

// ===== WIFI / MQTT DESATIVADOS POR ENQUANTO =====
// #define WIFI_SSID             "SEU_WIFI"
// #define WIFI_PASS             "SUA_SENHA"
// #define MQTT_BROKER_URI       "mqtt://broker.hivemq.com"
// #define MQTT_TOPIC            "/ana/estacao_ambiental"

#define DHT11_PIN GPIO_NUM_4
#define PIR_PIN GPIO_NUM_18
#define BUZZER_PIN GPIO_NUM_19
#define LED_R_PIN GPIO_NUM_25
#define LED_G_PIN GPIO_NUM_26
#define LED_B_PIN GPIO_NUM_27

#define LDR_ADC_UNIT ADC_UNIT_1
#define LDR_ADC_CHANNEL ADC_CHANNEL_6

// ===== EVENTOS DE WIFI/MQTT DESATIVADOS =====
// #define WIFI_CONNECTED_BIT    BIT0
// #define MQTT_CONNECTED_BIT    BIT1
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
// static esp_mqtt_client_handle_t g_mqtt_client = NULL;

static adc_oneshot_unit_handle_t g_adc_handle = NULL;

// =====================================================
// OLED - STUB
// =====================================================
static void oled_init_custom(void)
{
    ESP_LOGI(TAG, "OLED stub inicializado");
}

static void oled_clear_custom(void)
{
}

static void oled_print_4lines(const char *l1, const char *l2, const char *l3, const char *l4)
{
    ESP_LOGI("OLED", "%s", l1);
    ESP_LOGI("OLED", "%s", l2);
    ESP_LOGI("OLED", "%s", l3);
    ESP_LOGI("OLED", "%s", l4);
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
// WIFI / MQTT DESATIVADOS
// =====================================================
// static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
// {
// }
//
// static void mqtt_start(void)
// {
// }
//
// static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
// {
// }
//
// static void wifi_init(void)
// {
// }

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
        snprintf(l2, sizeof(l2), "Luz:%s (%d)", local.light_state, local.ldr_raw);
        snprintf(l3, sizeof(l3), "Presenca:%s", local.presence_raw ? "SIM" : "NAO");
        snprintf(l4, sizeof(l4), "Estado:%s", local.system_state);

        oled_clear_custom();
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
                rgb_set(255, 0, 0);
                buzzer_beep(250);
                vTaskDelay(pdMS_TO_TICKS(250));
            }
            else if (strcmp(local.system_state, "ALERTA") == 0)
            {
                rgb_set(255, 120, 0);
                buzzer_beep(80);
                vTaskDelay(pdMS_TO_TICKS(400));
            }
        }
        else
        {
            rgb_set(0, 255, 0);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
}

// =====================================================
// TASK MQTT DESATIVADA
// =====================================================
// static void task_mqtt_publish(void *pvParameters)
// {
// }

void app_main(void)
{
    g_env_mutex = xSemaphoreCreateMutex();
    g_event_group = xEventGroupCreate();

    configASSERT(g_env_mutex);
    configASSERT(g_event_group);

    DHT11_init(DHT11_PIN);

    pir_init();
    buzzer_init();
    rgb_init();
    ldr_adc_init();
    oled_init_custom();

    rgb_set(0, 0, 255); // boot

    // ===== WIFI / MQTT DESATIVADOS =====
    // wifi_init();
    // mqtt_start();

    xTaskCreate(task_sensors, "task_sensors", 4096, NULL, 5, NULL);
    xTaskCreate(task_display, "task_display", 4096, NULL, 3, NULL);
    xTaskCreate(task_alarm, "task_alarm", 3072, NULL, 3, NULL);

    // ===== TASK MQTT DESATIVADA =====
    // xTaskCreate(task_mqtt_publish, "task_mqtt_publish", 4096, NULL, 3, NULL);
}