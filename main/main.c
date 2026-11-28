#include <stdlib.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

#include "alarm_project.h"
#include "hardware.h"

QueueHandle_t SensorDataQueue;
QueueHandle_t AlarmQueue;
TaskHandle_t alarm_task_handle;
EventGroupHandle_t system_events;
int64_t start_time_ms;

static void display_refresh_callback(TimerHandle_t timer)
{
    (void)timer;
    xEventGroupSetBits(system_events, LCD_REFRESH_BIT | OLED_REFRESH_BIT);
}

static void ack_button_isr(void *parameter)
{
    (void)parameter;
    BaseType_t higher_priority_task_woken = pdFALSE;

    // Khoa ngat den khi AlarmTask thay nut da nha on dinh.
    gpio_intr_disable(ACK_BUTTON_GPIO);
    vTaskNotifyGiveFromISR(alarm_task_handle, &higher_priority_task_woken);
    if (higher_priority_task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(hardware_init());

    SensorDataQueue = xQueueCreate(16, sizeof(SensorData));
    AlarmQueue = xQueueCreate(1, sizeof(AlarmData));

    if (SensorDataQueue == NULL || AlarmQueue == NULL) {
        ESP_LOGE("MAIN", "Khong tao duoc queue");
        abort();
    }

    system_events = xEventGroupCreate();

    if (system_events == NULL) {
        ESP_LOGE("MAIN", "Khong tao duoc event group");
        abort();
    }

    start_time_ms = esp_timer_get_time() / 1000;
    AlarmData initial = {0};
    initial.state = STARTING;
    xQueueOverwrite(AlarmQueue, &initial);

    ESP_LOGI("MAIN", "HARDWARE: %d tasks, %d queues", TASK_COUNT, QUEUE_COUNT);

    if (xTaskCreate(TemperatureTask, "TemperatureTask", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao TemperatureTask");
        abort();
    }

    if (xTaskCreate(GasSensorTask, "GasSensorTask", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao GasSensorTask");
        abort();
    }

    // Lay handle cho ISR cua nut ACK truoc khi bat ngat.
    if (xTaskCreate(AlarmTask, "AlarmTask", 3072, NULL, 5, &alarm_task_handle) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao AlarmTask");
        abort();
    }

    if (xTaskCreate(MonitoringTask, "MonitoringTask", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao MonitoringTask");
        abort();
    }

    if (xTaskCreate(LCDTask, "LCDTask", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao LCDTask");
        abort();
    }

    if (xTaskCreate(OLEDTask, "OLEDTask", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao OLEDTask");
        abort();
    }

    TimerHandle_t display_timer = xTimerCreate(
        "DisplayRefresh",
        pdMS_TO_TICKS(500),
        pdTRUE,
        NULL,
        display_refresh_callback // Timer service callback
    );

    if (display_timer == NULL || xTimerStart(display_timer, 0) != pdPASS) {
        ESP_LOGE("MAIN", "Khong khoi dong duoc timer hien thi");
        abort();
    }

    // Cau hinh va bat ngat sau khi da co alarm_task_handle.
    const gpio_config_t ack_button_config = {
        .pin_bit_mask = 1ULL << ACK_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&ack_button_config));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ACK_BUTTON_GPIO, ack_button_isr, NULL));
    ESP_ERROR_CHECK(gpio_intr_disable(ACK_BUTTON_GPIO));
    ESP_ERROR_CHECK(gpio_set_intr_type(ACK_BUTTON_GPIO, GPIO_INTR_NEGEDGE));
    ESP_ERROR_CHECK(gpio_intr_enable(ACK_BUTTON_GPIO));

    ESP_LOGI("MAIN", "Da tao du %d task", TASK_COUNT);
}
