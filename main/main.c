#include <stdlib.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/timers.h"
#include "alarm_project.h"
#include "hardware.h"

QueueHandle_t SensorDataQueue;
QueueHandle_t AlarmQueue;
SemaphoreHandle_t alarm_changed_sem;
EventGroupHandle_t system_events;
int64_t start_time_ms;

static void display_refresh_callback(TimerHandle_t timer)
{
    (void)timer;
    xEventGroupSetBits(system_events, LCD_REFRESH_BIT | OLED_REFRESH_BIT);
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

    alarm_changed_sem = xSemaphoreCreateBinary();
    system_events = xEventGroupCreate();

    if (alarm_changed_sem == NULL || system_events == NULL) {
        ESP_LOGE("MAIN", "Khong tao duoc semaphore hoac event group");
        abort();
    }

    start_time_ms = esp_timer_get_time() / 1000;
    AlarmData initial = {0};
    initial.state = STARTING;
    xQueueOverwrite(AlarmQueue, &initial);

    ESP_LOGI("MAIN", "HARDWARE: %d tasks, %d queues", TASK_COUNT, QUEUE_COUNT);

    // ESP-IDF tinh stack theo byte. Moi task tao bang xTaskCreate rieng le.
    if (xTaskCreate(TemperatureTask, "TemperatureTask", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao TemperatureTask");
        abort();
    }

    if (xTaskCreate(GasSensorTask, "GasSensorTask", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao GasSensorTask");
        abort();
    }

    if (xTaskCreate(MonitoringTask, "MonitoringTask", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao MonitoringTask");
        abort();
    }

    if (xTaskCreate(AlarmTask, "AlarmTask", 3072, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE("MAIN", "Loi tao AlarmTask");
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
        pdTRUE,  // Auto-reload
        NULL,
        display_refresh_callback
    );

    if (display_timer == NULL || xTimerStart(display_timer, 0) != pdPASS) {
        ESP_LOGE("MAIN", "Khong khoi dong duoc timer hien thi");
        abort();
    }

    ESP_LOGI("MAIN", "Da tao du %d task", TASK_COUNT);
}