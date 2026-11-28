#ifndef ALARM_PROJECT_H
#define ALARM_PROJECT_H

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#define TASK_COUNT  6
#define QUEUE_COUNT 2

#define LCD_REFRESH_BIT   (1U << 0)
#define OLED_REFRESH_BIT  (1U << 1)
#define SENSORS_READY_BIT (1U << 2)
#define OLED_NEXT_PAGE_BIT (1U << 3)

#define SENSOR_TEMPERATURE 1
#define SENSOR_GAS         2

#define NORMAL       0
#define HIGH_TEMP    1
#define HIGH_GAS     2
#define HIGH_BOTH    3
#define SENSOR_ERROR 4
#define STARTING     5

#define ALARM_HISTORY_SIZE 3

typedef enum {
    OLED_PAGE_LIVE,
    OLED_PAGE_HISTORY,
    OLED_PAGE_STATISTICS
} OledPage;

typedef struct {
    int sensor;
    float value;
    float humidity;
    bool valid;
    int64_t time_ms;
} SensorData;

typedef struct {
    int state;
    uint32_t elapsed_s;
    float temperature;
    int gas;
    bool temperature_valid;
    bool gas_valid;
} AlarmEvent;

typedef struct {
    float temperature;
    float humidity;
    int gas;
    bool temperature_valid;
    bool gas_valid;
    int state;
    bool has_max_temperature;
    bool has_max_gas;
    float max_temperature;
    int max_gas;
    uint32_t alarm_count;
    AlarmEvent history[ALARM_HISTORY_SIZE];
} AlarmData;

extern QueueHandle_t SensorDataQueue;
extern QueueHandle_t AlarmQueue;
extern TaskHandle_t alarm_task_handle;
extern EventGroupHandle_t system_events;
extern int64_t start_time_ms;

void TemperatureTask(void *parameter);
void GasSensorTask(void *parameter);
void MonitoringTask(void *parameter);
void AlarmTask(void *parameter);
void LCDTask(void *parameter);
void OLEDTask(void *parameter);

#endif
