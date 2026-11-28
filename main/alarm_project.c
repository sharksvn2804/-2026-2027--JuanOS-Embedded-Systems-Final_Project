#include "esp_log.h"
#include "esp_timer.h"
#include "alarm_project.h"
#include "hardware.h"

/* LCDTask and OLEDTask share the I2C mutex in hardware.c. */

#define ALARM_MUTE_MS 30000
#define ACK_DEBOUNCE_MS 30

void TemperatureTask(void *parameter)
{
    (void)parameter;
    SensorData data = {0};
    data.sensor = SENSOR_TEMPERATURE;
    vTaskDelay(pdMS_TO_TICKS(1000)); // DHT power-up settling

    while (1) {
        data.valid = hardware_read_dht(&data.value, &data.humidity);
        // Thông báo rằng DHT bị lỗi:
        if (!data.valid) ESP_LOGW("TEMP", "DHT11 timeout/checksum error");
        data.time_ms = esp_timer_get_time() / 1000;

        if (xQueueSend(SensorDataQueue, &data, pdMS_TO_TICKS(20)) != pdPASS) {
            ESP_LOGW("TEMP", "SensorDataQueue day, bo mau DHT");
        }
        vTaskDelay(pdMS_TO_TICKS(2500));
    }
}

void GasSensorTask(void *parameter)
{
    (void)parameter;
    SensorData data = {0};
    data.sensor = SENSOR_GAS;

    while (1) {
        // Đọc cảm biến MQ2:
        int64_t now = esp_timer_get_time() / 1000;
        int raw = 0;
        bool read_ok = hardware_read_mq2(&raw);
        data.value = raw;
        data.valid = read_ok && (now - start_time_ms >= MQ2_WARMUP_MS);

        // Kiểm tra lỗi đọc ADC:
        if (!read_ok) ESP_LOGW("GAS", "ADC read error");
        data.time_ms = now;

        if (xQueueSend(SensorDataQueue, &data, pdMS_TO_TICKS(20)) != pdPASS) {
            ESP_LOGW("GAS", "SensorDataQueue day, bo mau MQ2");
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void MonitoringTask(void *parameter)
{
    (void)parameter;
    SensorData sensor;
    AlarmData data = {0};
    bool temperature_alarm = false;
    bool gas_alarm = false;
    bool temperature_valid = false;
    bool gas_valid = false;
    int64_t temperature_time = start_time_ms;
    int64_t gas_time = start_time_ms;
    int previous_state = STARTING;
    bool previous_sensors_ready = false;

    while (1) {
        // Chi MonitoringTask lay mau RA KHOI SensorDataQueue.
        if (xQueueReceive(SensorDataQueue, &sensor, pdMS_TO_TICKS(100)) == pdPASS) {
            if (sensor.sensor == SENSOR_TEMPERATURE) {
                temperature_valid = sensor.valid;
                temperature_time = sensor.time_ms;
                if (sensor.valid) {
                    data.temperature = sensor.value;
                    data.humidity = sensor.humidity;
                    if (!data.has_max_temperature || data.temperature > data.max_temperature) {
                        data.max_temperature = data.temperature;
                        data.has_max_temperature = true;
                    }
                    // Hai nguong tranh bat/tat lien tuc gan nguong.
                    if (data.temperature >= TEMP_ON) temperature_alarm = true;
                    else if (data.temperature <= TEMP_OFF) temperature_alarm = false;
                }
            } else if (sensor.sensor == SENSOR_GAS) {
                gas_valid = sensor.valid;
                gas_time = sensor.time_ms;
                if (sensor.valid) {
                    data.gas = (int)sensor.value;
                    if (!data.has_max_gas || data.gas > data.max_gas) {
                        data.max_gas = data.gas;
                        data.has_max_gas = true;
                    }
                    if (data.gas >= GAS_ON) gas_alarm = true;
                    else if (data.gas <= GAS_OFF) gas_alarm = false;
                }
            }
        }

        int64_t now = esp_timer_get_time() / 1000;
        data.temperature_valid = temperature_valid && (now - temperature_time <= 8000);
        data.gas_valid = gas_valid && (now - gas_time <= 2000);

        // Mau loi/qua han KHONG xoa canh bao da bat.
        // Uu tien hien canh bao nguy hiem; OLED van hien loi qua valid.
        if (temperature_alarm && gas_alarm) data.state = HIGH_BOTH;
        else if (temperature_alarm) data.state = HIGH_TEMP;
        else if (gas_alarm) data.state = HIGH_GAS;
        else if (!data.temperature_valid || !data.gas_valid) {
            if (now - start_time_ms < 5000 ||
                (data.temperature_valid && now - start_time_ms < MQ2_WARMUP_MS))
                data.state = STARTING;
            else data.state = SENSOR_ERROR;
        } else data.state = NORMAL;

        // Moi lan chuyen sang trang thai canh bao thi luu mot ban ghi.
        if (data.state != previous_state && data.state != NORMAL && data.state != STARTING) {
            for (int i = ALARM_HISTORY_SIZE - 1; i > 0; --i) {
                data.history[i] = data.history[i - 1];
            }
            data.history[0] = (AlarmEvent) {
                .state = data.state,
                .elapsed_s = (uint32_t)((now - start_time_ms) / 1000),
                .temperature = data.temperature,
                .gas = data.gas,
                .temperature_valid = data.temperature_valid,
                .gas_valid = data.gas_valid
            };
            ++data.alarm_count;
        }

        // Queue dai 1: ghi de bang BAN TONG HOP MOI NHAT.
        xQueueOverwrite(AlarmQueue, &data);

        // READY phan anh trang thai hien tai. Task doc de nguyen bit.
        bool sensors_ready = data.temperature_valid && data.gas_valid;
        if (sensors_ready != previous_sensors_ready) {
            if (sensors_ready) {
                xEventGroupSetBits(system_events, SENSORS_READY_BIT);
            } else {
                xEventGroupClearBits(system_events, SENSORS_READY_BIT);
            }
            previous_sensors_ready = sensors_ready;
        }

        // Lam moi hai man hinh khi trang thai thay doi.
        if (data.state != previous_state) {
            previous_state = data.state;
            xEventGroupSetBits(system_events, LCD_REFRESH_BIT | OLED_REFRESH_BIT);
        }
    }
}

void AlarmTask(void *parameter)
{
    (void)parameter;
    AlarmData data;
    bool led = false;
    bool buzzer = false;
    bool previous_led = false;
    bool previous_buzzer = false;
    int previous_state = -1;
    bool previous_sensors_ready = false;
    int64_t mute_until_ms = 0;
    bool ack_wait_release = false;
    int64_t ack_release_ms = -1;

    while (1) {
        // ACK thi thuc ngay, het 100 ms thi tu kiem tra queue va cap nhat canh bao.
        bool ack_pressed = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) > 0;
        int64_t now = esp_timer_get_time() / 1000;

        if (ack_pressed) {
            ack_wait_release = true;
            ack_release_ms = -1;
        }
        if (ack_wait_release) {
            if (gpio_get_level(ACK_BUTTON_GPIO) == 0) {
                ack_release_ms = -1;
            } else if (ack_release_ms < 0) {
                ack_release_ms = now;
            } else if (now - ack_release_ms >= ACK_DEBOUNCE_MS) {
                if (gpio_intr_enable(ACK_BUTTON_GPIO) == ESP_OK) {
                    ack_wait_release = false;
                }
            }
        }

        EventBits_t bits = xEventGroupWaitBits(
            system_events,
            SENSORS_READY_BIT,
            pdFALSE,  // Giữ nguyên bit sau khi đọc
            pdFALSE,  // Chỉ cần một bit được đặt
            0         // Kiểm tra ngay, không chờ
        );
        bool sensors_ready = (bits & SENSORS_READY_BIT) != 0;
        if (sensors_ready != previous_sensors_ready) {
            ESP_LOGI("SENSORS", "%s", sensors_ready ? "SENSORS READY" : "SENSORS NOT READY");
            previous_sensors_ready = sensors_ready;
        }

        if (xQueuePeek(AlarmQueue, &data, 0) == pdPASS) {
            bool high_temp = data.state == HIGH_TEMP || data.state == HIGH_BOTH;
            bool high_gas = data.state == HIGH_GAS || data.state == HIGH_BOTH;
            bool new_hazard =
                (high_temp && previous_state != HIGH_TEMP && previous_state != HIGH_BOTH) ||
                (high_gas && previous_state != HIGH_GAS && previous_state != HIGH_BOTH);

            // Neu co nguy co moi thi uu tien bao lai, ke ca khi ACK den cung luc.
            if ((!high_temp && !high_gas) || new_hazard || now >= mute_until_ms) {
                mute_until_ms = 0;
            }
            if (ack_pressed && (high_temp || high_gas) && !new_hazard && mute_until_ms == 0) {
                mute_until_ms = now + ALARM_MUTE_MS;
                ESP_LOGI("ALARM", "ACK: tat coi tam thoi 30 giay");
            }
            if (ack_pressed && (data.state == NORMAL || data.state == STARTING)) {
                xEventGroupSetBits(system_events, OLED_NEXT_PAGE_BIT);
            }

            led = false;
            buzzer = false;

            if (data.state == HIGH_TEMP || data.state == HIGH_GAS) {
                led = (now % 1000 < 500);
                buzzer = led;
            } else if (data.state == HIGH_BOTH) {
                led = (now % 400 < 200);
                buzzer = led;
            } else if (data.state == SENSOR_ERROR) {
                led = true;
                buzzer = (now % 3000 < 100);
            }

            if (mute_until_ms != 0) {
                buzzer = false;
            }

            if (data.state != previous_state) {
                ESP_LOGI("ALARM", "State=%d (0=NORMAL 1=TEMP 2=GAS 3=BOTH 4=ERROR 5=START)", data.state);
                previous_state = data.state;
            }
            if (led != previous_led || buzzer != previous_buzzer) {
                ESP_LOGI("ALARM", "LED=%d BUZZER=%d", led, buzzer);
                previous_led = led;
                previous_buzzer = buzzer;
            }
            hardware_alarm(led, buzzer);
        }
    }
}

void LCDTask(void *parameter)
{
    (void)parameter;
    AlarmData data;

    while (1) {
        xEventGroupWaitBits(system_events, LCD_REFRESH_BIT, pdTRUE, pdFALSE, portMAX_DELAY);

        if (xQueuePeek(AlarmQueue, &data, 0) == pdPASS) {
            hardware_display_lcd(&data);
        }
    }
}

void OLEDTask(void *parameter)
{
    (void)parameter;
    AlarmData data;
    OledPage page = OLED_PAGE_LIVE;

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(system_events, OLED_REFRESH_BIT | OLED_NEXT_PAGE_BIT, pdTRUE, pdFALSE, portMAX_DELAY);

        if (xQueuePeek(AlarmQueue, &data, 0) == pdPASS) {
            // Uu tien hien trang thai canh bao hoac loi cam bien.
            if (data.state != NORMAL && data.state != STARTING) {
                page = OLED_PAGE_LIVE;
            } else if ((bits & OLED_NEXT_PAGE_BIT) != 0) {
                page = page == OLED_PAGE_STATISTICS ? OLED_PAGE_LIVE : page + 1;
            }

            if (data.temperature_valid) {
                ESP_LOGI("OLED", "Temperature=%.1f C, Humidity=%.1f %%", data.temperature, data.humidity);
            } else {
                ESP_LOGI("OLED", "Temperature=--, Humidity=-- (DHT chua co du lieu/loi)");
            }
            if (data.gas_valid) ESP_LOGI("OLED", "MQ2=%d, State=%d", data.gas, data.state);
            else ESP_LOGI("OLED", "MQ2=-- (chua co du lieu/loi), State=%d", data.state);
            hardware_display_oled(&data, page);
        }
    }
}