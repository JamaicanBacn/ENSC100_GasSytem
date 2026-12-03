#include "display.h"
#include <stdio.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lcd.h"
#include "servo.h"

typedef struct {
    int position;
    const char *stop_label;
    int remembered;  // -1 hides the saved command.
} display_state_t;

static QueueHandle_t display_queue;

static void draw_display(int position, const char *stop_label, int remembered)
{
    char line[32];
    snprintf(line, sizeof(line), "Servo: %3d deg", servo_angle(position));
    lcd_write_line(0, line);
    if (stop_label) {
        lcd_write_line(1, stop_label);
    } else if (remembered >= 0) {
        snprintf(line, sizeof(line), "Saved: %3d deg", servo_angle(remembered));
        lcd_write_line(1, line);
    } else {
        lcd_write_line(1, position == 0 ? "ZERO - COMMAND" : "NORMAL - SET");
    }
}

void display_update(int position, const char *stop_label, int remembered)
{
    if (display_queue != NULL) {
        display_state_t state = { .position = position, .stop_label = stop_label,
                                  .remembered = remembered };
        xQueueOverwrite(display_queue, &state);
    }
}

static void lcd_task(void *arg)
{
    (void)arg;
    ESP_LOGI("lcd", "Initializing LCD on RS=19 E=21 D4-D7=22,23,25,26");
    esp_err_t result = lcd_init();
    if (result != ESP_OK) {
        ESP_LOGE("lcd", "LCD GPIO init failed: %s; motor control remains active",
                 esp_err_to_name(result));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI("lcd", "LCD init sequence sent (not a hardware acknowledgement)");
    display_state_t state = { .remembered = -1 };
    for (;;) {
        // Refresh periodically even when the knob is idle.
        xQueueReceive(display_queue, &state, pdMS_TO_TICKS(1000));
        draw_display(state.position, state.stop_label, state.remembered);
    }
}

void display_start(int position, const char *stop_label, int remembered)
{
    // A one-item mailbox keeps LCD writes off the control loop.
    display_queue = xQueueCreate(1, sizeof(display_state_t));
    if (display_queue == NULL) {
        ESP_LOGE("lcd", "Could not allocate display queue");
        return;
    }

    display_update(position, stop_label, remembered);
    if (xTaskCreate(lcd_task, "lcd", 3072, NULL, 1, NULL) != pdPASS) {
        ESP_LOGE("lcd", "Could not start display task");
        vQueueDelete(display_queue);
        display_queue = NULL;
    }
}
