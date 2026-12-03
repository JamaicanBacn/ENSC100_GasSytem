#include "display.h"
#include <stdio.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lcd.h"
#include "position.h"
#include "servo.h"

typedef struct {
    int position;
    const char *status_label;
    int remembered;  // -1 hides the saved command.
} display_state_t;

static QueueHandle_t display_queue;

static void format_position(char *line, size_t size, const char *label, int position)
{
    int angle = servo_angle(position);
    if (angle >= 0) {
        snprintf(line, size, "%s:~%3d deg", label, angle);
    } else {
        int percent = position * 100 / ENCODER_DETENTS_PER_REV;
        snprintf(line, size, "%s: %3d%% cmd", label, percent);
    }
}

static void draw_display(int position, const char *status_label, int remembered)
{
    char line[32];
    format_position(line, sizeof(line), "Servo", position);
    lcd_write_line(0, line);
    if (status_label) {
        lcd_write_line(1, status_label);
    } else if (remembered >= 0) {
        format_position(line, sizeof(line), "Saved", remembered);
        lcd_write_line(1, line);
    } else {
        lcd_write_line(1, position == 0 ? "ZERO - COMMAND" : "NORMAL - SET");
    }
}

void display_update(int position, const char *status_label, int remembered)
{
    if (display_queue != NULL) {
        display_state_t state = { .position = position, .status_label = status_label,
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
        draw_display(state.position, state.status_label, state.remembered);
    }
}

void display_start(int position, const char *status_label, int remembered)
{
    // A one-item mailbox keeps LCD writes off the control loop.
    display_queue = xQueueCreate(1, sizeof(display_state_t));
    if (display_queue == NULL) {
        ESP_LOGE("lcd", "Could not allocate display queue");
        return;
    }

    display_update(position, status_label, remembered);
    if (xTaskCreate(lcd_task, "lcd", 3072, NULL, 1, NULL) != pdPASS) {
        ESP_LOGE("lcd", "Could not start display task");
        vQueueDelete(display_queue);
        display_queue = NULL;
    }
}
