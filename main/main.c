#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// TinyUSB 核心與 HID/CDC API
#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"
#include "class/hid/hid_device.h"

#define LCD_PIN_BL      7
#define BOOT_PIN        0

#undef LINE_MAX
#define LINE_MAX      128
#define HEARTBEAT_MS 1000

static const char *TAG = "macro_terminal";
static QueueHandle_t line_queue;

typedef struct {
    bool connected;
    bool armed;
} dashboard_t;

static dashboard_t ui = {
    .connected = false,
    .armed = false, // 預設鎖定
};

static int64_t last_rx_us = 0;
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;

// --- 簡易字元轉 HID 鍵碼 (僅支援英數字與空白) ---
#define CHAR_TO_HID(c) ((c) >= 'a' && (c) <= 'z' ? HID_KEY_A + ((c) - 'a') : \
                        (c) >= 'A' && (c) <= 'Z' ? HID_KEY_A + ((c) - 'A') : \
                        (c) >= '1' && (c) <= '9' ? HID_KEY_1 + ((c) - '1') : \
                        (c) == '0' ? HID_KEY_0 : \
                        (c) == ' ' ? HID_KEY_SPACE : 0)

// --- 執行真正的硬體動作 ---
static void execute_macro_command(const char *cmd) {
    char key, extra;
    int x, y, ms;
    uint8_t keycode[6] = {0};

    if (sscanf(cmd, "KD:%c%c", &key, &extra) == 1) {
        keycode[0] = CHAR_TO_HID(key);
        tud_hid_keyboard_report(0, 0, keycode);
    } else if (sscanf(cmd, "KU:%c%c", &key, &extra) == 1) {
        tud_hid_keyboard_report(0, 0, NULL);
    } else if (sscanf(cmd, "TAP:%c%c", &key, &extra) == 1) {
        keycode[0] = CHAR_TO_HID(key);
        tud_hid_keyboard_report(0, 0, keycode);
        vTaskDelay(pdMS_TO_TICKS(30)); // 模擬人類按壓
        tud_hid_keyboard_report(0, 0, NULL);
    } else if (sscanf(cmd, "MM:%d,%d%c", &x, &y, &extra) == 2) {
        tud_hid_mouse_report(0, 0, (int8_t)x, (int8_t)y, 0, 0);
    } else if (strcmp(cmd, "MC:L") == 0) {
        tud_hid_mouse_report(0, MOUSE_BUTTON_LEFT, 0, 0, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(30));
        tud_hid_mouse_report(0, 0, 0, 0, 0, 0);
    } else if (sscanf(cmd, "DLY:%d%c", &ms, &extra) == 1 && ms >= 0) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    } else if (strcmp(cmd, "RELEASE_ALL") == 0) {
        tud_hid_keyboard_report(0, 0, NULL);
        tud_hid_mouse_report(0, 0, 0, 0, 0, 0);
    } else {
        ESP_LOGW(TAG, "無效指令: %s", cmd);
    }
}

// --- CDC 通訊接收回呼函數 ---
static void cdc_rx_cb(int itf, cdcacm_event_t *event) {
    uint8_t buf[64];
    size_t n = 0;
    if (tinyusb_cdcacm_read(itf, buf, sizeof(buf), &n) != ESP_OK) return;

    static char line[LINE_MAX];
    static size_t used = 0;

    portENTER_CRITICAL(&state_lock);
    ui.connected = true;
    last_rx_us = esp_timer_get_time();
    portEXIT_CRITICAL(&state_lock);

    for (size_t i = 0; i < n; ++i) {
        char c = (char)buf[i];
        if (c == '\r') continue;
        if (c == '|' || c == '\n') { // 支援 "|" 作為批次指令分隔符號
            if (used > 0) {
                line[used] = '\0';
                xQueueSend(line_queue, line, 0);
                used = 0;
            }
        } else if (used < sizeof(line) - 1) {
            line[used++] = c;
        }
    }
}

// --- 指令處理任務 (直譯器) ---
static void command_task(void *arg) {
    char cmd[LINE_MAX];
    while (true) {
        if (xQueueReceive(line_queue, cmd, portMAX_DELAY) == pdTRUE) {
            bool armed;
            portENTER_CRITICAL(&state_lock);
            armed = ui.armed;
            portEXIT_CRITICAL(&state_lock);

            if (armed || strcmp(cmd, "RELEASE_ALL") == 0) {
                execute_macro_command(cmd);
            } else {
                ESP_LOGW(TAG, "[LOCKED] 拒絕執行: %s", cmd);
            }
        }
    }
}

// --- 看門狗與安全任務 ---
static void safety_task(void *arg) {
    bool timed_out = false;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(50));
        int64_t now = esp_timer_get_time();
        bool expired = false;

        portENTER_CRITICAL(&state_lock);
        if (ui.armed && last_rx_us > 0 && (now - last_rx_us) > HEARTBEAT_MS * 1000LL) {
            ui.armed = false; // 逾時強制上鎖
            expired = true;
        }
        portEXIT_CRITICAL(&state_lock);

        if (expired && !timed_out) {
            ESP_LOGW(TAG, "[看門狗] 逾時斷線！強制釋放按鍵！");
            execute_macro_command("RELEASE_ALL");
            timed_out = true;
        } else if (!expired) {
            timed_out = false;
        }
    }
}

// --- BOOT 按鍵中斷 (切換 ARMED / LOCKED) ---
static void IRAM_ATTR boot_isr(void *arg) {
    static TickType_t last_tick = 0;
    TickType_t now = xTaskGetTickCountFromISR();
    if (now - last_tick < pdMS_TO_TICKS(200)) return; // 簡易防彈跳
    last_tick = now;

    portENTER_CRITICAL_ISR(&state_lock);
    ui.armed = !ui.armed;
    portEXIT_CRITICAL_ISR(&state_lock);

    // 如果切換回鎖定，要求安全任務釋放按鍵
    if (!ui.armed) {
        BaseType_t higher_woken = pdFALSE;
        char cmd[] = "RELEASE_ALL";
        xQueueSendFromISR(line_queue, cmd, &higher_woken);
        if (higher_woken) portYIELD_FROM_ISR();
    }
}

// --- LCD 關閉初始化：僅維持背光關閉 ---
static void init_lcd(void) {
    gpio_config_t bl = { .pin_bit_mask = 1ULL << LCD_PIN_BL, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bl);
    gpio_set_level(LCD_PIN_BL, 0);
}

void app_main(void) {
    line_queue = xQueueCreate(16, LINE_MAX);
    init_lcd();

    // 啟動 TinyUSB (同時掛載 CDC 和 HID)
    tinyusb_config_t tusb_cfg = { 0 }; 
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

    tinyusb_config_cdcacm_t cdc_cfg = {
        .usb_dev = TINYUSB_USBDEV_0,
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = cdc_rx_cb,
    };
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&cdc_cfg));

    // 設定 BOOT 按鍵中斷
    gpio_config_t boot = {
        .pin_bit_mask = 1ULL << BOOT_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&boot);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BOOT_PIN, boot_isr, NULL);

    xTaskCreate(command_task, "command", 4096, NULL, 5, NULL);
    xTaskCreate(safety_task, "safety", 3072, NULL, 5, NULL);

    ESP_LOGI(TAG, "自動化巨集終端啟動完成！");
}
