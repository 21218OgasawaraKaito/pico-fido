// SPDX-License-Identifier: AGPL-3.0-or-later
#include <stdatomic.h>
#include "picokeys.h"
#include "button.h"
#include "led/led.h"
#include "pico_time.h"
#include "signal.h"
#include "tusb.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "presence.h"

#define UP_TIMEOUT_MS 30000u
#define RESULT_MS 1200u

extern void execute_tasks(void);

int (*button_pressed_cb)(uint8_t) = NULL;
volatile uint32_t button_pressed_duration = 0;
volatile bool cancel_button = false;
volatile bool force_button_wait = true;
bool touch_accept_button = false;

static atomic_bool pending;
static atomic_uint mode = MODE_NOT_MOUNTED;
static i2c_master_dev_handle_t touch;
static lv_display_t *display;
static lv_obj_t *status_label, *approve, *reject;
static uint32_t result_started;
static bool showing_result;
static uint32_t shown_mode = UINT32_MAX;

static lv_obj_t *make_choice(lv_obj_t *screen, int x, uint32_t color,
                             const char *text) {
    lv_obj_t *obj = lv_obj_create(screen);
    lv_obj_set_pos(obj, x, 140);
    lv_obj_set_size(obj, 140, 80);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(obj, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(obj, 0, 0);
    lv_obj_t *label = lv_label_create(obj);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_center(label);
    return obj;
}

static bool show_status(const char *text, bool prompt) {
    if (!lvgl_port_lock(100)) {
        return false;
    }
    lv_label_set_text(status_label, text);
    if (prompt) {
        lv_obj_remove_flag(approve, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(reject, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(approve, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reject, LV_OBJ_FLAG_HIDDEN);
    }
    lv_refr_now(display);
    lvgl_port_unlock();
    return true;
}

static esp_err_t ui_init(void) {
    esp_err_t err;
    if ((err = bsp_i2c_init()) != ESP_OK ||
        (err = bsp_feature_enable(BSP_FEATURE_USB, false)) != ESP_OK) {
        return err;
    }
    const bsp_display_config_t panel_config = {
        .max_transfer_sz = 320 * 20 * sizeof(uint16_t),
    };
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
    if ((err = bsp_display_new(&panel_config, &panel, &io)) != ESP_OK ||
        (err = esp_lcd_panel_disp_on_off(panel, true)) != ESP_OK ||
        (err = bsp_feature_enable(BSP_FEATURE_TOUCH, true)) != ESP_OK) {
        return err;
    }
    // Read FT6336U directly so I2C errors cannot be treated as touch release.
    const i2c_device_config_t touch_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x38,
        .scl_speed_hz = 100000,
    };
    if ((err = i2c_master_bus_add_device(bsp_i2c_get_handle(), &touch_config, &touch)) != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    const uint8_t work_mode[] = {0x00, 0x00};
    if ((err = i2c_master_transmit(touch, work_mode, sizeof(work_mode), 100)) != ESP_OK) {
        return err;
    }
    const lvgl_port_cfg_t port_config = ESP_LVGL_PORT_INIT_CONFIG();
    if ((err = lvgl_port_init(&port_config)) != ESP_OK) {
        return err;
    }
    const lvgl_port_display_cfg_t disp_config = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = 320 * 20,
        .double_buffer = false,
        .hres = 320,
        .vres = 240,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {.buff_dma = true, .swap_bytes = true},
    };
    display = lvgl_port_add_disp(&disp_config);
    if (display == NULL || !lvgl_port_lock(1000)) {
        return ESP_FAIL;
    }
    lv_obj_t *screen = lv_display_get_screen_active(display);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x111827), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_t *title = lv_label_create(screen);
    lv_label_set_text(title, "Pico FIDO");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 20);
    status_label = lv_label_create(screen);
    lv_obj_set_width(status_label, 300);
    lv_obj_set_style_text_align(status_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(status_label, lv_color_white(), 0);
    lv_obj_align(status_label, LV_ALIGN_TOP_MID, 0, 75);
    reject = make_choice(screen, 10, 0x993333, "Reject");
    approve = make_choice(screen, 170, 0x236b48, "Approve");
    lvgl_port_unlock();
    if (!show_status("Connect USB", false)) {
        return ESP_FAIL;
    }
    return bsp_display_brightness_set(70);
}

static touch_sample_t read_touch(void) {
    const uint8_t reg = 0x02;
    uint8_t data[5];
    if (i2c_master_transmit_receive(touch, &reg, 1, data, sizeof(data), 50) != ESP_OK) {
        return TOUCH_ERROR;
    }
    unsigned count = data[0] & 0x0f;
    if (count == 0) {
        return TOUCH_NONE;
    }
    if (count != 1 || (data[1] >> 6) == 3 || (data[1] >> 6) == 1) {
        return TOUCH_OTHER;
    }
    unsigned x = ((data[1] & 0x0f) << 8) | data[2];
    unsigned y = ((data[3] & 0x0f) << 8) | data[4];
    return presence_region(x, y);
}

bool is_req_button_pending(void) {
    return atomic_load(&pending);
}

int button_wait(void) {
    if (atomic_exchange(&pending, true)) {
        return 2;
    }
    cancel_button = false;
    uint32_t previous_mode = led_get_mode();
    led_set_mode(MODE_BUTTON);
    presence_state_t state = WAIT_RELEASE;
    uint32_t start = board_millis();
    int ret = 2;
    signal_user_presence_request_data_t event = {.timeout = UP_TIMEOUT_MS / 1000};
    signal_emit_param(SIGNAL_USER_PRESENCE_REQUEST, &event);
    if (show_status("Confirm user presence", true)) {
        for (;;) {
            execute_tasks();
            if (cancel_button || !tud_mounted()) {
                break;
            }
            if ((uint32_t)(board_millis() - start) >= UP_TIMEOUT_MS) {
                ret = 1;
                break;
            }
            presence_result_t result = presence_step(&state, read_touch());
            if (cancel_button || !tud_mounted()) {
                break;
            }
            if ((uint32_t)(board_millis() - start) >= UP_TIMEOUT_MS) {
                ret = 1;
                break;
            }
            if (result != PRESENCE_PENDING) {
                ret = result == PRESENCE_APPROVED ? 0 : 2;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);
        }
    }
    led_set_mode(previous_mode);
    if (!show_status(ret == 0 ? "Touch approved" :
                     ret == 1 ? "Timed out" : "Request denied", false)) {
        ret = 2;
    }
    showing_result = true;
    result_started = board_millis();
    shown_mode = UINT32_MAX;
    atomic_store(&pending, false);
    signal_emit(ret == 0 ? SIGNAL_USER_PRESENCE_COMPLETED :
                ret == 1 ? SIGNAL_USER_PRESENCE_TIMEOUT : SIGNAL_USER_PRESENCE_CANCELLED);
    return ret;
}

// No idle touch shortcuts or OTP keyboard gestures on this FIDO-only board.
void button_task(void) {}

void led_init(void) {
    ESP_ERROR_CHECK(ui_init());
}

void led_set_mode(uint32_t next) {
    atomic_store(&mode, next);
}

uint32_t led_get_mode(void) {
    return atomic_load(&mode);
}

void led_blinking_task(void) {
    if (is_req_button_pending()) {
        return;
    }
    if (showing_result && (uint32_t)(board_millis() - result_started) < RESULT_MS) {
        return;
    }
    showing_result = false;
    uint32_t current = led_get_mode();
    if (current == shown_mode) {
        return;
    }
    const char *text = current == MODE_MOUNTED ? "Ready" :
                       current == MODE_PROCESSING ? "Processing" :
                       current == MODE_SUSPENDED ? "USB suspended" :
                       current == MODE_ALWAYS_OFF ? "" : "Connect USB";
    if (show_status(text, false)) {
        shown_mode = current;
    }
}

void led_off_all(void) {
    led_set_mode(MODE_ALWAYS_OFF);
}

// The board has no status LED. Presence feedback is displayed by button_wait.
void led_blink_n_times(uint8_t count, uint8_t color, uint32_t on_ms, uint32_t off_ms) {
    (void)count;
    (void)color;
    (void)on_ms;
    (void)off_ms;
}
