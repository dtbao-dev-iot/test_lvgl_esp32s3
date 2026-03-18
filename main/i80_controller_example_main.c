/*
 * SPDX-FileCopyrightText: 2021-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_spiffs.h"
#include "driver/gpio.h"
#include "lvgl.h"
#include "lv_demos.h"

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////// Please update the following configuration according to your LCD spec //////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#define LCD_BK_LIGHT_ON_LEVEL  1
#define LCD_BK_LIGHT_OFF_LEVEL !LCD_BK_LIGHT_ON_LEVEL
#define PIN_NUM_DATA0          35
#define PIN_NUM_DATA1          36
#define PIN_NUM_DATA2          37
#define PIN_NUM_DATA3          38
#define PIN_NUM_DATA4          39
#define PIN_NUM_DATA5          40
#define PIN_NUM_DATA6          41
#define PIN_NUM_DATA7          42
#define PIN_NUM_PCLK           1    // WR // NWE
#define PIN_NUM_CS             0    // LCD_CS
#define PIN_NUM_DC             48   // LCD_DCX
#define PIN_NUM_RST            -1
#define PIN_RD                  2
#define PIN_NUM_BK_LIGHT        45

/** ILI9806 can select different resolution */
#define ILI9806_RESOLUTION_VER 800  
// The pixel number in horizontal and vertical
#define LCD_V_RES              480
#define LCD_H_RES              320
// #define LCD_H_RES              800
// #define LCD_V_RES              480
// Bit number used to represent command and parameter
#define LCD_CMD_BITS           8
#define LCD_PARAM_BITS         8

#define LVGL_TICK_PERIOD_MS    2
#define LVGL_TASK_MAX_DELAY_MS 500
#define LVGL_TASK_MIN_DELAY_MS 10
#define LVGL_TASK_STACK_SIZE   (20 * 1024)
#define LVGL_TASK_PRIORITY     5

#define DMA_BURST_SIZE         64 // 16, 32, 64. Higher burst size can improve the performance when the DMA buffer comes from PSRAM

#define TAG "LCD_ILI9806"
#define ENABLE_PSRAM_LCD 1
#define ENABLE_DOUBLE_BUFFER 1
#define ENABLE_RGB565_SWAP 1
#if (CONFIG_SPIRAM && ENABLE_PSRAM_LCD)
#define MEMORY_LCD_LVGL LCD_V_RES
// PCLK frequency can't go too high as the limitation of PSRAM bandwidth
#define LCD_PIXEL_CLOCK_HZ     (10* 1000 * 1000)
#else
#define LCD_PIXEL_CLOCK_HZ     (20* 1000 * 1000)
#define MEMORY_LCD_LVGL 20
#endif
#define BUF_ATTRIBUTE_MEM_ALIGN_SIZE 16
#define ENABLE_TASK_PSRAM 1

static SemaphoreHandle_t lvgl_mux = NULL;

static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_display_t *disp = (lv_display_t *)user_ctx;
    lv_display_flush_ready(disp);
    return false;
}

static bool Verify_Alignment(void *buf, const lv_area_t *area)
{
    size_t len = lv_area_get_size(area);
    uint8_t color_bytes = lv_color_format_get_size(lv_display_get_color_format(lv_display_get_default()));
    size_t size = len * color_bytes;
    bool aligned = true;
    // if (((uint32_t)buf & (BUF_ATTRIBUTE_MEM_ALIGN_SIZE - 1)) != 0)
    // {
    //     ESP_LOGE(TAG, "Buffer %p is not aligned to %d bytes", buf, BUF_ATTRIBUTE_MEM_ALIGN_SIZE);
    //     aligned = false;
    // }
    if ((size & (BUF_ATTRIBUTE_MEM_ALIGN_SIZE - 1)) != 0)
    {
        ESP_LOGE(TAG, "Size %d is not aligned to %d bytes (%ld:%ld)(%ld:%ld) ", size, BUF_ATTRIBUTE_MEM_ALIGN_SIZE, (long)area->x1, (long)area->x2, (long)area->y1, (long)area->y2);
        aligned = false;
    }
    return aligned;
}

static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    // if(!lv_display_flush_is_last(disp)) return;
    #if ENABLE_RGB565_SWAP
    Verify_Alignment(px_map, area);
    size_t len = lv_area_get_size(area);
    lv_draw_sw_rgb565_swap(px_map, len);
    #endif

    esp_lcd_panel_handle_t panel_handle = lv_display_get_user_data(disp);
    int offsetx1 = area->x1;
    int offsetx2 = area->x2;
    int offsety1 = area->y1;
    int offsety2 = area->y2;
    Verify_Alignment(px_map, area);
    // ESP_LOGI(TAG, "Flush area: x1=%d, y1=%d, x2=%d, y2=%d", area->x1, area->y1, area->x2, area->y2);
    // copy a buffer's content to a specific area of the display
    esp_lcd_panel_draw_bitmap(panel_handle, offsetx1, offsety1, offsetx2 + 1, offsety2 + 1, px_map);
}

static int32_t align_round_up(int32_t v, uint16_t align)
{
    return (v + align - 1) & ~(align - 1);
}

static void esp_lvgl_rounder_cb(lv_event_t *e)
{
    lv_area_t *area = lv_event_get_param(e);
    int32_t w;
    int32_t h;
    if (area) 
    {
        area->x1 &= ~(BUF_ATTRIBUTE_MEM_ALIGN_SIZE - 1);
        area->y1 &= ~(BUF_ATTRIBUTE_MEM_ALIGN_SIZE - 1);

        w = align_round_up(lv_area_get_width(area), BUF_ATTRIBUTE_MEM_ALIGN_SIZE);
        h = align_round_up(lv_area_get_height(area), BUF_ATTRIBUTE_MEM_ALIGN_SIZE);

        area->x2 = area->x1 + w - 1;
        area->y2 = area->y1 + h - 1;
    }
}

/**
 * Custom idle percent function for ESP-IDF.
 * LVGL's built-in lv_os_get_idle_percent() requires traceTASK_SWITCHED_IN/OUT
 * hooks which are not easily configurable in ESP-IDF's FreeRTOS port.
 * This function uses ESP-IDF's runtime stats (configGENERATE_RUN_TIME_STATS)
 * to properly measure CPU idle time.
 */
uint32_t esp_lv_get_idle_percent(void)
{
    static uint32_t last_idle_counter = 0;
    static uint32_t last_total_counter = 0;

    TaskHandle_t idle_handle = xTaskGetIdleTaskHandleForCore(xPortGetCoreID());
    if (idle_handle == NULL) {
        return 0;
    }

    TaskStatus_t idle_status;
    vTaskGetInfo(idle_handle, &idle_status, pdFALSE, eRunning);

    uint32_t total_counter = (uint32_t)(esp_timer_get_time() / 1000); // ms
    uint32_t idle_counter = idle_status.ulRunTimeCounter / 1000;      // us -> ms

    uint32_t idle_diff = idle_counter - last_idle_counter;
    uint32_t total_diff = total_counter - last_total_counter;

    last_idle_counter = idle_counter;
    last_total_counter = total_counter;

    if (total_diff == 0) {
        return 0;
    }

    uint32_t pct = (idle_diff * 100) / total_diff;
    return pct > 100 ? 100 : pct;
}

static void increase_lvgl_tick(void *arg)
{
    /* Tell LVGL how many milliseconds has elapsed */
    lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

bool lvgl_lock(char *func, int timeout_ms)
{
    // ESP_LOGI(TAG, "lock lvgl mutex from %s", func);
    // Convert timeout in milliseconds to FreeRTOS ticks
    // If `timeout_ms` is set to -1, the program will block until the condition is met
    const TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTakeRecursive(lvgl_mux, timeout_ticks) == pdTRUE;
}

void lvgl_unlock(char *func)
{
    xSemaphoreGiveRecursive(lvgl_mux);
    // ESP_LOGI(TAG, "Release lvgl mutex from %s", func);
}

static void lvgl_port_task(void *arg)
{
    uint32_t task_delay_ms = LVGL_TASK_MAX_DELAY_MS;
    while (1) {
        // Lock the mutex due to the LVGL APIs are not thread-safe
        if (lvgl_lock(__func__, -1)) {
            task_delay_ms = lv_timer_handler();
            // Release the mutex
            lvgl_unlock(__func__);
        }
        if (task_delay_ms > LVGL_TASK_MAX_DELAY_MS) {
            task_delay_ms = LVGL_TASK_MAX_DELAY_MS;
        } else if (task_delay_ms < LVGL_TASK_MIN_DELAY_MS) {
            task_delay_ms = LVGL_TASK_MIN_DELAY_MS;
        }
        vTaskDelay(pdMS_TO_TICKS(task_delay_ms));
    }
}

static void ST7796S_193FPC_LCD_Config(const esp_lcd_panel_io_handle_t io)
{
    ESP_LOGI(TAG, "Init");
    // Sleep Out
    esp_lcd_panel_io_tx_param(io, 0x11, (uint8_t[]) {
        0x00
    }, 0);
    vTaskDelay(pdMS_TO_TICKS(120));

    esp_lcd_panel_io_tx_param(io, 0xf0, (uint8_t[]) {
        0xc3,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xf0, (uint8_t[]) {
        0x96,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0x36, (uint8_t[]) {
        0x48,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0x3A, (uint8_t[]) {
        0x55,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xB4, (uint8_t[]) {
        0x01,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xB6, (uint8_t[]) {
        0x20,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xB7, (uint8_t[]) {
        0xC6,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xe8, (uint8_t[]) {
        0x40,
        0x8a,
        0x00,
        0x00,
        0x29,
        0x19,
        0xa5,
        0x33,
    }, 8);

    esp_lcd_panel_io_tx_param(io, 0xc2, (uint8_t[]) {
        0xA7,
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0xc5, (uint8_t[]) {
        0x1c,
    }, 1);

    //Positive Voltage Gamma Control
    esp_lcd_panel_io_tx_param(io, 0xe0, (uint8_t[]) {
        0xf0,
        0x00,
        0x02,
        0x0a,
        0x0d,
        0x1d,
        0x35,
        0x55,
        0x45,
        0x3c,
        0x17,
        0x17,
        0x18,
        0x1b,
    }, 14);

    //Negative Voltage Gamma Control
    esp_lcd_panel_io_tx_param(io, 0xe1, (uint8_t[]) {
        0xf0,
        0x00,
        0x02,
        0x07,
        0x06,
        0x04,
        0x2e,
        0x44,
        0x45,
        0x0b,
        0x17,
        0x16,
        0x18,
        0x1b,
    }, 14);

    esp_lcd_panel_io_tx_param(io, 0xf0, (uint8_t[]) {
        0x3C,
    }, 1);

    /*Memory data access control*/
    esp_lcd_panel_io_tx_param(io, 0x36, (uint8_t[]) {
        0b10001000, // MY  MX = 1  MV  ML  RGB  MH  0  0 //
    }, 1);

    esp_lcd_panel_io_tx_param(io, 0x21, (uint8_t[]) {
        0x69,
    }, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

static void BSP_LCD_Init(void)
{
    int _timeout = 0;
    // Create display panel
    lv_display_t *display = NULL;
    lv_init();
    // create a lvgl display
    display = lv_display_create(LCD_H_RES, LCD_V_RES);

    gpio_config_t rd_pin_config = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << PIN_RD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&rd_pin_config);

    esp_lcd_i80_bus_handle_t i80_bus = NULL;
    esp_lcd_i80_bus_config_t bus_config = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .dc_gpio_num = PIN_NUM_DC,
        .wr_gpio_num = PIN_NUM_PCLK,
        .data_gpio_nums = {
            PIN_NUM_DATA0,
            PIN_NUM_DATA1,
            PIN_NUM_DATA2,
            PIN_NUM_DATA3,
            PIN_NUM_DATA4,
            PIN_NUM_DATA5,
            PIN_NUM_DATA6,
            PIN_NUM_DATA7,
        },
        .bus_width = 8,
        .max_transfer_bytes = LCD_H_RES * MEMORY_LCD_LVGL * sizeof(uint16_t),
        .dma_burst_size = DMA_BURST_SIZE,
    };
    ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_config, &i80_bus));

    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i80_config_t io_config = {
        .cs_gpio_num = PIN_NUM_CS,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .trans_queue_depth = 10,
        .dc_levels = {
            .dc_idle_level = 0,
            .dc_cmd_level = 0,
            .dc_dummy_level = 0,
            .dc_data_level = 1,
        },
        .flags = {
            .swap_color_bytes = false,
        },
        .user_ctx = lv_display_get_default(),
        .on_color_trans_done = notify_lvgl_flush_ready,
        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(i80_bus, &io_config, &io_handle));

    esp_lcd_panel_handle_t panel_handle = NULL;

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_NUM_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle)); // Create communiction interface with the LCD panel
    esp_lcd_panel_reset(panel_handle);
    // esp_lcd_panel_init(panel_handle);
    // ILI9806G_LCD105FPC_Config(io_handle);
    ST7796S_193FPC_LCD_Config(io_handle);

    // user can flush pre-defined pattern to the screen before we turn on the screen or backlight
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    ESP_LOGI(TAG, "Initialize LVGL library");
    // associate the rgb panel handle to the display
    lv_display_set_user_data(display, panel_handle);
    // set color depth
    lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
    // create draw buffers
    void *buf1 = NULL;
    void *buf2 = NULL;

    // alloc draw buffers used by LVGL
    // it's recommended to choose the size of the draw buffer(s) to be at least 1/10 screen sized
    uint32_t draw_buf_alloc_caps = 0;
#if (CONFIG_SPIRAM && ENABLE_PSRAM_LCD)
    draw_buf_alloc_caps |= MALLOC_CAP_SPIRAM;
#else
    draw_buf_alloc_caps |= MALLOC_CAP_INTERNAL;
#endif

    buf1 = esp_lcd_i80_alloc_draw_buffer(io_handle, LCD_H_RES * MEMORY_LCD_LVGL * lv_color_format_get_size(lv_display_get_color_format(lv_display_get_default())), draw_buf_alloc_caps);
    assert(buf1);
    #if ENABLE_DOUBLE_BUFFER
    buf2 = esp_lcd_i80_alloc_draw_buffer(io_handle, LCD_H_RES * MEMORY_LCD_LVGL * lv_color_format_get_size(lv_display_get_color_format(lv_display_get_default())), draw_buf_alloc_caps);
    assert(buf2);
    #endif

    lv_display_render_mode_t render_mode = LV_DISPLAY_RENDER_MODE_PARTIAL;
    // lv_display_render_mode_t render_mode = LV_DISPLAY_RENDER_MODE_DIRECT;
    
    lv_display_set_buffers(display, buf1, buf2, LCD_H_RES * LCD_V_RES * lv_color_format_get_size(lv_display_get_color_format(lv_display_get_default())), render_mode);
    lv_display_set_rotation(display, LV_DISPLAY_ROTATION_0);
    lv_display_set_antialiasing(display, true);
    ESP_LOGE(TAG, "Tile cnt: %d", (int)lv_display_get_tile_cnt(display));
    // set the callback which can copy the rendered image to an area of the display
    lv_display_set_flush_cb(display, lvgl_flush_cb);
    lv_display_add_event_cb(display, esp_lvgl_rounder_cb, LV_EVENT_INVALIDATE_AREA, display);
    
    // Tick interface for LVGL (using esp_timer to generate 2ms periodic event)
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = &increase_lvgl_tick,
        .name = "lvgl_tick"
    };
    esp_timer_handle_t lvgl_tick_timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, LVGL_TICK_PERIOD_MS * 1000));

    lvgl_mux = xSemaphoreCreateRecursiveMutex();
    assert(lvgl_mux);

    #if !ENABLE_TASK_PSRAM
    xTaskCreate(lvgl_port_task, "lvgl_port_task", LVGL_TASK_STACK_SIZE, NULL, LVGL_TASK_PRIORITY, NULL);
    #else
    void* stack_lvgl = heap_caps_malloc(LVGL_TASK_STACK_SIZE, MALLOC_CAP_SPIRAM);
    static StaticTask_t psram_task;
    if(!esp_ptr_external_ram(stack_lvgl))
    {
        ESP_LOGW(TAG, "Allocate stack upgrade usb in PSRAM failed");
    }
    if( xTaskCreateStatic(lvgl_port_task, "lvgl_port_task", LVGL_TASK_STACK_SIZE, NULL, LVGL_TASK_PRIORITY, stack_lvgl, &psram_task) != NULL)
    // if( xTaskCreateStaticPinnedToCore(lvgl_port_task, "lvgl_port_task", LVGL_TASK_STACK_SIZE, NULL, LVGL_TASK_PRIORITY, stack_lvgl, &psram_task, 0) != NULL)
    {
        ESP_LOGI(TAG, "Task created successfully");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to create task");
    }
    #endif
}

void app_main(void)
{
#if PIN_NUM_BK_LIGHT >= 0
    ESP_LOGI(TAG, "Turn off LCD backlight");
    gpio_config_t bk_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT
    };
    ESP_ERROR_CHECK(gpio_config(&bk_gpio_config));
    gpio_set_level(PIN_NUM_BK_LIGHT, 1);
#endif // PIN_NUM_BK_LIGHT >= 0

#if CONFIG_EXAMPLE_LCD_IMAGE_FROM_FILE_SYSTEM
    example_init_filesystem();
#endif // CONFIG_EXAMPLE_LCD_IMAGE_FROM_FILE_SYSTEM

    BSP_LCD_Init();

    ESP_LOGI(TAG, "Display LVGL animation");
    // Lock the mutex due to the LVGL APIs are not thread-safe
    if (lvgl_lock(__func__, -1)) {
        // lv_demo_widgets();
        lv_demo_benchmark();
        // Release the mutex
        lvgl_unlock(__func__);
    }
}
