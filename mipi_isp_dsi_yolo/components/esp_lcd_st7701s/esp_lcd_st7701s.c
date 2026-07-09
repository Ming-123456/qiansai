/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "soc/soc_caps.h"

#if SOC_MIPI_DSI_SUPPORTED
#include "esp_check.h"
#include "esp_log.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_vendor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_lcd_st7701s.h"
#include "sdkconfig.h"

#define ST7701S_CMD_PAGE_SEL              (0xFF)

#define ST7701S_CMD_MADCTL_MY_BIT         (1 << 7)
#define ST7701S_CMD_MADCTL_MX_BIT         (1 << 6)
#define ST7701S_CMD_MADCTL_MV_BIT         (1 << 5)
#define ST7701S_CMD_MADCTL_ML_BIT         (1 << 4)
#define ST7701S_CMD_MADCTL_BGR_BIT        (1 << 3)
#define ST7701S_CMD_MADCTL_MH_BIT         (1 << 2)

#define ST7701S_CMD_MADCTL_MY_TOP_TO_BOTTOM   (0)
#define ST7701S_CMD_MADCTL_MY_BOTTOM_TO_TOP   ST7701S_CMD_MADCTL_MY_BIT
#define ST7701S_CMD_MADCTL_MX_LEFT_TO_RIGHT   (0)
#define ST7701S_CMD_MADCTL_MX_RIGHT_TO_LEFT   ST7701S_CMD_MADCTL_MX_BIT

typedef struct {
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    uint8_t madctl_val;     // saved MADCTL register value
    uint8_t colmod_val;     // saved COLMOD register value
    const st7701s_lcd_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
    uint8_t lane_num;
    struct {
        unsigned int reset_level: 1;
    } flags;
    // Original MIPI DPI panel functions
    esp_err_t (*del)(esp_lcd_panel_t *panel);
    esp_err_t (*init)(esp_lcd_panel_t *panel);
} st7701s_panel_t;

static const char *TAG = "st7701s";

static esp_err_t panel_st7701s_del(esp_lcd_panel_t *panel);
static esp_err_t panel_st7701s_init(esp_lcd_panel_t *panel);
static esp_err_t panel_st7701s_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_st7701s_invert_color(esp_lcd_panel_t *panel, bool invert_color_data);
static esp_err_t panel_st7701s_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t panel_st7701s_disp_on_off(esp_lcd_panel_t *panel, bool on_off);
static esp_err_t panel_st7701s_sleep(esp_lcd_panel_t *panel, bool sleep);

esp_err_t esp_lcd_new_panel_st7701s(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel)
{
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    st7701s_vendor_config_t *vendor_config = (st7701s_vendor_config_t *)panel_dev_config->vendor_config;
    ESP_RETURN_ON_FALSE(vendor_config && vendor_config->mipi_config.dpi_config && vendor_config->mipi_config.dsi_bus,
                        ESP_ERR_INVALID_ARG, TAG, "invalid vendor config");

    esp_err_t ret = ESP_OK;
    st7701s_panel_t *st7701s = (st7701s_panel_t *)calloc(1, sizeof(st7701s_panel_t));
    ESP_RETURN_ON_FALSE(st7701s, ESP_ERR_NO_MEM, TAG, "no mem for st7701s panel");

    if (panel_dev_config->reset_gpio_num >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << panel_dev_config->reset_gpio_num,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io_conf), err, TAG, "configure GPIO for RST line failed");
    }

    switch (panel_dev_config->rgb_ele_order) {
    case LCD_RGB_ELEMENT_ORDER_RGB:
        st7701s->madctl_val = 0;
        break;
    case LCD_RGB_ELEMENT_ORDER_BGR:
        st7701s->madctl_val |= ST7701S_CMD_MADCTL_BGR_BIT;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported color space");
        break;
    }

    switch (panel_dev_config->bits_per_pixel) {
    case 16: // RGB565
        st7701s->colmod_val = 0x55;
        break;
    case 18: // RGB666
        st7701s->colmod_val = 0x66;
        break;
    case 24: // RGB888
        st7701s->colmod_val = 0x77;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported pixel width");
        break;
    }

    st7701s->io = io;
    st7701s->init_cmds = vendor_config->init_cmds;
    st7701s->init_cmds_size = vendor_config->init_cmds_size;
    st7701s->lane_num = vendor_config->mipi_config.lane_num;
    st7701s->reset_gpio_num = panel_dev_config->reset_gpio_num;
    st7701s->flags.reset_level = panel_dev_config->flags.reset_active_high;

    // Create MIPI DPI panel
    ESP_GOTO_ON_ERROR(esp_lcd_new_panel_dpi(vendor_config->mipi_config.dsi_bus, vendor_config->mipi_config.dpi_config, ret_panel),
                      err, TAG, "create MIPI DPI panel failed");
    ESP_LOGD(TAG, "new MIPI DPI panel @%p", *ret_panel);

    // Save original MIPI DPI panel functions
    st7701s->del = (*ret_panel)->del;
    st7701s->init = (*ret_panel)->init;

    // Overwrite MIPI DPI panel functions
    (*ret_panel)->del = panel_st7701s_del;
    (*ret_panel)->init = panel_st7701s_init;
    (*ret_panel)->reset = panel_st7701s_reset;
    (*ret_panel)->mirror = panel_st7701s_mirror;
    (*ret_panel)->invert_color = panel_st7701s_invert_color;
    (*ret_panel)->disp_on_off = panel_st7701s_disp_on_off;
    (*ret_panel)->disp_sleep = panel_st7701s_sleep;
    (*ret_panel)->user_data = st7701s;
    ESP_LOGD(TAG, "new st7701s panel @%p", st7701s);

    return ESP_OK;

err:
    if (st7701s) {
        if (panel_dev_config->reset_gpio_num >= 0) {
            gpio_reset_pin(panel_dev_config->reset_gpio_num);
        }
        free(st7701s);
    }
    return ret;
}

#if CONFIG_EXAMPLE_ST7701S_PANEL_2_4_INCH
/* Init commands for ST7701S 2.4" 480x640 LCD (WLK240) */
static const st7701s_lcd_init_cmd_t vendor_specific_init_default[] = {
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xEF, (uint8_t[]){0x08}, 1, 0},
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x10}, 5, 0},
    {0xC0, (uint8_t[]){0x4F, 0x00}, 2, 0},
    {0xC1, (uint8_t[]){0x10, 0x0C}, 2, 0},
    {0xC2, (uint8_t[]){0x07, 0x14}, 2, 0},
    {0xCC, (uint8_t[]){0x10}, 1, 0},
    {0xB0, (uint8_t[]){0x00, 0x0B, 0x13, 0x0D, 0x10, 0x07, 0x02, 0x08, 0x07, 0x1F, 0x04, 0x11, 0x0F, 0x28, 0x2F, 0x1F}, 16, 0},
    {0xB1, (uint8_t[]){0x00, 0x0C, 0x13, 0x0C, 0x10, 0x05, 0x02, 0x08, 0x08, 0x1E, 0x05, 0x13, 0x11, 0x27, 0x30, 0x1F}, 16, 0},

    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x11}, 5, 0},
    {0xB0, (uint8_t[]){0x4D}, 1, 0},
    {0xB1, (uint8_t[]){0x55}, 1, 0},
    {0xB2, (uint8_t[]){0x87}, 1, 0},
    {0xB3, (uint8_t[]){0x80}, 1, 0},
    {0xB5, (uint8_t[]){0x45}, 1, 0},
    {0xB7, (uint8_t[]){0x85}, 1, 0},
    {0xB8, (uint8_t[]){0x20}, 1, 0},
    {0xC0, (uint8_t[]){0x09}, 1, 0},
    {0xC1, (uint8_t[]){0x78}, 1, 0},
    {0xC2, (uint8_t[]){0x78}, 1, 0},
    {0xD0, (uint8_t[]){0x88}, 1, 100},

    {0xE0, (uint8_t[]){0x00, 0x00, 0x02}, 3, 0},
    {0xE1, (uint8_t[]){0x04, 0xB0, 0x06, 0xB0, 0x05, 0xB0, 0x07, 0xB0, 0x00, 0x44, 0x44}, 11, 0},
    {0xE2, (uint8_t[]){0x20, 0x20, 0x44, 0x44, 0x96, 0xA0, 0x00, 0x00, 0x96, 0xA0, 0x00, 0x00}, 12, 0},
    {0xE3, (uint8_t[]){0x00, 0x00, 0x22, 0x22}, 4, 0},
    {0xE4, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE5, (uint8_t[]){0x0C, 0x90, 0xB0, 0xA0, 0x0E, 0x92, 0xB0, 0xA0, 0x08, 0x8C, 0xB0, 0xA0, 0x0A, 0x8E, 0xB0, 0xA0}, 16, 0},
    {0xE6, (uint8_t[]){0x00, 0x00, 0x22, 0x22}, 4, 0},
    {0xE7, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE8, (uint8_t[]){0x0D, 0x91, 0xB0, 0xA0, 0x0F, 0x93, 0xB0, 0xA0, 0x09, 0x8D, 0xB0, 0xA0, 0x0B, 0x8F, 0xB0, 0xA0}, 16, 0},
    {0xE9, (uint8_t[]){0x36, 0x00}, 2, 0},
    {0xEB, (uint8_t[]){0x00, 0x00, 0xE4, 0xE4, 0x44, 0x88, 0x40}, 7, 0},
    {0xED, (uint8_t[]){0xF1, 0xB2, 0xAC, 0x0F, 0x67, 0x45, 0xFF, 0xFF, 0xFF, 0xFF, 0x54, 0x76, 0xF0, 0xCA, 0x2B, 0x1F}, 16, 0},
    {0xEF, (uint8_t[]){0x10, 0x0D, 0x04, 0x08, 0x3F, 0x1F}, 6, 0},

    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xE8, (uint8_t[]){0x00, 0x0E}, 2, 0},
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5, 0},

    {LCD_CMD_SLPOUT, (uint8_t[]){0x00}, 1, 120},

    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xE8, (uint8_t[]){0x00, 0x0C}, 2, 10},
    {0xE8, (uint8_t[]){0x00, 0x00}, 2, 0},

    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5, 0},
    {0x36, (uint8_t[]){0x10}, 1, 0},

    {LCD_CMD_DISPON, (uint8_t[]){0x00}, 1, 20},
};
#else
/* Default initialization commands for ST7701S 2.8" 480x640 LCD (WLK280) */
static const st7701s_lcd_init_cmd_t vendor_specific_init_default[] = {
    // {cmd, { data }, data_size, delay_ms}
    // Command2 BKx Selection: Page 0x13
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xEF, (uint8_t[]){0x08}, 1, 0},

    // Command2 BK0 Selection: Page 0x10
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x10}, 5, 0},
    // Display Line Setting
    {0xC0, (uint8_t[]){0x4F, 0x00}, 2, 0},
    // Porch Control
    {0xC1, (uint8_t[]){0x10, 0x0C}, 2, 0},
    // Inversion selection & Frame Rate Control
    {0xC2, (uint8_t[]){0x07, 0x14}, 2, 0},
    // Unknown
    {0xCC, (uint8_t[]){0x10}, 1, 0},
    // Positive Voltage Gamma Control
    {0xB0, (uint8_t[]){0x0A, 0x18, 0x1E, 0x12, 0x16, 0x0C, 0x0E, 0x0D, 0x0C, 0x29, 0x06, 0x14, 0x13, 0x29, 0x33, 0x1C}, 16, 0},
    // Negative Voltage Gamma Control
    {0xB1, (uint8_t[]){0x0A, 0x19, 0x21, 0x0A, 0x0C, 0x00, 0x0C, 0x03, 0x03, 0x23, 0x01, 0x0E, 0x0C, 0x27, 0x2B, 0x1C}, 16, 0},

    // Command2 BK1 Selection: Page 0x11
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x11}, 5, 0},
    // Vop Amplitude setting
    {0xB0, (uint8_t[]){0x5D}, 1, 0},
    // VCOM amplitude setting
    {0xB1, (uint8_t[]){0x61}, 1, 0},
    // VGH Voltage setting
    {0xB2, (uint8_t[]){0x84}, 1, 0},
    // TEST Command Setting
    {0xB3, (uint8_t[]){0x80}, 1, 0},
    // VGL Voltage setting
    {0xB5, (uint8_t[]){0x4D}, 1, 0},
    // Power Control 1
    {0xB7, (uint8_t[]){0x85}, 1, 0},
    // Power Control 2
    {0xB8, (uint8_t[]){0x20}, 1, 0},
    // Source pre_drive timing set1
    {0xC1, (uint8_t[]){0x78}, 1, 0},
    // Source EQ2 Setting
    {0xC2, (uint8_t[]){0x78}, 1, 0},
    // MIPI Setting 1
    {0xD0, (uint8_t[]){0x88}, 1, 0},
    // GIP Code
    {0xE0, (uint8_t[]){0x00, 0x00, 0x02}, 3, 0},
    {0xE1, (uint8_t[]){0x06, 0xA0, 0x08, 0xA0, 0x05, 0xA0, 0x07, 0xA0, 0x00, 0x44, 0x44}, 11, 0},
    {0xE2, (uint8_t[]){0x20, 0x20, 0x44, 0x44, 0x96, 0xA0, 0x00, 0x00, 0x96, 0xA0, 0x00, 0x00}, 12, 0},
    {0xE3, (uint8_t[]){0x00, 0x00, 0x22, 0x22}, 4, 0},
    {0xE4, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE5, (uint8_t[]){0x0D, 0x91, 0xA0, 0xA0, 0x0F, 0x93, 0xA0, 0xA0, 0x09, 0x8D, 0xA0, 0xA0, 0x0B, 0x8F, 0xA0, 0xA0}, 16, 0},
    {0xE6, (uint8_t[]){0x00, 0x00, 0x22, 0x22}, 4, 0},
    {0xE7, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE8, (uint8_t[]){0x0C, 0x90, 0xA0, 0xA0, 0x0E, 0x92, 0xA0, 0xA0, 0x08, 0x8C, 0xA0, 0xA0, 0x0A, 0x8E, 0xA0, 0xA0}, 16, 0},
    {0xE9, (uint8_t[]){0x36, 0x00}, 2, 0},
    {0xEB, (uint8_t[]){0x00, 0x01, 0xE4, 0xE4, 0x44, 0x88, 0x40}, 7, 0},
    {0xED, (uint8_t[]){0xFF, 0x45, 0x67, 0xFA, 0x01, 0x2B, 0xCF, 0xFF, 0xFF, 0xFC, 0xB2, 0x10, 0xAF, 0x76, 0x54, 0xFF}, 16, 0},
    {0xEF, (uint8_t[]){0x10, 0x0D, 0x04, 0x08, 0x3F, 0x1F}, 6, 0},

    // Disable Command2, back to Page 0x00
    {ST7701S_CMD_PAGE_SEL, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5, 0},

    // Sleep out
    {LCD_CMD_SLPOUT, (uint8_t[]){0x00}, 1, 120},

    // Display on
    {LCD_CMD_DISPON, (uint8_t[]){0x00}, 1, 20},
};
#endif

/* ----------------------------------------------------------------
 * Panel Operations
 * ---------------------------------------------------------------- */

static esp_err_t panel_st7701s_del(esp_lcd_panel_t *panel)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;

    if (st7701s->reset_gpio_num >= 0) {
        gpio_reset_pin(st7701s->reset_gpio_num);
    }
    // Delete MIPI DPI panel
    st7701s->del(panel);
    ESP_LOGD(TAG, "del st7701s panel @%p", st7701s);
    free(st7701s);

    return ESP_OK;
}

static esp_err_t panel_st7701s_send_init_cmds(st7701s_panel_t *st7701s)
{
    esp_lcd_panel_io_handle_t io = st7701s->io;
    const st7701s_lcd_init_cmd_t *init_cmds = NULL;
    uint16_t init_cmds_size = 0;

    // Use user-provided init commands or default
    if (st7701s->init_cmds) {
        init_cmds = st7701s->init_cmds;
        init_cmds_size = st7701s->init_cmds_size;
        ESP_LOGI(TAG, "using user defined init commands (size: %d)", init_cmds_size);
    } else {
        init_cmds = vendor_specific_init_default;
        init_cmds_size = sizeof(vendor_specific_init_default) / sizeof(st7701s_lcd_init_cmd_t);
        ESP_LOGI(TAG, "using default init commands");
    }

    for (int i = 0; i < init_cmds_size; i++) {
        // Send command
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, init_cmds[i].cmd, init_cmds[i].data,
                             init_cmds[i].data_bytes), TAG, "send command 0x%02X failed", init_cmds[i].cmd);
        if (init_cmds[i].delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(init_cmds[i].delay_ms));
        }
    }

    ESP_LOGD(TAG, "send init commands success");

    return ESP_OK;
}

static esp_err_t panel_st7701s_init(esp_lcd_panel_t *panel)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;

#if CONFIG_EXAMPLE_ST7701S_PANEL_2_4_INCH
    // WLK240: panel needs ML bit (0x10) for vertical refresh order
    st7701s->madctl_val |= (1 << 4);
#endif

    // Send COLMOD before vendor init
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_COLMOD, (uint8_t[]) {
        st7701s->colmod_val,
    }, 1), TAG, "send COLMOD failed");

    // Send vendor init commands
    ESP_RETURN_ON_ERROR(panel_st7701s_send_init_cmds(st7701s), TAG, "send init commands failed");

    // Send MADCTL AFTER vendor init (overrides hardcoded MADCTL in init sequence)
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_MADCTL, (uint8_t[]) {
        st7701s->madctl_val,
    }, 1), TAG, "send MADCTL failed");

    // Init MIPI DPI panel
    ESP_RETURN_ON_ERROR(st7701s->init(panel), TAG, "init MIPI DPI panel failed");

    return ESP_OK;
}

static esp_err_t panel_st7701s_reset(esp_lcd_panel_t *panel)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;

    // Perform hardware reset
    if (st7701s->reset_gpio_num >= 0) {
        gpio_set_level(st7701s->reset_gpio_num, st7701s->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(st7701s->reset_gpio_num, !st7701s->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(20));
    } else if (io) {
        // Perform software reset
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_SWRESET, NULL, 0), TAG, "SW reset failed");
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    return ESP_OK;
}

static esp_err_t panel_st7701s_invert_color(esp_lcd_panel_t *panel, bool invert_color_data)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;
    uint8_t command = 0;

    ESP_RETURN_ON_FALSE(io, ESP_ERR_INVALID_STATE, TAG, "invalid panel IO");

    if (invert_color_data) {
        command = LCD_CMD_INVON;
    } else {
        command = LCD_CMD_INVOFF;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, command, NULL, 0), TAG, "send command failed");

    return ESP_OK;
}

static esp_err_t panel_st7701s_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;
    uint8_t madctl_val = st7701s->madctl_val;

    ESP_RETURN_ON_FALSE(io, ESP_ERR_INVALID_STATE, TAG, "invalid panel IO");

    if (mirror_x) {
        madctl_val |= ST7701S_CMD_MADCTL_MX_BIT;
    } else {
        madctl_val &= ~ST7701S_CMD_MADCTL_MX_BIT;
    }
    if (mirror_y) {
        madctl_val |= ST7701S_CMD_MADCTL_MY_BIT;
    } else {
        madctl_val &= ~ST7701S_CMD_MADCTL_MY_BIT;
    }

    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_MADCTL, (uint8_t[]) {
        madctl_val
    }, 1), TAG, "send MADCTL failed");
    st7701s->madctl_val = madctl_val;

    return ESP_OK;
}

static esp_err_t panel_st7701s_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;
    int command = 0;

    if (on_off) {
        command = LCD_CMD_DISPON;
    } else {
        command = LCD_CMD_DISPOFF;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, command, NULL, 0), TAG, "send command failed");

    return ESP_OK;
}

static esp_err_t panel_st7701s_sleep(esp_lcd_panel_t *panel, bool sleep)
{
    st7701s_panel_t *st7701s = (st7701s_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7701s->io;
    int command = 0;

    if (sleep) {
        command = LCD_CMD_SLPIN;
    } else {
        command = LCD_CMD_SLPOUT;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, command, NULL, 0), TAG, "send command failed");
    vTaskDelay(pdMS_TO_TICKS(100));

    return ESP_OK;
}

#endif  // SOC_MIPI_DSI_SUPPORTED
