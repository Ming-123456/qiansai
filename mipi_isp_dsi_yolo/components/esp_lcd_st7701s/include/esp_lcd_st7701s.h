/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file
 * @brief ESP LCD: ST7701S (MIPI DSI, 1-lane)
 *
 * This driver supports ST7701S-based MIPI DSI LCD panels.
 * The ST7701S uses a command-page architecture (register 0xFF selects pages).
 */

#pragma once

#include <stdint.h>
#include "soc/soc_caps.h"

#if SOC_MIPI_DSI_SUPPORTED
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_mipi_dsi.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief LCD panel initialization commands.
 */
typedef struct {
    int cmd;                /*<! The specific LCD command */
    const void *data;       /*<! Buffer that holds the command specific data */
    size_t data_bytes;      /*<! Size of `data` in memory, in bytes */
    unsigned int delay_ms;  /*<! Delay in milliseconds after this command */
} st7701s_lcd_init_cmd_t;

/**
 * @brief LCD panel vendor configuration.
 *
 * @note  This structure needs to be passed to the `esp_lcd_panel_dev_config_t::vendor_config`.
 */
typedef struct {
    const st7701s_lcd_init_cmd_t *init_cmds;        /*!< Pointer to initialization commands array. Set to NULL if using default commands. */
    uint16_t init_cmds_size;                        /*<! Number of commands in above array */
    struct {
        esp_lcd_dsi_bus_handle_t dsi_bus;               /*!< MIPI-DSI bus configuration */
        const esp_lcd_dpi_panel_config_t *dpi_config;   /*!< MIPI-DPI panel configuration */
        uint8_t  lane_num;                              /*!< Number of MIPI-DSI lanes (1 or 2) */
    } mipi_config;
} st7701s_vendor_config_t;

/**
 * @brief Create LCD panel for model ST7701S
 *
 * @param[in]  io               LCD panel IO handle (DSI DBI)
 * @param[in]  panel_dev_config General panel device configuration
 * @param[out] ret_panel        Returned LCD panel handle
 * @return
 *      - ESP_ERR_INVALID_ARG   if parameter is invalid
 *      - ESP_OK                on success
 *      - Otherwise             on fail
 */
esp_err_t esp_lcd_new_panel_st7701s(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel);

/**
 * @brief MIPI DSI bus configuration structure (1-lane, 500 Mbps)
 */
#define ST7701S_PANEL_BUS_DSI_1CH_CONFIG()               \
    {                                                    \
        .bus_id = 0,                                     \
        .num_data_lanes = 1,                             \
        .phy_clk_src = 0,                                \
        .lane_bit_rate_mbps = 500,                       \
    }

/**
 * @brief MIPI DSI bus configuration structure (2-lane, 444 Mbps)
 */
#define ST7701S_PANEL_BUS_DSI_2CH_CONFIG()               \
    {                                                    \
        .bus_id = 0,                                     \
        .num_data_lanes = 2,                             \
        .phy_clk_src = 0,                                \
        .lane_bit_rate_mbps = 444,                       \
    }

/**
 * @brief MIPI DBI panel IO configuration structure
 */
#define ST7701S_PANEL_IO_DBI_CONFIG()  \
    {                                  \
        .virtual_channel = 0,          \
        .lcd_cmd_bits = 8,             \
        .lcd_param_bits = 8,           \
    }

/**
 * @brief MIPI DPI configuration structure for 480x640@25Hz (2.4"/2.8" ST7701S)
 *
 * @note  DPI clock = 25 MHz, 1-lane DSI @ 500 Mbps
 *        refresh_rate = 25e6 / (480+10+30+30) / (640+8+50+50) ≈ 25 Hz
 *
 * @param[in] color_format Input color format (LCD_COLOR_FMT_RGB565 or LCD_COLOR_FMT_RGB888)
 */
#define ST7701S_480_640_PANEL_25HZ_DPI_CONFIG(color_format) \
    {                                                       \
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,        \
        .dpi_clock_freq_mhz = 25,                           \
        .virtual_channel = 0,                               \
        .in_color_format = color_format,                    \
        .num_fbs = 1,                                       \
        .video_timing = {                                   \
            .h_size = 480,                                  \
            .v_size = 640,                                  \
            .hsync_back_porch = 30,                         \
            .hsync_pulse_width = 10,                        \
            .hsync_front_porch = 30,                        \
            .vsync_back_porch = 50,                         \
            .vsync_pulse_width = 8,                         \
            .vsync_front_porch = 50,                        \
        },                                                  \
        .flags.use_dma2d = true,                            \
    }

/**
 * @brief MIPI DPI configuration structure for 480x800@30Hz
 *
 * @param[in] color_format Input color format
 */
#define ST7701S_480_800_PANEL_30HZ_DPI_CONFIG(color_format) \
    {                                                       \
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,        \
        .dpi_clock_freq_mhz = 30,                           \
        .virtual_channel = 0,                               \
        .in_color_format = color_format,                    \
        .num_fbs = 1,                                       \
        .video_timing = {                                   \
            .h_size = 480,                                  \
            .v_size = 800,                                  \
            .hsync_back_porch = 40,                         \
            .hsync_pulse_width = 2,                         \
            .hsync_front_porch = 36,                        \
            .vsync_back_porch = 52,                         \
            .vsync_pulse_width = 10,                        \
            .vsync_front_porch = 48,                        \
        },                                                  \
        .flags.use_dma2d = true,                            \
    }

#ifdef __cplusplus
}
#endif

#endif  // SOC_MIPI_DSI_SUPPORTED
