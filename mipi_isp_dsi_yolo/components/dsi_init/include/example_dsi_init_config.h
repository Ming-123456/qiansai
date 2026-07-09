/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#if CONFIG_EXAMPLE_LCD_PATTERN_ILI9881C
// Refresh Rate = 80000000/(40+140+40+800)/(4+16+16+1280) = 60Hz
#define EXAMPLE_MIPI_DSI_DPI_CLK_MHZ              80
#define EXAMPLE_MIPI_DSI_IMAGE_HSYNC              40
#define EXAMPLE_MIPI_DSI_IMAGE_HBP                140
#define EXAMPLE_MIPI_DSI_IMAGE_HFP                40
#define EXAMPLE_MIPI_DSI_IMAGE_VSYNC              4
#define EXAMPLE_MIPI_DSI_IMAGE_VBP                16
#define EXAMPLE_MIPI_DSI_IMAGE_VFP                16
#elif CONFIG_EXAMPLE_LCD_PATTERN_EK79007
// Refresh Rate = 48000000/(10+120+120+1024)/(1+20+10+600) = 60Hz
#define EXAMPLE_MIPI_DSI_DPI_CLK_MHZ              48
#define EXAMPLE_MIPI_DSI_IMAGE_HSYNC              10
#define EXAMPLE_MIPI_DSI_IMAGE_HBP                120
#define EXAMPLE_MIPI_DSI_IMAGE_HFP                120
#define EXAMPLE_MIPI_DSI_IMAGE_VSYNC              1
#define EXAMPLE_MIPI_DSI_IMAGE_VBP                20
#define EXAMPLE_MIPI_DSI_IMAGE_VFP                10
#elif CONFIG_EXAMPLE_LCD_PATTERN_ST7701S
// ST7701S 800x640, 1-lane DSI @ 500 Mbps
// DPI clock = 25MHz → Refresh ≈ 25e6/(10+30+30+800)/(8+50+50+640) ≈ 38Hz
// Note: Camera outputs minimum 800-wide, so DSI must match CSI h_res to avoid buffer overflow
#define EXAMPLE_MIPI_DSI_DPI_CLK_MHZ              25
#define EXAMPLE_MIPI_DSI_IMAGE_HSYNC              10
#define EXAMPLE_MIPI_DSI_IMAGE_HBP                30
#define EXAMPLE_MIPI_DSI_IMAGE_HFP                30
#define EXAMPLE_MIPI_DSI_IMAGE_VSYNC              8
#define EXAMPLE_MIPI_DSI_IMAGE_VBP                50
#define EXAMPLE_MIPI_DSI_IMAGE_VFP                50
#endif

#ifdef __cplusplus
}
#endif
