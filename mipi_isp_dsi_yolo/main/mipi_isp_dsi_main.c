/*
 * ST7701S 480x640 MIPI DSI + OV5647 Camera + ISP + FACE DETECTION
 *
 * v1.3 chip limitations: No CSI format conv, No ISP crop.
 * Solution: CSI 800→ISP 800→ISP buffer(800x640).
 *           CPU copies center 480 cols to DPI buffer(480x640).
 *           DPI outputs 480x640 to ST7701S.
 *
 * Backlight: PCA9536 I2C GPIO expander @ 0x41
 *
 * Face Detection: ESP-DL HumanFaceDetect model runs on Core 1.
 *                 Core 0 handles video pipeline.
 *                 Boxes drawn on ISP buffer BEFORE crop_copy → zero tear.
 *                 Last known boxes persist between AI updates → no flicker.
 */

#include <inttypes.h>
#include <string.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_ldo_regulator.h"
#include "esp_cache.h"
#include "driver/i2c_master.h"
#include "hal/color_types.h"
#include "driver/isp.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_ctlr.h"
#include "esp_lcd_st7701s.h"
#include "example_sensor_init.h"
#include "example_config.h"
#include "face_detect.hpp"
#include "driver/uart.h"
#include <stdio.h>

static const char *TAG = "cam_disp";

#define CAM_W        800
#define CAM_H        640
#define DISP_W       480
#define DISP_H       640
#define DPI_CLK_MHZ  25
#define H_SYNC 10
#define H_BP   40
#define H_FP   50
#define V_SYNC 8
#define V_BP   50
#define V_FP   50
#define FB_SZ        (DISP_W * DISP_H * 2)
#define ISP_BUF_SZ   (CAM_W * CAM_H * 2)
#define CROP_X       ((CAM_W - DISP_W) / 2)

#define AI_W          420
#define AI_H          420
#define AI_BUF_SZ     (AI_W * AI_H * 2)
#define AI_EVERY_N    1           /* run detection every frame */
#define AI_HOLD_FRAMES 1          /* clear boxes 1 AI cycle after face leaves */
#define AI_X_OFFSET   (CROP_X + (DISP_W - AI_W) / 2)
#define AI_Y_OFFSET   ((DISP_H - AI_H) / 2)
/* AI frame is 1:1 ISP pixels, NOT downsampled.  Scale from AI to ISP is 1. */
#define AI_SCALE      1

/* ── PCA9536 ──────────────────────────────────────── */
#define PCA9536_ADDR     0x41
#define PCA9536_REG_OUT  0x01
#define PCA9536_REG_CFG  0x03
#define PCA9536_PIN_BL   0x02
static i2c_master_dev_handle_t pca9536;

static void pca9536_init(i2c_master_bus_handle_t bus) {
    i2c_device_config_t d = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PCA9536_ADDR,
        .scl_speed_hz    = 400000
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &d, &pca9536));
    uint8_t c[2] = {PCA9536_REG_CFG, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(pca9536, c, 2, 50));
}

static void pca9536_bl(bool on) {
    uint8_t v, r = PCA9536_REG_OUT;
    i2c_master_transmit_receive(pca9536, &r, 1, &v, 1, 50);
    v = on ? (v | PCA9536_PIN_BL) : (v & ~PCA9536_PIN_BL);
    uint8_t d[2] = {PCA9536_REG_OUT, v};
    i2c_master_transmit(pca9536, d, 2, 50);
}

/* ── Shared state ─────────────────────────────────── */
static SemaphoreHandle_t s_frame_ready;
static uint8_t  *s_isp_buf[2];
static volatile int  s_isp_ready;
static uint16_t *s_disp_buf;
static uint8_t  *s_ai_buf;
static SemaphoreHandle_t s_ai_input_ready;
static SemaphoreHandle_t s_ai_output_ready;
static face_detect_result_t s_ai_results;
static SemaphoreHandle_t s_ai_results_mutex;

/* ── CSI callbacks ────────────────────────────────── */
static bool get_vb(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *t, void *u) {
    t->buffer = s_isp_buf[s_isp_ready ^ 1];
    t->buflen = ISP_BUF_SZ;
    return false;
}

static bool on_done(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *t, void *u) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    s_isp_ready ^= 1;
    xSemaphoreGiveFromISR(s_frame_ready, &xHigherPriorityTaskWoken);
    return xHigherPriorityTaskWoken == pdTRUE;
}

/* ── Crop copy ────────────────────────────────────── */
static void crop_copy(uint8_t *isp_src)
{
    uint8_t *src = isp_src + CROP_X * 2;
    uint8_t *dst = (uint8_t *)s_disp_buf;
    for (int y = 0; y < DISP_H; y++) {
        memcpy(dst, src, DISP_W * 2);
        src += CAM_W * 2;
        dst += DISP_W * 2;
    }
    esp_cache_msync(s_disp_buf, FB_SZ, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}

/* ── Extract center 240x320 from ISP for AI ───────── */
static void extract_ai_frame(uint8_t *isp_src)
{
    uint8_t *src = isp_src + AI_Y_OFFSET * CAM_W * 2 + AI_X_OFFSET * 2;
    uint8_t *dst = s_ai_buf;
    for (int y = 0; y < AI_H; y++) {
        memcpy(dst, src, AI_W * 2);
        src += CAM_W * 2;
        dst += AI_W * 2;
    }
}

/* ── Draw box on ISP buffer ───────────────────────── */
static void draw_box_isp(int x1, int y1, int x2, int y2, uint16_t color,
                         uint8_t *isp_buf, int stride)
{
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 >= CAM_W) x2 = CAM_W - 1;
    if (y2 >= CAM_H) y2 = CAM_H - 1;
    if (x2 <= x1 || y2 <= y1) return;

    uint16_t *buf = (uint16_t *)isp_buf;
    for (int x = x1; x <= x2; x++) {
        buf[y1 * stride + x] = color;
        buf[(y1 + 1) * stride + x] = color;
        buf[y2 * stride + x] = color;
        buf[(y2 - 1) * stride + x] = color;
    }
    for (int y = y1; y <= y2; y++) {
        buf[y * stride + x1] = color;
        buf[y * stride + x1 + 1] = color;
        buf[y * stride + x2] = color;
        buf[y * stride + x2 - 1] = color;
    }
}

/* ── Overlay results on ISP buffer ────────────────── */
static void overlay_on_isp(uint8_t *isp_buf, const face_detect_result_t *r)
{
    if (!r || r->count == 0) return;

    for (int i = 0; i < r->count; i++) {
        const face_detect_face_t *f = &r->faces[i];
        if (f->score < 0.3f) continue;

        /* Discard boxes smaller than 20 px in either dimension */
        int w = (int)(f->box[2] - f->box[0]) * AI_SCALE;
        int h = (int)(f->box[3] - f->box[1]) * AI_SCALE;
        if (w < 20 || h < 20) continue;

        int x1 = AI_X_OFFSET + (int)(f->box[0] * AI_SCALE);
        int y1 = AI_Y_OFFSET + (int)(f->box[1] * AI_SCALE);
        int x2 = AI_X_OFFSET + (int)(f->box[2] * AI_SCALE);
        int y2 = AI_Y_OFFSET + (int)(f->box[3] * AI_SCALE);

        draw_box_isp(x1, y1, x2, y2, 0x07E0, isp_buf, CAM_W);

        uint16_t *buf = (uint16_t *)isp_buf;
        for (int k = 0; k < 5; k++) {
            int kx = AI_X_OFFSET + (int)(f->keypoint[2 * k] * AI_SCALE);
            int ky = AI_Y_OFFSET + (int)(f->keypoint[2 * k + 1] * AI_SCALE);
            if (kx > 0 && ky > 0 && kx < CAM_W && ky < CAM_H) {
                buf[ky * CAM_W + kx] = 0xF800;
            }
        }
    }
}

/* ── Core 1: AI task ──────────────────────────────── */
static void ai_task(void *arg)
{
    ESP_LOGI(TAG, "AI task starting on Core %d...", xPortGetCoreID());

    if (face_detect_init() != ESP_OK) {
        ESP_LOGE(TAG, "face_detect_init failed");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "AI task ready");

    face_detect_result_t local;
    uint32_t n = 0;

    while (1) {
        if (xSemaphoreTake(s_ai_input_ready, pdMS_TO_TICKS(2000)) != pdTRUE)
            continue;

        memset(&local, 0, sizeof(local));
        face_detect_run(s_ai_buf, AI_W, AI_H, AI_W * 2, &local);
        n++;

        if (xSemaphoreTake(s_ai_results_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            memcpy(&s_ai_results, &local, sizeof(s_ai_results));
            xSemaphoreGive(s_ai_results_mutex);
            xSemaphoreGive(s_ai_output_ready);
        }

        if (n % 10 == 0)
            ESP_LOGI(TAG, "AI: %" PRIu32 " frames, last=%d faces", n, local.count);
    }
}

/* ── Main ──────────────────────────────────────────── */
void app_main(void)
{
    s_frame_ready = xSemaphoreCreateBinary();
    s_ai_input_ready = xSemaphoreCreateBinary();
    s_ai_output_ready = xSemaphoreCreateBinary();
    s_ai_results_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK((s_frame_ready && s_ai_input_ready && s_ai_output_ready &&
                     s_ai_results_mutex) ? ESP_OK : ESP_ERR_NO_MEM);

    /* LDO */
    esp_ldo_channel_config_t lc = {
        .chan_id = CONFIG_EXAMPLE_USED_LDO_CHAN_ID,
        .voltage_mv = CONFIG_EXAMPLE_USED_LDO_VOLTAGE_MV
    };
    esp_ldo_channel_handle_t lh;
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&lc, &lh));

    /* DSI + Panel */
    esp_lcd_dsi_bus_config_t bc = {
        .bus_id = 0, .num_data_lanes = 1,
        .phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT,
        .lane_bit_rate_mbps = 500
    };
    esp_lcd_dsi_bus_handle_t db;
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bc, &db));

    esp_lcd_dbi_io_config_t dc = {
        .virtual_channel = 0, .lcd_cmd_bits = 8, .lcd_param_bits = 8
    };
    esp_lcd_panel_io_handle_t di;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(db, &dc, &di));

    esp_lcd_dpi_panel_config_t pc = {
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = DPI_CLK_MHZ,
        .virtual_channel = 0,
        .in_color_format = LCD_COLOR_FMT_RGB565,
        .num_fbs = 1, .flags.disable_lp = 0,
        .video_timing = {
            .h_size = DISP_W, .v_size = DISP_H,
            .hsync_pulse_width = H_SYNC, .hsync_back_porch = H_BP,
            .hsync_front_porch = H_FP, .vsync_pulse_width = V_SYNC,
            .vsync_back_porch = V_BP, .vsync_front_porch = V_FP,
        },
    };
    st7701s_vendor_config_t vc = {
        .mipi_config = {.dsi_bus = db, .dpi_config = &pc, .lane_num = 1}
    };
    esp_lcd_panel_dev_config_t pdc = {
        .reset_gpio_num = -1, .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16, .vendor_config = &vc
    };
    esp_lcd_panel_handle_t pn;
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7701s(di, &pdc, &pn));
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_enable_dma2d(pn));

    void *dpib;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(pn, 1, &dpib));
    s_disp_buf = (uint16_t *)dpib;

    /* ISP buffers */
    s_isp_buf[0] = heap_caps_aligned_alloc(64, ISP_BUF_SZ,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
    s_isp_buf[1] = heap_caps_aligned_alloc(64, ISP_BUF_SZ,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT | MALLOC_CAP_DMA);
    ESP_ERROR_CHECK((s_isp_buf[0] && s_isp_buf[1]) ? ESP_OK : ESP_ERR_NO_MEM);
    s_isp_ready = 0;

    /* AI buffer */
    s_ai_buf = heap_caps_aligned_alloc(64, AI_BUF_SZ,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_ERROR_CHECK(s_ai_buf ? ESP_OK : ESP_ERR_NO_MEM);

    /* Camera */
    example_sensor_handle_t sh = {0};
    example_sensor_config_t sc = {
        .i2c_port_num = I2C_NUM_0,
        .i2c_sda_io_num = EXAMPLE_MIPI_CSI_CAM_SCCB_SDA_IO,
        .i2c_scl_io_num = EXAMPLE_MIPI_CSI_CAM_SCCB_SCL_IO,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .format_name = EXAMPLE_CAM_FORMAT,
    };
    example_sensor_init(&sc, &sh);

    pca9536_init(sh.i2c_bus_handle);
    pca9536_bl(false);

    /* CSI */
    esp_cam_ctlr_csi_config_t cc = {
        .ctlr_id = 0, .h_res = CAM_W, .v_res = CAM_H,
        .lane_bit_rate_mbps = 400,
        .input_data_color_type = CAM_CTLR_COLOR_RAW8,
        .output_data_color_type = CAM_CTLR_COLOR_RAW8,
        .data_lane_num = 2, .byte_swap_en = false, .queue_items = 1,
    };
    esp_cam_ctlr_handle_t cm;
    ESP_ERROR_CHECK(esp_cam_new_csi_ctlr(&cc, &cm));
    esp_cam_ctlr_evt_cbs_t cb = {
        .on_get_new_trans = get_vb, .on_trans_finished = on_done
    };
    ESP_ERROR_CHECK(esp_cam_ctlr_register_event_callbacks(cm, &cb, NULL));
    ESP_ERROR_CHECK(esp_cam_ctlr_enable(cm));

    /* ISP */
    isp_proc_handle_t is;
    esp_isp_processor_cfg_t ic = {
        .clk_hz = 80 * 1000 * 1000,
        .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
        .input_data_color_type = ISP_COLOR_RAW8,
        .output_data_color_type = ISP_COLOR_RGB565,
        .has_line_start_packet = false, .has_line_end_packet = false,
        .h_res = CAM_W, .v_res = CAM_H,
        .bayer_order = COLOR_RAW_ELEMENT_ORDER_GRBG,
        .flags.byte_swap_en = false,
    };
    ESP_ERROR_CHECK(esp_isp_new_processor(&ic, &is));
    ESP_ERROR_CHECK(esp_isp_enable(is));

    /* Panel init */
    ESP_ERROR_CHECK(esp_lcd_panel_reset(pn));
    memset(s_disp_buf, 0x00, FB_SZ);
    esp_cache_msync(s_disp_buf, FB_SZ, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    ESP_ERROR_CHECK(esp_lcd_panel_init(pn));

    /* UART1: face coordinate output (GPIO17=TX, no RX) */
    uart_config_t uart1_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &uart1_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, 17, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    /* AI task on Core 1 */
    xTaskCreatePinnedToCore(ai_task, "ai_detect", 8192, NULL, 2, NULL, 1);

    /* Start */
    ESP_ERROR_CHECK(esp_cam_ctlr_start(cm));
    pca9536_bl(true);
    ESP_LOGI(TAG, "=== Camera + Display + Face Detection ===");

    /* Main loop */
    uint32_t frame_count = 0;
    bool     ai_busy = false;
    face_detect_result_t last_results = {0};
    int      hold_frames = 0;    /* decay counter: keep boxes after detection drops */

    while (1) {
        if (xSemaphoreTake(s_frame_ready, pdMS_TO_TICKS(100)) == pdTRUE) {
            frame_count++;
            int ready = s_isp_ready;
            uint8_t *isp = s_isp_buf[ready];

            esp_cache_msync(isp, ISP_BUF_SZ, ESP_CACHE_MSYNC_FLAG_DIR_M2C);

            /* New AI result? Update persistent state with decay */
            if (ai_busy && xSemaphoreTake(s_ai_output_ready, 0) == pdTRUE) {
                if (xSemaphoreTake(s_ai_results_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    int n = s_ai_results.count;
                    char buf[128];
                    /* Count faces above score threshold */
                    int valid = 0;
                    for (int i = 0; i < n; i++) {
                        if (s_ai_results.faces[i].score >= 0.3f) valid++;
                    }
                    if (valid > 0) {
                        memcpy(&last_results, &s_ai_results, sizeof(last_results));
                        hold_frames = AI_HOLD_FRAMES;
                        for (int i = 0; i < n; i++) {
                            face_detect_face_t *f = &s_ai_results.faces[i];
                            if (f->score < 0.3f) continue;
                            int cx = (int)((f->box[0] + f->box[2]) / 2.0f);
                            int cy = (int)((f->box[1] + f->box[3]) / 2.0f);
                            int ox = cx - AI_W / 2;
                            int oy = cy - AI_H / 2;
                            int len = snprintf(buf, sizeof(buf), "(%d,%d)\n", ox, oy);
                            uart_write_bytes(UART_NUM_1, buf, len);
                        }
                    } else {
                        uart_write_bytes(UART_NUM_1, "null\n", 5);
                        hold_frames--;
                        if (hold_frames < 0) hold_frames = 0;
                    }
                    xSemaphoreGive(s_ai_results_mutex);
                }
                ai_busy = false;
            }

            /* Draw boxes while hold counter is active */
            if (hold_frames > 0)
                overlay_on_isp(isp, &last_results);

            crop_copy(isp);

            if (!ai_busy && (frame_count % AI_EVERY_N == 0)) {
                extract_ai_frame(isp);
                xSemaphoreGive(s_ai_input_ready);
                ai_busy = true;
            }
        }
    }
}
