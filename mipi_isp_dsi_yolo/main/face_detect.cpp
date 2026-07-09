/*
 * Face Detection Wrapper — C++ implementation using ESP-DL HumanFaceDetect.
 *
 * Depends on components (auto-downloaded via idf_component.yml):
 *   - espressif/esp-dl            (>=3.2.0)
 *   - espressif/human_face_detect (>=0.3.0)
 */

#include "face_detect.hpp"
#include "human_face_detect.hpp"
#include "dl_image.hpp"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "face_detect";

/* ── Global state ──────────────────────────────── */
static dl::detect::Detect  *g_model = nullptr;
static SemaphoreHandle_t    g_mutex = nullptr;

/* ── Initialisation ──────────────────────────────── */

esp_err_t face_detect_init(void)
{
    if (g_model) {
        ESP_LOGW(TAG, "Already initialised");
        return ESP_OK;
    }

    g_mutex = xSemaphoreCreateMutex();
    if (!g_mutex) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    /*
     * Create the HumanFaceDetect model.
     *
     * Constructor signature (see human_face_detect.hpp in the component):
     *   HumanFaceDetect(HumanFaceDetect::model_type_t type, bool static_mem)
     *
     * model_type_t options (may vary by component version):
     *   - MDL_S8_224_112  → 224×112 px input, smallest / fastest
     *   - MDL_S8_240_320  → 240×320 px input, balanced (default)
     *   - MDL_S8_320_240  → 320×240 px input, landscape
     *
     * static_mem = false  → use heap (PSRAM) for runtime tensors.
     * static_mem = true   → use a pre-allocated static buffer (custom).
     *
     * We use the medium model with dynamic heap allocation.
     */
    HumanFaceDetect::model_type_t model_type =
        static_cast<HumanFaceDetect::model_type_t>(CONFIG_DEFAULT_HUMAN_FACE_DETECT_MODEL);

    ESP_LOGI(TAG, "Creating HumanFaceDetect model (type=%d)...", (int)model_type);
    ESP_LOGI(TAG, "Free PSRAM before model: %" PRIu32 " bytes",
             esp_get_free_heap_size());

    g_model = new HumanFaceDetect(model_type, false);

    if (!g_model) {
        ESP_LOGE(TAG, "Failed to create HumanFaceDetect model");
        vSemaphoreDelete(g_mutex);
        g_mutex = nullptr;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Free PSRAM after model:  %" PRIu32 " bytes",
             esp_get_free_heap_size());

    /* ESPDET is single-stage, tune score_thr for precision/recall balance.
     * Start with the default 0.5; lower if faces are missed. */
    g_model->set_score_thr(0.3f, 0);   // lower threshold for stable detection

    ESP_LOGI(TAG, "Face detection model ready");
    return ESP_OK;
}

/* ── Detection ────────────────────────────────────── */

esp_err_t face_detect_run(const uint8_t *img_data,
                          int width, int height, int stride,
                          face_detect_result_t *results)
{
    if (!g_model || !g_mutex || !img_data || !results) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        ESP_LOGW(TAG, "Mutex timeout — model busy");
        return ESP_ERR_TIMEOUT;
    }

    /*
     * Build a dl::image::img_t from the raw RGB565 buffer.
     * The struct is POD (from dl_image.hpp):
     *   struct img_t {
     *       void       *data;
     *       int         width;
     *       int         height;
     *       pix_type_t  pix_type;  // DL_IMAGE_PIX_TYPE_RGB565 = 0
     *       ...
     *   };
     *
     * NOTE: The model may internally resize.  If the image is large
     * (e.g. 480×640), it will be down-scaled to the model's expected
     * input (e.g. 240×320).  For better performance, pre-scale in
     * hardware (PPA) or software before calling this function.
     */
    dl::image::img_t img;
    img.data     = const_cast<uint8_t *>(img_data);
    img.width    = (uint16_t)width;
    img.height   = (uint16_t)height;
    img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;

    /*
     * Run inference.  The model returns a reference to an internal
     * std::list<dl::detect::result_t>.  Each result_t has:
     *   - box[4]      : [x1, y1, x2, y2] in model-input space
     *   - score       : confidence
     *   - keypoint[10]: 5 facial landmarks (may be empty if model lacks them)
     */
    auto &det_res = g_model->run(img);

    results->count      = 0;
    results->img_width  = width;
    results->img_height = height;

    for (const auto &r : det_res) {
        if (results->count >= FACE_DETECT_MAX_FACES) break;

        face_detect_face_t *f = &results->faces[results->count];

        f->box[0] = r.box[0];   // x1
        f->box[1] = r.box[1];   // y1
        f->box[2] = r.box[2];   // x2
        f->box[3] = r.box[3];   // y2
        f->score  = r.score;

        if (!r.keypoint.empty() && r.keypoint.size() >= 10) {
            for (int k = 0; k < 10; k++) {
                f->keypoint[k] = r.keypoint[k];
            }
        } else {
            for (int k = 0; k < 10; k++) {
                f->keypoint[k] = 0.0f;
            }
        }

        results->count++;
    }

    xSemaphoreGive(g_mutex);
    return ESP_OK;
}

/* ── De-initialisation ────────────────────────────── */

void face_detect_deinit(void)
{
    if (g_mutex) {
        xSemaphoreTake(g_mutex, portMAX_DELAY);
    }

    if (g_model) {
        ESP_LOGI(TAG, "Destroying face detection model...");
        delete g_model;
        g_model = nullptr;
    }

    if (g_mutex) {
        xSemaphoreGive(g_mutex);
        vSemaphoreDelete(g_mutex);
        g_mutex = nullptr;
    }

    ESP_LOGI(TAG, "Face detection deinitialised");
}
