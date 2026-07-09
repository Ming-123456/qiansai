/*
 * Face Detection Wrapper — C-compatible API for ESP-DL HumanFaceDetect model
 *
 * Usage:
 *   1. face_detect_init() once at startup.
 *   2. face_detect_run() on a frame to get bounding boxes + keypoints.
 *   3. face_detect_deinit() at shutdown.
 *
 * Thread-safe: yes (internal mutex).
 * Memory:        model weights live in flash; runtime buffers in PSRAM.
 */
#pragma once

#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Result structures ────────────────────────────── */

/** Maximum number of faces the detector can return per frame. */
#define FACE_DETECT_MAX_FACES  8

/** One detected face. Box coordinates are in the original image pixel space. */
typedef struct {
    float box[4];        /* [x1, y1, x2, y2] — top-left, bottom-right */
    float score;         /* confidence [0, 1] */
    float keypoint[10];  /* 5 facial landmarks: (x0,y0)...(x4,y4) for
                            left-eye, right-eye, nose, left-mouth, right-mouth */
} face_detect_face_t;

/** Full detection result for one frame. */
typedef struct {
    face_detect_face_t faces[FACE_DETECT_MAX_FACES];
    int  count;          /* number of faces actually detected (0..MAX) */
    int  img_width;      /* original image width passed to run() */
    int  img_height;     /* original image height passed to run() */
} face_detect_result_t;

/* ── API ──────────────────────────────────────────── */

/**
 * @brief  Initialise the face-detection model.
 *
 * Call once at startup (after PSRAM is available).  The model weights are
 * stored in flash / on SD card (depending on sdkconfig).
 *
 * @return ESP_OK on success.
 */
esp_err_t face_detect_init(void);

/**
 * @brief  Run face detection on an RGB565 image.
 *
 * @param img_data   Pointer to RGB565 pixel data (top-left origin).
 * @param width      Image width in pixels.
 * @param height     Image height in pixels.
 * @param stride     Row stride in bytes (usually width*2).
 * @param results    Output structure (caller-allocated).  Box coordinates
 *                   are in the original (width × height) pixel space.
 *
 * @return ESP_OK on success.  results->count == 0 means no face found.
 *
 * @note  This function is thread-safe (internal mutex) but the model runs
 *        synchronously — call from a low-priority task to avoid blocking
 *        the video pipeline.
 */
esp_err_t face_detect_run(const uint8_t *img_data,
                          int width, int height, int stride,
                          face_detect_result_t *results);

/**
 * @brief  Release the model and all associated memory.
 */
void face_detect_deinit(void);

#ifdef __cplusplus
}
#endif
