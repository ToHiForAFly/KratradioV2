/*
 * bt_app_core.c
 * Bluetooth application task + I2S ringbuffer writer task
 *
 * Audio data from A2DP arrives via write_ringbuf() and is drained
 * to the I2S TX channel by a dedicated high-priority task.
 */

#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"
#include "driver/i2s_std.h"
#include "bt_app_core.h"

/* ---- Ringbuffer water-level thresholds (bytes) ---- */
#define RINGBUF_HIGHEST_WATER_LEVEL    (32 * 1024)
#define RINGBUF_PREFETCH_WATER_LEVEL   (20 * 1024)

enum {
    RINGBUFFER_MODE_PROCESSING,    /* I2S is draining, ringbuf accepting data */
    RINGBUFFER_MODE_PREFETCHING,   /* I2S is waiting, ringbuf is filling up   */
    RINGBUFFER_MODE_DROPPING       /* ringbuf full, dropping incoming data     */
};

/* -------------------- Static variables -------------------- */
static QueueHandle_t      s_bt_app_queue       = NULL;
static TaskHandle_t       s_bt_app_task        = NULL;
static TaskHandle_t       s_bt_i2s_task        = NULL;
static RingbufHandle_t    s_ringbuf_i2s        = NULL;
static SemaphoreHandle_t  s_i2s_write_semaphore = NULL;
static uint16_t           ringbuffer_mode      = RINGBUFFER_MODE_PROCESSING;

/* The I2S TX channel handle — created in bt_app_av.c */
extern i2s_chan_handle_t tx_chan;

/* ==================== BT App task ==================== */

static bool bt_app_send_msg(bt_app_msg_t *msg)
{
    if (s_bt_app_queue == NULL) {
        ESP_LOGE(BT_APP_CORE_TAG, "Queue not initialised");
        return false;
    }
    if (xQueueSend(s_bt_app_queue, msg, 10 / portTICK_PERIOD_MS) != pdTRUE) {
        ESP_LOGE(BT_APP_CORE_TAG, "Queue full, message dropped");
        return false;
    }
    return true;
}

static void bt_app_task_handler(void *arg)
{
    bt_app_msg_t msg;
    for (;;) {
        if (xQueueReceive(s_bt_app_queue, &msg, portMAX_DELAY) == pdTRUE) {
            if (msg.cb) {
                msg.cb(msg.event, msg.param);
            }
            if (msg.param) {
                free(msg.param);
            }
        }
    }
}

bool bt_app_work_dispatch(bt_app_cb_t cb, uint16_t event, void *param, int param_len)
{
    bt_app_msg_t msg = {0};
    msg.cb    = cb;
    msg.event = event;

    if (param_len > 0 && param != NULL) {
        msg.param = malloc(param_len);
        if (msg.param == NULL) {
            ESP_LOGE(BT_APP_CORE_TAG, "malloc failed");
            return false;
        }
        memcpy(msg.param, param, param_len);
    }

    return bt_app_send_msg(&msg);
}

void bt_app_task_start_up(void)
{
    s_bt_app_queue = xQueueCreate(10, sizeof(bt_app_msg_t));
    xTaskCreate(bt_app_task_handler, "BtAppTask", 3072, NULL, 10, &s_bt_app_task);
}

void bt_app_task_shut_down(void)
{
    if (s_bt_app_task) {
        vTaskDelete(s_bt_app_task);
        s_bt_app_task = NULL;
    }
    if (s_bt_app_queue) {
        vQueueDelete(s_bt_app_queue);
        s_bt_app_queue = NULL;
    }
}

/* ==================== I2S ringbuffer task ==================== */

static void bt_i2s_task_handler(void *arg)
{
    uint8_t *data = NULL;
    size_t item_size = 0;
    /*
     * DMA-friendly chunk size:
     * dma_frame_num(240) * dma_desc_num(6) = 1440 bytes per round-trip
     */
    const size_t item_size_upto = 240 * 6;
    size_t bytes_written = 0;

    for (;;) {
        /* wait until the prefetch level is reached */
        if (pdTRUE == xSemaphoreTake(s_i2s_write_semaphore, portMAX_DELAY)) {
            for (;;) {
                item_size = 0;
                data = (uint8_t *)xRingbufferReceiveUpTo(s_ringbuf_i2s, &item_size,
                                                          pdMS_TO_TICKS(20), item_size_upto);
                if (item_size == 0) {
                    ESP_LOGI(BT_APP_CORE_TAG, "Ringbuffer underflow → PREFETCHING");
                    ringbuffer_mode = RINGBUFFER_MODE_PREFETCHING;
                    break;
                }

                i2s_channel_write(tx_chan, data, item_size, &bytes_written, portMAX_DELAY);
                vRingbufferReturnItem(s_ringbuf_i2s, (void *)data);
            }
        }
    }
}

void bt_i2s_task_start_up(void)
{
    ESP_LOGI(BT_APP_CORE_TAG, "I2S task starting → PREFETCHING");
    ringbuffer_mode = RINGBUFFER_MODE_PREFETCHING;

    if ((s_i2s_write_semaphore = xSemaphoreCreateBinary()) == NULL) {
        ESP_LOGE(BT_APP_CORE_TAG, "Semaphore create failed");
        return;
    }
    if ((s_ringbuf_i2s = xRingbufferCreate(RINGBUF_HIGHEST_WATER_LEVEL, RINGBUF_TYPE_BYTEBUF)) == NULL) {
        ESP_LOGE(BT_APP_CORE_TAG, "Ringbuffer create failed");
        return;
    }
    xTaskCreate(bt_i2s_task_handler, "BtI2STask", 2048, NULL,
                configMAX_PRIORITIES - 3, &s_bt_i2s_task);
}

void bt_i2s_task_shut_down(void)
{
    if (s_bt_i2s_task) {
        vTaskDelete(s_bt_i2s_task);
        s_bt_i2s_task = NULL;
    }
    if (s_ringbuf_i2s) {
        vRingbufferDelete(s_ringbuf_i2s);
        s_ringbuf_i2s = NULL;
    }
    if (s_i2s_write_semaphore) {
        vSemaphoreDelete(s_i2s_write_semaphore);
        s_i2s_write_semaphore = NULL;
    }
}

size_t write_ringbuf(const uint8_t *data, size_t size)
{
    size_t item_size = 0;
    BaseType_t done = pdFALSE;

    if (ringbuffer_mode == RINGBUFFER_MODE_DROPPING) {
        ESP_LOGW(BT_APP_CORE_TAG, "Ringbuffer full — dropping packet");
        vRingbufferGetInfo(s_ringbuf_i2s, NULL, NULL, NULL, NULL, &item_size);
        if (item_size <= RINGBUF_PREFETCH_WATER_LEVEL) {
            ESP_LOGI(BT_APP_CORE_TAG, "Ringbuffer drained → PROCESSING");
            ringbuffer_mode = RINGBUFFER_MODE_PROCESSING;
        }
        return 0;
    }

    done = xRingbufferSend(s_ringbuf_i2s, (void *)data, size, (TickType_t)0);

    if (!done) {
        ESP_LOGW(BT_APP_CORE_TAG, "Ringbuffer overflow → DROPPING");
        ringbuffer_mode = RINGBUFFER_MODE_DROPPING;
    }

    if (ringbuffer_mode == RINGBUFFER_MODE_PREFETCHING) {
        vRingbufferGetInfo(s_ringbuf_i2s, NULL, NULL, NULL, NULL, &item_size);
        if (item_size >= RINGBUF_PREFETCH_WATER_LEVEL) {
            ESP_LOGI(BT_APP_CORE_TAG, "Ringbuffer prefetched → PROCESSING");
            ringbuffer_mode = RINGBUFFER_MODE_PROCESSING;
            xSemaphoreGive(s_i2s_write_semaphore);
        }
    }

    return done ? size : 0;
}
