/*
 * bt_app_core.h
 * Bluetooth application task infrastructure + I2S ringbuffer task
 */

#ifndef __BT_APP_CORE_H__
#define __BT_APP_CORE_H__

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

/* log tag */
#define BT_APP_CORE_TAG "BT_APP_CORE"

/* BT app message --- passed between callbacks and the dispatch task */
typedef void (*bt_app_cb_t)(uint16_t event, void *param);

typedef struct {
    bt_app_cb_t cb;    /* callback function */
    uint16_t    event; /* message event id */
    void       *param; /* parameter (heap-allocated copy) */
} bt_app_msg_t;

/**
 * @brief  Send a message to the BT application task
 */
bool bt_app_work_dispatch(bt_app_cb_t cb, uint16_t event, void *param, int param_len);

/**
 * @brief  Start the BT application task
 */
void bt_app_task_start_up(void);

/**
 * @brief  Shut down the BT application task
 */
void bt_app_task_shut_down(void);

/**
 * @brief  Start up the I2S output task (creates ringbuffer + writer task)
 */
void bt_i2s_task_start_up(void);

/**
 * @brief  Shut down the I2S output task
 */
void bt_i2s_task_shut_down(void);

/**
 * @brief  Write decoded PCM data into the I2S ringbuffer
 *
 * @param [in] data  pointer to PCM data
 * @param [in] size  data length in bytes
 *
 * @return  number of bytes written (0 if dropped)
 */
size_t write_ringbuf(const uint8_t *data, size_t size);

#endif /* __BT_APP_CORE_H__ */
