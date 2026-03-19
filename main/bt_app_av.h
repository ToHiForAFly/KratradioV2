/*
 * bt_app_av.h
 * Bluetooth A2DP sink & AVRCP event handling
 */

#ifndef __BT_APP_AV_H__
#define __BT_APP_AV_H__

#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

/**
 * @brief  Handle A2DP sink callback events (dispatched via bt_app_work_dispatch)
 */
void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);

/**
 * @brief  Handle A2DP sink data — called when audio data arrives
 */
void bt_app_a2d_data_cb(const uint8_t *data, uint32_t len);

/**
 * @brief  Handle AVRCP controller callback events
 */
void bt_app_avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param);

#endif /* __BT_APP_AV_H__ */
