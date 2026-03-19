/*
 * main.c — Kratradio-V2 Bluetooth Speaker
 *
 * Initialises Classic Bluetooth in A2DP Sink mode so the ESP32 appears as
 * a Bluetooth speaker named "Kratradio-V2".  A phone or laptop can pair
 * with it and stream audio.  Audio data arrives in bt_app_a2d_data_cb()
 * (bt_app_av.c) — currently logged; I2S output will be added later.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

#include "bt_app_core.h"
#include "bt_app_av.h"

#define TAG "KRATRADIO"
#define DEVICE_NAME "Kratradio-V2"

/* event for stack up */
enum {
    BT_APP_EVT_STACK_UP = 0,
};

/* ---- helper ---- */
static char *bda2str(uint8_t *bda, char *str, size_t size)
{
    if (bda == NULL || str == NULL || size < 18) return NULL;
    sprintf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return str;
}

/* ---- GAP callback ---- */
static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Authentication success: %s", param->auth_cmpl.device_name);
            ESP_LOG_BUFFER_HEX(TAG, param->auth_cmpl.bda, ESP_BD_ADDR_LEN);
        } else {
            ESP_LOGW(TAG, "Authentication failed, status: %d", param->auth_cmpl.stat);
        }
        break;

    case ESP_BT_GAP_ENC_CHG_EVT: {
        const char *enc_str[] = {"OFF", "E0", "AES"};
        uint8_t *bda = (uint8_t *)param->enc_chg.bda;
        ESP_LOGI(TAG, "Encryption to [%02x:%02x:%02x:%02x:%02x:%02x] changed to %s",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                 enc_str[param->enc_chg.enc_mode]);
        break;
    }

    /* SSP events — auto-accept for a speaker (no display / no keyboard) */
    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP confirm request, num_val: %" PRIu32, param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(TAG, "SSP passkey notify: %" PRIu32, param->key_notif.passkey);
        break;

    case ESP_BT_GAP_KEY_REQ_EVT:
        ESP_LOGI(TAG, "SSP passkey request");
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
        ESP_LOGI(TAG, "Legacy PIN request — replying 1234");
        {
            esp_bt_pin_code_t pin = {'1', '2', '3', '4'};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        }
        break;

    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "GAP mode changed: mode=%d, interval=%.2f ms",
                 param->mode_chg.mode, param->mode_chg.interval * 0.625);
        break;

    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT: {
        uint8_t *bda = (uint8_t *)param->acl_conn_cmpl_stat.bda;
        ESP_LOGI(TAG, "ACL connected [%02x:%02x:%02x:%02x:%02x:%02x] status: 0x%x",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                 param->acl_conn_cmpl_stat.stat);
        break;
    }

    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT: {
        uint8_t *bda = (uint8_t *)param->acl_disconn_cmpl_stat.bda;
        ESP_LOGI(TAG, "ACL disconnected [%02x:%02x:%02x:%02x:%02x:%02x] reason: 0x%x",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                 param->acl_disconn_cmpl_stat.reason);
        break;
    }

    default:
        ESP_LOGD(TAG, "GAP event: %d", event);
        break;
    }
}

/* ---- Called once the BT stack is up (dispatched via bt_app_work_dispatch) ---- */
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param)
{
    switch (event) {
    case BT_APP_EVT_STACK_UP: {
        char bda_str[18] = {0};

        /* Set device name */
        esp_bt_gap_set_device_name(DEVICE_NAME);
        ESP_LOGI(TAG, "Device name: %s", DEVICE_NAME);

        /* Register GAP callback */
        esp_bt_gap_register_callback(bt_gap_cb);

        /* ---- Set Class of Device: Audio/Video – Loudspeaker ---- */
        esp_bt_cod_t cod;
        cod.reserved_2 = 0;
        cod.minor      = 5;   /* Loudspeaker */
        cod.major      = 4;   /* Audio/Video */
        cod.service    = 0x120; /* Audio (bit 8) + Rendering (bit 5) */
        cod.reserved_8 = 0;
        esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);

        /* ---- Secure Simple Pairing: NoInputNoOutput for a speaker ---- */
        esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
        esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE; /* NoInputNoOutput — just works */
        esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));

        /* Legacy pairing fallback: fixed PIN 1234 */
        esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
        esp_bt_pin_code_t pin_code;
        pin_code[0] = '1'; pin_code[1] = '2';
        pin_code[2] = '3'; pin_code[3] = '4';
        esp_bt_gap_set_pin(pin_type, 4, pin_code);

        /* ---- AVRCP Controller ---- */
        esp_avrc_ct_register_callback(bt_app_avrc_ct_cb);
        esp_avrc_ct_init();

        /* ---- A2DP Sink ---- */
        esp_a2d_register_callback(bt_app_a2d_cb);
        esp_a2d_sink_register_data_callback(bt_app_a2d_data_cb);
        esp_a2d_sink_init();

        /* ---- Make discoverable & connectable ---- */
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);

        ESP_LOGI(TAG, "Own BD Addr: [%s]",
                 bda2str((uint8_t *)esp_bt_dev_get_address(), bda_str, sizeof(bda_str)));
        ESP_LOGI(TAG, "Bluetooth A2DP Sink ready — waiting for connections...");
        break;
    }
    default:
        ESP_LOGW(TAG, "Unhandled stack event: %d", event);
        break;
    }
}

void app_main(void)
{
    esp_err_t ret;

    /* ---------- 1. NVS (required by BT stack) ---------- */
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ---------- 2. Release memory for BLE (we only need Classic BT) ---------- */
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    /* ---------- 3. BT Controller ---------- */
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    /* ---------- 4. Bluedroid (with SSP enabled) ---------- */
    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    /* ssp_en defaults to true in BT_BLUEDROID_INIT_CONFIG_DEFAULT */
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    /* ---------- 5. Start app task & trigger stack-up handler ---------- */
    bt_app_task_start_up();
    bt_app_work_dispatch(bt_av_hdl_stack_evt, BT_APP_EVT_STACK_UP, NULL, 0);
}
