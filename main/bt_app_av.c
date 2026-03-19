/*
 * bt_app_av.c
 * Bluetooth A2DP Sink & AVRCP controller event handling
 *
 * Audio data arriving via A2DP is written to a ringbuffer that is drained
 * by the I2S writer task in bt_app_core.c → actual audio output on I2S pins.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

#include "driver/i2s_std.h"
#include "bt_app_av.h"
#include "bt_app_core.h"

#define BT_AV_TAG "BT_AV"

/* ---- I2S pin configuration (override via Kconfig.projbuild) ---- */
#define I2S_BCK_PIN   CONFIG_I2S_BCK_PIN
#define I2S_LRCK_PIN  CONFIG_I2S_LRCK_PIN
#define I2S_DATA_PIN  CONFIG_I2S_DATA_PIN

/* ---- state ---- */
static uint32_t s_pkt_cnt = 0;
static esp_a2d_audio_state_t s_audio_state = ESP_A2D_AUDIO_STATE_STOPPED;

static const char *s_a2d_conn_state_str[] = {"Disconnected", "Connecting", "Connected", "Disconnecting"};
static const char *s_a2d_audio_state_str[] = {"Suspended", "Started"};

/* ---- I2S channel handle (shared with bt_app_core.c via extern) ---- */
i2s_chan_handle_t tx_chan = NULL;

/* ========================== I2S driver ========================== */

static void bt_i2s_driver_install(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;   /* zero-fill DMA buffer on underrun */

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                     I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCK_PIN,
            .ws   = I2S_LRCK_PIN,
            .dout = I2S_DATA_PIN,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };

    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_chan, NULL));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));
    ESP_LOGI(BT_AV_TAG, "I2S driver installed (BCK=%d, LRCK=%d, DATA=%d)",
             I2S_BCK_PIN, I2S_LRCK_PIN, I2S_DATA_PIN);
}

static void bt_i2s_driver_uninstall(void)
{
    if (tx_chan) {
        ESP_ERROR_CHECK(i2s_channel_disable(tx_chan));
        ESP_ERROR_CHECK(i2s_del_channel(tx_chan));
        tx_chan = NULL;
        ESP_LOGI(BT_AV_TAG, "I2S driver uninstalled");
    }
}

/* ========================== A2DP data callback ========================== */

void bt_app_a2d_data_cb(const uint8_t *data, uint32_t len)
{
    /* push decoded PCM into the ringbuffer → I2S task drains it */
    write_ringbuf(data, len);

    if (++s_pkt_cnt % 100 == 0) {
        ESP_LOGI(BT_AV_TAG, "Audio packet count: %" PRIu32, s_pkt_cnt);
    }
}

/* ============= A2DP event handler (dispatched in app task) ============= */

static void bt_app_a2d_handler(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;

    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT: {
        uint8_t *bda = a2d->conn_stat.remote_bda;
        ESP_LOGI(BT_AV_TAG, "A2DP connection state: %s [%02x:%02x:%02x:%02x:%02x:%02x]",
                 s_a2d_conn_state_str[a2d->conn_stat.state],
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);

        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
            bt_i2s_driver_uninstall();
            bt_i2s_task_shut_down();
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
            bt_i2s_driver_install();
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
            bt_i2s_task_start_up();
        }
        break;
    }

    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "A2DP audio state: %s", s_a2d_audio_state_str[a2d->audio_stat.state]);
        s_audio_state = a2d->audio_stat.state;
        if (s_audio_state == ESP_A2D_AUDIO_STATE_STARTED) {
            s_pkt_cnt = 0;
        }
        break;

    case ESP_A2D_AUDIO_CFG_EVT: {
        esp_a2d_mcc_t *mcc = &a2d->audio_cfg.mcc;
        ESP_LOGI(BT_AV_TAG, "A2DP audio config, codec type: %d", mcc->type);

        if (mcc->type == ESP_A2D_MCT_SBC) {
            int sample_rate = 16000;
            int ch_count = 2;

            if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_32K)      sample_rate = 32000;
            else if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_44K)  sample_rate = 44100;
            else if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_48K)  sample_rate = 48000;

            if (mcc->cie.sbc_info.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO)   ch_count = 1;

            /* reconfigure I2S clock & slot to match the incoming stream */
            i2s_channel_disable(tx_chan);
            i2s_std_clk_config_t  clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
            i2s_std_slot_config_t slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(
                                                  I2S_DATA_BIT_WIDTH_16BIT, ch_count);
            i2s_channel_reconfig_std_clock(tx_chan, &clk_cfg);
            i2s_channel_reconfig_std_slot(tx_chan, &slot_cfg);
            i2s_channel_enable(tx_chan);

            ESP_LOGI(BT_AV_TAG, "Audio configured: %d Hz, %d ch", sample_rate, ch_count);
        }
        break;
    }

    case ESP_A2D_PROF_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "A2DP PROF STATE: %s",
                 a2d->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS ? "Init OK" : "Deinit OK");
        break;

    case ESP_A2D_SNK_PSC_CFG_EVT:
        ESP_LOGI(BT_AV_TAG, "PSC capabilities: 0x%x %s",
                 a2d->a2d_psc_cfg_stat.psc_mask,
                 (a2d->a2d_psc_cfg_stat.psc_mask & ESP_A2D_PSC_DELAY_RPT)
                     ? "(delay reporting supported)" : "");
        break;

    case ESP_A2D_SNK_SET_DELAY_VALUE_EVT:
        if (a2d->a2d_set_delay_value_stat.set_state == ESP_A2D_SET_INVALID_PARAMS) {
            ESP_LOGW(BT_AV_TAG, "Set delay report: invalid params");
        } else {
            ESP_LOGI(BT_AV_TAG, "Set delay report: %u × 0.1 ms",
                     a2d->a2d_set_delay_value_stat.delay_value);
        }
        break;

    case ESP_A2D_SNK_GET_DELAY_VALUE_EVT:
        ESP_LOGI(BT_AV_TAG, "Get delay report: %u × 0.1 ms",
                 a2d->a2d_get_delay_value_stat.delay_value);
        /* add 5 ms application-layer delay */
        esp_a2d_sink_set_delay_value(a2d->a2d_get_delay_value_stat.delay_value + 50);
        break;

    default:
        ESP_LOGW(BT_AV_TAG, "Unhandled A2DP event: %d", event);
        break;
    }
}

/* ========================== A2DP callback ========================== */

void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_PROF_STATE_EVT:
    case ESP_A2D_SNK_PSC_CFG_EVT:
    case ESP_A2D_SNK_SET_DELAY_VALUE_EVT:
    case ESP_A2D_SNK_GET_DELAY_VALUE_EVT:
        bt_app_work_dispatch((bt_app_cb_t)bt_app_a2d_handler, (uint16_t)event,
                             param, sizeof(esp_a2d_cb_param_t));
        break;
    default:
        ESP_LOGW(BT_AV_TAG, "Invalid A2DP event: %d", event);
        break;
    }
}

/* ============= AVRC CT handler (dispatched in app task) ============= */

static void bt_app_avrc_ct_handler(uint16_t event, void *param)
{
    esp_avrc_ct_cb_param_t *rc = (esp_avrc_ct_cb_param_t *)param;

    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "AVRC conn state: %s [%02x:%02x:%02x:%02x:%02x:%02x]",
                 rc->conn_stat.connected ? "Connected" : "Disconnected",
                 rc->conn_stat.remote_bda[0], rc->conn_stat.remote_bda[1],
                 rc->conn_stat.remote_bda[2], rc->conn_stat.remote_bda[3],
                 rc->conn_stat.remote_bda[4], rc->conn_stat.remote_bda[5]);
        break;

    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(BT_AV_TAG, "AVRC passthrough rsp: key 0x%x, state %d",
                 rc->psth_rsp.key_code, rc->psth_rsp.key_state);
        break;

    case ESP_AVRC_CT_METADATA_RSP_EVT:
        ESP_LOGI(BT_AV_TAG, "AVRC metadata: attr_id 0x%x, len %d",
                 rc->meta_rsp.attr_id, rc->meta_rsp.attr_length);
        if (rc->meta_rsp.attr_text) {
            ESP_LOGI(BT_AV_TAG, "  %s", rc->meta_rsp.attr_text);
        }
        break;

    default:
        ESP_LOGW(BT_AV_TAG, "Unhandled AVRC event: %d", event);
        break;
    }
}

/* ========================== AVRC controller callback ========================== */

void bt_app_avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    bt_app_work_dispatch((bt_app_cb_t)bt_app_avrc_ct_handler, (uint16_t)event,
                         param, sizeof(esp_avrc_ct_cb_param_t));
}
