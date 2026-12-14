#include "a2dp_source.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "audio_in.h"
#include "esp_a2dp_api.h"
#include "esp_aac_enc.h"
#include "esp_audio_enc.h"
#include "esp_avrc_api.h"
#include "esp_bt_defs.h"
#include "esp_check.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_sbc_enc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "a2dp_source";

/* How long one scan runs, in units of 1.28 s. Kept short: an inquiry
 * transmits without pause on every channel, and with the host's Wi-Fi
 * antenna a few centimetres away it starves the host's stream for as long
 * as it runs (measured: the DAC ran dry within 4 s of a 10 s scan, and at
 * the lowest TX power just the same). A speaker in the room answers in the
 * first seconds. */
#define A2DP_SCAN_LENGTH 4
/* The stream is started when the bus is clocked and stopped when it has
 * gone quiet, checked on this period. Bluedroid's media control is a
 * request/ack pair, so the state below is the request in flight. */
#define A2DP_MEDIA_TICK_US (500 * 1000)

typedef enum {
    MEDIA_IDLE,
    MEDIA_CHECKING,
    MEDIA_STARTING,
    MEDIA_STARTED,
    MEDIA_STOPPING,
} media_state_t;

static a2dp_source_listener_t s_listener;
static bool s_up;
static bool s_connected;
static esp_bd_addr_t s_peer;
static bool s_scanning;
static media_state_t s_media;
static esp_timer_handle_t s_media_timer;
static uint8_t s_transaction;
static bool s_peer_takes_volume;

static uint8_t a2dp_next_transaction(void)
{
    s_transaction = (uint8_t)((s_transaction + 1U) & 0x0FU);
    return s_transaction;
}

/* The encoder: what the pull used to be. A task of its own takes PCM from
 * audio_in - 44.1 kHz stereo, as much as the bus delivered, silence for the
 * rest - encodes it in the format the speaker agreed on, and pushes the
 * frames to it. The link and the MTU are the connection's; the format is the
 * negotiation's, held here for the task. */
#define A2DP_STREAM_TASK_STACK 4096
#define A2DP_STREAM_TASK_PRIO 10
#define A2DP_STREAM_STOP_WAIT_MS 3000U
#define A2DP_SEND_RETRY_MAX 10U
#define A2DP_SEND_RETRY_MS 2U
/* The A2DP payload's headroom under the MTU: the RTP framing, the way the
 * stack counts it. */
#define A2DP_MTU_OVERHEAD 20U

static esp_a2d_conn_hdl_t s_conn_hdl;
static uint16_t s_audio_mtu;
static esp_a2d_mcc_t s_stream_mcc;
static bool s_stream_mcc_valid;
static TaskHandle_t s_stream_task;
static volatile bool s_stream_run;

typedef struct {
    esp_audio_enc_handle_t enc_hdl;
    esp_audio_type_t enc_type;
    uint8_t *pcm;      /* what the encoder eats, in its own shape */
    uint8_t *stereo;   /* audio_in's shape, before the downmix */
    uint8_t *encoded;
    int inbuf_sz;
    int outbuf_sz;
    int sample_rate_hz;
    int channels;
    uint32_t samples_per_frame;
    uint64_t frame_us;
    int64_t next_frame_us;
    uint32_t rtp_ts;
    uint8_t sbc_block;
} a2dp_stream_ctx_t;

static uint32_t a2dp_m24_bitrate_bps(const esp_a2d_cie_m24_t *m24)
{
    return ((uint32_t)(m24->br1 & ESP_A2D_M24_CIE_BR1_MSK) << 16) |
           ((uint32_t)(m24->br2 & ESP_A2D_M24_CIE_BR2_MSK) << 8) |
           (uint32_t)(m24->br3 & ESP_A2D_M24_CIE_BR3_MSK);
}

/* The speaker agreed to one rate and one channel count; the CIE is how it
 * says them. The bus feeds 44.1 kHz stereo and nothing else, so that is the
 * fallback when the CIE is not what was expected. */
static bool a2dp_stream_open(a2dp_stream_ctx_t *ctx)
{
    const esp_a2d_mcc_t *mcc = &s_stream_mcc;
    esp_audio_enc_config_t enc_cfg = {0};

    if (mcc->type == ESP_A2D_MCT_M24) {
        const esp_a2d_cie_m24_t *m24 = &mcc->cie.m24_info;
        esp_aac_enc_config_t aac_cfg = {
            .sample_rate = 44100,
            .channel = (m24->ch & ESP_A2D_M24_CIE_CH_1) != 0U ? ESP_AUDIO_MONO : ESP_AUDIO_DUAL,
            .bits_per_sample = ESP_AUDIO_BIT16,
            .bitrate = 128000,
            .adts_used = false,
        };
        const uint8_t sf2 = m24->samp_freq2;
        const uint8_t sf1 = m24->samp_freq1;
        if (sf2 & ESP_A2D_M24_CIE_SF2_48K) aac_cfg.sample_rate = 48000;
        else if (sf1 & ESP_A2D_M24_CIE_SF1_44K) aac_cfg.sample_rate = 44100;
        else if (sf1 & ESP_A2D_M24_CIE_SF1_32K) aac_cfg.sample_rate = 32000;
        const uint32_t br = a2dp_m24_bitrate_bps(m24);
        aac_cfg.bitrate = br > 0U ? (int)br : 0; /* zero is VBR, the negotiation allowed it */
        enc_cfg.type = ESP_AUDIO_TYPE_AAC;
        enc_cfg.cfg = &aac_cfg;
        enc_cfg.cfg_sz = sizeof(aac_cfg);
        ctx->enc_type = ESP_AUDIO_TYPE_AAC;
        const esp_audio_err_t reg = esp_aac_enc_register();
        if (reg != ESP_AUDIO_ERR_OK && reg != ESP_AUDIO_ERR_ALREADY_EXIST) {
            ESP_LOGE(TAG, "the AAC encoder would not register");
            return false;
        }
    } else if (mcc->type == ESP_A2D_MCT_SBC) {
        const esp_a2d_cie_sbc_t *sbc = &mcc->cie.sbc_info;
        esp_sbc_enc_config_t sbc_cfg = ESP_SBC_STD_ENC_CONFIG_DEFAULT();
        sbc_cfg.sbc_mode = ESP_SBC_MODE_STD;
        sbc_cfg.sample_rate = (sbc->samp_freq & ESP_A2D_SBC_CIE_SF_44K) != 0U ? 44100U : 48000U;
        sbc_cfg.bits_per_sample = 16U;
        if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) sbc_cfg.ch_mode = ESP_SBC_CH_MODE_MONO;
        else if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL) sbc_cfg.ch_mode = ESP_SBC_CH_MODE_DUAL;
        else if (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO) sbc_cfg.ch_mode = ESP_SBC_CH_MODE_JOINT_STEREO;
        else sbc_cfg.ch_mode = ESP_SBC_CH_MODE_STEREO;
        sbc_cfg.allocation_method = (sbc->alloc_mthd & ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS) != 0U
                                       ? ESP_SBC_ALLOC_LOUDNESS
                                       : ESP_SBC_ALLOC_SNR;
        if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_4) sbc_cfg.block_length = 4;
        else if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_8) sbc_cfg.block_length = 8;
        else if (sbc->block_len & ESP_A2D_SBC_CIE_BLOCK_LEN_12) sbc_cfg.block_length = 12;
        else sbc_cfg.block_length = 16;
        sbc_cfg.sub_bands_num = (sbc->num_subbands & ESP_A2D_SBC_CIE_NUM_SUBBANDS_8) != 0U ? 8U : 4U;
        /* Not negotiated: ours to choose. 64 is the quality the A2DP
         * examples settle on at 44.1 kHz, and the speaker decodes what
         * the stream says. */
        sbc_cfg.bitpool = 64;
        enc_cfg.type = ESP_AUDIO_TYPE_SBC;
        enc_cfg.cfg = &sbc_cfg;
        enc_cfg.cfg_sz = sizeof(sbc_cfg);
        ctx->enc_type = ESP_AUDIO_TYPE_SBC;
        ctx->sbc_block = sbc_cfg.block_length;
        const esp_audio_err_t reg = esp_sbc_enc_register();
        if (reg != ESP_AUDIO_ERR_OK && reg != ESP_AUDIO_ERR_ALREADY_EXIST) {
            ESP_LOGE(TAG, "the SBC encoder would not register");
            return false;
        }
    } else {
        ESP_LOGE(TAG, "no format to encode");
        return false;
    }

    esp_audio_enc_handle_t hdl = NULL;
    if (esp_audio_enc_open(&enc_cfg, &hdl) != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(TAG, "the encoder would not open");
        return false;
    }
    ctx->enc_hdl = hdl;
    (void)esp_audio_enc_get_frame_size(hdl, &ctx->inbuf_sz, &ctx->outbuf_sz);
    esp_audio_enc_info_t info = {0};
    (void)esp_audio_enc_get_info(hdl, &info);
    ctx->sample_rate_hz = info.sample_rate > 0U ? (int)info.sample_rate : 44100;
    ctx->channels = info.channel > 0U ? (int)info.channel : 2;
    ctx->samples_per_frame = (uint32_t)(ctx->inbuf_sz / (sizeof(int16_t) * ctx->channels));
    if (ctx->samples_per_frame == 0U) ctx->samples_per_frame = 1024U;
    ESP_LOGI(TAG, "encoder open, %u Hz, %u ch, in %d out %d",
             (unsigned)ctx->sample_rate_hz, (unsigned)ctx->channels, ctx->inbuf_sz, ctx->outbuf_sz);
    return true;
}

static void a2dp_stream_downmix(a2dp_stream_ctx_t *ctx)
{
    int16_t *out = (int16_t *)ctx->pcm;
    const int16_t *in = (const int16_t *)ctx->stereo;
    for (uint32_t i = 0U; i < ctx->samples_per_frame; ++i) {
        out[i] = (int16_t)(((int32_t)in[2U * i] + (int32_t)in[2U * i + 1U]) / 2);
    }
}

static void a2dp_pace_frame(a2dp_stream_ctx_t *ctx)
{
    const int64_t now_us = esp_timer_get_time();
    if (ctx->next_frame_us <= 0) {
        ctx->next_frame_us = now_us + (int64_t)ctx->frame_us;
        return;
    }
    if (now_us < ctx->next_frame_us) {
        const uint32_t wait_ms = (uint32_t)((ctx->next_frame_us - now_us + 999) / 1000);
        if (wait_ms > 0U) (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
    } else if ((uint64_t)(now_us - ctx->next_frame_us) > ctx->frame_us) {
        ctx->next_frame_us = now_us;
    }
    ctx->next_frame_us += (int64_t)ctx->frame_us;
}

static esp_err_t a2dp_send_audio_frame(esp_a2d_audio_buff_t *buff)
{
    for (unsigned retry = 0U; retry < A2DP_SEND_RETRY_MAX && s_stream_run; ++retry) {
        const esp_err_t err = esp_a2d_source_audio_data_send(s_conn_hdl, buff);
        if (err == ESP_OK) return ESP_OK;
        if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_INVALID_SIZE ||
            err == ESP_ERR_INVALID_STATE) {
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(A2DP_SEND_RETRY_MS));
    }
    return ESP_FAIL;
}

static void a2dp_stream_task(void *arg)
{
    (void)arg;
    a2dp_stream_ctx_t ctx = {0};

    if (!a2dp_stream_open(&ctx)) {
        vTaskDelete(NULL);
        return;
    }
    ctx.frame_us = (uint64_t)ctx.samples_per_frame * 1000000ULL / (uint64_t)ctx.sample_rate_hz;
    ctx.next_frame_us = 0;
    const size_t stereo_sz = (size_t)ctx.samples_per_frame * 4U;

    ctx.pcm = malloc((size_t)ctx.inbuf_sz);
    ctx.stereo = malloc(stereo_sz);
    ctx.encoded = malloc((size_t)ctx.outbuf_sz);
    if (ctx.pcm == NULL || ctx.stereo == NULL || ctx.encoded == NULL) {
        ESP_LOGE(TAG, "the stream buffers would not fit");
        goto cleanup;
    }

    ESP_LOGI(TAG, "streaming, %" PRIu64 " us/frame", ctx.frame_us);

    while (s_stream_run) {
        a2dp_pace_frame(&ctx);
        if (!s_stream_run) break;

        (void)audio_in_read(ctx.stereo, stereo_sz);
        if (ctx.channels == 1) a2dp_stream_downmix(&ctx);
        else memcpy(ctx.pcm, ctx.stereo, (size_t)ctx.inbuf_sz);

        esp_audio_enc_in_frame_t in_frame = {.buffer = ctx.pcm, .len = (uint32_t)ctx.inbuf_sz};
        esp_audio_enc_out_frame_t out_frame = {.buffer = ctx.encoded, .len = (uint32_t)ctx.outbuf_sz};
        const esp_audio_err_t enc_ret = esp_audio_enc_process(ctx.enc_hdl, &in_frame, &out_frame);
        if (enc_ret != ESP_AUDIO_ERR_OK || out_frame.encoded_bytes == 0U) {
            ESP_LOGE(TAG, "encode failed: %d", enc_ret);
            continue;
        }

        const uint16_t encoded_bytes = (uint16_t)out_frame.encoded_bytes;
        if (s_audio_mtu == 0U || encoded_bytes > (uint16_t)(s_audio_mtu - A2DP_MTU_OVERHEAD)) {
            ESP_LOGW(TAG, "encoded %u does not fit the MTU %u, drop",
                     (unsigned)encoded_bytes, (unsigned)s_audio_mtu);
            continue;
        }

        esp_a2d_audio_buff_t *buff = esp_a2d_audio_buff_alloc(encoded_bytes);
        if (buff == NULL) {
            ESP_LOGE(TAG, "no buffer for the stream");
            continue;
        }
        buff->data_len = encoded_bytes;
        buff->number_frame = ctx.enc_type == ESP_AUDIO_TYPE_SBC
                                ? (uint16_t)(ctx.samples_per_frame / (uint32_t)ctx.sbc_block)
                                : 1U;
        buff->timestamp = ctx.rtp_ts;
        memcpy(buff->data, ctx.encoded, encoded_bytes);

        if (a2dp_send_audio_frame(buff) != ESP_OK) {
            esp_a2d_audio_buff_free(buff);
            break;
        }
        ctx.rtp_ts += ctx.samples_per_frame;
    }

    ESP_LOGI(TAG, "stream task out");

cleanup:
    free(ctx.pcm);
    free(ctx.stereo);
    free(ctx.encoded);
    if (ctx.enc_hdl != NULL) esp_audio_enc_close(ctx.enc_hdl);
    s_stream_task = NULL;
    s_stream_run = false;
    vTaskDelete(NULL);
}

static esp_err_t a2dp_encode_launch(void)
{
    if (s_stream_task != NULL) return ESP_ERR_INVALID_STATE;
    if (!s_stream_mcc_valid) {
        ESP_LOGE(TAG, "no negotiated format to encode");
        return ESP_ERR_INVALID_STATE;
    }
    s_stream_run = true;
    if (xTaskCreate(a2dp_stream_task, "a2dp_enc", A2DP_STREAM_TASK_STACK, NULL,
                    A2DP_STREAM_TASK_PRIO, &s_stream_task) != pdPASS) {
        ESP_LOGE(TAG, "the encode task would not start");
        s_stream_run = false;
        s_stream_task = NULL;
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void a2dp_encode_stop(void)
{
    TaskHandle_t task = s_stream_task;
    if (task == NULL) return;
    s_stream_run = false;
    xTaskNotifyGive(task);
    for (unsigned waited_ms = 0U; waited_ms < A2DP_STREAM_STOP_WAIT_MS; waited_ms += 10U) {
        if (s_stream_task == NULL) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_stream_task != NULL) {
        ESP_LOGW(TAG, "the encode task would not stop, deleted");
        vTaskDelete(s_stream_task);
        s_stream_task = NULL;
        s_stream_run = false;
    }
    s_conn_hdl = 0;
    s_audio_mtu = 0;
}

/* What the speaker may pick, in the order it will pick them: AAC first,
 * SBC to fall back on. Both at 44.1 kHz only: the bus is resampled to
 * 44.1 kHz stereo and nothing else, so a rate we could not feed would be
 * a stream at the wrong speed. */
static void a2dp_register_src_seps(void)
{
    esp_a2d_mcc_t mcc_aac = {0};
    mcc_aac.type = ESP_A2D_MCT_M24;
    mcc_aac.cie.m24_info.drc = ESP_A2D_M24_CIE_DRC_NS;
    mcc_aac.cie.m24_info.obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC |
                                    ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC;
    mcc_aac.cie.m24_info.samp_freq1 = ESP_A2D_M24_CIE_SF1_44K;
    mcc_aac.cie.m24_info.ch = ESP_A2D_M24_CIE_CH_1 | ESP_A2D_M24_CIE_CH_2;
    mcc_aac.cie.m24_info.vbr = ESP_A2D_M24_CIE_VBR_SUPPORT;
    /* 160 kbps, the quality the speaker settles on when we are the ones
     * choosing: one value, not a range, so the encoder knows it exactly. */
    mcc_aac.cie.m24_info.br1 = 0x02 & ESP_A2D_M24_CIE_BR1_MSK;
    mcc_aac.cie.m24_info.br2 = 0x71 & ESP_A2D_M24_CIE_BR2_MSK;
    mcc_aac.cie.m24_info.br3 = 0x00 & ESP_A2D_M24_CIE_BR3_MSK;
    if (esp_a2d_source_register_stream_endpoint(0, &mcc_aac) != ESP_OK) {
        ESP_LOGW(TAG, "the AAC endpoint was refused");
    }

    esp_a2d_mcc_t mcc_sbc = {0};
    mcc_sbc.type = ESP_A2D_MCT_SBC;
    mcc_sbc.cie.sbc_info.samp_freq = ESP_A2D_SBC_CIE_SF_44K;
    mcc_sbc.cie.sbc_info.ch_mode = ESP_A2D_SBC_CIE_CH_MODE_MONO |
                                   ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL |
                                   ESP_A2D_SBC_CIE_CH_MODE_STEREO |
                                   ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
    mcc_sbc.cie.sbc_info.block_len = ESP_A2D_SBC_CIE_BLOCK_LEN_4 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_8 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_12 |
                                     ESP_A2D_SBC_CIE_BLOCK_LEN_16;
    mcc_sbc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_4 |
                                        ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
    mcc_sbc.cie.sbc_info.alloc_mthd = ESP_A2D_SBC_CIE_ALLOC_MTHD_SNR |
                                      ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
    mcc_sbc.cie.sbc_info.min_bitpool = 2;
    mcc_sbc.cie.sbc_info.max_bitpool = 250;
    if (esp_a2d_source_register_stream_endpoint(1, &mcc_sbc) != ESP_OK) {
        ESP_LOGW(TAG, "the SBC endpoint was refused");
    }
}

static void a2dp_media_tick(void *arg)
{
    (void)arg;
    if (!s_connected) return;
    const bool clocked = audio_in_clocked();
    switch (s_media) {
    case MEDIA_IDLE:
        if (clocked) {
            s_media = MEDIA_CHECKING;
            (void)esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        }
        break;
    case MEDIA_STARTED:
        if (!clocked) {
            /* The host stopped clocking - a pause, a source change. The
             * speaker is told rather than fed silence, so it can idle; the
             * encoder goes with the stream, not after it. */
            s_media = MEDIA_STOPPING;
            a2dp_encode_stop();
            (void)esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        }
        break;
    default: break; /* a request is in flight; its ack moves the state */
    }
}

static void a2dp_media_ack(esp_a2d_media_ctrl_t command, esp_a2d_media_ctrl_ack_t status)
{
    const bool ok = status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS;
    switch (s_media) {
    case MEDIA_CHECKING:
        if (command == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY) {
            if (ok) {
                s_media = MEDIA_STARTING;
                (void)esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
            } else {
                s_media = MEDIA_IDLE;
            }
        }
        break;
    case MEDIA_STARTING:
        if (command == ESP_A2D_MEDIA_CTRL_START) {
            s_media = ok ? MEDIA_STARTED : MEDIA_IDLE;
            if (ok) {
                ESP_LOGI(TAG, "streaming to the speaker");
                if (s_listener.play != NULL) s_listener.play(JBT_PLAY_PLAYING);
                if (a2dp_encode_launch() != ESP_OK) {
                    ESP_LOGE(TAG, "the encoder did not come up");
                }
            }
        }
        break;
    case MEDIA_STOPPING:
        if (command == ESP_A2D_MEDIA_CTRL_SUSPEND) {
            s_media = MEDIA_IDLE;
            a2dp_encode_stop();
            ESP_LOGI(TAG, "stream suspended");
            if (s_listener.play != NULL) s_listener.play(JBT_PLAY_PAUSED);
        }
        break;
    default: break;
    }
}

static void a2dp_scan_result(esp_bt_gap_cb_param_t *param)
{
    a2dp_scan_result_t result = {0};
    memcpy(result.address, param->disc_res.bda, sizeof(result.address));
    result.rssi = -127;
    uint8_t *eir = NULL;
    for (int i = 0; i < param->disc_res.num_prop; ++i) {
        const esp_bt_gap_dev_prop_t *prop = &param->disc_res.prop[i];
        switch (prop->type) {
        case ESP_BT_GAP_DEV_PROP_COD: result.class_of_device = *(uint32_t *)prop->val; break;
        case ESP_BT_GAP_DEV_PROP_RSSI: result.rssi = *(int8_t *)prop->val; break;
        case ESP_BT_GAP_DEV_PROP_EIR: eir = (uint8_t *)prop->val; break;
        case ESP_BT_GAP_DEV_PROP_BDNAME:
            snprintf(result.name, sizeof(result.name), "%.*s", prop->len, (const char *)prop->val);
            break;
        default: break;
        }
    }
    /* Only things that render audio: a phone or a laptop answers an inquiry
     * too, and a list with them in it is a list to scroll past. */
    if (!esp_bt_gap_is_valid_cod(result.class_of_device) ||
        !(esp_bt_gap_get_cod_srvc(result.class_of_device) & ESP_BT_COD_SRVC_RENDERING)) {
        return;
    }
    if (result.name[0] == '\0' && eir != NULL) {
        uint8_t length = 0;
        uint8_t *name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &length);
        if (name == NULL) name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &length);
        if (name != NULL) snprintf(result.name, sizeof(result.name), "%.*s", length, (const char *)name);
    }
    ESP_LOGI(TAG, "found %02X:%02X:%02X:%02X:%02X:%02X %d dBm \"%s\"", result.address[0],
             result.address[1], result.address[2], result.address[3], result.address[4],
             result.address[5], result.rssi, result.name);
    if (s_listener.scan_result != NULL) s_listener.scan_result(&result);
}

static void a2dp_gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        if (s_scanning) a2dp_scan_result(param);
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        s_scanning = param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED;
        ESP_LOGI(TAG, "scan %s", s_scanning ? "started" : "ended");
        if (s_listener.scanning != NULL) s_listener.scanning(s_scanning);
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "paired with \"%s\"", param->auth_cmpl.device_name);
        } else {
            ESP_LOGW(TAG, "pairing failed: %d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        /* An old speaker with a fixed code: 0000 is what nearly all of them
         * use, and there is no keypad here to ask for another. */
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        (void)esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }
    case ESP_BT_GAP_READ_REMOTE_NAME_EVT:
        if (param->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS && s_listener.peer_name != NULL) {
            s_listener.peer_name((const char *)param->read_rmt_name.rmt_name);
        }
        break;
    default: break;
    }
}

static void a2dp_callback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT: {
        const uint8_t *address = param->conn_stat.remote_bda;
        jbt_conn_t state = JBT_CONN_NONE;
        switch (param->conn_stat.state) {
        case ESP_A2D_CONNECTION_STATE_CONNECTING: state = JBT_CONN_CONNECTING; break;
        case ESP_A2D_CONNECTION_STATE_CONNECTED: state = JBT_CONN_CONNECTED; break;
        default: break;
        }
        s_connected = state == JBT_CONN_CONNECTED;
        if (s_connected) {
            memcpy(s_peer, address, sizeof(s_peer));
            s_media = MEDIA_IDLE;
            s_stream_mcc_valid = false;
            s_conn_hdl = param->conn_stat.conn_hdl;
            s_audio_mtu = param->conn_stat.audio_mtu;
            (void)esp_bt_gap_read_remote_name(s_peer);
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            a2dp_encode_stop();
            memset(s_peer, 0, sizeof(s_peer));
            s_media = MEDIA_IDLE;
            s_stream_mcc_valid = false;
            s_peer_takes_volume = false;
        }
        ESP_LOGI(TAG, "connection %d %02X:%02X:%02X:%02X:%02X:%02X", param->conn_stat.state,
                 address[0], address[1], address[2], address[3], address[4], address[5]);
        if (s_listener.connection != NULL) s_listener.connection(state, address);
        break;
    }
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        a2dp_media_ack(param->media_ctrl_stat.cmd, param->media_ctrl_stat.status);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_SUSPEND) {
            a2dp_encode_stop();
            if (s_media == MEDIA_STARTED || s_media == MEDIA_STOPPING) s_media = MEDIA_IDLE;
        }
        ESP_LOGI(TAG, "audio %s", param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED ? "started" : "stopped");
        break;
    case ESP_A2D_PROF_STATE_EVT:
        if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) a2dp_register_src_seps();
        if (s_listener.profile != NULL) {
            s_listener.profile(param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS);
        }
        break;
    case ESP_A2D_AUDIO_CFG_EVT: {
        const esp_a2d_mcc_t *mcc = &param->audio_cfg.mcc;
        if (mcc->type == ESP_A2D_MCT_M24 || mcc->type == ESP_A2D_MCT_SBC) {
            s_stream_mcc = *mcc;
            s_stream_mcc_valid = true;
            ESP_LOGI(TAG, "negotiated codec %d", mcc->type);
        }
        break;
    }
    case ESP_A2D_SEP_REG_STATE_EVT:
        if (param->a2d_sep_reg_stat.reg_state != ESP_A2D_SEP_REG_SUCCESS) {
            ESP_LOGW(TAG, "endpoint %d refused: %d", param->a2d_sep_reg_stat.seid,
                     param->a2d_sep_reg_stat.reg_state);
        }
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        break;
    default:
        ESP_LOGD(TAG, "a2dp event %d", event);
        break;
    }
}

static void a2dp_subscribe_volume(void)
{
    (void)esp_avrc_ct_send_register_notification_cmd(a2dp_next_transaction(), ESP_AVRC_RN_VOLUME_CHANGE, 0U);
}

/* The speaker's own volume: we are the controller here, and a speaker that
 * supports absolute volume takes it as a command. */
static void a2dp_ct_callback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
        s_peer_takes_volume = (param->rmt_feats.feat_mask & ESP_AVRC_FEAT_ADV_CTRL) != 0U;
        ESP_LOGI(TAG, "speaker %s absolute volume", s_peer_takes_volume ? "takes" : "does not take");
        break;
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        if (param->conn_stat.connected) {
            (void)esp_avrc_ct_send_get_rn_capabilities_cmd(a2dp_next_transaction());
        }
        break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        /* A speaker with its own volume wheel does not send it as keys: it
         * changes the level itself and tells a subscribed controller. */
        if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST,
                                               (esp_avrc_rn_evt_cap_mask_t *)&param->get_rn_caps_rsp.evt_set,
                                               ESP_AVRC_RN_VOLUME_CHANGE)) {
            a2dp_subscribe_volume();
        }
        break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        if (param->change_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            const uint8_t volume = param->change_ntf.event_parameter.volume & 0x7FU;
            ESP_LOGI(TAG, "speaker turned its volume to %u", volume);
            if (s_listener.volume != NULL) s_listener.volume(volume);
            /* A notification fires once; ask again for the next turn. */
            a2dp_subscribe_volume();
        }
        break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        break;
    default:
        ESP_LOGD(TAG, "avrc ct event %d", event);
        break;
    }
}

/* The speaker's side of AVRCP: its buttons come here as passthrough, its
 * volume wheel as SetAbsoluteVolume. We are the "phone" to it. */
static void a2dp_tg_callback(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT: {
        if (param->psth_cmd.key_state != ESP_AVRC_PT_CMD_STATE_PRESSED) break;
        jbt_key_t key;
        switch (param->psth_cmd.key_code) {
        case ESP_AVRC_PT_CMD_PLAY: key = JBT_KEY_PLAY; break;
        case ESP_AVRC_PT_CMD_PAUSE: key = JBT_KEY_PAUSE; break;
        case ESP_AVRC_PT_CMD_STOP: key = JBT_KEY_STOP; break;
        case ESP_AVRC_PT_CMD_FORWARD: key = JBT_KEY_NEXT; break;
        case ESP_AVRC_PT_CMD_BACKWARD: key = JBT_KEY_PREV; break;
        case ESP_AVRC_PT_CMD_FAST_FORWARD: key = JBT_KEY_FAST_FORWARD; break;
        case ESP_AVRC_PT_CMD_REWIND: key = JBT_KEY_REWIND; break;
        case ESP_AVRC_PT_CMD_VOL_UP: key = JBT_KEY_VOLUME_UP; break;
        case ESP_AVRC_PT_CMD_VOL_DOWN: key = JBT_KEY_VOLUME_DOWN; break;
        case ESP_AVRC_PT_CMD_MUTE: key = JBT_KEY_MUTE; break;
        default: ESP_LOGI(TAG, "speaker key 0x%02x ignored", param->psth_cmd.key_code); return;
        }
        ESP_LOGI(TAG, "speaker key %d", key);
        if (s_listener.key != NULL) s_listener.key(key);
        break;
    }
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG, "speaker's controller %s", param->conn_stat.connected ? "connected" : "gone");
        break;
    case ESP_AVRC_TG_REMOTE_FEATURES_EVT:
        ESP_LOGI(TAG, "speaker's controller features 0x%x flags 0x%x", (unsigned)param->rmt_feats.feat_mask,
                 (unsigned)param->rmt_feats.ct_feat_flag);
        break;
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        ESP_LOGI(TAG, "speaker set volume %u", param->set_abs_vol.volume & 0x7FU);
        if (s_listener.volume != NULL) s_listener.volume(param->set_abs_vol.volume & 0x7FU);
        break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            /* The speaker may ask to hear our volume; answer with the
             * interim so the request does not hang, and leave it there. */
            esp_avrc_rn_param_t rn = {.volume = 100};
            (void)esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM, &rn);
        }
        break;
    default: break;
    }
}

esp_err_t a2dp_source_start(const a2dp_source_listener_t *listener)
{
    if (listener == NULL) return ESP_ERR_INVALID_ARG;
    if (s_up) return ESP_OK;
    s_listener = *listener;
    if (s_media_timer == NULL) {
        const esp_timer_create_args_t tick = {.callback = a2dp_media_tick, .name = "media_tick"};
        ESP_RETURN_ON_ERROR(esp_timer_create(&tick, &s_media_timer), TAG, "timer");
    }
    ESP_RETURN_ON_ERROR(esp_bt_gap_register_callback(a2dp_gap_callback), TAG, "gap cb");
    ESP_RETURN_ON_ERROR(esp_avrc_ct_init(), TAG, "avrc ct");
    ESP_RETURN_ON_ERROR(esp_avrc_ct_register_callback(a2dp_ct_callback), TAG, "avrc ct cb");
    ESP_RETURN_ON_ERROR(esp_avrc_tg_init(), TAG, "avrc tg");
    ESP_RETURN_ON_ERROR(esp_avrc_tg_register_callback(a2dp_tg_callback), TAG, "avrc tg cb");
    /* The keys a speaker carries, accepted rather than refused: the default
     * filter is empty, and a refused key never reaches the callback. Listed
     * one by one because the set must stay inside the stack's allowed set -
     * one code outside it (RECORD, EJECT) and the whole call is rejected,
     * which is how the speaker's buttons once did nothing. Not read back
     * from the stack: the target's init is still in flight here. */
    static const esp_avrc_pt_cmd_t codes[] = {
        ESP_AVRC_PT_CMD_VOL_UP, ESP_AVRC_PT_CMD_VOL_DOWN, ESP_AVRC_PT_CMD_MUTE,
        ESP_AVRC_PT_CMD_PLAY, ESP_AVRC_PT_CMD_STOP, ESP_AVRC_PT_CMD_PAUSE,
        ESP_AVRC_PT_CMD_REWIND, ESP_AVRC_PT_CMD_FAST_FORWARD,
        ESP_AVRC_PT_CMD_FORWARD, ESP_AVRC_PT_CMD_BACKWARD,
    };
    esp_avrc_psth_bit_mask_t keys = {0};
    for (size_t i = 0; i < sizeof(codes) / sizeof(codes[0]); ++i) {
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &keys, codes[i]);
    }
    ESP_RETURN_ON_ERROR(esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &keys), TAG,
                        "psth supported");
    esp_avrc_rn_evt_cap_mask_t capabilities = {0};
    esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &capabilities, ESP_AVRC_RN_VOLUME_CHANGE);
    (void)esp_avrc_tg_set_rn_evt_cap(&capabilities);
    ESP_RETURN_ON_ERROR(esp_a2d_register_callback(a2dp_callback), TAG, "a2dp cb");
    ESP_RETURN_ON_ERROR(esp_a2d_source_init(), TAG, "source init");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(s_media_timer, A2DP_MEDIA_TICK_US), TAG, "tick");
    /* Not discoverable: nobody connects to a source. Connectable so a
     * speaker that was paired can come back on its own. */
    (void)esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    s_up = true;
    s_media = MEDIA_IDLE;
    ESP_LOGI(TAG, "ready");
    return ESP_OK;
}

esp_err_t a2dp_source_stop(void)
{
    if (!s_up) return ESP_OK;
    s_up = false;
    a2dp_encode_stop();
    s_stream_mcc_valid = false;
    (void)esp_timer_stop(s_media_timer);
    if (s_scanning) (void)esp_bt_gap_cancel_discovery();
    if (s_connected) (void)esp_a2d_source_disconnect(s_peer);
    (void)esp_avrc_tg_deinit();
    (void)esp_avrc_ct_deinit();
    ESP_RETURN_ON_ERROR(esp_a2d_source_deinit(), TAG, "source deinit");
    return ESP_OK;
}

esp_err_t a2dp_source_scan(bool on)
{
    if (!s_up) return ESP_ERR_INVALID_STATE;
    if (on) {
        if (s_scanning) return ESP_OK;
        return esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, A2DP_SCAN_LENGTH, 0);
    }
    if (!s_scanning) return ESP_OK;
    return esp_bt_gap_cancel_discovery();
}

esp_err_t a2dp_source_connect(const uint8_t *address)
{
    if (!s_up) return ESP_ERR_INVALID_STATE;
    if (s_scanning) (void)esp_bt_gap_cancel_discovery();
    esp_bd_addr_t bda;
    memcpy(bda, address, sizeof(bda));
    ESP_LOGI(TAG, "connecting to %02X:%02X:%02X:%02X:%02X:%02X", bda[0], bda[1], bda[2], bda[3],
             bda[4], bda[5]);
    return esp_a2d_source_connect(bda);
}

esp_err_t a2dp_source_disconnect(void)
{
    if (!s_connected) return ESP_OK;
    return esp_a2d_source_disconnect(s_peer);
}

esp_err_t a2dp_source_set_volume(uint8_t volume)
{
    if (!s_connected || !s_peer_takes_volume) return ESP_ERR_NOT_SUPPORTED;
    return esp_avrc_ct_send_set_absolute_volume_cmd(a2dp_next_transaction(), volume > 127U ? 127U : volume);
}
