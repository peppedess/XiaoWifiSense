#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "mdns.h"

#define TAG "wifisense"
#define LED_GPIO   GPIO_NUM_21   /* LED utente XIAO, attivo basso */
#define BOOT_GPIO  GPIO_NUM_0    /* tasto B */
#define NSUB       64
#define WARMUP_US  (3LL * 1000000)
#define CALIB_US   (20LL * 1000000)
#define HOLD_US    (15LL * 1000000)
#define NO_THR     1e9f

#define CONNECTED_BIT BIT0

/* ---------- modello e dataset ---------- */
#define NF        21            /* feature per finestra da 1 s */
#define MH        16            /* neuroni nascosti */
#define MC        3             /* classi */
#define DS_MAX    900           /* campioni registrabili (15 minuti) */
#define MODEL_MAGIC 0x4D4C5357u /* "WSLM" */

static const char *CLASS_NAMES[MC] = { "Vuoto", "Movimento", "Fermo" };

typedef struct {
    uint32_t magic, nf, nh, nc;
    float mu[NF], sd[NF];
    float w1[MH * NF], b1[MH];
    float w2[MC * MH], b2[MC];
} model_t;

typedef struct {
    int8_t label;
    float f[NF];
} sample_t;

typedef struct {
    uint32_t n;
    float dsum, dsq, dmax;
    float asum[NSUB], asq[NSUB];
    float rsum, rsq;
} acc_t;

/* ---------- Improv Serial (configurazione Wi-Fi dalla pagina web) ---------- */
#define IMP_TYPE_STATE      0x01
#define IMP_TYPE_ERROR      0x02
#define IMP_TYPE_RPC        0x03
#define IMP_TYPE_RESULT     0x04
#define IMP_ST_READY        0x02
#define IMP_ST_PROVISIONING 0x03
#define IMP_ST_PROVISIONED  0x04
#define IMP_ERR_INVALID     0x01
#define IMP_ERR_UNKNOWN_RPC 0x02
#define IMP_ERR_CONNECT     0x03
#define IMP_CMD_WIFI        0x01
#define IMP_CMD_STATE       0x02
#define IMP_CMD_INFO        0x03
#define IMP_CMD_SCAN        0x04

extern const char index_html_start[] asm("_binary_index_html_start");

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static EventGroupHandle_t s_wifi_ev;
static uint8_t s_bssid[6];
static volatile bool s_have_bssid;
static volatile bool s_has_creds;
static char s_ip_str[20];

static float s_prev[NSUB];
static bool s_have_prev;
static float s_score;
static float s_threshold = NO_THR;
static bool s_calibrating;
static int64_t s_calib_start;
static double s_cal_sum, s_cal_sumsq;
static uint32_t s_cal_n;
static int64_t s_last_motion;
static volatile uint32_t s_pkt_count;
static volatile float s_rate;
static volatile int s_rssi;
static esp_ping_handle_t s_ping;

static acc_t s_acc;
static sample_t *s_ds;
static volatile int s_ds_n;
static volatile int s_rec_label = -1;
static volatile int64_t s_rec_start, s_rec_end;

static model_t s_model;
static volatile bool s_model_ok;
static float s_probs[MC];
static volatile int s_cls = -1;

/* ---------- NVS ---------- */

static void load_threshold(void)
{
    nvs_handle_t h;
    if (nvs_open("ws", NVS_READONLY, &h) == ESP_OK) {
        float t = 0;
        size_t l = sizeof(t);
        if (nvs_get_blob(h, "thr", &t, &l) == ESP_OK && l == sizeof(t) && t > 0) {
            s_threshold = t;
        }
        nvs_close(h);
    }
}

static void save_threshold(float t)
{
    nvs_handle_t h;
    if (nvs_open("ws", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "thr", &t, sizeof(t));
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool model_valid(const model_t *m)
{
    if (m->magic != MODEL_MAGIC || m->nf != NF || m->nh != MH || m->nc != MC) return false;
    for (int i = 0; i < NF; i++) {
        if (!(m->sd[i] > 0) || !isfinite(m->mu[i])) return false;
    }
    return true;
}

static void load_model(void)
{
    nvs_handle_t h;
    if (nvs_open("ws", NVS_READONLY, &h) == ESP_OK) {
        size_t l = sizeof(s_model);
        if (nvs_get_blob(h, "model", &s_model, &l) == ESP_OK && l == sizeof(s_model) &&
            model_valid(&s_model)) {
            s_model_ok = true;
        }
        nvs_close(h);
    }
}

static esp_err_t save_model(const model_t *m)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("ws", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    if (m) err = nvs_set_blob(h, "model", m, sizeof(*m));
    else err = nvs_erase_key(h, "model");
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void start_calibration(void)
{
    portENTER_CRITICAL(&s_lock);
    s_calibrating = true;
    s_calib_start = esp_timer_get_time();
    s_cal_sum = 0;
    s_cal_sumsq = 0;
    s_cal_n = 0;
    s_last_motion = 0;
    portEXIT_CRITICAL(&s_lock);
}

/* ---------- CSI ---------- */

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || !s_have_bssid) return;
    if (memcmp(info->mac, s_bssid, 6) != 0) return;

    int n = info->len / 2;
    if (n > NSUB) n = NSUB;
    if (n < 16) return;

    float amp[NSUB] = {0};
    float sum = 0;
    for (int i = 0; i < n; i++) {
        float im = info->buf[2 * i];
        float re = info->buf[2 * i + 1];
        amp[i] = sqrtf(re * re + im * im);
        sum += amp[i];
    }
    if (sum < 1.0f) return;

    float diff = 0;
    for (int i = 0; i < n; i++) {
        amp[i] /= sum;
        if (s_have_prev) diff += fabsf(amp[i] - s_prev[i]);
        s_prev[i] = amp[i];
    }
    bool first = !s_have_prev;
    s_have_prev = true;
    s_pkt_count++;
    if (first) return;

    float rssi = info->rx_ctrl.rssi;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    s_acc.n++;
    s_acc.dsum += diff;
    s_acc.dsq += diff * diff;
    if (diff > s_acc.dmax) s_acc.dmax = diff;
    for (int i = 0; i < NSUB; i++) {
        s_acc.asum[i] += amp[i];
        s_acc.asq[i] += amp[i] * amp[i];
    }
    s_acc.rsum += rssi;
    s_acc.rsq += rssi * rssi;

    s_score = 0.9f * s_score + 0.1f * diff * 100.0f;
    if (s_calibrating) {
        int64_t el = now - s_calib_start;
        if (el > WARMUP_US) {
            s_cal_sum += s_score;
            s_cal_sumsq += (double)s_score * s_score;
            s_cal_n++;
        }
        if (el > CALIB_US && s_cal_n > 50) {
            double mean = s_cal_sum / s_cal_n;
            double var = s_cal_sumsq / s_cal_n - mean * mean;
            if (var < 0) var = 0;
            double thr = mean + 4.0 * sqrt(var);
            if (thr < mean * 1.5) thr = mean * 1.5;
            s_threshold = (float)thr;
            s_calibrating = false;
        }
    } else if (s_score > s_threshold) {
        s_last_motion = now;
    }
    portEXIT_CRITICAL(&s_lock);
}

/* ---------- feature e inferenza ---------- */

static void compute_features(const acc_t *a, float *f)
{
    float n = (float)a->n;
    float dm = a->dsum / n;
    float dv = a->dsq / n - dm * dm;
    if (dv < 0) dv = 0;
    f[0] = dm * 100.0f;
    f[1] = sqrtf(dv) * 100.0f;
    f[2] = a->dmax * 100.0f;
    for (int g = 0; g < 8; g++) {
        float ms = 0, ss = 0;
        for (int k = g * 8; k < g * 8 + 8; k++) {
            float m = a->asum[k] / n;
            float v = a->asq[k] / n - m * m;
            if (v < 0) v = 0;
            ms += m;
            ss += sqrtf(v);
        }
        f[3 + g] = ms / 8.0f * 100.0f;
        f[11 + g] = ss / 8.0f * 1000.0f;
    }
    float rm = a->rsum / n;
    float rv = a->rsq / n - rm * rm;
    if (rv < 0) rv = 0;
    f[19] = rm;
    f[20] = sqrtf(rv);
}

static void infer(const float *f)
{
    const model_t *m = &s_model;
    float x[NF], h[MH], z[MC];
    for (int i = 0; i < NF; i++) x[i] = (f[i] - m->mu[i]) / m->sd[i];
    for (int j = 0; j < MH; j++) {
        float s = m->b1[j];
        for (int i = 0; i < NF; i++) s += m->w1[j * NF + i] * x[i];
        h[j] = s > 0 ? s : 0;
    }
    float zmax = -1e30f;
    for (int c = 0; c < MC; c++) {
        float s = m->b2[c];
        for (int j = 0; j < MH; j++) s += m->w2[c * MH + j] * h[j];
        z[c] = s;
        if (s > zmax) zmax = s;
    }
    float tot = 0;
    for (int c = 0; c < MC; c++) {
        z[c] = expf(z[c] - zmax);
        tot += z[c];
    }
    int best = 0;
    for (int c = 0; c < MC; c++) {
        float p = z[c] / tot;
        s_probs[c] = (s_cls < 0) ? p : 0.5f * s_probs[c] + 0.5f * p;
    }
    for (int c = 1; c < MC; c++) {
        if (s_probs[c] > s_probs[best]) best = c;
    }
    s_cls = best;
}

static void process_window(int64_t now)
{
    acc_t a;
    portENTER_CRITICAL(&s_lock);
    a = s_acc;
    memset(&s_acc, 0, sizeof(s_acc));
    portEXIT_CRITICAL(&s_lock);
    if (a.n < 10) return;

    float f[NF];
    compute_features(&a, f);

    if (s_model_ok) infer(f);

    int lab = s_rec_label;
    if (lab >= 0) {
        if (now >= s_rec_end) {
            s_rec_label = -1;
        } else if (now >= s_rec_start && s_ds && s_ds_n < DS_MAX) {
            sample_t *s = &s_ds[s_ds_n];
            s->label = (int8_t)lab;
            memcpy(s->f, f, sizeof(f));
            s_ds_n = s_ds_n + 1;
        }
    }
}

static void start_ping(esp_ip4_addr_t gw)
{
    if (s_ping) return;
    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    ip4_addr_set_u32(ip_2_ip4(&cfg.target_addr), gw.addr);
    IP_SET_TYPE_VAL(cfg.target_addr, IPADDR_TYPE_V4);
    cfg.count = ESP_PING_COUNT_INFINITE;
    cfg.interval_ms = 20;
    cfg.timeout_ms = 1000;
    cfg.data_size = 8;
    esp_ping_callbacks_t cbs = {0};
    if (esp_ping_new_session(&cfg, &cbs, &s_ping) == ESP_OK) {
        esp_ping_start(s_ping);
    }
}

/* ---------- Wi-Fi ---------- */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (s_has_creds) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_have_bssid = false;
        xEventGroupClearBits(s_wifi_ev, CONNECTED_BIT);
        if (s_has_creds) esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            memcpy(s_bssid, ap.bssid, 6);
            s_have_prev = false;
            s_have_bssid = true;
        }
        start_ping(e->ip_info.gw);
        if (s_threshold >= NO_THR) start_calibration();
        xEventGroupSetBits(s_wifi_ev, CONNECTED_BIT);
    }
}

static bool is_connected(void)
{
    return (xEventGroupGetBits(s_wifi_ev) & CONNECTED_BIT) != 0;
}

/* ---------- Improv Serial ---------- */

static void imp_send(uint8_t type, const uint8_t *data, uint8_t len)
{
    uint8_t pkt[6 + 3 + 255 + 2];
    memcpy(pkt, "IMPROV", 6);
    pkt[6] = 1;
    pkt[7] = type;
    pkt[8] = len;
    if (len) memcpy(pkt + 9, data, len);
    uint8_t cs = 0;
    for (int i = 0; i < 9 + len; i++) cs += pkt[i];
    pkt[9 + len] = cs;
    pkt[10 + len] = '\n';
    usb_serial_jtag_write_bytes(pkt, 11 + len, pdMS_TO_TICKS(200));
}

static void imp_state(uint8_t st) { imp_send(IMP_TYPE_STATE, &st, 1); }
static void imp_error(uint8_t err) { imp_send(IMP_TYPE_ERROR, &err, 1); }

static void imp_result(uint8_t cmd, const char **strs, int n)
{
    uint8_t d[255];
    int p = 2;
    for (int i = 0; i < n; i++) {
        size_t l = strlen(strs[i]);
        if (l > 200) l = 200;
        if (p + 1 + (int)l > (int)sizeof(d)) break;
        d[p++] = (uint8_t)l;
        memcpy(d + p, strs[i], l);
        p += l;
    }
    d[0] = cmd;
    d[1] = (uint8_t)(p - 2);
    imp_send(IMP_TYPE_RESULT, d, (uint8_t)p);
}

static void imp_send_url(uint8_t cmd)
{
    char url[40];
    snprintf(url, sizeof(url), "http://%s", s_ip_str);
    const char *s[] = { url };
    imp_result(cmd, s, 1);
}

static void imp_handle_wifi(const uint8_t *d, uint8_t len)
{
    if (len < 2) { imp_error(IMP_ERR_INVALID); return; }
    uint8_t sl = d[0];
    if (sl == 0 || sl > 32 || 1 + sl + 1 > len) { imp_error(IMP_ERR_INVALID); return; }
    uint8_t pl = d[1 + sl];
    if (pl > 63 || 2 + sl + pl > len) { imp_error(IMP_ERR_INVALID); return; }

    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    memcpy(wc.sta.ssid, d + 1, sl);
    memcpy(wc.sta.password, d + 2 + sl, pl);

    imp_state(IMP_ST_PROVISIONING);
    s_has_creds = true;
    xEventGroupClearBits(s_wifi_ev, CONNECTED_BIT);
    esp_wifi_disconnect();
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_connect();

    EventBits_t b = xEventGroupWaitBits(s_wifi_ev, CONNECTED_BIT, pdFALSE, pdFALSE,
                                        pdMS_TO_TICKS(25000));
    if (b & CONNECTED_BIT) {
        imp_state(IMP_ST_PROVISIONED);
        imp_send_url(IMP_CMD_WIFI);
    } else {
        imp_error(IMP_ERR_CONNECT);
        imp_state(IMP_ST_READY);
    }
}

static void imp_handle_scan(void)
{
    wifi_scan_config_t sc = { .show_hidden = false };
    if (esp_wifi_scan_start(&sc, true) == ESP_OK) {
        uint16_t num = 20;
        wifi_ap_record_t recs[20];
        if (esp_wifi_scan_get_ap_records(&num, recs) == ESP_OK) {
            for (int i = 0; i < num; i++) {
                if (recs[i].ssid[0] == 0) continue;
                bool dup = false;
                for (int j = 0; j < i; j++) {
                    if (strcmp((char *)recs[j].ssid, (char *)recs[i].ssid) == 0) { dup = true; break; }
                }
                if (dup) continue;
                char rssi[8];
                snprintf(rssi, sizeof(rssi), "%d", recs[i].rssi);
                const char *s[] = { (char *)recs[i].ssid, rssi,
                                    recs[i].authmode == WIFI_AUTH_OPEN ? "NO" : "YES" };
                imp_result(IMP_CMD_SCAN, s, 3);
            }
        }
    }
    uint8_t end[2] = { IMP_CMD_SCAN, 0 };
    imp_send(IMP_TYPE_RESULT, end, 2);
}

static void imp_handle_rpc(const uint8_t *d, uint8_t len)
{
    if (len < 2 || d[1] + 2 > len) { imp_error(IMP_ERR_INVALID); return; }
    uint8_t cmd = d[0];
    const uint8_t *data = d + 2;
    uint8_t dlen = d[1];

    switch (cmd) {
    case IMP_CMD_WIFI:
        imp_handle_wifi(data, dlen);
        break;
    case IMP_CMD_STATE:
        if (is_connected()) {
            imp_state(IMP_ST_PROVISIONED);
            imp_send_url(IMP_CMD_STATE);
        } else {
            imp_state(IMP_ST_READY);
        }
        break;
    case IMP_CMD_INFO: {
        const char *s[] = { "XIAO WiFi Sense", esp_app_get_description()->version,
                            "ESP32-S3", "wifisense" };
        imp_result(IMP_CMD_INFO, s, 4);
        break;
    }
    case IMP_CMD_SCAN:
        imp_handle_scan();
        break;
    default:
        imp_error(IMP_ERR_UNKNOWN_RPC);
        break;
    }
}

static void improv_task(void *arg)
{
    static const char hdr[] = "IMPROV";
    uint8_t buf[6 + 3 + 255 + 1];
    int pos = 0;
    uint8_t b;
    while (1) {
        if (usb_serial_jtag_read_bytes(&b, 1, portMAX_DELAY) <= 0) continue;
        if (pos < 6) {
            if (b == (uint8_t)hdr[pos]) {
                buf[pos++] = b;
            } else {
                pos = 0;
                if (b == 'I') buf[pos++] = b;
            }
            continue;
        }
        buf[pos++] = b;
        if (pos == 7 && b != 1) { pos = 0; continue; }
        if (pos >= 9) {
            uint8_t len = buf[8];
            if (pos == 9 + len + 1) {
                uint8_t cs = 0;
                for (int i = 0; i < 9 + len; i++) cs += buf[i];
                if (cs == buf[9 + len] && buf[7] == IMP_TYPE_RPC) {
                    imp_handle_rpc(buf + 9, len);
                }
                pos = 0;
            }
        }
        if (pos >= (int)sizeof(buf)) pos = 0;
    }
}

/* ---------- HTTP ---------- */

static esp_err_t send_json(httpd_req_t *r, const char *s)
{
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, s, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_index(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, index_html_start, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_state(httpd_req_t *r)
{
    int64_t now = esp_timer_get_time();
    float score, thr;
    bool cal;
    int64_t last;
    portENTER_CRITICAL(&s_lock);
    score = s_score;
    thr = s_threshold;
    cal = s_calibrating;
    last = s_last_motion;
    portEXIT_CRITICAL(&s_lock);

    bool model = s_model_ok;
    int cls = s_cls;
    bool motion = !cal && thr < NO_THR && score > thr;
    bool presence = !cal && last != 0 && (now - last) < HOLD_US;
    if (model && cls >= 0) {
        motion = motion || cls == 1;
        presence = cls != 0;
    }

    int counts[MC] = {0};
    int n = s_ds_n;
    for (int i = 0; i < n; i++) {
        int l = s_ds[i].label;
        if (l >= 0 && l < MC) counts[l]++;
    }

    int rec = s_rec_label;
    int wait = 0, left = 0;
    if (rec >= 0) {
        wait = s_rec_start > now ? (int)((s_rec_start - now) / 1000000) + 1 : 0;
        left = s_rec_end > now ? (int)((s_rec_end - now) / 1000000) + 1 : 0;
    }

    char buf[512];
    snprintf(buf, sizeof(buf),
             "{\"motion\":%s,\"presence\":%s,\"calibrating\":%s,"
             "\"score\":%.3f,\"threshold\":%.3f,\"rate\":%.1f,\"rssi\":%d,"
             "\"model\":%s,\"cls\":%d,\"label\":\"%s\",\"p\":[%.3f,%.3f,%.3f],"
             "\"rec\":%d,\"wait\":%d,\"left\":%d,\"counts\":[%d,%d,%d],\"max\":%d}",
             motion ? "true" : "false", presence ? "true" : "false",
             cal ? "true" : "false", score, thr < NO_THR ? thr : 0.0f,
             s_rate, s_rssi,
             model ? "true" : "false", model ? cls : -1,
             (model && cls >= 0) ? CLASS_NAMES[cls] : "",
             s_probs[0], s_probs[1], s_probs[2],
             rec, wait, left, counts[0], counts[1], counts[2], DS_MAX);
    return send_json(r, buf);
}

static esp_err_t h_cal(httpd_req_t *r)
{
    start_calibration();
    return send_json(r, "{\"ok\":true}");
}

static int query_int(const char *q, const char *key, int def, int lo, int hi)
{
    char v[12];
    if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return def;
    int x = atoi(v);
    if (x < lo) x = lo;
    if (x > hi) x = hi;
    return x;
}

static esp_err_t h_record(httpd_req_t *r)
{
    char q[96] = "";
    httpd_req_get_url_query_str(r, q, sizeof(q));
    int label = query_int(q, "label", -1, -1, MC - 1);
    int secs = query_int(q, "secs", 30, 5, 300);
    int delay = query_int(q, "delay", 0, 0, 120);
    if (label < 0) {
        s_rec_label = -1;
        return send_json(r, "{\"ok\":true}");
    }
    int64_t now = esp_timer_get_time();
    s_rec_start = now + (int64_t)delay * 1000000;
    s_rec_end = s_rec_start + (int64_t)secs * 1000000;
    s_rec_label = label;
    return send_json(r, "{\"ok\":true}");
}

static esp_err_t h_dataset(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/csv");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    char line[384];
    int p = snprintf(line, sizeof(line), "label");
    for (int i = 0; i < NF; i++) p += snprintf(line + p, sizeof(line) - p, ",f%d", i);
    snprintf(line + p, sizeof(line) - p, "\n");
    if (httpd_resp_send_chunk(r, line, HTTPD_RESP_USE_STRLEN) != ESP_OK) return ESP_FAIL;

    int n = s_ds_n;
    for (int k = 0; k < n; k++) {
        const sample_t *s = &s_ds[k];
        p = snprintf(line, sizeof(line), "%d", s->label);
        for (int i = 0; i < NF; i++) p += snprintf(line + p, sizeof(line) - p, ",%.5g", s->f[i]);
        snprintf(line + p, sizeof(line) - p, "\n");
        if (httpd_resp_send_chunk(r, line, HTTPD_RESP_USE_STRLEN) != ESP_OK) return ESP_FAIL;
    }
    return httpd_resp_send_chunk(r, NULL, 0);
}

static esp_err_t h_dataset_clear(httpd_req_t *r)
{
    s_rec_label = -1;
    s_ds_n = 0;
    return send_json(r, "{\"ok\":true}");
}

static esp_err_t h_model(httpd_req_t *r)
{
    if (r->content_len != sizeof(model_t)) {
        httpd_resp_set_status(r, "400 Bad Request");
        return send_json(r, "{\"ok\":false,\"error\":\"dimensione del modello errata\"}");
    }
    model_t *m = malloc(sizeof(model_t));
    if (!m) {
        httpd_resp_set_status(r, "500 Internal Server Error");
        return send_json(r, "{\"ok\":false,\"error\":\"memoria\"}");
    }
    size_t got = 0;
    while (got < sizeof(model_t)) {
        int k = httpd_req_recv(r, (char *)m + got, sizeof(model_t) - got);
        if (k == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (k <= 0) { free(m); return ESP_FAIL; }
        got += k;
    }
    if (!model_valid(m)) {
        free(m);
        httpd_resp_set_status(r, "400 Bad Request");
        return send_json(r, "{\"ok\":false,\"error\":\"modello non valido\"}");
    }
    esp_err_t err = save_model(m);
    s_model_ok = false;
    memcpy(&s_model, m, sizeof(model_t));
    s_cls = -1;
    s_model_ok = true;
    free(m);
    return send_json(r, err == ESP_OK ? "{\"ok\":true}" : "{\"ok\":true,\"saved\":false}");
}

static esp_err_t h_model_clear(httpd_req_t *r)
{
    s_model_ok = false;
    s_cls = -1;
    save_model(NULL);
    return send_json(r, "{\"ok\":true}");
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 12;
    cfg.stack_size = 8192;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) return;
    const httpd_uri_t uris[] = {
        { .uri = "/", .method = HTTP_GET, .handler = h_index },
        { .uri = "/api/state", .method = HTTP_GET, .handler = h_state },
        { .uri = "/api/calibrate", .method = HTTP_POST, .handler = h_cal },
        { .uri = "/api/record", .method = HTTP_POST, .handler = h_record },
        { .uri = "/api/dataset", .method = HTTP_GET, .handler = h_dataset },
        { .uri = "/api/dataset/clear", .method = HTTP_POST, .handler = h_dataset_clear },
        { .uri = "/api/model", .method = HTTP_POST, .handler = h_model },
        { .uri = "/api/model/clear", .method = HTTP_POST, .handler = h_model_clear },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(srv, &uris[i]);
    }
}

/* ---------- LED, tasto, finestre ---------- */

static void monitor_task(void *arg)
{
    bool was_cal = false;
    int64_t last_rate = esp_timer_get_time();
    int64_t last_win = last_rate;
    uint32_t last_cnt = 0;
    int boot_ticks = 0;
    while (1) {
        int64_t now = esp_timer_get_time();
        bool cal, motion;
        float thr;
        portENTER_CRITICAL(&s_lock);
        cal = s_calibrating;
        thr = s_threshold;
        motion = !cal && thr < NO_THR && s_score > thr;
        portEXIT_CRITICAL(&s_lock);

        if (was_cal && !cal) save_threshold(thr);
        was_cal = cal;

        if (now - last_win >= 1000000) {
            last_win = now;
            process_window(now);
        }

        bool on = motion;
        if (s_model_ok && s_cls >= 0) on = s_cls != 0;

        if (!s_has_creds) gpio_set_level(LED_GPIO, (now / 1000000) & 1);      /* lento: da configurare */
        else if (cal) gpio_set_level(LED_GPIO, (now / 250000) & 1);           /* veloce: calibrazione */
        else gpio_set_level(LED_GPIO, on ? 0 : 1);                            /* acceso: presenza */

        if (now - last_rate >= 1000000) {
            uint32_t c = s_pkt_count;
            s_rate = (c - last_cnt) * 1e6f / (float)(now - last_rate);
            last_cnt = c;
            last_rate = now;
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) s_rssi = ap.rssi;
        }

        if (gpio_get_level(BOOT_GPIO) == 0) {
            if (++boot_ticks == 10) start_calibration();
        } else {
            boot_ticks = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    load_threshold();
    load_model();
    s_wifi_ev = xEventGroupCreate();
    s_ds = calloc(DS_MAX, sizeof(sample_t));

    /* USB seriale con driver: serve per ricevere i comandi Improv */
    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));
    usb_serial_jtag_vfs_use_driver();

    gpio_config_t led = { .pin_bit_mask = 1ULL << LED_GPIO, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&led);
    gpio_set_level(LED_GPIO, 1);
    gpio_config_t btn = { .pin_bit_mask = 1ULL << BOOT_GPIO, .mode = GPIO_MODE_INPUT,
                          .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(sta, "wifisense");

    wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&icfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* Le credenziali salvate dalla pagina web restano nella flash del Wi-Fi */
    wifi_config_t cur;
    memset(&cur, 0, sizeof(cur));
    if (esp_wifi_get_config(WIFI_IF_STA, &cur) == ESP_OK && cur.sta.ssid[0] != 0) {
        s_has_creds = true;
    }

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);

    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = false,
        .stbc_htltf2_en = false,
        .ltf_merge_en = true,
        .channel_filter_en = false,
        .manu_scale = false,
        .shift = 0,
    };
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    if (mdns_init() == ESP_OK) {
        mdns_hostname_set("wifisense");
        mdns_instance_name_set("XIAO WiFi Sense");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }

    start_http();
    xTaskCreate(monitor_task, "monitor", 6144, NULL, 5, NULL);
    xTaskCreate(improv_task, "improv", 6144, NULL, 5, NULL);
}
