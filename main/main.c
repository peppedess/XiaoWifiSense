#include <string.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "driver/gpio.h"
#include "mdns.h"
#include "secrets.h"

#define TAG "wifisense"
#define LED_GPIO   GPIO_NUM_21   /* LED utente XIAO, attivo basso */
#define BOOT_GPIO  GPIO_NUM_0    /* tasto B */
#define NSUB       64
#define WARMUP_US  (3LL * 1000000)
#define CALIB_US   (20LL * 1000000)
#define HOLD_US    (15LL * 1000000)
#define NO_THR     1e9f

extern const char index_html_start[] asm("_binary_index_html_start");

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_bssid[6];
static volatile bool s_have_bssid;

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

static void load_threshold(void)
{
    nvs_handle_t h;
    if (nvs_open("ws", NVS_READONLY, &h) == ESP_OK) {
        float t = 0;
        size_t l = sizeof(t);
        if (nvs_get_blob(h, "thr", &t, &l) == ESP_OK && l == sizeof(t) && t > 0) {
            s_threshold = t;
            ESP_LOGI(TAG, "Soglia caricata: %.3f", t);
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
    ESP_LOGI(TAG, "Calibrazione avviata: stanza vuota per 20 s");
}

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || !s_have_bssid) return;
    if (memcmp(info->mac, s_bssid, 6) != 0) return;

    int n = info->len / 2;
    if (n > NSUB) n = NSUB;
    if (n < 16) return;

    float amp[NSUB];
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

    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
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
        ESP_LOGI(TAG, "Ping al gateway avviato");
    }
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_have_bssid = false;
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "IP: " IPSTR, IP2STR(&e->ip_info.ip));
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            memcpy(s_bssid, ap.bssid, 6);
            s_have_prev = false;
            s_have_bssid = true;
        }
        start_ping(e->ip_info.gw);
        if (s_threshold >= NO_THR) start_calibration();
    }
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

    bool motion = !cal && thr < NO_THR && score > thr;
    bool presence = !cal && last != 0 && (now - last) < HOLD_US;
    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"motion\":%s,\"presence\":%s,\"calibrating\":%s,"
             "\"score\":%.3f,\"threshold\":%.3f,\"rate\":%.1f,\"rssi\":%d}",
             motion ? "true" : "false", presence ? "true" : "false",
             cal ? "true" : "false", score, thr < NO_THR ? thr : 0.0f,
             s_rate, s_rssi);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_cal(httpd_req_t *r)
{
    start_calibration();
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, "{\"ok\":true}");
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) return;
    httpd_uri_t u1 = { .uri = "/", .method = HTTP_GET, .handler = h_index };
    httpd_uri_t u2 = { .uri = "/api/state", .method = HTTP_GET, .handler = h_state };
    httpd_uri_t u3 = { .uri = "/api/calibrate", .method = HTTP_POST, .handler = h_cal };
    httpd_register_uri_handler(srv, &u1);
    httpd_register_uri_handler(srv, &u2);
    httpd_register_uri_handler(srv, &u3);
}

static void monitor_task(void *arg)
{
    bool was_cal = false;
    int64_t last_rate = esp_timer_get_time();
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

        if (was_cal && !cal) {
            save_threshold(thr);
            ESP_LOGI(TAG, "Calibrazione finita, soglia %.3f salvata", thr);
        }
        was_cal = cal;

        if (cal) gpio_set_level(LED_GPIO, (now / 250000) & 1);
        else gpio_set_level(LED_GPIO, motion ? 0 : 1);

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
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));

    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    strlcpy((char *)wc.sta.ssid, WIFI_SSID, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, WIFI_PASS, sizeof(wc.sta.password));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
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
    xTaskCreate(monitor_task, "monitor", 4096, NULL, 5, NULL);
}
