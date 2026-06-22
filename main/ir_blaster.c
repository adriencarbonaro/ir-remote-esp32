/*
 * DIY networked IR blaster (ESP-IDF) for controlling an AC over the network.
 *
 * What it does:
 *   - LEARN: capture a raw IR frame from the remote via a 38 kHz receiver (RMT RX)
 *            and store it in NVS under a name (a "slot").
 *   - SEND:  replay a stored frame through an IR LED with a 38 kHz carrier (RMT TX).
 *   - HTTP:  a tiny REST API + web page over WiFi to learn / send / list / delete.
 *
 * Approach: RAW record-and-replay of whole remote states (the Blyss protocol is
 * unknown). Point the remote at the right state (e.g. cool 22C, fan auto), LEARN it
 * into a slot, then SEND that slot later. Decoding into a real thermostat is a
 * separate, larger step.
 *
 * Requires ESP-IDF v5.1+ (new rmt_rx.h / rmt_tx.h driver, partial-receive is_last).
 *
 * Home Assistant: call the endpoints with rest_command, e.g.
 *   rest_command:
 *     ac_send:
 *       url: "http://<esp-ip>/api/send?name={{ slot }}"
 *       method: POST
 */

#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"

/* ===== User config ======================================================= */
#define WIFI_SSID         "Freebox-5A1A69"      /* <-- set me (or use menuconfig) */
#define WIFI_PASS         "ChezNala2022"        /* <-- set me                     */

#define IR_RX_GPIO        5        /* receiver OUT -> this GPIO                */
#define IR_TX_GPIO        4         /* IR LED (via transistor) <- this GPIO    */

#define IR_RESOLUTION_HZ  1000000   /* 1 MHz -> 1 RMT tick = 1 microsecond     */
#define IR_CARRIER_HZ     38000     /* AC remotes use a 38 kHz carrier         */
#define IR_CARRIER_DUTY   0.33f

/* The receiver output is active-low (idle HIGH, LOW during a carrier burst), so a
 * captured "mark" is level 0. For TX the carrier is overlaid on HIGH levels, so we
 * invert each level on replay. Flip this to 0 if your range/behaviour is wrong. */
#define IR_TX_INVERT      1

#define IR_RX_MEM         64        /* hw block; 64 is safe on every chip      */
#define IR_FRAME_MAX      300       /* max symbols per stored frame            */
#define IR_MIN_SYMBOLS    8         /* ignore shorter blips as noise           */
#define IR_LEARN_MS       12000     /* how long LEARN waits for a button press */

#define NVS_NS            "ir"
#define IDX_KEY           "_idx"
#define MAX_SLOTS         16
#define NAME_LEN          16        /* NVS key max is 15 chars + NUL           */
/* ========================================================================== */

static const char *TAG = "ir_blaster";

typedef struct {
    uint16_t          num_symbols;
    rmt_symbol_word_t symbols[IR_FRAME_MAX];
} ir_frame_t;

/* RMT + sync globals */
static rmt_channel_handle_t  rx_chan;
static rmt_channel_handle_t  tx_chan;
static rmt_encoder_handle_t  copy_encoder;
static QueueHandle_t         rx_queue;
static SemaphoreHandle_t     ir_mutex;
static rmt_symbol_word_t     rx_chunk[IR_RX_MEM];
static const rmt_receive_config_t rx_cfg = {
    .signal_range_min_ns = 1250,
    .signal_range_max_ns = 12 * 1000 * 1000,   /* 12 ms gap ends a frame */
};

/* WiFi */
static EventGroupHandle_t wifi_events;
#define WIFI_CONNECTED_BIT BIT0

/* ===== NVS slot store ===================================================== */

static esp_err_t idx_load(char names[][NAME_LEN], uint8_t *count)
{
    *count = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return ESP_OK; /* empty */
    size_t len = MAX_SLOTS * NAME_LEN;
    uint8_t buf[MAX_SLOTS * NAME_LEN];
    if (nvs_get_blob(h, IDX_KEY, buf, &len) == ESP_OK && len % NAME_LEN == 0) {
        *count = len / NAME_LEN;
        memcpy(names, buf, len);
    }
    nvs_close(h);
    return ESP_OK;
}

static esp_err_t idx_save(char names[][NAME_LEN], uint8_t count)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs_open");
    esp_err_t err = nvs_set_blob(h, IDX_KEY, names, (size_t)count * NAME_LEN);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void idx_add(const char *name)
{
    char names[MAX_SLOTS][NAME_LEN];
    uint8_t count = 0;
    idx_load(names, &count);
    for (uint8_t i = 0; i < count; i++)
        if (strncmp(names[i], name, NAME_LEN) == 0) return; /* already present */
    if (count >= MAX_SLOTS) return;
    strlcpy(names[count++], name, NAME_LEN);
    idx_save(names, count);
}

static void idx_remove(const char *name)
{
    char names[MAX_SLOTS][NAME_LEN];
    uint8_t count = 0;
    idx_load(names, &count);
    uint8_t out = 0;
    for (uint8_t i = 0; i < count; i++)
        if (strncmp(names[i], name, NAME_LEN) != 0)
            strlcpy(names[out++], names[i], NAME_LEN);
    idx_save(names, out);
}

static esp_err_t store_save(const char *name, const ir_frame_t *f)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs_open");
    size_t len = offsetof(ir_frame_t, symbols) + (size_t)f->num_symbols * sizeof(rmt_symbol_word_t);
    esp_err_t err = nvs_set_blob(h, name, f, len);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) idx_add(name);
    return err;
}

static esp_err_t store_load(const char *name, ir_frame_t *f)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READONLY, &h), TAG, "nvs_open");
    size_t len = sizeof(*f);
    esp_err_t err = nvs_get_blob(h, name, f, &len);
    nvs_close(h);
    return err;
}

static void store_delete(const char *name)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, name);
        nvs_commit(h);
        nvs_close(h);
    }
    idx_remove(name);
}

/* ===== IR receive (learn) ================================================ */

static bool IRAM_ATTR on_recv(rmt_channel_handle_t ch,
                              const rmt_rx_done_event_data_t *edata, void *ctx)
{
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR((QueueHandle_t)ctx, edata, &hp);
    return hp == pdTRUE;
}

/* Capture one full frame (stitching partial chunks until is_last). */
static esp_err_t ir_learn(ir_frame_t *out, int timeout_ms)
{
    ESP_LOGI(TAG, "ir_learn");
    out->num_symbols = 0;
    xQueueReset(rx_queue);
    ESP_RETURN_ON_ERROR(rmt_receive(rx_chan, rx_chunk, sizeof(rx_chunk), &rx_cfg),
                        TAG, "rx start");

    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    rmt_rx_done_event_data_t ev;

    while (1) {
        TickType_t now = xTaskGetTickCount();
        if (now >= deadline) return ESP_ERR_TIMEOUT;
        if (xQueueReceive(rx_queue, &ev, deadline - now) != pdTRUE) return ESP_ERR_TIMEOUT;

        size_t room = IR_FRAME_MAX - out->num_symbols;
        size_t take = ev.num_symbols < room ? ev.num_symbols : room;
        memcpy(&out->symbols[out->num_symbols], ev.received_symbols,
               take * sizeof(rmt_symbol_word_t));
        out->num_symbols += take;

        if (ev.flags.is_last) {
            if (out->num_symbols >= IR_MIN_SYMBOLS) return ESP_OK;
            out->num_symbols = 0;  /* too short -> noise, keep waiting */
        }
        ESP_RETURN_ON_ERROR(rmt_receive(rx_chan, rx_chunk, sizeof(rx_chunk), &rx_cfg),
                            TAG, "rx rearm");
    }
}

/* Print a captured frame to the console: one line per RMT symbol, each symbol
 * being a (level,duration_us) mark/space pair. Handy for reverse-engineering. */
static void ir_dump(const char *name, const ir_frame_t *f)
{
    ESP_LOGI(TAG, "frame '%s': %u symbols", name, f->num_symbols);
    for (uint16_t i = 0; i < f->num_symbols; i++) {
        const rmt_symbol_word_t *s = &f->symbols[i];
        ESP_LOGI(TAG, "  [%3u] %u:%-5u %u:%-5u", i,
                 s->level0, s->duration0, s->level1, s->duration1);
    }
}

/* ===== IR transmit (send) ================================================ */

static esp_err_t ir_send(const ir_frame_t *f)
{
    static rmt_symbol_word_t tx[IR_FRAME_MAX];
    for (uint16_t i = 0; i < f->num_symbols; i++) {
        tx[i] = f->symbols[i];
#if IR_TX_INVERT
        tx[i].level0 = !f->symbols[i].level0;
        tx[i].level1 = !f->symbols[i].level1;
#endif
    }
    rmt_transmit_config_t txc = { .loop_count = 0 };
    ESP_RETURN_ON_ERROR(
        rmt_transmit(tx_chan, copy_encoder, tx,
                     (size_t)f->num_symbols * sizeof(rmt_symbol_word_t), &txc),
        TAG, "tx");
    return rmt_tx_wait_all_done(tx_chan, 2000);
}

static esp_err_t ir_init(void)
{
    ir_mutex = xSemaphoreCreateMutex();

    /* RX */
    rmt_rx_channel_config_t rxc = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = IR_RESOLUTION_HZ,
        .mem_block_symbols = IR_RX_MEM,
        .gpio_num          = IR_RX_GPIO,
    };
    ESP_RETURN_ON_ERROR(rmt_new_rx_channel(&rxc, &rx_chan), TAG, "rx chan");
    rx_queue = xQueueCreate(8, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_recv };
    ESP_RETURN_ON_ERROR(rmt_rx_register_event_callbacks(rx_chan, &cbs, rx_queue),
                        TAG, "rx cbs");
    ESP_RETURN_ON_ERROR(rmt_enable(rx_chan), TAG, "rx enable");

    /* TX + 38 kHz carrier + copy encoder */
    rmt_tx_channel_config_t txc = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = IR_RESOLUTION_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
        .gpio_num          = IR_TX_GPIO,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&txc, &tx_chan), TAG, "tx chan");
    rmt_carrier_config_t carrier = {
        .frequency_hz = IR_CARRIER_HZ,
        .duty_cycle   = IR_CARRIER_DUTY,
    };
    ESP_RETURN_ON_ERROR(rmt_apply_carrier(tx_chan, &carrier), TAG, "carrier");
    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&copy_cfg, &copy_encoder), TAG, "encoder");
    ESP_RETURN_ON_ERROR(rmt_enable(tx_chan), TAG, "tx enable");

    return ESP_OK;
}

/* ===== HTTP API ========================================================== */

/* Read a "name" query param into buf; returns false if missing/too long. */
static bool get_name(httpd_req_t *req, char *buf, size_t buflen)
{
    char query[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) return false;
    if (httpd_query_key_value(query, "name", buf, buflen) != ESP_OK) return false;
    return buf[0] != '\0' && strlen(buf) < NAME_LEN;
}

static esp_err_t root_get(httpd_req_t *req)
{
    static const char html[] =
        "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
        "<title>AC IR blaster</title>"
        "<h2>AC IR blaster</h2>"
        "<p>Learn: <input id=n placeholder='slot e.g. cool_22'>"
        "<button onclick=\"go('learn')\">Learn</button> "
        "(point remote &amp; press a button within 12s)</p>"
        "<ul id=l></ul>"
        "<script>"
        "function go(a){let n=document.getElementById('n').value;"
        "fetch('/api/'+a+'?name='+encodeURIComponent(n),{method:'POST'})"
        ".then(r=>r.text()).then(t=>{alert(t);load();});}"
        "function send(n){fetch('/api/send?name='+encodeURIComponent(n),{method:'POST'})"
        ".then(r=>r.text()).then(alert);}"
        "function del(n){fetch('/api/delete?name='+encodeURIComponent(n),{method:'POST'})"
        ".then(()=>load());}"
        "function load(){fetch('/api/slots').then(r=>r.json()).then(s=>{"
        "document.getElementById('l').innerHTML=s.map(n=>"
        "'<li>'+n+' <button onclick=\"send(\\''+n+'\\')\">Send</button>'"
        "+' <button onclick=\"del(\\''+n+'\\')\">Del</button></li>').join('');});}"
        "load();"
        "</script>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t slots_get(httpd_req_t *req)
{
    char names[MAX_SLOTS][NAME_LEN];
    uint8_t count = 0;
    idx_load(names, &count);

    char json[MAX_SLOTS * (NAME_LEN + 4) + 4];
    size_t p = 0;
    json[p++] = '[';
    for (uint8_t i = 0; i < count; i++)
        p += snprintf(json + p, sizeof(json) - p, "%s\"%s\"", i ? "," : "", names[i]);
    json[p++] = ']';
    json[p] = '\0';

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, p);
}

static esp_err_t learn_post(httpd_req_t *req)
{
    char name[NAME_LEN];
    if (!get_name(req, name, sizeof(name))) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "missing/invalid 'name' (max 15 chars)");
    }

    static ir_frame_t f;  /* large; keep off the stack */
    xSemaphoreTake(ir_mutex, portMAX_DELAY);
    esp_err_t err = ir_learn(&f, IR_LEARN_MS);
    if (err == ESP_OK) {
        ir_dump(name, &f);
        err = store_save(name, &f);
    }
    xSemaphoreGive(ir_mutex);

    if (err == ESP_ERR_TIMEOUT) {
        httpd_resp_set_status(req, "408 Request Timeout");
        return httpd_resp_sendstr(req, "no IR frame received (timeout)");
    }
    if (err != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, esp_err_to_name(err));
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "learned '%s' (%u symbols)", name, f.num_symbols);
    ESP_LOGI(TAG, "%s", msg);
    return httpd_resp_sendstr(req, msg);
}

static esp_err_t send_post(httpd_req_t *req)
{
    char name[NAME_LEN];
    if (!get_name(req, name, sizeof(name))) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "missing/invalid 'name'");
    }

    static ir_frame_t f;
    xSemaphoreTake(ir_mutex, portMAX_DELAY);
    esp_err_t err = store_load(name, &f);
    if (err == ESP_OK) err = ir_send(&f);
    xSemaphoreGive(ir_mutex);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "no such slot");
    }
    if (err != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, esp_err_to_name(err));
    }
    ESP_LOGI(TAG, "sent '%s'", name);
    return httpd_resp_sendstr(req, "sent");
}

static esp_err_t delete_post(httpd_req_t *req)
{
    char name[NAME_LEN];
    if (!get_name(req, name, sizeof(name))) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "missing/invalid 'name'");
    }
    store_delete(name);
    return httpd_resp_sendstr(req, "deleted");
}

static void start_webserver(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    ESP_ERROR_CHECK(httpd_start(&server, &cfg));

    httpd_uri_t routes[] = {
        { .uri = "/",            .method = HTTP_GET,  .handler = root_get   },
        { .uri = "/api/slots",   .method = HTTP_GET,  .handler = slots_get  },
        { .uri = "/api/learn",   .method = HTTP_POST, .handler = learn_post },
        { .uri = "/api/send",    .method = HTTP_POST, .handler = send_post  },
        { .uri = "/api/delete",  .method = HTTP_POST, .handler = delete_post},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &routes[i]));
}

/* ===== WiFi (station) ==================================================== */

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "wifi disconnected, retrying");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "got IP: " IPSTR " -- open http://" IPSTR "/", IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(wifi_events, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void)
{
    wifi_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));

    wifi_config_t wc = {
        .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "connecting to WiFi '%s'...", WIFI_SSID);
    xEventGroupWaitBits(wifi_events, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

/* ===== app_main ========================================================== */

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(ir_init());
    wifi_init_sta();
    start_webserver();

    ESP_LOGI(TAG, "ready. RX=GPIO%d TX=GPIO%d. Learn/send via the web page or /api.",
             IR_RX_GPIO, IR_TX_GPIO);
}
