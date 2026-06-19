/*
 * IR capture for reverse-engineering an AC remote.
 *
 * Listens to a 38 kHz demodulating IR receiver (VS1838B / TSOP38238-style, 3-pin
 * VCC/GND/OUT) using the ESP32 RMT RX peripheral and prints the raw pulse timings
 * of every frame the remote sends to the serial console.
 *
 * Output per frame:  a "=== frame ===" header, a human-readable +mark/-space list
 * in microseconds, and a compact comma-separated array you can paste elsewhere.
 *
 * Requires ESP-IDF v5.1+ (uses the rmt_rx.h driver and partial-reception is_last flag).
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/rmt_rx.h"
#include "esp_log.h"

/* ---- User config -------------------------------------------------------- */
#define IR_RX_GPIO        4          /* receiver OUT pin -> this GPIO          */
#define IR_RESOLUTION_HZ  1000000    /* 1 MHz -> 1 RMT tick = 1 microsecond    */

/* mem_block_symbols is the on-chip hardware block. 64 is safe on every chip,
 * including the classic ESP32 (which has no RMT DMA). AC remotes send long
 * frames (100-300+ symbols), so the driver fires the receive-done callback
 * repeatedly as blocks fill; we stitch the chunks together (see ir_task).
 *
 * On ESP32-S3 / ESP32-C6 you can instead grab a whole frame in one shot:
 *   set cfg.flags.with_dma = true and raise IR_MEM_SYMBOLS to e.g. 1024.    */
#define IR_MEM_SYMBOLS    64

/* Software accumulator: max symbols we can stitch together for one frame.    */
#define IR_FRAME_MAX      1024
/* ------------------------------------------------------------------------- */

static const char *TAG = "ir";
static QueueHandle_t rx_queue;

/* ISR callback: hand the receive-done event to the task via a queue. */
static bool IRAM_ATTR on_recv(rmt_channel_handle_t channel,
                              const rmt_rx_done_event_data_t *edata,
                              void *ctx)
{
    BaseType_t high_task_wakeup = pdFALSE;
    xQueueSendFromISR((QueueHandle_t)ctx, edata, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

static void print_frame(const rmt_symbol_word_t *syms, size_t n)
{
    printf("\n=== frame: %u symbols ===\n", (unsigned)n);

    /* Readable mark/space view (microseconds). */
    for (size_t i = 0; i < n; i++) {
        printf("%c%u %c%u ",
               syms[i].level0 ? '+' : '-', (unsigned)syms[i].duration0,
               syms[i].level1 ? '+' : '-', (unsigned)syms[i].duration1);
    }
    printf("\n");

    /* Compact array form: flat list of durations in us, easy to copy/paste. */
    printf("raw[%u] = {", (unsigned)(n * 2));
    for (size_t i = 0; i < n; i++) {
        printf("%u,%u%s", (unsigned)syms[i].duration0, (unsigned)syms[i].duration1,
               (i + 1 < n) ? "," : "");
    }
    printf("}\n");
}

void app_main(void)
{
    rmt_rx_channel_config_t cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = IR_RESOLUTION_HZ,
        .mem_block_symbols = IR_MEM_SYMBOLS,
        .gpio_num          = IR_RX_GPIO,
        /* .flags.with_dma = true,  // ESP32-S3/C6: enable + raise IR_MEM_SYMBOLS */
    };
    rmt_channel_handle_t rx = NULL;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&cfg, &rx));

    rx_queue = xQueueCreate(8, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_recv };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx, &cbs, rx_queue));

    /* signal_range_min_ns: reject glitches shorter than this (~carrier period).
     * signal_range_max_ns: a level longer than this ends the frame (the long
     *                      inter-frame gap on AC remotes).                    */
    rmt_receive_config_t rcfg = {
        .signal_range_min_ns = 1250,
        .signal_range_max_ns = 12 * 1000 * 1000,   /* 12 ms */
    };

    ESP_ERROR_CHECK(rmt_enable(rx));

    /* Buffer the driver writes each chunk into (must outlive each receive). */
    static rmt_symbol_word_t chunk[IR_MEM_SYMBOLS];
    /* Accumulator we stitch a full frame into across partial-receive chunks. */
    static rmt_symbol_word_t frame[IR_FRAME_MAX];
    size_t frame_len = 0;

    rmt_rx_done_event_data_t ev;

    ESP_LOGI(TAG, "Listening for IR on GPIO %d. Point the remote and press a button.",
             IR_RX_GPIO);
    ESP_ERROR_CHECK(rmt_receive(rx, chunk, sizeof(chunk), &rcfg));

    while (1) {
        if (xQueueReceive(rx_queue, &ev, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        /* Append this chunk to the frame accumulator (clamp on overflow). */
        size_t room = IR_FRAME_MAX - frame_len;
        size_t take = ev.num_symbols < room ? ev.num_symbols : room;
        if (take) {
            memcpy(&frame[frame_len], ev.received_symbols,
                   take * sizeof(rmt_symbol_word_t));
            frame_len += take;
        }
        if (take < ev.num_symbols) {
            ESP_LOGW(TAG, "frame > %d symbols, truncated; raise IR_FRAME_MAX",
                     IR_FRAME_MAX);
        }

        /* is_last marks the end of a frame; otherwise more chunks are coming. */
        if (ev.flags.is_last) {
            print_frame(frame, frame_len);
            frame_len = 0;
        }

        /* Re-arm to keep receiving (also continues a multi-chunk frame). */
        ESP_ERROR_CHECK(rmt_receive(rx, chunk, sizeof(chunk), &rcfg));
    }
}
