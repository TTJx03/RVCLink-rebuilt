// RVC Cloud ESP32-S3 DIRECT-mode firmware (separate from bridge mode;
// bridge firmware/archive untouched -- this tree is a copy of the
// 2026-12-24 bridge stable firmware plus the INMP441 uplink).
//
// INMP441 mic --I2S--> ESP32-S3 --WiFi UDP 8768 (48k mono)--> PC client
// PC local RVC converts, returns audio --WiFi UDP 8766--> ESP32-S3
// ESP32-S3 --USB UAC microphone 48kHz/16bit/mono--> phone
//
// Packet (both directions, bridge format):
//   4-byte little-endian sequence + 480 int16 mono samples (964 B, 10 ms)
// Discovery: broadcast "RVCDIRECT <ip>" on UDP 8767 every 2 s
//   (bridge uses "RVCBRIDGE"; distinct prefix, modes never cross-connect)
// Rendezvous: PC sends hello "RVCH" to :8766 (or any downstream
//   packet); firmware learns the PC IP from it and sends mic audio
//   to <pc_ip>:8768.  No upstream audio before the PC is known.
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "usb_device_uac.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"

// ===== 改这里: 你的 WiFi (ESP32 只支持 2.4GHz) =====
#define WIFI_SSID "YOUR_WIFI"
#define WIFI_PASS "YOUR_PASS"
// ===================================================

#define UDP_PORT        8766   // downstream: PC -> ESP32 (converted)
#define UPSTREAM_PORT   8768   // upstream:   ESP32 -> PC (raw mic)
// INMP441 wiring (mic test passed with these pins: avg/peak moved)
#define I2S_SCK_GPIO    GPIO_NUM_4
#define I2S_WS_GPIO     GPIO_NUM_5
#define I2S_SD_GPIO     GPIO_NUM_6
// INMP441 delivers 24-bit samples left-justified in a 32-bit slot.
// >>14 puts full scale near int16 full scale.  UNVERIFIED gain:
// the mic test only proved avg/peak move, not the level.  If the
// PC-side level is too quiet/hot, change this one number
// (smaller shift = louder) before touching anything else.
#define MIC_SHIFT       14
#define SAMPLES_PER_PKT 480                 // 10 ms @ 48 kHz
#define PKT_BYTES       (4 + SAMPLES_PER_PKT * 2)
#define RING_SAMPLES    (SAMPLES_PER_PKT * 8)   // 80 ms capacity
#define PREBUFFER       (SAMPLES_PER_PKT * 3)

_Static_assert(sizeof(WIFI_SSID) <= 33, "SSID too long");
_Static_assert(sizeof(WIFI_PASS) <= 65, "WiFi password too long");

static const char *TAG = "DIRECT";

// ---- ring buffer (udp_task writes, mic_cb reads) ----
static int16_t s_ring[RING_SAMPLES];
static int s_head, s_tail, s_count;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_playing;

static void ring_push(const int16_t *samples, int n)
{
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < n; i++) {
        if (s_count == RING_SAMPLES) {          // full: drop oldest, never
            s_tail = (s_tail + 1) % RING_SAMPLES; // alias full as empty
            s_count--;
        }
        s_ring[s_head] = samples[i];
        s_head = (s_head + 1) % RING_SAMPLES;
        s_count++;
    }
    portEXIT_CRITICAL(&s_mux);
}

static void ring_push_silence(int packets)
{
    static const int16_t zeros[SAMPLES_PER_PKT] = {0};
    for (int i = 0; i < packets; i++) ring_push(zeros, SAMPLES_PER_PKT);
}

static int ring_level(void)
{
    portENTER_CRITICAL(&s_mux);
    int n = s_count;
    portEXIT_CRITICAL(&s_mux);
    return n;
}

// USB mic callback: must always return a full buffer (silence on underrun)
static esp_err_t mic_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *ctx)
{
    (void)ctx;
    int16_t *out = (int16_t *)buf;
    int want = (int)(len / sizeof(int16_t));
    static int64_t last_mic_us;
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    // Phone was not recording: do not play out stale audio that piled
    // up meanwhile. Keep only the newest 20 ms.
    if (last_mic_us && now_us - last_mic_us > 300000 && s_count > PREBUFFER) {
        s_tail = (s_tail + (s_count - PREBUFFER)) % RING_SAMPLES;
        s_count = PREBUFFER;
    }
    last_mic_us = now_us;
    if (!s_playing && s_count >= PREBUFFER) s_playing = true;
    for (int i = 0; i < want; i++) {
        if (s_playing && s_count > 0) {
            out[i] = s_ring[s_tail];
            s_tail = (s_tail + 1) % RING_SAMPLES;
            s_count--;
            // Gentle drift correction only. PC sends ~101 pkt/s vs
            // USB consuming 100, i.e. ~1% excess: dropping 1/96
            // samples above target cancels it. (1/8 = 12.5% was
            // audible time-compression; whole-packet drops at
            // 30 ms were 10 ms gaps.) Harder only far from target.
            // Persistent phase: i resets every USB callback, so
            // i % step would make the rate depend on callback size.
            static int phase;
            int step = 0;
            if (0) step = 32;       // >30 ms
            else if (0) step = 96;          // >20 ms
            else if (s_count < SAMPLES_PER_PKT/2) step = -32; // <5 ms
            else if (s_count < SAMPLES_PER_PKT) step = -96;   // <10 ms
            if (step != 0 && ++phase >= (step > 0 ? step : -step)) {
                phase = 0;
                if (step > 0 && s_count > 1) {
                    out[i] = (out[i] + s_ring[s_tail]) / 2; s_tail = (s_tail + 1) % RING_SAMPLES; s_count--;
                } else if (step < 0 && i + 1 < want) {
                    out[i+1] = out[i]; i++;
                }
            }
        } else {
            out[i] = 0;
        }
    }
    if (s_count == 0) s_playing = false;   // re-prebuffer on next burst
    portEXIT_CRITICAL(&s_mux);
    *bytes_read = len;
    return ESP_OK;
}

// ---- WiFi ----
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "========================================");
        ESP_LOGI(TAG, "ESP32 IP: " IPSTR "  <-- 填到电脑端直连模式的 ESP32 地址", IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "========================================");
    }
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));
    wifi_config_t w = {0};
    memcpy(w.sta.ssid, WIFI_SSID, sizeof(WIFI_SSID));
    memcpy(w.sta.password, WIFI_PASS, sizeof(WIFI_PASS));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &w));
    ESP_ERROR_CHECK(esp_wifi_start());   // connect happens in STA_START handler
}

// ---- learned PC address (upstream target) ----
static struct sockaddr_in s_pc_addr;
static volatile bool s_pc_known;
static void learn_pc(const struct sockaddr_in *from)
{
    if (!s_pc_known || s_pc_addr.sin_addr.s_addr != from->sin_addr.s_addr) {
        s_pc_addr = *from;
        s_pc_addr.sin_port = htons(UPSTREAM_PORT);
        s_pc_known = true;
        ESP_LOGI(TAG, "PC learned: " IPSTR ":%d (mic uplink target)",
                 IP2STR((esp_ip4_addr_t *)&from->sin_addr), UPSTREAM_PORT);
    }
}

// ---- UDP receive (downstream converted audio) ----
static void udp_task(void *arg)
{
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (sock < 0 || bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "UDP socket/bind failed");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "UDP listening on %d", UDP_PORT);

    static uint8_t pkt[PKT_BYTES];
    uint32_t expect = 0;
    bool first = true;
    int64_t last_rx_us = 0, last_log_us = esp_timer_get_time();
    uint32_t rx = 0, lost = 0, dup = 0;

    while (1) {
        struct sockaddr_in from; socklen_t fl=sizeof(from); int n = recvfrom(sock, pkt, sizeof(pkt), 0, (struct sockaddr*)&from, &fl);
        if (n == 4 && memcmp(pkt, "RVCH", 4) == 0) { learn_pc(&from); continue; }
        if (n != PKT_BYTES) continue;
        learn_pc(&from);
        int64_t now = esp_timer_get_time();
        // PC restarted the bridge (sequence back to 0) or long silence:
        // resync instead of dropping everything as "old" forever.
        if (now - last_rx_us > 1000000) first = true;
        last_rx_us = now;

        uint32_t seq = (uint32_t)pkt[0] | ((uint32_t)pkt[1] << 8) |
                       ((uint32_t)pkt[2] << 16) | ((uint32_t)pkt[3] << 24);
        if (!first) {
            int32_t diff = (int32_t)(seq - expect);
            if (diff < 0) { dup++; continue; }        // duplicate / out of order
            if (diff > 0 && diff <= 10) {             // lost packets: fill silence
                if (ring_level() <= SAMPLES_PER_PKT*3) ring_push_silence(diff > 3 ? 3 : (int)diff);
                lost += (uint32_t)diff;
            } else if (diff > 10) {                   // big jump: resync, no fill
                lost += (uint32_t)diff;
            }
        }
        first = false;
        expect = seq + 1;
        // Whole-packet drop is stale protection only (>50 ms, e.g.
        // phone not recording), never the normal 20-30 ms control.
        if (ring_level() <= SAMPLES_PER_PKT*5) ring_push((const int16_t *)(pkt + 4), SAMPLES_PER_PKT);
        rx++; // ack disabled
        if (0) sendto(sock, pkt, 4, 0, (struct sockaddr*)&from, fl);

        if (now - last_log_us >= 1000000) {
            ESP_LOGI(TAG, "rx %lu pkt/s, lost %lu, dup %lu, buffer %d ms",
                     (unsigned long)rx, (unsigned long)lost, (unsigned long)dup,
                     ring_level() * 1000 / 48000);
            rx = lost = dup = 0;
            last_log_us = now;
        }
    }
}

static void bcast_task(void*a){(void)a;int sk=socket(AF_INET,SOCK_DGRAM,0);int on=1;setsockopt(sk,SOL_SOCKET,SO_BROADCAST,&on,sizeof(on));struct sockaddr_in d={.sin_family=AF_INET,.sin_port=htons(8767),.sin_addr.s_addr=htonl(INADDR_BROADCAST)};while(1){esp_netif_ip_info_t ip;if(esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"),&ip)==ESP_OK){char m[64];int n=snprintf(m,sizeof(m),"RVCDIRECT " IPSTR,IP2STR(&ip.ip));sendto(sk,m,n,0,(struct sockaddr*)&d,sizeof(d));}vTaskDelay(2000/portTICK_PERIOD_MS);}}
// ---- INMP441 uplink: I2S capture -> UDP 8768 to learned PC ----
// UNVERIFIED on hardware in this form: the standalone INMP441 test
// (D:\\Muse\\ESP-IDF\\INMP441-test, pins 4/5/6) proved the mic, but
// slot side (assumed LEFT, i.e. L/R pin tied to GND), 32-bit slot
// format and MIC_SHIFT gain still need a real direct-mode test.
// If audio is silent, first try I2S_STD_SLOT_RIGHT; if level is
// wrong, adjust MIC_SHIFT.  Capture keeps running before the PC is
// known; packets are simply not sent until learn_pc() fires.
static void mic_task(void *arg)
{
    (void)arg;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(
        I2S_NUM_AUTO, I2S_ROLE_MASTER);
    i2s_chan_handle_t rx = NULL;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx));
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_SCK_GPIO,
            .ws = I2S_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din = I2S_SD_GPIO,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false,
                              .ws_inv = false },
        },
    };
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx));
    ESP_LOGI(TAG, "INMP441 I2S started (SCK=4 WS=5 SD=6, 48kHz)");

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    static int32_t raw[SAMPLES_PER_PKT];
    static uint8_t pkt[PKT_BYTES];
    uint32_t seq = 0;
    uint32_t tx = 0;
    int64_t last_log_us = esp_timer_get_time();
    while (1) {
        size_t got = 0;
        esp_err_t err = i2s_channel_read(rx, raw, sizeof(raw), &got,
                                         portMAX_DELAY);
        if (err != ESP_OK || got != sizeof(raw)) continue;
        int16_t *out = (int16_t *)(pkt + 4);
        for (int i = 0; i < SAMPLES_PER_PKT; i++) {
            int32_t v = raw[i] >> MIC_SHIFT;
            if (v > 32767) v = 32767;
            if (v < -32768) v = -32768;
            out[i] = (int16_t)v;
        }
        pkt[0] = seq & 0xff; pkt[1] = (seq >> 8) & 0xff;
        pkt[2] = (seq >> 16) & 0xff; pkt[3] = (seq >> 24) & 0xff;
        seq++;
        if (s_pc_known && sock >= 0) {
            if (sendto(sock, pkt, PKT_BYTES, 0,
                       (struct sockaddr *)&s_pc_addr,
                       sizeof(s_pc_addr)) == PKT_BYTES) tx++;
        }
        int64_t now = esp_timer_get_time();
        if (now - last_log_us >= 1000000) {
            ESP_LOGI(TAG, "mic tx %lu pkt/s, pc %s",
                     (unsigned long)tx, s_pc_known ? "known" : "unknown");
            tx = 0;
            last_log_us = now;
        }
    }
}

void app_main(void)
{
    wifi_init();
    uac_device_config_t uac = {
        .output_cb = NULL,      // mic only; speaker disabled in sdkconfig too
        .input_cb = mic_cb,
        .set_mute_cb = NULL,
        .set_volume_cb = NULL,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uac_device_init(&uac));
    xTaskCreate(udp_task, "udp_rx", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "USB UAC mic started (48kHz/16bit/mono)");
xTaskCreate(bcast_task,"bcast",4096,NULL,5,NULL);
    xTaskCreate(mic_task, "mic_tx", 6144, NULL, 6, NULL);
}
