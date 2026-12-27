// Emulation only: a Wi-Fi radio made of QEMU's OpenCores Ethernet, behind the esp_wifi API
// (linker --wrap), so the unchanged firmware runs its real boot election, SoftAP, STA,
// multicast relay and supervisor against other emulated nodes on one virtual segment.
//
// Model: an AP beacons; a scan collects beacons; a STA associates with one BSSID; data
// frames carry that BSSID, so two APs are two separate networks. As on the ESP32 SoftAP,
// multicast does not cross from the AP (or one station) to a station (`gap`, on by
// default); station multicast does reach the AP, whose relay is what bridges it.
// The harness host (MAC 02:00:00:00:00:xx) sends plain frames and behaves as a station.
#include <string.h>

#include "esp_eth.h"
#include "esp_eth_mac_openeth.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "virtual_radio.h"

static const char* TAG = "VRADIO";

#define ETYPE_CONTROL 0x88B5
#define ETYPE_DATA    0x88B6
#define ENCAP_BYTES   8
#define MAX_STATIONS  8
#define MAX_SCAN      12

enum { C_BEACON = 1, C_ASSOC_REQ, C_ASSOC_OK, C_ASSOC_FAIL, C_DEAUTH, C_DISASSOC, C_KEEPALIVE };

static const int64_t BEACON_US = 100000;
static const int64_t KEEPALIVE_US = 1000000;
static const int64_t BEACON_LOSS_US = 4000000;
static const int64_t STATION_IDLE_US = 8000000;
static const int64_t CONNECT_TIMEOUT_US = 2500000;
static const int SCAN_ALL_MS = 1500;
static const int SCAN_ONE_MS = 250;

typedef struct {
    uint8_t dst[6], src[6];
    uint8_t etype[2];
    uint8_t type, channel, ssid_len;
    char ssid[32];
    uint8_t pad[10];
} __attribute__((packed)) control_frame_t;

typedef struct {
    esp_netif_driver_base_t base;
    wifi_interface_t ifx;
    esp_netif_t* netif;
} vdriver_t;

typedef struct { uint8_t mac[6]; int64_t seen_us; bool used; } station_t;

enum { STA_IDLE, STA_CONNECTING, STA_CONNECTED };

static SemaphoreHandle_t s_lock;
static esp_eth_handle_t s_eth;
static esp_netif_t* s_netif[2];
static uint8_t s_mac[2][6];
static wifi_mode_t s_mode = WIFI_MODE_STA;
static bool s_started;
static wifi_config_t s_cfg[2];
static int s_sta_state = STA_IDLE;
static uint8_t s_bssid[6];
static bool s_have_target;
static int64_t s_connect_deadline_us, s_beacon_seen_us, s_keepalive_us, s_beacon_sent_us;
static station_t s_stations[MAX_STATIONS];
static volatile bool s_scanning;
static wifi_ap_record_t s_scan[MAX_SCAN];
static uint16_t s_scan_n;
static char s_scan_ssid[33];
static uint8_t s_scan_channel;
static volatile bool s_radio_on = true;
static volatile bool s_gap = true;
static volatile int s_loss;
static bool s_handlers_set;

static const uint8_t kBroadcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static void lock(void) { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }
static bool mac_eq(const uint8_t* a, const uint8_t* b) { return memcmp(a, b, 6) == 0; }
static bool is_host_mac(const uint8_t* m) {
    return m[0] == 0x02 && !m[1] && !m[2] && !m[3] && !m[4];
}
static bool is_multicast(const uint8_t* m) { return (m[0] & 1) && !mac_eq(m, kBroadcast); }
static bool ap_up(void) { return s_started && (s_mode == WIFI_MODE_AP || s_mode == WIFI_MODE_APSTA); }
static bool sta_up(void) { return s_started && (s_mode == WIFI_MODE_STA || s_mode == WIFI_MODE_APSTA); }
static bool lost(void) { return s_loss > 0 && (int)(esp_random() % 100) < s_loss; }

static void post(int32_t id, const void* data, size_t len) {
    esp_event_post(WIFI_EVENT, id, data, len, portMAX_DELAY);
}

static void post_sta_disconnected(uint8_t reason) {
    wifi_event_sta_disconnected_t ev = {0};
    memcpy(ev.bssid, s_bssid, 6);
    ev.reason = reason;
    post(WIFI_EVENT_STA_DISCONNECTED, &ev, sizeof ev);
}

static void wire_tx(const void* buf, size_t len) {
    if (!s_eth || !s_radio_on) return;
    esp_eth_transmit(s_eth, (void*)buf, len);
}

static void send_control(uint8_t type, const uint8_t* dst, const uint8_t* src,
                         const uint8_t* ssid, uint8_t channel) {
    control_frame_t f = {0};
    memcpy(f.dst, dst, 6);
    memcpy(f.src, src, 6);
    f.etype[0] = ETYPE_CONTROL >> 8;
    f.etype[1] = ETYPE_CONTROL & 0xff;
    f.type = type;
    f.channel = channel;
    if (ssid) {
        f.ssid_len = strnlen((const char*)ssid, 32);
        memcpy(f.ssid, ssid, f.ssid_len);
    }
    if (type != C_BEACON && lost()) return;
    wire_tx(&f, sizeof f);
}

static station_t* station_find(const uint8_t* mac) {
    for (int i = 0; i < MAX_STATIONS; i++)
        if (s_stations[i].used && mac_eq(s_stations[i].mac, mac)) return &s_stations[i];
    return NULL;
}

static void station_drop(station_t* st) {
    wifi_event_ap_stadisconnected_t ev = {0};
    memcpy(ev.mac, st->mac, 6);
    st->used = false;
    post(WIFI_EVENT_AP_STADISCONNECTED, &ev, sizeof ev);
}

static void on_control(const control_frame_t* f) {
    lock();
    const int64_t now = esp_timer_get_time();
    switch (f->type) {
    case C_BEACON: {
        if (s_scanning && s_scan_n < MAX_SCAN && f->ssid_len <= 32 &&
            (!s_scan_channel || s_scan_channel == f->channel) &&
            (!s_scan_ssid[0] || (strlen(s_scan_ssid) == f->ssid_len &&
                                 memcmp(s_scan_ssid, f->ssid, f->ssid_len) == 0))) {
            uint16_t i = 0;
            while (i < s_scan_n && !mac_eq(s_scan[i].bssid, f->src)) i++;
            if (i == s_scan_n) {
                memset(&s_scan[i], 0, sizeof s_scan[i]);
                memcpy(s_scan[i].bssid, f->src, 6);
                memcpy(s_scan[i].ssid, f->ssid, f->ssid_len);
                s_scan[i].primary = f->channel;
                s_scan[i].rssi = -40;
                s_scan_n++;
            }
        }
        if (sta_up() && s_sta_state == STA_CONNECTED && mac_eq(f->src, s_bssid)) s_beacon_seen_us = now;
        if (sta_up() && s_sta_state == STA_CONNECTING && !s_have_target &&
            strncmp((const char*)s_cfg[WIFI_IF_STA].sta.ssid, f->ssid, f->ssid_len) == 0) {
            memcpy(s_bssid, f->src, 6);
            s_have_target = true;
        }
        break;
    }
    case C_ASSOC_REQ: {
        if (!ap_up() || !mac_eq(f->dst, s_mac[WIFI_IF_AP])) break;
        station_t* st = station_find(f->src);
        bool fresh = false;
        if (!st) {
            int max = s_cfg[WIFI_IF_AP].ap.max_connection;
            if (max <= 0 || max > MAX_STATIONS) max = MAX_STATIONS;
            for (int i = 0; i < max && !st; i++)
                if (!s_stations[i].used) st = &s_stations[i];
            if (st) {
                st->used = true;
                memcpy(st->mac, f->src, 6);
                fresh = true;
            }
        }
        if (!st) {
            send_control(C_ASSOC_FAIL, f->src, s_mac[WIFI_IF_AP], NULL, 6);
            break;
        }
        st->seen_us = now;
        send_control(C_ASSOC_OK, f->src, s_mac[WIFI_IF_AP], NULL, 6);
        if (fresh) {
            wifi_event_ap_staconnected_t ev = {0};
            memcpy(ev.mac, f->src, 6);
            post(WIFI_EVENT_AP_STACONNECTED, &ev, sizeof ev);
        }
        break;
    }
    case C_ASSOC_OK:
    case C_ASSOC_FAIL: {
        if (!sta_up() || s_sta_state != STA_CONNECTING || !mac_eq(f->dst, s_mac[WIFI_IF_STA]) ||
            !mac_eq(f->src, s_bssid)) break;
        if (f->type == C_ASSOC_FAIL) {
            s_sta_state = STA_IDLE;
            post_sta_disconnected(WIFI_REASON_ASSOC_TOOMANY);
            break;
        }
        s_sta_state = STA_CONNECTED;
        s_beacon_seen_us = now;
        wifi_event_sta_connected_t ev = {0};
        memcpy(ev.bssid, s_bssid, 6);
        ev.channel = 6;
        ev.aid = 1;
        post(WIFI_EVENT_STA_CONNECTED, &ev, sizeof ev);
        break;
    }
    case C_DEAUTH:
        if (sta_up() && s_sta_state != STA_IDLE && mac_eq(f->src, s_bssid) &&
            (mac_eq(f->dst, kBroadcast) || mac_eq(f->dst, s_mac[WIFI_IF_STA]))) {
            s_sta_state = STA_IDLE;
            post_sta_disconnected(WIFI_REASON_AUTH_LEAVE);
        }
        break;
    case C_DISASSOC:
    case C_KEEPALIVE: {
        if (!ap_up() || !mac_eq(f->dst, s_mac[WIFI_IF_AP])) break;
        station_t* st = station_find(f->src);
        if (!st) {
            if (f->type == C_KEEPALIVE) send_control(C_DEAUTH, f->src, s_mac[WIFI_IF_AP], NULL, 6);
            break;
        }
        if (f->type == C_DISASSOC) station_drop(st);
        else st->seen_us = now;
        break;
    }
    default:
        break;
    }
    unlock();
}

// Called with the lock held, so a netif cannot be destroyed under us.
static void deliver(int ifx, const uint8_t* dst, const uint8_t* src,
                    const uint8_t* body, size_t body_len) {
    esp_netif_t* netif = s_netif[ifx];
    if (!netif) return;
    uint8_t* frame = malloc(12 + body_len);
    if (!frame) return;
    memcpy(frame, dst, 6);
    memcpy(frame + 6, src, 6);
    memcpy(frame + 12, body, body_len);
    esp_netif_receive(netif, frame, 12 + body_len, frame);
}

static esp_err_t on_eth_frame(esp_eth_handle_t eth, uint8_t* buf, uint32_t len, void* priv) {
    if (s_radio_on && len >= 14) {
        const uint16_t etype = (uint16_t)(buf[12] << 8 | buf[13]);
        const uint8_t* dst = buf;
        const uint8_t* src = buf + 6;
        if (etype == ETYPE_CONTROL) {
            if (len >= sizeof(control_frame_t) - 10) on_control((const control_frame_t*)buf);
        } else if (!lost()) {
            lock();
            if (is_host_mac(src)) {
                const bool group = (dst[0] & 1) != 0;
                if (ap_up() && (group || mac_eq(dst, s_mac[WIFI_IF_AP]))) {
                    deliver(WIFI_IF_AP, dst, src, buf + 12, len - 12);
                } else if (sta_up() && s_sta_state == STA_CONNECTED &&
                           (mac_eq(dst, s_mac[WIFI_IF_STA]) || mac_eq(dst, kBroadcast) ||
                            (is_multicast(dst) && !s_gap))) {
                    deliver(WIFI_IF_STA, dst, src, buf + 12, len - 12);
                }
            } else if (etype == ETYPE_DATA && len >= 14 + ENCAP_BYTES) {
                const uint8_t* bssid = buf + 14;
                if (ap_up() && mac_eq(bssid, s_mac[WIFI_IF_AP])) {
                    station_t* st = station_find(src);
                    if (st) {
                        st->seen_us = esp_timer_get_time();
                        if (mac_eq(dst, s_mac[WIFI_IF_AP]) || (dst[0] & 1))
                            deliver(WIFI_IF_AP, dst, src, buf + 12 + ENCAP_BYTES, len - 12 - ENCAP_BYTES);
                    }
                } else if (sta_up() && s_sta_state == STA_CONNECTED && mac_eq(bssid, s_bssid)) {
                    if (mac_eq(dst, s_mac[WIFI_IF_STA]) || mac_eq(dst, kBroadcast) ||
                        (is_multicast(dst) && !s_gap))
                        deliver(WIFI_IF_STA, dst, src, buf + 12 + ENCAP_BYTES, len - 12 - ENCAP_BYTES);
                }
            }
            unlock();
        }
    }
    free(buf);
    return ESP_OK;
}

static void radio_task(void* arg) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        lock();
        const int64_t now = esp_timer_get_time();
        if (ap_up() && now - s_beacon_sent_us >= BEACON_US) {
            s_beacon_sent_us = now;
            send_control(C_BEACON, kBroadcast, s_mac[WIFI_IF_AP], s_cfg[WIFI_IF_AP].ap.ssid,
                         s_cfg[WIFI_IF_AP].ap.channel);
        }
        if (ap_up()) {
            for (int i = 0; i < MAX_STATIONS; i++)
                if (s_stations[i].used && now - s_stations[i].seen_us > STATION_IDLE_US)
                    station_drop(&s_stations[i]);
        }
        if (sta_up() && s_sta_state == STA_CONNECTING) {
            if (now >= s_connect_deadline_us) {
                s_sta_state = STA_IDLE;
                post_sta_disconnected(WIFI_REASON_NO_AP_FOUND);
            } else if (s_have_target && now - s_keepalive_us >= 250000) {
                s_keepalive_us = now;
                send_control(C_ASSOC_REQ, s_bssid, s_mac[WIFI_IF_STA], s_cfg[WIFI_IF_STA].sta.ssid, 6);
            }
        } else if (sta_up() && s_sta_state == STA_CONNECTED) {
            if (now - s_beacon_seen_us > BEACON_LOSS_US) {
                s_sta_state = STA_IDLE;
                post_sta_disconnected(WIFI_REASON_BEACON_TIMEOUT);
            } else if (now - s_keepalive_us >= KEEPALIVE_US) {
                s_keepalive_us = now;
                send_control(C_KEEPALIVE, s_bssid, s_mac[WIFI_IF_STA], NULL, 6);
            }
        }
        unlock();
    }
}

// ---- netif driver ---------------------------------------------------------------------

static esp_err_t vtransmit(void* handle, void* buffer, size_t len) {
    vdriver_t* drv = handle;
    const uint8_t* p = buffer;
    if (len < 14 || !s_radio_on) return ESP_OK;
    static uint8_t out[1600];
    static SemaphoreHandle_t out_lock;
    static StaticSemaphore_t out_lock_mem;
    if (!out_lock) out_lock = xSemaphoreCreateMutexStatic(&out_lock_mem);
    if (len + ENCAP_BYTES > sizeof out) return ESP_ERR_INVALID_SIZE;

    lock();
    const bool usable = drv->ifx == WIFI_IF_AP ? ap_up() : (sta_up() && s_sta_state == STA_CONNECTED);
    uint8_t bssid[6];
    memcpy(bssid, drv->ifx == WIFI_IF_AP ? s_mac[WIFI_IF_AP] : s_bssid, 6);
    unlock();
    if (!usable) return ESP_FAIL;
    if (lost()) return ESP_OK;

    xSemaphoreTake(out_lock, portMAX_DELAY);
    if (is_host_mac(p) || mac_eq(p, kBroadcast) || (is_multicast(p) && !s_gap)) wire_tx(p, len);
    if (!is_host_mac(p)) {
        memcpy(out, p, 12);
        out[12] = ETYPE_DATA >> 8;
        out[13] = ETYPE_DATA & 0xff;
        memcpy(out + 14, bssid, 6);
        memcpy(out + 20, p + 12, len - 12);
        wire_tx(out, len + ENCAP_BYTES);
    }
    xSemaphoreGive(out_lock);
    return ESP_OK;
}

static esp_err_t vtransmit_wrap(void* handle, void* buffer, size_t len, void* stack_buf) {
    return vtransmit(handle, buffer, len);
}

static void vfree_rx(void* handle, void* buffer) { free(buffer); }

static esp_err_t vpost_attach(esp_netif_t* netif, void* args) {
    vdriver_t* drv = args;
    drv->netif = netif;
    const esp_netif_driver_ifconfig_t ifc = {
        .handle = drv,
        .transmit = vtransmit,
        .transmit_wrap = vtransmit_wrap,
        .driver_free_rx_buffer = vfree_rx,
    };
    return esp_netif_set_driver_config(netif, &ifc);
}

// Same actions, in the same place in the handler chain, as esp_wifi's wifi_default.c.
static void default_action(void* arg, esp_event_base_t base, int32_t id, void* data) {
    lock();
    esp_netif_t* sta = s_netif[WIFI_IF_STA];
    esp_netif_t* ap = s_netif[WIFI_IF_AP];
    unlock();
    if (base == IP_EVENT) {
        if (sta) esp_netif_action_got_ip(sta, base, id, data);
        return;
    }
    switch (id) {
    case WIFI_EVENT_STA_START:
        if (sta) { esp_netif_set_mac(sta, s_mac[WIFI_IF_STA]); esp_netif_action_start(sta, base, id, data); }
        break;
    case WIFI_EVENT_STA_STOP:
        if (sta) esp_netif_action_stop(sta, base, id, data);
        break;
    case WIFI_EVENT_STA_CONNECTED:
        if (sta) esp_netif_action_connected(sta, base, id, data);
        break;
    case WIFI_EVENT_STA_DISCONNECTED:
        if (sta) esp_netif_action_disconnected(sta, base, id, data);
        break;
    case WIFI_EVENT_AP_START:
        if (ap) { esp_netif_set_mac(ap, s_mac[WIFI_IF_AP]); esp_netif_action_start(ap, base, id, data); }
        break;
    case WIFI_EVENT_AP_STOP:
        if (ap) esp_netif_action_stop(ap, base, id, data);
        break;
    default:
        break;
    }
}

static esp_netif_t* create_default(wifi_interface_t ifx) {
    esp_netif_config_t sta_cfg = ESP_NETIF_DEFAULT_WIFI_STA();
    esp_netif_config_t ap_cfg = ESP_NETIF_DEFAULT_WIFI_AP();
    esp_netif_t* netif = esp_netif_new(ifx == WIFI_IF_STA ? &sta_cfg : &ap_cfg);
    ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);
    vdriver_t* drv = calloc(1, sizeof *drv);
    drv->base.post_attach = vpost_attach;
    drv->ifx = ifx;
    ESP_ERROR_CHECK(esp_netif_attach(netif, drv));
    if (!s_handlers_set) {
        const int32_t ids[] = {WIFI_EVENT_STA_START, WIFI_EVENT_STA_STOP, WIFI_EVENT_STA_CONNECTED,
                               WIFI_EVENT_STA_DISCONNECTED, WIFI_EVENT_AP_START, WIFI_EVENT_AP_STOP};
        for (unsigned i = 0; i < sizeof ids / sizeof ids[0]; i++)
            ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ids[i], default_action, NULL));
        ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, default_action, NULL));
        s_handlers_set = true;
    }
    lock();
    s_netif[ifx] = netif;
    unlock();
    return netif;
}

esp_netif_t* __wrap_esp_netif_create_default_wifi_sta(void) { return create_default(WIFI_IF_STA); }
esp_netif_t* __wrap_esp_netif_create_default_wifi_ap(void) { return create_default(WIFI_IF_AP); }

void __wrap_esp_netif_destroy_default_wifi(void* netif) {
    if (!netif) return;
    lock();
    for (int i = 0; i < 2; i++)
        if (s_netif[i] == netif) s_netif[i] = NULL;
    unlock();
    void* drv = esp_netif_get_io_driver(netif);
    esp_netif_destroy(netif);
    free(drv);
}

// ---- esp_wifi -------------------------------------------------------------------------

esp_err_t __wrap_esp_wifi_init(const wifi_init_config_t* config) {
    s_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(esp_read_mac(s_mac[WIFI_IF_STA], ESP_MAC_WIFI_STA));
    ESP_ERROR_CHECK(esp_read_mac(s_mac[WIFI_IF_AP], ESP_MAC_WIFI_SOFTAP));

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    mac_cfg.rx_task_prio = 23;  // the Wi-Fi task's priority
    mac_cfg.rx_task_stack_size = 4096;
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.autonego_timeout_ms = 100;
    esp_eth_mac_t* mac = esp_eth_mac_new_openeth(&mac_cfg);
    esp_eth_phy_t* phy = esp_eth_phy_new_generic(&phy_cfg);
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_cfg, &s_eth));
    ESP_ERROR_CHECK(esp_eth_update_input_path(s_eth, on_eth_frame, NULL));
    bool promiscuous = true;
    ESP_ERROR_CHECK(esp_eth_ioctl(s_eth, ETH_CMD_S_PROMISCUOUS, &promiscuous));
    ESP_ERROR_CHECK(esp_eth_start(s_eth));
    xTaskCreate(radio_task, "vradio", 4096, NULL, 22, NULL);
    virtual_inputs_start();
    ESP_LOGW(TAG, "EMULATION BUILD: virtual radio over OpenCores Ethernet, sta " MACSTR " ap " MACSTR,
             MAC2STR(s_mac[WIFI_IF_STA]), MAC2STR(s_mac[WIFI_IF_AP]));
    return ESP_OK;
}

static void iface_stop_locked(wifi_interface_t ifx) {
    if (ifx == WIFI_IF_STA) {
        if (s_sta_state != STA_IDLE) {
            send_control(C_DISASSOC, s_bssid, s_mac[WIFI_IF_STA], NULL, 6);
            s_sta_state = STA_IDLE;
            post_sta_disconnected(WIFI_REASON_ASSOC_LEAVE);
        }
        post(WIFI_EVENT_STA_STOP, NULL, 0);
    } else {
        send_control(C_DEAUTH, kBroadcast, s_mac[WIFI_IF_AP], NULL, 6);
        memset(s_stations, 0, sizeof s_stations);
        post(WIFI_EVENT_AP_STOP, NULL, 0);
    }
}

static void apply(wifi_mode_t mode, bool started) {
    lock();
    const bool sta_was = sta_up(), ap_was = ap_up();
    const bool sta_now = started && (mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA);
    const bool ap_now = started && (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA);
    if (sta_was && !sta_now) iface_stop_locked(WIFI_IF_STA);
    if (ap_was && !ap_now) iface_stop_locked(WIFI_IF_AP);
    s_mode = mode;
    s_started = started;
    if (!sta_was && sta_now) post(WIFI_EVENT_STA_START, NULL, 0);
    if (!ap_was && ap_now) post(WIFI_EVENT_AP_START, NULL, 0);
    unlock();
}

esp_err_t __wrap_esp_wifi_start(void) { apply(s_mode, true); return ESP_OK; }
esp_err_t __wrap_esp_wifi_stop(void) { apply(s_mode, false); return ESP_OK; }
esp_err_t __wrap_esp_wifi_set_mode(wifi_mode_t mode) { apply(mode, s_started); return ESP_OK; }
esp_err_t __wrap_esp_wifi_get_mode(wifi_mode_t* mode) { *mode = s_mode; return ESP_OK; }

static bool mode_has(wifi_interface_t ifx) {
    if (ifx == WIFI_IF_STA) return s_mode == WIFI_MODE_STA || s_mode == WIFI_MODE_APSTA;
    return s_mode == WIFI_MODE_AP || s_mode == WIFI_MODE_APSTA;
}

esp_err_t __wrap_esp_wifi_set_config(wifi_interface_t ifx, wifi_config_t* conf) {
    if (ifx != WIFI_IF_STA && ifx != WIFI_IF_AP) return ESP_ERR_WIFI_IF;
    if (!mode_has(ifx)) return ESP_ERR_WIFI_MODE;
    lock();
    s_cfg[ifx] = *conf;
    unlock();
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_get_config(wifi_interface_t ifx, wifi_config_t* conf) {
    if (ifx != WIFI_IF_STA && ifx != WIFI_IF_AP) return ESP_ERR_WIFI_IF;
    lock();
    *conf = s_cfg[ifx];
    unlock();
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_connect(void) {
    lock();
    if (!s_started) { unlock(); return ESP_ERR_WIFI_NOT_STARTED; }
    if (!sta_up()) { unlock(); return ESP_ERR_WIFI_MODE; }
    if (s_sta_state == STA_IDLE) {
        s_sta_state = STA_CONNECTING;
        s_have_target = s_cfg[WIFI_IF_STA].sta.bssid_set;
        if (s_have_target) memcpy(s_bssid, s_cfg[WIFI_IF_STA].sta.bssid, 6);
        s_connect_deadline_us = esp_timer_get_time() + CONNECT_TIMEOUT_US;
        s_keepalive_us = 0;
    }
    unlock();
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_disconnect(void) {
    lock();
    if (s_sta_state != STA_IDLE) {
        send_control(C_DISASSOC, s_bssid, s_mac[WIFI_IF_STA], NULL, 6);
        s_sta_state = STA_IDLE;
        post_sta_disconnected(WIFI_REASON_ASSOC_LEAVE);
    }
    unlock();
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_scan_start(const wifi_scan_config_t* config, bool block) {
    lock();
    if (!s_started) { unlock(); return ESP_ERR_WIFI_NOT_STARTED; }
    if (!sta_up()) { unlock(); return ESP_ERR_WIFI_MODE; }
    if (s_sta_state == STA_CONNECTING) { unlock(); return ESP_ERR_WIFI_STATE; }
    s_scan_n = 0;
    s_scan_ssid[0] = 0;
    if (config && config->ssid) strlcpy(s_scan_ssid, (const char*)config->ssid, sizeof s_scan_ssid);
    s_scan_channel = config ? config->channel : 0;
    s_scanning = true;
    unlock();
    vTaskDelay(pdMS_TO_TICKS(s_scan_channel ? SCAN_ONE_MS : SCAN_ALL_MS));
    s_scanning = false;
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_scan_get_ap_num(uint16_t* number) { *number = s_scan_n; return ESP_OK; }

esp_err_t __wrap_esp_wifi_scan_get_ap_records(uint16_t* number, wifi_ap_record_t* records) {
    lock();
    const uint16_t n = *number < s_scan_n ? *number : s_scan_n;
    memcpy(records, s_scan, n * sizeof records[0]);
    *number = n;
    s_scan_n = 0;
    unlock();
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_set_ps(wifi_ps_type_t type) { return ESP_OK; }

esp_err_t __wrap_esp_wifi_get_mac(wifi_interface_t ifx, uint8_t mac[6]) {
    if (ifx != WIFI_IF_STA && ifx != WIFI_IF_AP) return ESP_ERR_WIFI_IF;
    memcpy(mac, s_mac[ifx], 6);
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_sta_get_ap_info(wifi_ap_record_t* ap) {
    lock();
    const bool connected = sta_up() && s_sta_state == STA_CONNECTED;
    if (connected) {
        memset(ap, 0, sizeof *ap);
        memcpy(ap->bssid, s_bssid, 6);
        ap->rssi = -40;
        ap->primary = 6;
    }
    unlock();
    return connected ? ESP_OK : ESP_ERR_WIFI_NOT_CONNECT;
}

esp_err_t __wrap_esp_wifi_statis_dump(uint32_t modules) { return ESP_OK; }

// ---- harness ----------------------------------------------------------------------------

void virtual_radio_set_on(bool on) { s_radio_on = on; }
void virtual_radio_set_loss(int percent) { s_loss = percent; }
void virtual_radio_set_gap(bool gap) { s_gap = gap; }

void virtual_radio_print_state(void) {
    int stations = 0;
    for (int i = 0; i < MAX_STATIONS; i++) stations += s_stations[i].used;
    printf("QRADIO mode=%d started=%d sta=%d stations=%d on=%d loss=%d gap=%d bssid=" MACSTR "\n",
           (int)s_mode, s_started, s_sta_state, stations, s_radio_on, s_loss, s_gap, MAC2STR(s_bssid));
}
