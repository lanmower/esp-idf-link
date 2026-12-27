#include "wifi_config.h"
#include <string.h>
#include <esp_log.h>
#include <esp_event.h>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <lwip/ip_addr.h>
#include <lwip/igmp.h>
#include <lwip/dhcp.h>
#include <lwip/netif.h>
#include <esp_mac.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <lwip/raw.h>
#include <lwip/pbuf.h>
#include <lwip/tcpip.h>
#include <lwip/stats.h>
#include <errno.h>
#include <esp_system.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <stdio.h>
#include "freertos/semphr.h"
#include "link_peer_endpoint_guard.h"
#include "main.h"
#include "ticker_join.h"
#include "sdkconfig.h"

// The SoftAP relay depends on Link calling wifi_link_multicast_forward() on every send,
// and the status/diag output on the wifi_link_* tallies. Both are Kconfig opt-ins of the
// link-esp component; without them discovery across the SoftAP silently stops.
#if !defined(CONFIG_LINK_ESP_SEND_HOOK) || !defined(CONFIG_LINK_ESP_DIAG_HOOKS)
#error "ticker needs CONFIG_LINK_ESP_SEND_HOOK=y and CONFIG_LINK_ESP_DIAG_HOOKS=y (sdkconfig.defaults)"
#endif

static const ip4_addr_t LINK_DISCOVERY_MULTICAST_GROUP = {
    .addr = PP_HTONL(LWIP_MAKEU32(LINK_MCAST_OCTET_A, LINK_MCAST_OCTET_B,
                                  LINK_MCAST_OCTET_C, LINK_MCAST_OCTET_D))
};

static uint32_t g_igmp_join_ok = 0;
static uint32_t g_igmp_join_fail = 0;

static esp_err_t igmp_join_on_tcpip(void* ctx) {
    struct netif* lwip_netif = (struct netif*)ctx;
    if (!lwip_netif) return ESP_ERR_INVALID_ARG;
    return igmp_joingroup_netif(lwip_netif, &LINK_DISCOVERY_MULTICAST_GROUP) == ERR_OK
               ? ESP_OK
               : ESP_FAIL;
}

static void igmp_join_link(esp_netif_t* netif) {
    if (!netif) return;
    struct netif* lwip_netif = (struct netif*)esp_netif_get_netif_impl(netif);
    if (!lwip_netif) return;
    const esp_err_t err = esp_netif_tcpip_exec(igmp_join_on_tcpip, lwip_netif);
    if (err == ESP_OK) g_igmp_join_ok++;
    else               g_igmp_join_fail++;
    ESP_LOGI("WIFI", "IGMP join " LINK_DISCOVERY_MULTICAST_ADDR ": %s (ok=%u fail=%u err=%d)",
             err == ESP_OK ? "ok" : "failed", g_igmp_join_ok, g_igmp_join_fail, (int)err);
}

static const char* TAG = "WIFI";
static volatile bool g_wifi_connected = false;
static volatile bool g_ap_active = false;
static volatile bool g_sta_wanted = false;
static volatile int g_ap_client_count = 0;
static const char* const kWtlNames[] = {"", "assoc", "dhcp_ack", "disc", "dhcp_state", "join_ok", "join_timeout"};
static const unsigned kWtlCap = 32;
struct WifiTimelineEntry { int64_t t_us; unsigned kind; int a; int b; };
static WifiTimelineEntry s_wtl[kWtlCap];
static WifiTimelineEntry s_wtl_copy[kWtlCap];
static unsigned s_wtl_n = 0;
static portMUX_TYPE s_wtl_mux = portMUX_INITIALIZER_UNLOCKED;

void wifi_timeline_note(WifiTimelineKind kind, int a, int b) {
    portENTER_CRITICAL(&s_wtl_mux);
    if (s_wtl_n < kWtlCap) {
        s_wtl[s_wtl_n] = WifiTimelineEntry{esp_timer_get_time(), (unsigned)kind, a, b};
        s_wtl_n++;
    }
    portEXIT_CRITICAL(&s_wtl_mux);
}

int wifi_timeline_json(char* out, unsigned cap) {
    portENTER_CRITICAL(&s_wtl_mux);
    const unsigned n = s_wtl_n;
    memcpy(s_wtl_copy, s_wtl, n * sizeof(WifiTimelineEntry));
    portEXIT_CRITICAL(&s_wtl_mux);
    int len = snprintf(out, cap, "{\"wtl\":[");
    for (unsigned i = 0; i < n && len > 0 && (unsigned)len < cap; i++) {
        len += snprintf(out + len, cap - (unsigned)len, "%s[%lld,\"%s\",%d,%d]", i ? "," : "",
                        (long long)(s_wtl_copy[i].t_us / 1000), kWtlNames[s_wtl_copy[i].kind], s_wtl_copy[i].a, s_wtl_copy[i].b);
    }
    if (len > 0 && (unsigned)len < cap) len += snprintf(out + len, cap - (unsigned)len, "]}\n");
    return len;
}

static bool ap_has_associated_stations() {
    return g_ap_client_count > 0;
}

#define MAX_AP_STA_IPS 8
static const uint32_t AP_STA_IP_SLOT_EMPTY = 0;
static volatile uint32_t g_ap_sta_ips[MAX_AP_STA_IPS] = {0};

static void remember_ap_sta_ip(uint32_t ip) {
    for (int i = 0; i < MAX_AP_STA_IPS; i++) if (g_ap_sta_ips[i] == ip) return;
    for (int i = 0; i < MAX_AP_STA_IPS; i++) if (g_ap_sta_ips[i] == AP_STA_IP_SLOT_EMPTY) { g_ap_sta_ips[i] = ip; return; }
}

static esp_netif_t* g_sta_netif = NULL;
static esp_netif_t* g_ap_netif = NULL;
static volatile uint32_t g_role_epoch = 0;
static SemaphoreHandle_t g_ap_netif_lock = NULL;
static TaskHandle_t volatile g_relay_task = NULL;
static volatile bool g_relay_stop = false;

static int g_fwd_sock = -1;
static SemaphoreHandle_t g_fwd_lock = NULL;

static SemaphoreHandle_t fwd_sock_lock() {
    if (!g_fwd_lock) g_fwd_lock = xSemaphoreCreateMutex();
    return g_fwd_lock;
}

void wifi_close_link_forward() {
    SemaphoreHandle_t lock = fwd_sock_lock();
    xSemaphoreTake(lock, portMAX_DELAY);
    if (g_fwd_sock >= 0) {
        close(g_fwd_sock);
        g_fwd_sock = -1;
    }
    xSemaphoreGive(lock);
}

static SemaphoreHandle_t ap_netif_lock() {
    if (!g_ap_netif_lock) g_ap_netif_lock = xSemaphoreCreateMutex();
    return g_ap_netif_lock;
}

static const int64_t STA_RECONNECT_MIN_INTERVAL_US = 1000000;
static int64_t s_last_sta_reconnect_us = 0;

static bool sta_has_ip();

static void request_sta_reconnect(const char* why) {
    if (!g_sta_wanted) return;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - s_last_sta_reconnect_us < STA_RECONNECT_MIN_INTERVAL_US) return;
    s_last_sta_reconnect_us = now_us;
    ESP_LOGI(TAG, "STA reconnect (%s)", why);
    esp_wifi_connect();
}

static void wifi_event_handler(void* arg, esp_event_base_t base,
                               int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        g_wifi_connected = false;
        wifi_event_sta_disconnected_t* ev = (wifi_event_sta_disconnected_t*)data;
        ESP_LOGW(TAG, "STA disconnected (reason=%d)", ev ? ev->reason : -1);
        wifi_timeline_note(WTL_DISC, ev ? (int)ev->reason : -1, 0);
        request_sta_reconnect("disconnect event");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        wifi_event_sta_connected_t* ev = (wifi_event_sta_connected_t*)data;
        wifi_timeline_note(WTL_ASSOC, (int)ev->aid, (int)ev->bssid[5]);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* ev = (ip_event_got_ip_t*)data;
        ESP_LOGI(TAG, "IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        wifi_timeline_note(WTL_DHCP_ACK, (int)(ev->ip_info.ip.addr >> 24), 0);
        g_wifi_connected = true;
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
        if (g_sta_netif && !g_ap_active) esp_netif_set_default_netif(g_sta_netif);
#endif
    } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
        g_wifi_connected = false;
        ESP_LOGW(TAG, "IP lost -- STA still associated, treating as down");
        request_sta_reconnect("lost ip");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_START) {
        ESP_LOGI(TAG, "AP started");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* ev = (wifi_event_ap_staconnected_t*)data;
        g_ap_client_count = g_ap_client_count + 1;
        ESP_LOGI(TAG, "Client joined: " MACSTR " (clients=%d)", MAC2STR(ev->mac), g_ap_client_count);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* ev = (wifi_event_ap_stadisconnected_t*)data;
        if (g_ap_client_count > 0) g_ap_client_count = g_ap_client_count - 1;
        if (g_ap_client_count == 0) {
            for (int i = 0; i < MAX_AP_STA_IPS; i++) g_ap_sta_ips[i] = AP_STA_IP_SLOT_EMPTY;
        }
        ESP_LOGI(TAG, "Client left: " MACSTR " (clients=%d)", MAC2STR(ev->mac), g_ap_client_count);
    } else if (base == IP_EVENT && id == IP_EVENT_AP_STAIPASSIGNED) {
        ip_event_ap_staipassigned_t* ev = (ip_event_ap_staipassigned_t*)data;
        uint32_t ip = ev->ip.addr;
        ESP_LOGI(TAG, "Station got IP: " IPSTR, IP2STR(&ev->ip));
        remember_ap_sta_ip(ip);
    }
}

#if WIFI_NO_TEARDOWN_ROLE_SWITCH
static esp_err_t netif_admin_up_on_tcpip(void* ctx) {
    struct netif* lwip_netif = (struct netif*)ctx;
    if (!lwip_netif) return ESP_ERR_INVALID_ARG;
    netif_set_up(lwip_netif);
    return ESP_OK;
}

static esp_err_t netif_admin_down_on_tcpip(void* ctx) {
    struct netif* lwip_netif = (struct netif*)ctx;
    if (!lwip_netif) return ESP_ERR_INVALID_ARG;
    netif_set_down(lwip_netif);
    return ESP_OK;
}

static void netif_set_admin_state(esp_netif_t* n, bool up) {
    if (!n) return;
    struct netif* lwip_netif = (struct netif*)esp_netif_get_netif_impl(n);
    if (!lwip_netif) return;
    esp_netif_tcpip_exec(up ? netif_admin_up_on_tcpip : netif_admin_down_on_tcpip, lwip_netif);
}

static void role_park_netif(esp_netif_t* n) {
    if (!n) return;
    esp_netif_dhcps_stop(n);
    esp_netif_dhcpc_stop(n);
    esp_netif_ip_info_t zeroed;
    memset(&zeroed, 0, sizeof(zeroed));
    esp_netif_set_ip_info(n, &zeroed);
    netif_set_admin_state(n, false);
}

static void role_activate_netif(esp_netif_t* n) {
    if (!n) return;
    netif_set_admin_state(n, true);
    if (n == g_sta_netif) esp_netif_dhcpc_start(n);
    esp_netif_set_default_netif(n);
}

static void role_log(esp_netif_t* in_role) {
    esp_netif_ip_info_t sta_info = {};
    esp_netif_ip_info_t ap_info = {};
    if (g_sta_netif) esp_netif_get_ip_info(g_sta_netif, &sta_info);
    if (g_ap_netif) esp_netif_get_ip_info(g_ap_netif, &ap_info);
    ESP_LOGI(TAG, "role: in=%s sta_up=%d sta_ip=" IPSTR " ap_up=%d ap_ip=" IPSTR,
             in_role == g_sta_netif ? "STA" : "AP",
             g_sta_netif ? (int)esp_netif_is_netif_up(g_sta_netif) : 0, IP2STR(&sta_info.ip),
             g_ap_netif ? (int)esp_netif_is_netif_up(g_ap_netif) : 0, IP2STR(&ap_info.ip));
}

static void role_enforce(esp_netif_t* in_role) {
    if (in_role == g_sta_netif) {
        role_park_netif(g_ap_netif);
        role_activate_netif(g_sta_netif);
    } else if (in_role == g_ap_netif) {
        role_park_netif(g_sta_netif);
        role_activate_netif(g_ap_netif);
    }
    role_log(in_role);
}
#endif

esp_err_t wifi_config_init() {
    ap_netif_lock();
    fwd_sock_lock();
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                        wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID,
                                        wifi_event_handler, NULL, NULL);
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    if (!g_sta_netif) g_sta_netif = esp_netif_create_default_wifi_sta();
    if (!g_ap_netif) {
        SemaphoreHandle_t ap_lock = ap_netif_lock();
        xSemaphoreTake(ap_lock, portMAX_DELAY);
        g_ap_netif = esp_netif_create_default_wifi_ap();
        xSemaphoreGive(ap_lock);
    }
#endif
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    const esp_err_t init_err = esp_wifi_init(&cfg);
    if (init_err != ESP_OK) return init_err;
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    role_enforce(g_sta_netif);
#endif
    return ESP_OK;
}

static bool g_wifi_started = false;

static void ensure_sta_started() {
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    role_enforce(g_ap_active ? g_ap_netif : g_sta_netif);
#else
    if (!g_sta_netif) {
        g_sta_netif = esp_netif_create_default_wifi_sta();
    }
    wifi_mode_t want = g_ap_active ? WIFI_MODE_APSTA : WIFI_MODE_STA;
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK || mode != want) {
        ESP_ERROR_CHECK(esp_wifi_set_mode(want));
    }
#endif
    if (!g_wifi_started) {
        esp_err_t err = esp_wifi_start();
        const bool start_tolerated = (err == ESP_OK || err == ESP_ERR_WIFI_CONN);
        if (!start_tolerated) {
            ESP_LOGW(TAG, "esp_wifi_start: %s", esp_err_to_name(err));
        }
        g_wifi_started = true;
        esp_err_t pserr = esp_wifi_set_ps(WIFI_PS_NONE);
        if (pserr != ESP_OK) ESP_LOGW(TAG, "esp_wifi_set_ps: %s", esp_err_to_name(pserr));
        else ESP_LOGI(TAG, "WiFi power-save disabled (reliable multicast)");
    }
}

void wifi_get_sta_mac(uint8_t out_mac[6]) {
    esp_read_mac(out_mac, ESP_MAC_WIFI_STA);
}

static bool wifi_get_own_ap_mac(uint8_t out_mac[6]) {
    return esp_wifi_get_mac(WIFI_IF_AP, out_mac) == ESP_OK;
}

int wifi_scan_best_bssid(const char* ssid, uint8_t out_best_bssid[6], uint8_t channel) {
    ensure_sta_started();

    uint8_t own_ap_mac[6];
    const bool have_own_ap_mac = wifi_get_own_ap_mac(own_ap_mac);

    wifi_scan_config_t scan_cfg = {};
    scan_cfg.ssid = (uint8_t*)ssid;
    scan_cfg.channel = channel;
    scan_cfg.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    scan_cfg.scan_time.active.min = 100;
    scan_cfg.scan_time.active.max = 300;
    esp_err_t serr = esp_wifi_scan_start(&scan_cfg, true);
    if (serr != ESP_OK) {
        ESP_LOGW(TAG, "scan_start failed: %s", esp_err_to_name(serr));
        return 0;
    }

    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count == 0) {
        ESP_LOGI(TAG, "Scan: no '%s' AP found", ssid);
        return 0;
    }

    static const uint16_t MAX_RECORDS = 12;
    wifi_ap_record_t records[MAX_RECORDS];
    uint16_t n = (count < MAX_RECORDS) ? count : MAX_RECORDS;
    if (esp_wifi_scan_get_ap_records(&n, records) != ESP_OK) {
        ESP_LOGW(TAG, "scan_get_ap_records failed; no BSSID to elect on");
        return 0;
    }

    TickerBssidRecord seen[MAX_RECORDS];
    for (uint16_t i = 0; i < n; ++i) {
        memcpy(seen[i].bssid, records[i].bssid, 6);
        seen[i].rssi = records[i].rssi;
    }
    const int peers = ticker_elect_lowest(seen, n, have_own_ap_mac ? own_ap_mac : nullptr, out_best_bssid);
    if (peers == 0) {
        ESP_LOGI(TAG, "Scan: no eligible '%s' AP to elect (%u seen)", ssid, n);
        return 0;
    }
    ESP_LOGI(TAG, "Scan: %d '%s' AP(s); lowest BSSID %02x:%02x:%02x:%02x:%02x:%02x",
             peers, ssid,
             out_best_bssid[0], out_best_bssid[1], out_best_bssid[2],
             out_best_bssid[3], out_best_bssid[4], out_best_bssid[5]);
    return peers;
}

bool wifi_scan_for_ssid(const char* ssid) {
    uint8_t bssid[6];
    return wifi_scan_best_bssid(ssid, bssid) > 0;
}

esp_err_t wifi_connect_sta(const char* ssid, const char* password, const uint8_t* elected_bssid) {
    wifi_config_t cfg = {};
    strncpy((char*)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid) - 1);
    strncpy((char*)cfg.sta.password, password, sizeof(cfg.sta.password) - 1);
    cfg.sta.threshold.authmode = (strlen(password) == 0) ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    const TickerStaPin pin = ticker_sta_pin(elected_bssid);
    cfg.sta.bssid_set = pin.set;
    memcpy(cfg.sta.bssid, pin.bssid, 6);

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_LOGI(TAG, "Connecting STA to '%s' pinned=%d bssid=%02x:%02x:%02x:%02x:%02x:%02x", ssid,
             pin.set ? 1 : 0, pin.bssid[0], pin.bssid[1], pin.bssid[2], pin.bssid[3], pin.bssid[4], pin.bssid[5]);
    g_sta_wanted = true;
    return esp_wifi_connect();
}

esp_err_t wifi_start_link_ap(const char* ssid) {
    g_sta_wanted = false;
    SemaphoreHandle_t ap_lock = ap_netif_lock();
    xSemaphoreTake(ap_lock, portMAX_DELAY);
#if !WIFI_NO_TEARDOWN_ROLE_SWITCH
    if (!g_ap_netif) {
        g_ap_netif = esp_netif_create_default_wifi_ap();
    }
#endif
    esp_netif_t* ap = g_ap_netif;
    xSemaphoreGive(ap_lock);
    if (!ap) {
        ESP_LOGE(TAG, "AP netif unavailable -- not hosting");
        return ESP_ERR_INVALID_STATE;
    }
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    role_enforce(g_ap_netif);
#else
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
#endif

    wifi_config_t cfg = {};
    strncpy((char*)cfg.ap.ssid, ssid, sizeof(cfg.ap.ssid) - 1);
    cfg.ap.ssid_len      = strlen(ssid);
    cfg.ap.channel       = 6;
    cfg.ap.authmode      = WIFI_AUTH_OPEN;
    cfg.ap.max_connection = 8;
    cfg.ap.beacon_interval = 100;

    const esp_err_t ap_cfg_err = esp_wifi_set_config(WIFI_IF_AP, &cfg);
    ESP_ERROR_CHECK(ap_cfg_err);
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    {
        wifi_config_t applied = {};
        uint8_t ap_mac[6] = {0};
        esp_wifi_get_config(WIFI_IF_AP, &applied);
        esp_wifi_get_mac(WIFI_IF_AP, ap_mac);
        ESP_LOGI(TAG, "ap cfg: ret=%d ssid=%s ch=%d ap_mac=" MACSTR,
                 (int)ap_cfg_err, (const char*)applied.ap.ssid, (int)applied.ap.channel, MAC2STR(ap_mac));
    }
#endif
    if (!g_wifi_started) {
        esp_err_t serr = esp_wifi_start();
        if (serr != ESP_OK) ESP_LOGW(TAG, "esp_wifi_start (AP): %s", esp_err_to_name(serr));
        g_wifi_started = true;
    }

    esp_netif_ip_info_t ip = {};
    ip.ip.addr      = ipaddr_addr("192.168.4.1");
    ip.gw.addr      = ipaddr_addr("192.168.4.1");
    ip.netmask.addr = ipaddr_addr("255.255.255.0");
    ESP_ERROR_CHECK(esp_netif_dhcps_stop(ap));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(ap, &ip));
    ESP_ERROR_CHECK(esp_netif_dhcps_start(ap));

    g_ap_active = true;
    g_ap_client_count = 0;
    for (int i = 0; i < MAX_AP_STA_IPS; i++) g_ap_sta_ips[i] = AP_STA_IP_SLOT_EMPTY;
    ESP_LOGI(TAG, "Link AP '%s' on ch6, 192.168.4.1, max 8 clients", ssid);
    igmp_join_link(ap);
    return ESP_OK;
}

void wifi_join_link_multicast() {
    if (!sta_has_ip()) return;
    igmp_join_link(g_sta_netif);
}

volatile uint32_t g_link_send_hook_calls = 0;
volatile uint32_t g_link_send_last_dstip = 0;
volatile uint32_t g_link_send_last_dport = 0;
volatile uint32_t g_link_scan_calls = 0;
volatile uint32_t g_link_scan_last_ip = 0;
volatile uint32_t g_link_scan_last_count = 0;
volatile uint32_t g_link_gw_init_attempts = 0;
volatile uint32_t g_link_gw_init_ok = 0;
volatile uint32_t g_link_gw_init_fail = 0;
volatile uint32_t g_link_send_mc = 0;
volatile uint32_t g_link_send_mc_20808 = 0;
volatile uint32_t g_link_send_uc = 0;
volatile uint32_t g_link_send_dst_ip = 0;
volatile uint32_t g_link_send_dst_port = 0;
volatile uint32_t g_link_send_ok_first = 0;
volatile uint32_t g_link_send_ok_retry = 0;
volatile uint32_t g_link_send_fail_attempt = 0;
volatile uint32_t g_link_send_giveup = 0;
volatile uint32_t g_link_send_errno = 0;

volatile uint32_t g_link_rx_total = 0;
volatile uint32_t g_link_rx_badmagic = 0;
volatile uint32_t g_link_rx_last_ip = 0;
volatile uint32_t g_link_rx_last_port = 0;
volatile uint32_t g_link_rx_last_len = 0;
volatile uint32_t g_link_rx_last_type = 0;
volatile uint32_t g_link_rx_alive = 0;
volatile uint32_t g_link_rx_alive_ip = 0;
volatile uint32_t g_link_rx_alive_port = 0;
volatile uint32_t g_link_rx_response = 0;
volatile uint32_t g_link_rx_byebye = 0;
volatile uint32_t g_link_rx_unknown = 0;
volatile uint32_t g_link_rx_self = 0;
volatile uint32_t g_link_rx_group = 0;
volatile uint32_t g_link_rx_state_ok = 0;
volatile uint32_t g_link_rx_state_fail = 0;
char g_link_rx_fail_msg[64] = {0};

volatile uint32_t g_link_ping_rx = 0;
volatile uint32_t g_link_ping_rx_ip = 0;
volatile uint32_t g_link_ping_rx_port = 0;
volatile uint32_t g_link_ping_rx_last_type = 0;
volatile uint32_t g_link_ping_rx_last_len = 0;
volatile uint32_t g_link_pong_tx = 0;
volatile uint32_t g_link_pong_tx_fail = 0;
volatile uint32_t g_link_pong_tx_ip = 0;
volatile uint32_t g_link_pong_tx_port = 0;
volatile uint32_t g_link_msr_rx = 0;
volatile uint32_t g_link_msr_rx_last_type = 0;
volatile uint32_t g_link_msr_rx_last_len = 0;
volatile uint32_t g_link_msr_match = 0;
volatile uint32_t g_link_msr_mismatch = 0;
volatile uint32_t g_link_msr_parsefail = 0;
volatile uint32_t g_link_msr_finish = 0;
volatile uint32_t g_link_msr_fail = 0;
volatile uint32_t g_link_msr_start = 0;
volatile uint32_t g_link_msr_start_ip = 0;
volatile uint32_t g_link_msr_start_port = 0;
volatile uint32_t g_link_peer_mep_ip = 0;
volatile uint32_t g_link_peer_mep_port = 0;
volatile uint32_t g_link_peer_sess_lo = 0;
volatile uint32_t g_link_peer_sess_hi = 0;
volatile uint32_t g_link_self_sess_lo = 0;
volatile uint32_t g_link_self_sess_hi = 0;
volatile uint32_t g_link_msr_pings = 0;
volatile uint32_t g_link_msr_ping_fail = 0;
volatile uint32_t g_link_msr_rtt_last = 0;
volatile uint32_t g_link_msr_rtt_max = 0;
volatile uint32_t g_link_msr_rtt_count = 0;
volatile uint32_t g_link_msr_datapoints = 0;
volatile uint32_t g_link_msr_nodata = 0;
volatile uint32_t g_link_msr_fail_pts_last = 0;
volatile uint32_t g_link_msr_fail_pts_max = 0;
volatile uint32_t g_link_peer_mep_offlink = 0;
volatile uint32_t g_link_peer_mep_offlink_ip = 0;
volatile uint32_t g_link_peer_mep_offlink_port = 0;
char g_link_pong_fail_msg[64] = {0};

static bool has_link_magic(const uint8_t* d, unsigned len)
{
    static const uint8_t kMagic[8] = {'_', 'a', 's', 'd', 'p', '_', 'v', 1};
    if (len < 20) return false;
    for (unsigned i = 0; i < 8; i++) {
        if (d[i] != kMagic[i]) return false;
    }
    return true;
}

static void capture_announce_fields(const uint8_t* d, unsigned len)
{
    unsigned off = 20;
    while (off + 8 <= len) {
        const uint32_t key = ((uint32_t)d[off] << 24) | ((uint32_t)d[off + 1] << 16) |
                             ((uint32_t)d[off + 2] << 8) | (uint32_t)d[off + 3];
        const uint32_t esize = ((uint32_t)d[off + 4] << 24) | ((uint32_t)d[off + 5] << 16) |
                               ((uint32_t)d[off + 6] << 8) | (uint32_t)d[off + 7];
        if (off + 8 + esize > len) return;
        const uint8_t* v = d + off + 8;
        if (key == 0x73657373u && esize >= 8) {
            g_link_peer_sess_hi = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) |
                                  ((uint32_t)v[2] << 8) | (uint32_t)v[3];
            g_link_peer_sess_lo = ((uint32_t)v[4] << 24) | ((uint32_t)v[5] << 16) |
                                  ((uint32_t)v[6] << 8) | (uint32_t)v[7];
        } else if (key == 0x6d657034u && esize >= 6) {
            g_link_peer_mep_ip = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) |
                                 ((uint32_t)v[2] << 8) | (uint32_t)v[3];
            g_link_peer_mep_port = ((uint32_t)v[4] << 8) | (uint32_t)v[5];
        }
        off = off + 8 + esize;
    }
}

static bool link_peer_endpoint_on_sta_subnet(uint32_t mepIp, uint32_t* subnetHost, uint32_t* maskHost)
{
    esp_netif_ip_info_t info = {};
    if (!g_sta_netif || esp_netif_get_ip_info(g_sta_netif, &info) != ESP_OK || info.ip.addr == 0)
        return false;
    const uint32_t staIpHost = ntohl(info.ip.addr);
    if (mepIp == 0 || mepIp == staIpHost) return false;
    const uint32_t mepNetwork = htonl(mepIp);
    const uint32_t staNetwork = info.ip.addr & info.netmask.addr;
    if ((mepNetwork & info.netmask.addr) != staNetwork) return false;
    *subnetHost = ntohl(staNetwork);
    *maskHost = ntohl(info.netmask.addr);
    return true;
}

extern "C" void wifi_link_ping_rx(unsigned srcip, unsigned srcport, unsigned mtype, unsigned len)
{
    g_link_ping_rx = g_link_ping_rx + 1;
    g_link_ping_rx_ip = srcip;
    g_link_ping_rx_port = srcport;
    g_link_ping_rx_last_type = mtype;
    g_link_ping_rx_last_len = len;
}

extern "C" void wifi_link_pong_tx(unsigned ok, unsigned dstip, unsigned dstport)
{
    if (ok) g_link_pong_tx = g_link_pong_tx + 1;
    else g_link_pong_tx_fail = g_link_pong_tx_fail + 1;
    g_link_pong_tx_ip = dstip;
    g_link_pong_tx_port = dstport;
}

extern "C" void wifi_link_msr_rx(unsigned mtype, unsigned len)
{
    g_link_msr_rx = g_link_msr_rx + 1;
    g_link_msr_rx_last_type = mtype;
    g_link_msr_rx_last_len = len;
}

#if LINK_SESS_HOOK

struct SessFailSnap {
    uint32_t seq;
    uint32_t heap;
    uint32_t heapMin;
    uint32_t intFree;
    uint32_t intLargest;
    uint32_t pongFail;
    uint32_t sendAttemptFail;
    uint32_t sendGiveup;
    uint32_t giveupErrno;
    uint32_t giveupIp;
    uint32_t giveupPort;
    uint32_t pool[7][4];
};

static const char* const kSessPoolNames[7] = {"netbuf", "netconn", "pbuf", "pbuf_pool", "udp_pcb", "tcpip_api", "tcpip_inpkt"};
static QueueHandle_t s_sess_fail_q = NULL;
static uint32_t s_sess_fail_seq = 0;
static uint32_t s_sess_giveup_errno = 0;
static uint32_t s_sess_giveup_ip = 0;
static uint32_t s_sess_giveup_port = 0;

static void sess_pool_snapshot(SessFailSnap* s) {
#if MEMP_STATS
    static const unsigned kPoolIds[7] = {MEMP_NETBUF, MEMP_NETCONN, MEMP_PBUF, MEMP_PBUF_POOL,
                                         MEMP_UDP_PCB, MEMP_TCPIP_MSG_API, MEMP_TCPIP_MSG_INPKT};
    for (int i = 0; i < 7; i++) {
        const struct stats_mem* m = lwip_stats.memp[kPoolIds[i]];
        if (m) {
            s->pool[i][0] = m->used;
            s->pool[i][1] = m->max;
            s->pool[i][2] = m->err;
            s->pool[i][3] = m->avail;
        }
    }
#else
    for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 4; j++) s->pool[i][j] = 0;
    }
#endif
}

#if LINK_SESS_HOOK
extern "C" {
int __real_esp_wifi_internal_tx(wifi_interface_t ifx, void* buffer, uint16_t len);
int __real_esp_wifi_internal_tx_by_ref(wifi_interface_t ifx, void* buffer, size_t len, void* netstack_buf);
esp_err_t esp_wifi_set_tx_done_cb(void (*cb)(uint8_t ifidx, uint8_t* data, uint16_t* data_len, bool txStatus));
}

namespace {
constexpr int kTxdSlots = 256;
constexpr int kTxdBuckets = 192;
constexpr uint32_t kTxdStaleUs = 30u * 1000000u;
constexpr uint32_t kTxdOverUs = 1000000u;

struct TxdSlot {
    const void* ptr;
    uint32_t t0;
    uint16_t len;
    bool used;
    bool multicast;
};

TxdSlot s_txd_slots[kTxdSlots];
uint32_t s_txd_hist_uc[kTxdBuckets];
uint32_t s_txd_hist_mc[kTxdBuckets];
uint32_t s_txd_sent, s_txd_sent_ref, s_txd_send_fail, s_txd_done, s_txd_fail;
uint32_t s_txd_n_uc, s_txd_n_mc, s_txd_over_uc, s_txd_over_mc, s_txd_max_us;
uint32_t s_txd_by_ptr, s_txd_by_fifo, s_txd_unmatched, s_txd_overflow, s_txd_stale;
const void* s_txd_last_sent;
uint16_t s_txd_last_sent_len;
uint8_t s_txd_last_dst[6];
const void* s_txd_last_done;
uint16_t s_txd_last_done_len;
bool s_txd_registered;
portMUX_TYPE s_txd_mux = portMUX_INITIALIZER_UNLOCKED;

int txd_bucket(uint32_t us) {
    if (us < 8) return (int)us;
    const int octave = 31 - __builtin_clz(us);
    if (octave > 23) return kTxdBuckets - 1;
    return octave * 8 + (int)((us >> (octave - 3)) & 7u);
}

uint32_t txd_bucket_floor_us(int idx) {
    if (idx < 8) return (uint32_t)idx;
    return (uint32_t)(8 + idx % 8) << (idx / 8 - 3);
}

uint32_t txd_quantile_us(const uint32_t* hist, uint32_t n, uint32_t permille) {
    if (n == 0) return 0;
    const uint32_t target = (n * permille + 999u) / 1000u;
    uint32_t cum = 0;
    for (int i = 0; i < kTxdBuckets; i++) {
        cum += hist[i];
        if (cum >= target) return txd_bucket_floor_us(i);
    }
    return txd_bucket_floor_us(kTxdBuckets - 1);
}

int txd_track(const void* buffer, uint16_t len, bool byRef) {
    const uint32_t now = (uint32_t)esp_timer_get_time();
    const uint8_t* frame = static_cast<const uint8_t*>(buffer);
    const bool mc = len > 0 && (frame[0] & 0x01u);
    int slot = -1;
    taskENTER_CRITICAL(&s_txd_mux);
    for (int i = 0; i < kTxdSlots && slot < 0; i++) {
        if (!s_txd_slots[i].used) slot = i;
    }
    if (slot >= 0) s_txd_slots[slot] = TxdSlot{buffer, now, len, true, mc};
    else s_txd_overflow++;
    s_txd_sent++;
    if (byRef) s_txd_sent_ref++;
    s_txd_last_sent = buffer;
    s_txd_last_sent_len = len;
    if (len >= 6) {
        for (int i = 0; i < 6; i++) s_txd_last_dst[i] = frame[i];
    }
    taskEXIT_CRITICAL(&s_txd_mux);
    return slot;
}

void txd_untrack(int slot, bool sendFailed) {
    taskENTER_CRITICAL(&s_txd_mux);
    if (slot >= 0) s_txd_slots[slot].used = false;
    if (sendFailed) s_txd_send_fail++;
    taskEXIT_CRITICAL(&s_txd_mux);
}

void txd_on_done(uint8_t, uint8_t* data, uint16_t* data_len, bool txStatus) {
    const uint32_t now = (uint32_t)esp_timer_get_time();
    const uint16_t len = data_len ? *data_len : 0;
    taskENTER_CRITICAL(&s_txd_mux);
    int hit = -1;
    for (int i = 0; i < kTxdSlots && hit < 0; i++) {
        if (s_txd_slots[i].used && s_txd_slots[i].ptr == data) hit = i;
    }
    if (hit >= 0) {
        s_txd_by_ptr++;
    } else {
        uint32_t oldestAge = 0;
        for (int i = 0; i < kTxdSlots; i++) {
            const TxdSlot& s = s_txd_slots[i];
            if (!s.used || s.len != len) continue;
            const uint32_t age = now - s.t0;
            if (hit < 0 || age > oldestAge) {
                hit = i;
                oldestAge = age;
            }
        }
        if (hit >= 0) s_txd_by_fifo++;
        else s_txd_unmatched++;
    }
    if (hit >= 0) {
        const TxdSlot s = s_txd_slots[hit];
        s_txd_slots[hit].used = false;
        const uint32_t dt = now - s.t0;
        s_txd_done++;
        if (!txStatus) s_txd_fail++;
        if (dt > s_txd_max_us) s_txd_max_us = dt;
        if (s.multicast) {
            s_txd_n_mc++;
            s_txd_hist_mc[txd_bucket(dt)]++;
            if (dt >= kTxdOverUs) s_txd_over_mc++;
        } else {
            s_txd_n_uc++;
            s_txd_hist_uc[txd_bucket(dt)]++;
            if (dt >= kTxdOverUs) s_txd_over_uc++;
        }
    }
    s_txd_last_done = data;
    s_txd_last_done_len = len;
    taskEXIT_CRITICAL(&s_txd_mux);
}

void txd_report(uint32_t upSec) {
    static uint32_t snapUc[kTxdBuckets], snapMc[kTxdBuckets], snapAll[kTxdBuckets];
    static uint8_t lastDst[6];
    uint32_t sent, sentRef, sendFail, done, fail, nUc, nMc, overUc, overMc, maxUs;
    uint32_t byPtr, byFifo, unmatched, overflow, stale;
    const void* lastSent;
    uint16_t lastSentLen, lastDoneLen;
    const void* lastDone;
    taskENTER_CRITICAL(&s_txd_mux);
    const uint32_t now = (uint32_t)esp_timer_get_time();
    for (int i = 0; i < kTxdSlots; i++) {
        if (s_txd_slots[i].used && now - s_txd_slots[i].t0 > kTxdStaleUs) {
            s_txd_slots[i].used = false;
            s_txd_stale++;
        }
    }
    sent = s_txd_sent; sentRef = s_txd_sent_ref; sendFail = s_txd_send_fail;
    done = s_txd_done; fail = s_txd_fail; maxUs = s_txd_max_us;
    nUc = s_txd_n_uc; nMc = s_txd_n_mc; overUc = s_txd_over_uc; overMc = s_txd_over_mc;
    byPtr = s_txd_by_ptr; byFifo = s_txd_by_fifo; unmatched = s_txd_unmatched;
    overflow = s_txd_overflow; stale = s_txd_stale;
    lastSent = s_txd_last_sent; lastSentLen = s_txd_last_sent_len;
    lastDone = s_txd_last_done; lastDoneLen = s_txd_last_done_len;
    for (int i = 0; i < kTxdBuckets; i++) {
        snapUc[i] = s_txd_hist_uc[i];
        snapMc[i] = s_txd_hist_mc[i];
    }
    for (int i = 0; i < 6; i++) lastDst[i] = s_txd_last_dst[i];
    taskEXIT_CRITICAL(&s_txd_mux);
    for (int i = 0; i < kTxdBuckets; i++) snapAll[i] = snapUc[i] + snapMc[i];
#if !LINK_SESS_NO_DUMP
    const uint32_t nAll = nUc + nMc;
    ESP_LOGI("TXD", "up=%us sent=%u ref=%u send_fail=%u done=%u fail=%u max_us=%u",
             (unsigned)upSec, (unsigned)sent, (unsigned)sentRef, (unsigned)sendFail,
             (unsigned)done, (unsigned)fail, (unsigned)maxUs);
    ESP_LOGI("TXD", "all n=%u med_us=%u p95_us=%u over1s=%u | uc n=%u med_us=%u p95_us=%u over1s=%u",
             (unsigned)nAll, (unsigned)txd_quantile_us(snapAll, nAll, 500u),
             (unsigned)txd_quantile_us(snapAll, nAll, 950u), (unsigned)(overUc + overMc),
             (unsigned)nUc, (unsigned)txd_quantile_us(snapUc, nUc, 500u),
             (unsigned)txd_quantile_us(snapUc, nUc, 950u), (unsigned)overUc);
    ESP_LOGI("TXD", "mc n=%u med_us=%u p95_us=%u over1s=%u | by_ptr=%u by_fifo=%u unmatched=%u overflow=%u stale=%u",
             (unsigned)nMc, (unsigned)txd_quantile_us(snapMc, nMc, 500u),
             (unsigned)txd_quantile_us(snapMc, nMc, 950u), (unsigned)overMc,
             (unsigned)byPtr, (unsigned)byFifo, (unsigned)unmatched,
             (unsigned)overflow, (unsigned)stale);
    ESP_LOGI("TXD", "last_sent=%p/%u dst=%02x:%02x:%02x:%02x:%02x:%02x last_done=%p/%u registered=%d",
             lastSent, (unsigned)lastSentLen,
             lastDst[0], lastDst[1], lastDst[2], lastDst[3], lastDst[4], lastDst[5],
             lastDone, (unsigned)lastDoneLen, (int)s_txd_registered);
#endif
}
}  // namespace

extern "C" int __wrap_esp_wifi_internal_tx(wifi_interface_t ifx, void* buffer, uint16_t len) {
#if LINK_SESS_NO_TXWRAP
    return __real_esp_wifi_internal_tx(ifx, buffer, len);
#else
    const int slot = txd_track(buffer, len, false);
    const int rc = __real_esp_wifi_internal_tx(ifx, buffer, len);
    txd_untrack(rc == 0 ? -1 : slot, rc != 0);
    return rc;
#endif
}

extern "C" int __wrap_esp_wifi_internal_tx_by_ref(wifi_interface_t ifx, void* buffer, size_t len, void* netstack_buf) {
#if LINK_SESS_NO_TXWRAP
    return __real_esp_wifi_internal_tx_by_ref(ifx, buffer, len, netstack_buf);
#else
    const int slot = txd_track(buffer, (uint16_t)len, true);
    const int rc = __real_esp_wifi_internal_tx_by_ref(ifx, buffer, len, netstack_buf);
    txd_untrack(rc == 0 ? -1 : slot, rc != 0);
    return rc;
#endif
}

static void sess_tx_sample_task(void*) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
#if !LINK_SESS_NO_DUMP
        ESP_LOGI("TXS", "alloc sample up=%llus heap=%u int_largest=%u",
                 (unsigned long long)(esp_timer_get_time() / 1000000LL),
                 (unsigned)esp_get_free_heap_size(),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        esp_wifi_statis_dump(WIFI_STATIS_BUFFER);
#endif
#if !LINK_SESS_NO_TXDCB
        if (!s_txd_registered) {
            s_txd_registered = esp_wifi_set_tx_done_cb(txd_on_done) == ESP_OK;
        }
#endif
        txd_report((uint32_t)(esp_timer_get_time() / 1000000LL));
    }
}
#endif

static void sess_fail_log_task(void*) {
    SessFailSnap s;
    for (;;) {
        if (xQueueReceive(s_sess_fail_q, &s, portMAX_DELAY) != pdTRUE) continue;
        char line[320];
        int n = snprintf(line, sizeof line, "measure fail pools seq=%u", (unsigned)s.seq);
        for (int i = 0; i < 7 && n > 0 && n < (int)sizeof line; i++) {
            n += snprintf(line + n, sizeof line - (size_t)n, " %s=%u/%u/%u/%u", kSessPoolNames[i],
                          (unsigned)s.pool[i][0], (unsigned)s.pool[i][1], (unsigned)s.pool[i][2], (unsigned)s.pool[i][3]);
        }
        ESP_LOGI("LINK_SESS", "%s", line);
        ESP_LOGI("LINK_SESS", "measure fail send seq=%u giveup_errno=%u giveup_dst=%u.%u.%u.%u:%u attempt_fail=%u giveup=%u pong_fail=%u int_free=%u int_largest=%u heap=%u heap_min=%u",
                 (unsigned)s.seq, (unsigned)s.giveupErrno,
                 (unsigned)((s.giveupIp >> 24) & 0xFF), (unsigned)((s.giveupIp >> 16) & 0xFF),
                 (unsigned)((s.giveupIp >> 8) & 0xFF), (unsigned)(s.giveupIp & 0xFF), (unsigned)s.giveupPort,
                 (unsigned)s.sendAttemptFail, (unsigned)s.sendGiveup, (unsigned)s.pongFail,
                 (unsigned)s.intFree, (unsigned)s.intLargest, (unsigned)s.heap, (unsigned)s.heapMin);
        ESP_LOGI("LINK_SESS", "measure fail dump seq=%u", (unsigned)s.seq);
        esp_wifi_statis_dump(0xffffffffu);
    }
}

static void sess_fail_snapshot() {
#if LINK_SESS_NO_FAILLOG
    return;
#endif
    if (!s_sess_fail_q) {
        s_sess_fail_q = xQueueCreate(16, sizeof(SessFailSnap));
        if (!s_sess_fail_q) return;
        xTaskCreate(sess_fail_log_task, "sess_fail_log", 6144, NULL, 1, NULL);
    }
    SessFailSnap s = {};
    s.seq = ++s_sess_fail_seq;
    s.heap = esp_get_free_heap_size();
    s.heapMin = esp_get_minimum_free_heap_size();
    s.intFree = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    s.intLargest = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    s.pongFail = g_link_pong_tx_fail;
    s.sendAttemptFail = g_link_send_fail_attempt;
    s.sendGiveup = g_link_send_giveup;
    s.giveupErrno = s_sess_giveup_errno;
    s.giveupIp = s_sess_giveup_ip;
    s.giveupPort = s_sess_giveup_port;
    sess_pool_snapshot(&s);
    xQueueSend(s_sess_fail_q, &s, 0);
}
#endif

#if LINK_SESS_HOOK
#include "link_rx_probe.h"

extern "C" esp_err_t __real_esp_wifi_internal_reg_rxcb(wifi_interface_t ifx, esp_err_t (*fn)(void*, uint16_t, void*));

namespace {
using RxCb = esp_err_t (*)(void*, uint16_t, void*);
RxCb s_rxp_sta_orig = nullptr;
portMUX_TYPE s_rxp_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t s_rxp_sta = 0;
uint32_t s_rxp_udp = 0;
uint32_t s_rxp_uc = 0;
uint32_t s_rxp_pi = 0;
link_rx_probe::PortTable<64> s_rxp_wifi_pi;
link_rx_probe::PortTable<64> s_rxp_msr;
uint32_t s_rxp_prev_wifi[64];
uint32_t s_rxp_prev_msr[64];
uint32_t s_rxp_prev_pi = 0;
uint32_t s_rxp_prev_sta = 0;

esp_err_t rxp_sta_trampoline(void* buffer, uint16_t len, void* eb) {
    link_rx_probe::UdpFrame u;
    const bool udp = link_rx_probe::parse_udp_frame(static_cast<const uint8_t*>(buffer), len, u);
    portENTER_CRITICAL(&s_rxp_mux);
    ++s_rxp_sta;
    if (udp) {
        ++s_rxp_udp;
        if (link_rx_probe::is_unicast(u.dstIp)) {
            ++s_rxp_uc;
            if (u.srcIp == link_rx_probe::kPiIpHost) {
                ++s_rxp_pi;
                s_rxp_wifi_pi.add(u.dstPort);
            }
        }
    }
    portEXIT_CRITICAL(&s_rxp_mux);
    return s_rxp_sta_orig ? s_rxp_sta_orig(buffer, len, eb) : ESP_FAIL;
}

void rxp_emit_ports(const char* tag, const char* kind, link_rx_probe::PortTable<64>& t, uint32_t* prev) {
    char line[200];
    int n = snprintf(line, sizeof line, "RXP %s %s", tag, kind);
    portENTER_CRITICAL(&s_rxp_mux);
    const int used = t.used;
    portEXIT_CRITICAL(&s_rxp_mux);
    for (int i = 0; i < used; ++i) {
        portENTER_CRITICAL(&s_rxp_mux);
        const uint16_t port = t.e[i].port;
        const uint32_t count = t.e[i].count;
        portEXIT_CRITICAL(&s_rxp_mux);
        const uint32_t d = count - prev[i];
        prev[i] = count;
        if (d == 0) continue;
        if (n > (int)sizeof line - 16) {
            ESP_LOGI("LINK_SESS", "%s", line);
            n = snprintf(line, sizeof line, "RXP %s %s +", tag, kind);
        }
        n += snprintf(line + n, sizeof line - (size_t)n, " %u:%u", (unsigned)port, (unsigned)d);
    }
    ESP_LOGI("LINK_SESS", "%s", line);
}

void rxp_log(const char* tag) {
    uint32_t sta, udp, uc, pi, ovW, ovM;
    portENTER_CRITICAL(&s_rxp_mux);
    sta = s_rxp_sta;
    udp = s_rxp_udp;
    uc = s_rxp_uc;
    pi = s_rxp_pi;
    ovW = s_rxp_wifi_pi.overflow;
    ovM = s_rxp_msr.overflow;
    portEXIT_CRITICAL(&s_rxp_mux);
    ESP_LOGI("LINK_SESS", "RXP %s sta=%u udp=%u uc=%u pi=%u d_sta=%u d_pi=%u ovf_wifi=%u ovf_msr=%u",
             tag, (unsigned)sta, (unsigned)udp, (unsigned)uc, (unsigned)pi,
             (unsigned)(sta - s_rxp_prev_sta), (unsigned)(pi - s_rxp_prev_pi), (unsigned)ovW, (unsigned)ovM);
    s_rxp_prev_sta = sta;
    s_rxp_prev_pi = pi;
    rxp_emit_ports(tag, "wifi_pi", s_rxp_wifi_pi, s_rxp_prev_wifi);
    rxp_emit_ports(tag, "msr", s_rxp_msr, s_rxp_prev_msr);
}
} // namespace

extern "C" esp_err_t __wrap_esp_wifi_internal_reg_rxcb(wifi_interface_t ifx, RxCb fn)
{
#if LINK_SESS_NO_RXTRAMP
    return __real_esp_wifi_internal_reg_rxcb(ifx, fn);
#endif
    if (ifx != WIFI_IF_STA) return __real_esp_wifi_internal_reg_rxcb(ifx, fn);
    s_rxp_sta_orig = fn;
    return __real_esp_wifi_internal_reg_rxcb(ifx, fn ? rxp_sta_trampoline : nullptr);
}

extern "C" void wifi_link_msr_rx_port(unsigned localPort)
{
    portENTER_CRITICAL(&s_rxp_mux);
    s_rxp_msr.add((uint16_t)localPort);
    portEXIT_CRITICAL(&s_rxp_mux);
}
#endif

static void format_session_id8(char* out, const unsigned char* id)
{
    static const char hex[] = "0123456789abcdef";
    for (int i = 0; i < 8; ++i) {
        out[2 * i] = hex[id[i] >> 4];
        out[2 * i + 1] = hex[id[i] & 0x0F];
    }
    out[16] = 0;
}

extern "C" void wifi_link_sess_note(unsigned kind, const unsigned char* sessionId, const unsigned char* currentId, long long detail)
{
    char session[17];
    char current[17];
    format_session_id8(session, sessionId);
    format_session_id8(current, currentId);
    const unsigned heap = (unsigned)esp_get_free_heap_size();
    switch (kind) {
    case 1: ESP_LOGI("LINK_SESS", "measure start session=%s current=%s heap=%u", session, current, heap); break;
    case 2:
        ESP_LOGI("LINK_SESS", "measure complete session=%s current=%s gdiff_us=%lld heap=%u", session, current, detail, heap);
#if LINK_SESS_HOOK
        rxp_log("ok");
#endif
        break;
    case 3: ESP_LOGI("LINK_SESS", "measure fail session=%s current=%s heap=%u", session, current, heap); break;
    case 4: {
        int onMem = 0, onLink = 0, onEtharp = 0, onIp = 0, onUdp = 0;
        unsigned memErr = 0, linkMemErr = 0, linkDrop = 0, etharpMemErr = 0, ipMemErr = 0, ipDrop = 0, udpMemErr = 0, udpXmit = 0;
#if MEM_STATS
        onMem = 1; memErr = (unsigned)lwip_stats.mem.err;
#endif
#if LINK_STATS
        onLink = 1; linkMemErr = (unsigned)lwip_stats.link.memerr; linkDrop = (unsigned)lwip_stats.link.drop;
#endif
#if ETHARP_STATS
        onEtharp = 1; etharpMemErr = (unsigned)lwip_stats.etharp.memerr;
#endif
#if IP_STATS
        onIp = 1; ipMemErr = (unsigned)lwip_stats.ip.memerr; ipDrop = (unsigned)lwip_stats.ip.drop;
#endif
#if UDP_STATS
        onUdp = 1; udpMemErr = (unsigned)lwip_stats.udp.memerr; udpXmit = (unsigned)lwip_stats.udp.xmit;
#endif
        ESP_LOGI("LINK_SESS", "measure fail lwip session=%s on_mem=%d on_link=%d on_etharp=%d on_ip=%d on_udp=%d mem_err=%u link_memerr=%u link_drop=%u etharp_memerr=%u ip_memerr=%u ip_drop=%u udp_memerr=%u udp_xmit=%u largest_int=%u heap_min=%u",
                 session, onMem, onLink, onEtharp, onIp, onUdp, memErr, linkMemErr, linkDrop, etharpMemErr, ipMemErr, ipDrop, udpMemErr, udpXmit,
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), (unsigned)esp_get_minimum_free_heap_size());
        break;
    }
    case 5: ESP_LOGI("LINK_SESS", "measure fail pingpong session=%s ping_tx=%u ping_fail=%u pong_rx=%u pong_tx=%u pong_tx_fail=%u pts_last=%u pts_max=%u", session, (unsigned)g_link_msr_pings, (unsigned)g_link_msr_ping_fail, (unsigned)g_link_msr_match, (unsigned)g_link_pong_tx, (unsigned)g_link_pong_tx_fail, (unsigned)g_link_msr_fail_pts_last, (unsigned)g_link_msr_fail_pts_max);
#if LINK_SESS_HOOK
        rxp_log("fail");
#endif
        break;
#if LINK_SESS_HOOK
    case 6: sess_fail_snapshot(); break;
#endif
    default: break;
    }
}

extern "C" void wifi_link_msr_note(unsigned kind)
{
    switch (kind) {
    case 1: g_link_msr_match = g_link_msr_match + 1; break;
    case 2: g_link_msr_mismatch = g_link_msr_mismatch + 1; break;
    case 3: g_link_msr_parsefail = g_link_msr_parsefail + 1; break;
    case 4: g_link_msr_finish = g_link_msr_finish + 1; break;
    case 5: g_link_msr_fail = g_link_msr_fail + 1; break;
    case 6: g_link_msr_ping_fail = g_link_msr_ping_fail + 1; break;
    case 7: g_link_msr_datapoints = g_link_msr_datapoints + 1; break;
    case 8: g_link_msr_nodata = g_link_msr_nodata + 1; break;
    default: break;
    }
}

extern "C" void wifi_link_msr_rtt(unsigned micros)
{
    g_link_msr_rtt_last = micros;
    g_link_msr_rtt_count = g_link_msr_rtt_count + 1;
    if (micros > g_link_msr_rtt_max) g_link_msr_rtt_max = micros;
}

extern "C" void wifi_link_msr_ping(unsigned len)
{
    (void)len;
    g_link_msr_pings = g_link_msr_pings + 1;
}

extern "C" void wifi_link_msr_fail_pts(unsigned n)
{
    g_link_msr_fail_pts_last = n;
    if (n > g_link_msr_fail_pts_max) g_link_msr_fail_pts_max = n;
}

extern "C" void wifi_link_peer_mep_offlink(unsigned ip, unsigned port)
{
    g_link_peer_mep_offlink = g_link_peer_mep_offlink + 1;
    g_link_peer_mep_offlink_ip = ip;
    g_link_peer_mep_offlink_port = port;
}

extern "C" void wifi_link_pong_fail(const char* what)
{
    unsigned i = 0;
    if (!what) what = "";
    for (; i < sizeof(g_link_pong_fail_msg) - 1 && what[i]; i++) {
        g_link_pong_fail_msg[i] = what[i];
    }
    g_link_pong_fail_msg[i] = 0;
}

extern "C" void wifi_link_msr_start(unsigned ip, unsigned port)
{
    g_link_msr_start = g_link_msr_start + 1;
    g_link_msr_start_ip = ip;
    g_link_msr_start_port = port;
}

extern "C" void wifi_link_rx_datagram(unsigned srcip, unsigned srcport, unsigned len, const uint8_t* data)
{
    g_link_rx_total = g_link_rx_total + 1;
    g_link_rx_last_ip = srcip;
    g_link_rx_last_port = srcport;
    g_link_rx_last_len = len;
    if (!has_link_magic(data, len)) {
        g_link_rx_badmagic = g_link_rx_badmagic + 1;
        g_link_rx_last_type = 0xfffffffe;
        return;
    }
    g_link_rx_last_type = (unsigned)data[8] | ((unsigned)data[9] << 8);
    capture_announce_fields(data, len);
    static LinkPeerEndpointWatch s_peer_endpoint_watch;
    uint32_t subnetHost = 0;
    uint32_t maskHost = 0;
    const uint32_t mepIp = g_link_peer_mep_ip;
    const uint16_t mepPort = (uint16_t)g_link_peer_mep_port;
    if (mepIp != 0 && mepPort != 0 &&
        link_peer_endpoint_on_sta_subnet(mepIp, &subnetHost, &maskHost) &&
        s_peer_endpoint_watch.observe(mepIp, mepPort, esp_timer_get_time(),
                                      subnetHost, maskHost)) {
        ESP_LOGI(TAG, "Link peer measurement endpoint changed to %u.%u.%u.%u:%u -- resetting Link session",
                 (mepIp >> 24) & 0xff, (mepIp >> 16) & 0xff,
                 (mepIp >> 8) & 0xff, mepIp & 0xff, mepPort);
        link_request_session_reset();
    }
}

extern "C" void wifi_link_rx_note(unsigned kind, unsigned srcip, unsigned srcport)
{
    switch (kind) {
    case 1:
        g_link_rx_alive = g_link_rx_alive + 1;
        g_link_rx_alive_ip = srcip;
        g_link_rx_alive_port = srcport;
        break;
    case 2: g_link_rx_response = g_link_rx_response + 1; break;
    case 3: g_link_rx_byebye = g_link_rx_byebye + 1; break;
    case 4: g_link_rx_unknown = g_link_rx_unknown + 1; break;
    case 5: g_link_rx_self = g_link_rx_self + 1; break;
    case 6: g_link_rx_group = g_link_rx_group + 1; break;
    case 7: g_link_rx_state_ok = g_link_rx_state_ok + 1; break;
    default: break;
    }
}

extern "C" void wifi_link_rx_fail(const char* what)
{
    g_link_rx_state_fail = g_link_rx_state_fail + 1;
    if (!what) return;
    unsigned i = 0;
    while (i + 1 < sizeof(g_link_rx_fail_msg) && what[i] != 0) {
        g_link_rx_fail_msg[i] = what[i];
        i = i + 1;
    }
    g_link_rx_fail_msg[i] = 0;
}

static bool is_ipv4_multicast_dst(unsigned dstip) {
    const uint8_t first_octet = (dstip >> 24) & 0xff;
    return first_octet >= 224 && first_octet <= 239;
}

extern "C" void wifi_link_send_dst(unsigned dstip, unsigned port) {
    g_link_send_dst_ip = dstip;
    g_link_send_dst_port = port;
    if (is_ipv4_multicast_dst(dstip)) {
        g_link_send_mc = g_link_send_mc + 1;
        if (port == 20808) g_link_send_mc_20808 = g_link_send_mc_20808 + 1;
    } else {
        g_link_send_uc = g_link_send_uc + 1;
    }
}

static void log_send_failure_probe();

static constexpr uint32_t SEND_BACKOFF_MAX_TICKS = 8;
static uint32_t s_send_fail_streak = 0;

static void note_send_result(bool ok) {
    if (ok) s_send_fail_streak = 0;
    else if (s_send_fail_streak < 8) s_send_fail_streak = s_send_fail_streak + 1;
}

extern "C" void wifi_link_send_note(unsigned kind, unsigned err) {
    if (kind == 0) g_link_send_ok_first = g_link_send_ok_first + 1;
    else if (kind == 1) g_link_send_ok_retry = g_link_send_ok_retry + 1;
    else if (kind == 2) {
        g_link_send_fail_attempt = g_link_send_fail_attempt + 1;
        g_link_send_errno = err;
    } else if (kind == 3) {
        g_link_send_giveup = g_link_send_giveup + 1;
#if LINK_SESS_HOOK
        s_sess_giveup_errno = err;
        s_sess_giveup_ip = g_link_send_dst_ip;
        s_sess_giveup_port = g_link_send_dst_port;
#endif
        g_link_send_errno = err;
        log_send_failure_probe();
    }
    note_send_result(kind == 0 || kind == 1);
}

extern "C" void wifi_link_send_backoff() {
    const uint32_t ticks = (s_send_fail_streak == 0) ? 1u : (1u << s_send_fail_streak);
    vTaskDelay(ticks > SEND_BACKOFF_MAX_TICKS ? SEND_BACKOFF_MAX_TICKS : ticks);
}

extern "C" void wifi_link_multicast_forward(const uint8_t* data, unsigned len, unsigned dport, unsigned dstip) {
    g_link_send_hook_calls = g_link_send_hook_calls + 1;
    g_link_send_last_dstip = dstip;
    g_link_send_last_dport = dport;

    static int s_tx_dump = 0;
    if (is_ipv4_multicast_dst(dstip) && len >= 20 && has_link_magic(data, len) && data[8] == 1) {
        const uint32_t keep_lo = g_link_self_sess_lo;
        const uint32_t keep_hi = g_link_self_sess_hi;
        const uint32_t keep_mep_ip = g_link_peer_mep_ip;
        const uint32_t keep_mep_port = g_link_peer_mep_port;
        capture_announce_fields(data, len);
        g_link_self_sess_lo = g_link_peer_sess_lo;
        g_link_self_sess_hi = g_link_peer_sess_hi;
        g_link_peer_sess_lo = keep_lo;
        g_link_peer_sess_hi = keep_hi;
        g_link_peer_mep_ip = keep_mep_ip;
        g_link_peer_mep_port = keep_mep_port;
    }
    if (is_ipv4_multicast_dst(dstip) && s_tx_dump < 2 && len >= 20) {
        s_tx_dump = s_tx_dump + 1;
        uint64_t ident = 0;
        for (unsigned i = 0; i < 8; i++) ident = (ident << 8) | (uint64_t)data[12 + i];
        ESP_LOGI(TAG, "LINK tx announce type=%u ttl=%u group=%u ident=%08llx%08llx len=%u",
                 (unsigned)data[8], (unsigned)data[9],
                 ((unsigned)data[10] << 8) | (unsigned)data[11],
                 (unsigned long long)((ident >> 32) & 0xffffffffu),
                 (unsigned long long)(ident & 0xffffffffu), len);
        unsigned off = 20;
        while (off + 8 <= len) {
            const uint32_t key = ((uint32_t)data[off] << 24) | ((uint32_t)data[off + 1] << 16) |
                                 ((uint32_t)data[off + 2] << 8) | (uint32_t)data[off + 3];
            const uint32_t esize = ((uint32_t)data[off + 4] << 24) |
                                   ((uint32_t)data[off + 5] << 16) |
                                   ((uint32_t)data[off + 6] << 8) | (uint32_t)data[off + 7];
            ESP_LOGI(TAG, "LINK tx entry %c%c%c%c size=%u",
                     (int)((key >> 24) & 0xff), (int)((key >> 16) & 0xff),
                     (int)((key >> 8) & 0xff), (int)(key & 0xff), (unsigned)esize);
            off = off + 8 + esize;
        }
    }

    if (!is_ipv4_multicast_dst(dstip)) return;
    if (!g_ap_active) return;

    SemaphoreHandle_t fwd_lock = fwd_sock_lock();
    xSemaphoreTake(fwd_lock, portMAX_DELAY);
    if (!g_ap_active) {
        xSemaphoreGive(fwd_lock);
        return;
    }
    if (g_fwd_sock < 0) {
        g_fwd_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (g_fwd_sock < 0) {
            xSemaphoreGive(fwd_lock);
            return;
        }
    }
    struct sockaddr_in dst = {};
    dst.sin_family = AF_INET;
    dst.sin_port   = htons((uint16_t)dport);

    static int s_fwd_log = 0;
    int sent = 0;
    for (int i = 0; i < MAX_AP_STA_IPS; i++) {
        uint32_t ip = g_ap_sta_ips[i];
        if (ip == AP_STA_IP_SLOT_EMPTY) continue;
        dst.sin_addr.s_addr = ip;
        sendto(g_fwd_sock, data, len, 0, (struct sockaddr*)&dst, sizeof(dst));
        sent++;
    }
    if (s_fwd_log < 8) { ESP_LOGI(TAG, "LINK fwd(AP) %u bytes -> %d station(s)", len, sent); s_fwd_log++; }
    xSemaphoreGive(fwd_lock);
}

static const uint32_t RELAY_RECV_TIMEOUT_MS = 20;
static const uint32_t RELAY_STOP_POLL_MS = 20;
static const long RELAY_SELECT_TIMEOUT_US = 20 * 1000;

struct RelayEmit {
    struct raw_pcb* pcb;
    struct pbuf*    p;
    struct netif*   netif;
    ip_addr_t       src;
    ip_addr_t       group;
    ip_addr_t       ap;
    uint32_t        sta_ips[MAX_AP_STA_IPS];
    int             sta_ip_count;
    bool            from_self;
};

static esp_err_t relay_emit_on_tcpip(void* ctx) {
    RelayEmit* e = (RelayEmit*)ctx;
    if (!e->netif) return ESP_ERR_INVALID_STATE;
    if (!e->from_self) {
        raw_sendto_if_src(e->pcb, e->p, &e->group, e->netif, &e->src);
        raw_sendto_if_src(e->pcb, e->p, &e->ap,    e->netif, &e->src);
    }
    for (int i = 0; i < e->sta_ip_count; i++) {
        ip_addr_t sta_addr;
        ip_addr_set_ip4_u32(&sta_addr, e->sta_ips[i]);
        raw_sendto_if_src(e->pcb, e->p, &sta_addr, e->netif, &e->src);
    }
    return ESP_OK;
}

struct RawPcbSlot {
    struct raw_pcb* pcb;
};

static esp_err_t raw_new_on_tcpip(void* ctx) {
    RawPcbSlot* slot = (RawPcbSlot*)ctx;
    slot->pcb = raw_new(IPPROTO_UDP);
    return slot->pcb ? ESP_OK : ESP_FAIL;
}

static esp_err_t raw_remove_on_tcpip(void* ctx) {
    raw_remove((struct raw_pcb*)ctx);
    return ESP_OK;
}

static void link_relay_release(int rs, struct raw_pcb* rpcb) {
    if (rpcb) esp_netif_tcpip_exec(raw_remove_on_tcpip, rpcb);
    if (rs >= 0) close(rs);
    g_relay_task = NULL;
    vTaskDelete(NULL);
}

static void link_multicast_relay_task(void*) {
    static const char* RELAY_TAG = "LINK_RELAY";
    static const char* AP_ADDR   = "192.168.4.1";

    int rs = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (rs < 0) { ESP_LOGE(RELAY_TAG, "recv socket failed"); link_relay_release(rs, NULL); return; }
    int one = 1;
    setsockopt(rs, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    int recv_timeout_ms = (int)RELAY_RECV_TIMEOUT_MS;
    setsockopt(rs, SOL_SOCKET, SO_RCVTIMEO, &recv_timeout_ms, sizeof(recv_timeout_ms));
    struct sockaddr_in bind_addr = {};
    bind_addr.sin_family      = AF_INET;
    bind_addr.sin_port        = htons(LINK_DISCOVERY_MULTICAST_PORT);
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    if (bind(rs, (struct sockaddr*)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(RELAY_TAG, "bind failed"); link_relay_release(rs, NULL); return;
    }
    struct ip_mreq mreq = {};
    inet_aton(LINK_DISCOVERY_MULTICAST_ADDR, &mreq.imr_multiaddr);
    inet_aton(AP_ADDR,    &mreq.imr_interface);
    setsockopt(rs, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq));

    RawPcbSlot slot = {NULL};
    esp_netif_tcpip_exec(raw_new_on_tcpip, &slot);
    struct raw_pcb* rpcb = slot.pcb;
    if (!rpcb) {
        ESP_LOGE(RELAY_TAG, "raw_new failed -- relay disabled");
        link_relay_release(rs, NULL); return;
    }

    uint32_t ap_ip    = inet_addr(AP_ADDR);
    uint32_t mcast_ip = inet_addr(LINK_DISCOVERY_MULTICAST_ADDR);

    static const uint16_t MAX_UDP_PAYLOAD_BYTES = 1500 - 20 - 8;
    static uint8_t payload[MAX_UDP_PAYLOAD_BYTES];

    int rx_log = 0;

    ESP_LOGI(RELAY_TAG, "Ableton Link relay running on %s:%u", LINK_DISCOVERY_MULTICAST_ADDR, LINK_DISCOVERY_MULTICAST_PORT);

    for (;;) {
        if (g_relay_stop) break;
        fd_set readset;
        FD_ZERO(&readset);
        FD_SET(rs, &readset);
        struct timeval tv = {};
        tv.tv_usec = RELAY_SELECT_TIMEOUT_US;
        const int ready = select(rs + 1, &readset, NULL, NULL, &tv);
        if (ready <= 0) continue;
        struct sockaddr_in src = {};
        socklen_t sl = sizeof(src);
        int n = recvfrom(rs, payload, sizeof(payload), 0, (struct sockaddr*)&src, &sl);
        if (g_relay_stop) break;
        if (n <= 0) continue;

        bool from_self = (src.sin_addr.s_addr == ap_ip);

        if (!from_self && src.sin_addr.s_addr != 0) {
            remember_ap_sta_ip(src.sin_addr.s_addr);
        }

        if (rx_log < 10) {
            ESP_LOGI(RELAY_TAG, "rx from %s:%u (%d bytes)%s",
                     inet_ntoa(src.sin_addr), ntohs(src.sin_port), n,
                     from_self ? " [self]" : "");
            rx_log++;
        }

        struct pbuf* p = pbuf_alloc(PBUF_RAW, (uint16_t)(8 + n), PBUF_RAM);
        if (!p) continue;

        uint8_t* buf = (uint8_t*)p->payload;
        uint16_t sport = src.sin_port;
        uint16_t dport = PP_HTONS(LINK_DISCOVERY_MULTICAST_PORT);
        uint16_t ulen  = lwip_htons((uint16_t)(8 + n));
        const uint16_t udp_checksum_omitted = 0;
        memcpy(buf + 0, &sport, 2);
        memcpy(buf + 2, &dport, 2);
        memcpy(buf + 4, &ulen,  2);
        memcpy(buf + 6, &udp_checksum_omitted, 2);
        memcpy(buf + 8, payload, n);

        uint32_t sta_ips[MAX_AP_STA_IPS];
        int sta_ip_count = 0;
        for (int i = 0; i < MAX_AP_STA_IPS; i++) {
            uint32_t sta_ip = g_ap_sta_ips[i];
            if (sta_ip == AP_STA_IP_SLOT_EMPTY || sta_ip == src.sin_addr.s_addr) continue;
            sta_ips[sta_ip_count++] = sta_ip;
        }

        const uint32_t emit_epoch = g_role_epoch;

        SemaphoreHandle_t netif_lock = ap_netif_lock();
        xSemaphoreTake(netif_lock, portMAX_DELAY);
        struct netif* ap_lwip = g_ap_netif ? (struct netif*)esp_netif_get_netif_impl(g_ap_netif) : NULL;
        xSemaphoreGive(netif_lock);

        if (ap_lwip && g_ap_active && emit_epoch == g_role_epoch) {
            RelayEmit emit;
            memset(&emit, 0, sizeof(emit));
            emit.pcb          = rpcb;
            emit.p            = p;
            emit.netif        = ap_lwip;
            emit.sta_ip_count = sta_ip_count;
            emit.from_self    = from_self;
            ip_addr_set_ip4_u32(&emit.src,   src.sin_addr.s_addr);
            ip_addr_set_ip4_u32(&emit.group, mcast_ip);
            ip_addr_set_ip4_u32(&emit.ap,    ap_ip);
            memcpy(emit.sta_ips, sta_ips, sizeof(sta_ips));
            esp_netif_tcpip_exec(relay_emit_on_tcpip, &emit);
        }

        pbuf_free(p);

        if (emit_epoch != g_role_epoch) {
            ESP_LOGW(RELAY_TAG, "role changed mid-emit -- dropping the relay");
            break;
        }
    }
    link_relay_release(rs, rpcb);
}

static const int RELAY_STOP_MAX_POLLS = 250;

void wifi_stop_link_relay() {
    if (!g_relay_task) return;
    g_relay_stop = true;
    int polls = 0;
    while (g_relay_task && polls < RELAY_STOP_MAX_POLLS) {
        vTaskDelay(pdMS_TO_TICKS(RELAY_STOP_POLL_MS));
        polls++;
    }
    if (g_relay_task) {
        ESP_LOGE(TAG, "relay did not stop after %d polls -- leaving it running", polls);
        g_relay_stop = false;
        return;
    }
    g_relay_stop = false;
}

void wifi_start_link_relay() {
    wifi_stop_link_relay();
    if (g_relay_task) return;
    g_relay_stop = false;
    TaskHandle_t relay_task = NULL;
    if (xTaskCreate(link_multicast_relay_task, "link_relay", 4096, NULL, 5, &relay_task) != pdPASS) {
        ESP_LOGE(TAG, "relay task create failed");
        return;
    }
    g_relay_task = relay_task;
}

static const int AP_SCAN_EVERY_TICKS = 4;
static const int TX_PROBE_EVERY_TICKS = 5;
static const uint16_t TX_PROBE_PORT = 34999;
static const uint8_t TX_PROBE_SILENT_HOST_LAST_OCTET = 99;
static const unsigned TX_PROBE_LAST_OCTET_SHIFT = 24;

static esp_netif_t* multicast_egress_netif() {
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
    if (g_ap_active && g_ap_netif) return g_ap_netif;
#endif
    return g_sta_netif;
}

static int udp_sendto_errno(uint32_t addr_network_order, uint16_t port_network_order, int* sock_err) {
    const int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_err) *sock_err = (fd < 0) ? errno : 0;
    if (fd < 0) return -1;
    if (is_ipv4_multicast_dst(addr_network_order)) {
        esp_netif_t* egress = multicast_egress_netif();
        esp_netif_ip_info_t ipinfo;
        if (egress && esp_netif_get_ip_info(egress, &ipinfo) == ESP_OK && ipinfo.ip.addr != 0) {
            struct in_addr ifaddr;
            ifaddr.s_addr = ipinfo.ip.addr;
            setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &ifaddr, sizeof ifaddr);
        }
    }
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = addr_network_order;
    dst.sin_port = port_network_order;
    const char payload = 0;
    const int rc = sendto(fd, &payload, 1, 0, (struct sockaddr*)&dst, sizeof(dst));
    const int err = (rc < 0) ? errno : 0;
    close(fd);
    return err;
}

static void log_send_failure_probe() {
    static int s_budget = 12;
    static int64_t s_last_us = 0;
    const int64_t now_us = esp_timer_get_time();
    if (s_budget <= 0) return;
    if (now_us - s_last_us < 250000) return;
    s_last_us = now_us;
    s_budget = s_budget - 1;

    struct pbuf* pb = pbuf_alloc(PBUF_RAW, 1, PBUF_POOL);
    const int have_pb = pb ? 1 : 0;
    if (pb) pbuf_free(pb);

    const uint16_t probe_port = htons(TX_PROBE_PORT);
    ip4_addr_t dst_addr;
    dst_addr.addr = htonl(g_link_send_dst_ip);
    const uint32_t dst = dst_addr.addr;
    int sock_err = 0;
    const int same = udp_sendto_errno(dst, htons((uint16_t)g_link_send_dst_port), &sock_err);
    const int group = udp_sendto_errno(LINK_DISCOVERY_MULTICAST_GROUP.addr, probe_port, NULL);

    int stall_ms = -1;
    int stall_tries = 0;
    if (same != 0) {
        const int64_t t0 = esp_timer_get_time();
        for (int i = 0; i < 40; i++) {
            stall_tries = i + 1;
            if (udp_sendto_errno(dst, htons((uint16_t)g_link_send_dst_port), NULL) == 0) {
                stall_ms = (int)((esp_timer_get_time() - t0) / 1000);
                break;
            }
            vTaskDelay(1);
        }
    }

    unsigned memerr = 0, linkdrop = 0, linkmemerr = 0;
#if LWIP_STATS
#if MEM_STATS
    memerr = (unsigned)lwip_stats.mem.err;
#endif
#if LINK_STATS
    linkdrop   = (unsigned)lwip_stats.link.drop;
    linkmemerr = (unsigned)lwip_stats.link.memerr;
#endif
#endif

    const uint32_t kAllWifiStatisModules = 0xffffffffu;
    esp_wifi_statis_dump(kAllWifiStatisModules);

    ESP_LOGI(TAG, "sendfail: dst=" IPSTR ":%u err=%u same=%d group=%d sock=%d pb=%d stall=%dms/%d memerr=%u linkdrop=%u linkmemerr=%u heap=%u min=%u",
             IP2STR(&dst_addr), g_link_send_dst_port, g_link_send_errno, same, group, sock_err, have_pb,
             stall_ms, stall_tries, memerr, linkdrop, linkmemerr,
             esp_get_free_heap_size(), esp_get_minimum_free_heap_size());
}

static void log_netif_state() {
    for (esp_netif_t* n = esp_netif_next_unsafe(NULL); n != NULL; n = esp_netif_next_unsafe(n)) {
        const char* key = esp_netif_get_ifkey(n);
        const char* name = key ? key : "unkeyed";
        struct netif* lwip_netif = (struct netif*)esp_netif_get_netif_impl(n);
        const int link_up = lwip_netif ? (int)netif_is_link_up(lwip_netif) : -1;
        esp_netif_ip_info_t info;
        if (esp_netif_get_ip_info(n, &info) == ESP_OK) {
            ESP_LOGI(TAG, "netif %s up=%d link=%d ip=" IPSTR " gw=" IPSTR " mask=" IPSTR,
                     name, (int)esp_netif_is_netif_up(n), link_up,
                     IP2STR(&info.ip), IP2STR(&info.gw), IP2STR(&info.netmask));
        } else {
            ESP_LOGI(TAG, "netif %s up=%d link=%d ip=none", name, (int)esp_netif_is_netif_up(n), link_up);
        }
    }
}

void wifi_log_peer_loss_state() {
    wifi_ap_record_t ap;
    const bool have_ap = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    esp_netif_ip_info_t info;
    uint32_t sta_ip = 0;
    if (g_sta_netif && esp_netif_get_ip_info(g_sta_netif, &info) == ESP_OK) sta_ip = info.ip.addr;
    ip4_addr_t sta_ip_addr;
    sta_ip_addr.addr = sta_ip;
    ESP_LOGI(TAG, "peerloss: flag=%d ap=%d ap_sta=%d ip=" IPSTR " rssi=%d chan=%d igmp(ok=%u fail=%u) heap=%u min=%u",
             g_wifi_connected, g_ap_active, g_ap_client_count, IP2STR(&sta_ip_addr),
             have_ap ? ap.rssi : 0, have_ap ? (int)ap.primary : 0,
             g_igmp_join_ok, g_igmp_join_fail,
             esp_get_free_heap_size(), esp_get_minimum_free_heap_size());
    log_netif_state();
}

static void log_tx_probe() {
    esp_netif_ip_info_t info;
    uint32_t gw = 0;
    if (g_sta_netif && esp_netif_get_ip_info(g_sta_netif, &info) == ESP_OK) gw = info.gw.addr;

    const uint16_t port = htons(TX_PROBE_PORT);
    struct pbuf* pb = pbuf_alloc(PBUF_RAW, 1, PBUF_POOL);
    const int have_pb = pb ? 1 : 0;
    if (pb) pbuf_free(pb);

    int sock_err = 0;
    const int64_t t0_us = esp_timer_get_time();
    const int to_gw = gw ? udp_sendto_errno(gw, port, &sock_err) : -1;
    const int t_gw_us = (int)(esp_timer_get_time() - t0_us);
    const uint32_t same_subnet_silent_host =
        (gw & 0x00ffffffu) | ((uint32_t)TX_PROBE_SILENT_HOST_LAST_OCTET << TX_PROBE_LAST_OCTET_SHIFT);
    const int to_unknown = gw ? udp_sendto_errno(same_subnet_silent_host, port, NULL) : -1;
    const int to_group = udp_sendto_errno(LINK_DISCOVERY_MULTICAST_GROUP.addr, port, NULL);

    ip4_addr_t gw_ip;
    gw_ip.addr = gw;
    wifi_ap_record_t ap;
    const bool have_ap = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    ESP_LOGI(TAG, "txprobe: gw=" IPSTR " e_gw=%d e_unknown=%d e_group=%d e_sock=%d pb=%d t_gw=%d rssi=%d chan=%d heap=%u",
             IP2STR(&gw_ip),
             to_gw, to_unknown, to_group, sock_err, have_pb, t_gw_us,
             have_ap ? ap.rssi : 0,
             have_ap ? (int)ap.primary : 0, esp_get_free_heap_size());
    log_netif_state();
}

void wifi_timeline_sample_dhcp() {
    if (!g_sta_netif) return;
    struct netif* n = (struct netif*)esp_netif_get_netif_impl(g_sta_netif);
    if (!n) return;
    const struct dhcp* d = netif_dhcp_data(n);
    if (!d) return;
    static int s_last_state = -1;
    static int s_last_tries = -1;
    if (d->state == s_last_state && d->tries == s_last_tries) return;
    s_last_state = d->state;
    s_last_tries = d->tries;
    wifi_timeline_note(WTL_DHCP_STATE, (int)d->state, (int)d->tries);
}

static bool sta_has_ip() {
    if (!g_sta_netif) return false;
    esp_netif_ip_info_t info;
    if (esp_netif_get_ip_info(g_sta_netif, &info) != ESP_OK) return false;
    return info.ip.addr != 0;
}

static void wifi_supervisor_task(void* arg) {
    const char* ssid = (const char*)arg;
    const int RECONNECT_TRIES = 30;
    const int IGMP_REASSERT_PERIOD_TICKS = 15;
    uint8_t my_mac[6];
    wifi_get_sta_mac(my_mac);

    int sta_down_count = 0;
    int igmp_reassert_countdown = 0;
    int ap_scan_countdown = 0;
    int tx_probe_countdown = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        wifi_timeline_sample_dhcp();

        const bool sta_up = g_wifi_connected && sta_has_ip();

        if (!g_ap_active && sta_up) {
            if (tx_probe_countdown <= 0) {
                log_tx_probe();
                tx_probe_countdown = TX_PROBE_EVERY_TICKS;
            }
            tx_probe_countdown--;
        }

        if (!g_ap_active) {
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
            role_park_netif(g_ap_netif);
#endif
            if (sta_up) {
                sta_down_count = 0;
                if (igmp_reassert_countdown <= 0) {
                    igmp_join_link(g_sta_netif);
                    igmp_reassert_countdown = IGMP_REASSERT_PERIOD_TICKS;
                }
                igmp_reassert_countdown--;
                continue;
            }
            igmp_reassert_countdown = 0;
            sta_down_count++;
            if (sta_down_count <= RECONNECT_TRIES) {
                ESP_LOGW(TAG, "STA down (%d/%d) -- reconnecting", sta_down_count, RECONNECT_TRIES);
                esp_wifi_connect();
            } else {
                ESP_LOGW(TAG, "STA down past %d tries -- host '%s' disappeared, re-hosting", RECONNECT_TRIES, ssid);
                g_role_epoch = g_role_epoch + 1;
                g_sta_wanted = false;
                esp_wifi_disconnect();
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
                role_park_netif(g_sta_netif);
#else
                esp_wifi_stop();
                g_wifi_started = false;
                if (g_sta_netif) {
                    esp_netif_destroy_default_wifi(g_sta_netif);
                    g_sta_netif = NULL;
                }
#endif
                wifi_start_link_ap(ssid);
                wifi_start_link_relay();
                sta_down_count = 0;
            }
        } else {
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
            role_park_netif(g_sta_netif);
#endif
            if (igmp_reassert_countdown <= 0) {
                SemaphoreHandle_t igmp_lock = ap_netif_lock();
                xSemaphoreTake(igmp_lock, portMAX_DELAY);
                esp_netif_t* ap_netif = g_ap_netif;
                xSemaphoreGive(igmp_lock);
                igmp_join_link(ap_netif);
                igmp_reassert_countdown = IGMP_REASSERT_PERIOD_TICKS;
            }
            igmp_reassert_countdown--;
            if (ap_has_associated_stations()) {
                ap_scan_countdown = 0;
                continue;
            }
            if (ap_scan_countdown > 0) {
                ap_scan_countdown--;
                continue;
            }
            ap_scan_countdown = AP_SCAN_EVERY_TICKS;
            uint8_t best[6] = {0};
            int matches = wifi_scan_best_bssid(ssid, best, kTickerChannel);
            uint8_t own_ap_mac[6];
            const bool bssid_is_self = wifi_get_own_ap_mac(own_ap_mac) && memcmp(best, own_ap_mac, 6) == 0;
            if (matches > 0 && !bssid_is_self && memcmp(best, my_mac, 6) < 0) {
                ESP_LOGW(TAG, "Lost dual-host tie-break (lower BSSID seen) -- dropping AP, joining");
                g_role_epoch = g_role_epoch + 1;
                wifi_stop_link_relay();
                if (g_relay_task) {
                    ESP_LOGW(TAG, "relay still running -- deferring the yield, not tearing down under it");
                    continue;
                }
                wifi_close_link_forward();
#if WIFI_NO_TEARDOWN_ROLE_SWITCH
                g_ap_active = false;
                ensure_sta_started();
#else
                esp_wifi_stop();
                g_wifi_started = false;
                g_ap_active = false;
                SemaphoreHandle_t ap_lock = ap_netif_lock();
                xSemaphoreTake(ap_lock, portMAX_DELAY);
                if (g_ap_netif) {
                    vTaskDelay(pdMS_TO_TICKS(200));
                    esp_netif_destroy_default_wifi(g_ap_netif);
                    g_ap_netif = NULL;
                }
                xSemaphoreGive(ap_lock);
                ensure_sta_started();
#endif
                wifi_connect_sta(ssid, "", best);
                igmp_reassert_countdown = 0;
                wifi_join_link_multicast();
            }
        }
    }
}

void wifi_start_supervisor(const char* ssid) {
#if LINK_SESS_HOOK
    xTaskCreate(sess_tx_sample_task, "txs_sample", 4096, NULL, 1, NULL);
#endif
    xTaskCreate(wifi_supervisor_task, "wifi_super", 8192, (void*)ssid, 4, NULL);
}

bool wifi_is_connected() { return g_wifi_connected; }
bool wifi_is_ap_active()  { return g_ap_active; }
