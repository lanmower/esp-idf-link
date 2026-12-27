#include "link_sync.h"
#include "io_helpers.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <driver/gptimer.h>
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include "esp_netif.h"
#include <esp_netif_net_stack.h>
#include <lwip/netif.h>
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wifi_config.h"
#include "ltmp_request.h"
#include "phrase_boundary_guard.h"
#include "link_origin_guard.h"
#include "io_helpers.h"
#include "live_pot_status.h"
#include "status_request_guard.h"

extern const uint8_t MIDI_USER_CHANNEL_MIN;
extern const uint8_t MIDI_USER_CHANNEL_MAX;
uint8_t midi_wire_channel_from_user_channel(uint8_t user_channel);

static constexpr int     MIDI_PULSES_PER_QUARTER_NOTE = 24;
static constexpr int     MIDI_SPP_UNITS_PER_BEAT      = 4;
static constexpr int     MIDI_SPP_UNITS_MASK          = 0x3FFF;
static constexpr int     MIDI_DATA_BYTE_MASK          = 0x7F;
static constexpr int     MIDI_DATA_BYTE_SHIFT         = 7;
static constexpr double  LINK_TEMPO_MIN_BPM           = 20.0;
static constexpr double  LINK_TEMPO_MAX_BPM           = 999.0;
static constexpr double  FALLBACK_TEMPO_BPM           = 120.0;
static constexpr double  MICROS_PER_MINUTE            = 60000000.0;
static constexpr double  MICROBEATS_PER_BEAT          = 1e6;
static constexpr int     MULTICAST_TTL                = 2;
static constexpr int64_t CLOCK_BROADCAST_MIN_INTERVAL_US    = 20000;
static constexpr int64_t TIMELINE_BROADCAST_MIN_INTERVAL_US = 100000;
static constexpr int64_t CLOCK_BROADCAST_IDLE_INTERVAL_US    = 1000000;
static constexpr int64_t TIMELINE_BROADCAST_IDLE_INTERVAL_US = 5000000;
static constexpr int64_t SUBSCRIBER_HOLD_US                  = 15000000;
static constexpr int64_t FORCE_START_AFTER_NO_PEERS_US      = 8000000;
static constexpr int     MAX_CATCHUP_PULSES_PER_SCHEDULE    = 1024;
static constexpr int     WATCHDOG_MISSED_PULSES       = 3;
static constexpr int64_t WATCHDOG_GRACE_US            = 5000;

#define LINK_PHASE_PORT 20810
static int s_clk_sock = -1;

static volatile int64_t s_subscriber_until_us = 0;

static void note_telemetry_subscriber() {
    s_subscriber_until_us = esp_timer_get_time() + SUBSCRIBER_HOLD_US;
}

static bool telemetry_subscribed() {
    return esp_timer_get_time() < s_subscriber_until_us;
}

static bool netif_ready_for_multicast(esp_netif_t* nif) {
#if !WIFI_NO_TEARDOWN_ROLE_SWITCH
    (void)nif;
    return true;
#else
    if (!nif) return false;
    if (!esp_netif_is_netif_up(nif)) return false;
    struct netif* lwip_netif = (struct netif*)esp_netif_get_netif_impl(nif);
    if (!lwip_netif) return false;
    return netif_is_link_up(lwip_netif);
#endif
}

static void broadcast_link_clock(int64_t linkMicros) {
    static int64_t s_lastSend = 0;
    int64_t nowUs = esp_timer_get_time();
    const int64_t minInterval = telemetry_subscribed() ? CLOCK_BROADCAST_MIN_INTERVAL_US
                                                       : CLOCK_BROADCAST_IDLE_INTERVAL_US;
    if (nowUs - s_lastSend < minInterval) return;
    s_lastSend = nowUs;
    if (s_clk_sock < 0) {
        s_clk_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_clk_sock < 0) return;
        uint8_t ttl = MULTICAST_TTL;
        setsockopt(s_clk_sock, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof ttl);
    }
    uint8_t pkt[12];
    memcpy(pkt, "LCLK", 4);
    memcpy(pkt + 4, &linkMicros, 8);
    struct sockaddr_in dst = {};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(LINK_PHASE_PORT);
    dst.sin_addr.s_addr = inet_addr(LINK_DISCOVERY_MULTICAST_ADDR);

    esp_netif_t* nif = esp_netif_next_unsafe(NULL);
    for (; nif; nif = esp_netif_next_unsafe(nif)) {
        esp_netif_ip_info_t ipinfo;
        if (esp_netif_get_ip_info(nif, &ipinfo) != ESP_OK || ipinfo.ip.addr == 0) continue;
        if (!netif_ready_for_multicast(nif)) continue;
        struct in_addr ifaddr; ifaddr.s_addr = ipinfo.ip.addr;
        setsockopt(s_clk_sock, IPPROTO_IP, IP_MULTICAST_IF, &ifaddr, sizeof ifaddr);
        sendto(s_clk_sock, pkt, sizeof pkt, 0, (struct sockaddr*)&dst, sizeof dst);
    }
}

#define LINK_TTMP_PORT 20812
static int s_ttmp_sock = -1;
static void broadcast_ticker_timeline(const ableton::Link::SessionState& state,
                                      int64_t linkMicros) {
    static int64_t s_lastSend = 0;
    const int64_t minInterval = telemetry_subscribed() ? TIMELINE_BROADCAST_MIN_INTERVAL_US
                                                       : TIMELINE_BROADCAST_IDLE_INTERVAL_US;
    if (linkMicros - s_lastSend < minInterval) return;
    s_lastSend = linkMicros;
    if (s_ttmp_sock < 0) {
        s_ttmp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_ttmp_sock < 0) return;
        uint8_t ttl = MULTICAST_TTL;
        setsockopt(s_ttmp_sock, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof ttl);
    }
    double bpm = state.tempo();
    if (!(bpm >= LINK_TEMPO_MIN_BPM && bpm <= LINK_TEMPO_MAX_BPM)) return;
    int64_t mpb = (int64_t)(MICROS_PER_MINUTE / bpm + 0.5);
    double beats = state.beatAtTime(std::chrono::microseconds(linkMicros), LINK_QUANTUM);
    int64_t beatOriginUb = (int64_t)(beats * MICROBEATS_PER_BEAT);
    int64_t timeOrigin   = linkMicros;
    uint8_t pkt[28];
    memcpy(pkt,      "TTMP", 4);
    memcpy(pkt + 4,  &mpb, 8);
    memcpy(pkt + 12, &beatOriginUb, 8);
    memcpy(pkt + 20, &timeOrigin, 8);
    struct sockaddr_in dst = {};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(LINK_TTMP_PORT);
    dst.sin_addr.s_addr = inet_addr(LINK_DISCOVERY_MULTICAST_ADDR);
    esp_netif_t* nif = esp_netif_next_unsafe(NULL);
    for (; nif; nif = esp_netif_next_unsafe(nif)) {
        esp_netif_ip_info_t ipinfo;
        if (esp_netif_get_ip_info(nif, &ipinfo) != ESP_OK || ipinfo.ip.addr == 0) continue;
        if (!netif_ready_for_multicast(nif)) continue;
        struct in_addr ifaddr; ifaddr.s_addr = ipinfo.ip.addr;
        setsockopt(s_ttmp_sock, IPPROTO_IP, IP_MULTICAST_IF, &ifaddr, sizeof ifaddr);
        sendto(s_ttmp_sock, pkt, sizeof pkt, 0, (struct sockaddr*)&dst, sizeof dst);
    }
}

struct BroadcastCost { const char* name; int64_t maxUs; int64_t windowStartUs; };
static BroadcastCost s_lclk_cost = {"LCLK", 0, 0};
static BroadcastCost s_ttmp_cost = {"TTMP", 0, 0};

static void report_broadcast_cost(BroadcastCost& cost, int64_t durationUs) {
    const int64_t nowUs = esp_timer_get_time();
    if (durationUs > cost.maxUs) cost.maxUs = durationUs;
    if (nowUs - cost.windowStartUs >= 30000000) {
        ESP_LOGI("LINK_SYNC", "%s broadcast max %lld us over 30 s", cost.name, (long long)cost.maxUs);
        cost.maxUs = 0;
        cost.windowStartUs = nowUs;
    }
    if (durationUs > 1000) {
        ESP_LOGW("LINK_SYNC", "%s broadcast took %lld us", cost.name, (long long)durationUs);
    }
}

#define LINK_TEMPO_PORT 20811
static LtmpRequest s_ltmpRequest;
static LtmpGate s_ltmpGate;

#define LINK_STATUS_PORT 20813

struct MetroStats { uint32_t fired; int64_t last; int64_t worst; double mean; double rms; };
MetroStats metro_stats();

static char s_wtl_reply[1536];

static void status_responder_task(void*) {
    int rs = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (rs < 0) { vTaskDelete(NULL); return; }
    int one = 1;
    setsockopt(rs, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in ba = {};
    ba.sin_family      = AF_INET;
    ba.sin_port        = htons(LINK_STATUS_PORT);
    ba.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(rs, (struct sockaddr*)&ba, sizeof ba) < 0) { close(rs); vTaskDelete(NULL); return; }

    uint8_t req[64];
    char reply[384];
    for (;;) {
        struct sockaddr_in src = {};
        socklen_t sl = sizeof src;
        int n = recvfrom(rs, req, sizeof req, 0, (struct sockaddr*)&src, &sl);
        if (n < 0) continue;
        if (!status_request_answerable(ntohs(src.sin_port), LINK_STATUS_PORT)) continue;
        if (n == 3 && memcmp(req, "WTL", 3) == 0) {
            const int wlen = wifi_timeline_json(s_wtl_reply, sizeof s_wtl_reply);
            sendto(rs, s_wtl_reply, wlen > 0 ? (size_t)wlen : 0, 0, (struct sockaddr*)&src, sl);
            continue;
        }
        note_telemetry_subscriber();
        if (!g_link) {
            int len = snprintf(reply, sizeof reply, "{\"link\":false}\n");
            sendto(rs, reply, len, 0, (struct sockaddr*)&src, sl);
            continue;
        }
        auto st = g_link->captureAppSessionState();
        const auto now = g_link->clock().micros();
        const MetroStats ms = metro_stats();
        // g_link is built once and never destroyed, so its "link" task handle is cached.
        static TaskHandle_t s_link_task = nullptr;
        if (s_link_task == nullptr) s_link_task = xTaskGetHandle("link");
        const unsigned link_stack_free =
            s_link_task ? (unsigned)uxTaskGetStackHighWaterMark(s_link_task) : 0u;
        const int pot0 = g_live_pot_value[0].load(std::memory_order_relaxed);
        const int pot1 = g_live_pot_value[1].load(std::memory_order_relaxed);
        int len = snprintf(reply, sizeof reply,
            "{\"link\":true,\"peers\":%u,\"bpm\":%.3f,\"playing\":%s,"
            "\"beat\":%.3f,\"phase\":%.3f,\"quantum\":%.1f,\"ap\":%s,\"link_stack_free\":%u,"
            "\"metro\":{\"fired\":%u,\"late_last_us\":%lld,\"late_worst_us\":%lld,"
            "\"late_mean_us\":%.1f,\"late_rms_us\":%.1f}",
            (unsigned)g_link->numPeers(),
            st.tempo(),
            st.isPlaying() ? "true" : "false",
            st.beatAtTime(now, LINK_QUANTUM),
            st.phaseAtTime(now, LINK_QUANTUM),
            (double)LINK_QUANTUM,
            wifi_is_ap_active() ? "true" : "false",
            link_stack_free,
            (unsigned)ms.fired, (long long)ms.last, (long long)ms.worst, ms.mean, ms.rms);
        if (len < 0) len = 0;
        if (len > (int)sizeof reply) len = (int)sizeof reply;
        if ((std::size_t)len < sizeof reply) {
            const int suffix = live_pot_status_suffix(reply + len, sizeof reply - (std::size_t)len, pot0, pot1);
            if (suffix > 0) len += suffix;
        }
        if (len > (int)sizeof reply) len = (int)sizeof reply;
        sendto(rs, reply, len, 0, (struct sockaddr*)&src, sl);
    }
}

static volatile bool s_linkResetPending = false;

void link_request_session_reset() { s_linkResetPending = true; }

bool link_consume_session_reset() {
    if (!s_linkResetPending) return false;
    s_linkResetPending = false;
    return true;
}

static void tempo_listener_task(void*) {
    int rs = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (rs < 0) { vTaskDelete(NULL); return; }
    int one = 1;
    setsockopt(rs, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in ba = {};
    ba.sin_family = AF_INET;
    ba.sin_port   = htons(LINK_TEMPO_PORT);
    ba.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(rs, (struct sockaddr*)&ba, sizeof ba) < 0) { close(rs); vTaskDelete(NULL); return; }
    struct ip_mreq mreq = {};
    inet_aton(LINK_DISCOVERY_MULTICAST_ADDR, &mreq.imr_multiaddr);
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    setsockopt(rs, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof mreq);
    uint8_t buf[64];
    for (;;) {
        int n = recvfrom(rs, buf, sizeof buf, 0, NULL, NULL);
        if (n < 0) continue;
        note_telemetry_subscriber();
        if (n >= 4 && memcmp(buf, "LRST", 4) == 0) {
            link_request_session_reset();
            continue;
        }
        if (n >= 12 && memcmp(buf, "LTMP", 4) == 0) {
            int64_t mpb;
            memcpy(&mpb, buf + 4, 8);
            bool hasTempo = false;
            double bpm = 0.0;
            if (mpb > 0) {
                bpm = MICROS_PER_MINUTE / (double)mpb;
                hasTempo = bpm >= LINK_TEMPO_MIN_BPM && bpm <= LINK_TEMPO_MAX_BPM;
            }
            bool hasPhase = false;
            int64_t beat0us = 0;
            double quantum = 4.0;
            if (n >= 28) {
                int64_t quantumUb;
                memcpy(&beat0us,  buf + 12, 8);
                memcpy(&quantumUb, buf + 20, 8);
                if (ltmpPhaseUsable(beat0us, quantumUb)) {
                    quantum = (double)quantumUb / MICROBEATS_PER_BEAT;
                    hasPhase = true;
                }
            }
            if (hasTempo || hasPhase) {
                ltmpPublish(s_ltmpRequest, s_ltmpGate, hasTempo, bpm, hasPhase, beat0us, quantum);
            }
        }
    }
}

void link_start_tempo_listener() {
    xTaskCreate(tempo_listener_task, "ltmp_rx", 4096, NULL, 5, NULL);
    xTaskCreate(status_responder_task, "link_status", 4096, NULL, 5, NULL);
}

static const char *TAG_LINK = "LINK_SYNC";

static int s_last_quantum_number = 0;
static int s_last_phrase_number = 0;
static bool s_quantum_baseline_captured = false;
static bool s_phrase_baseline_captured = false;
static gptimer_handle_t s_link_gptimer = nullptr;
static esp_timer_handle_t s_buzzer_off_timer = nullptr;

static volatile bool      s_evt_armed   = false;
static volatile bool      s_evt_enabled = false;
static volatile int64_t   s_evt_due_us   = 0;
static volatile int64_t   s_last_fire_us = 0;
static int64_t            s_next_pulse       = 0;
static bool               s_next_pulse_valid = false;
static uint32_t           s_next_click_freq  = FREQ_NORMAL;
static int                s_next_click_ms    = LENGTH_NORMAL;

static volatile int64_t  s_fire_late_last_us  = 0;
static volatile int64_t  s_fire_late_worst_us = 0;
static uint32_t          s_fire_count         = 0;
static double            s_fire_late_sum_us   = 0.0;
static double            s_fire_late_sq_us    = 0.0;

MetroStats metro_stats() {
    MetroStats ms{};
    ms.fired = s_fire_count;
    ms.last  = s_fire_late_last_us;
    ms.worst = s_fire_late_worst_us;
    ms.mean  = s_fire_count ? s_fire_late_sum_us / (double)s_fire_count : 0.0;
    ms.rms   = s_fire_count ? std::sqrt(s_fire_late_sq_us / (double)s_fire_count) : 0.0;
    return ms;
}

static void metronome_accent_for_beat(double beat, uint32_t& freq, int& ms);
static void link_event_cb(void*);

static void buzzer_off_cb(void*) {
    set_buzzer_state(false);
    if (g_link) {
        const auto st = g_link->captureAppSessionState();
        const double beatNow = st.beatAtTime(g_link->clock().micros(), LINK_QUANTUM);
        metronome_accent_for_beat(std::floor(beatNow) + 1.0, s_next_click_freq, s_next_click_ms);
    }
    prime_buzzer_freq(s_next_click_freq);
}

static bool IRAM_ATTR link_gptimer_callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event_data, void *user_data) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(static_cast<TaskHandle_t>(user_data), LINK_TICK_NOTIFY_BIT, eSetBits, &xHigherPriorityTaskWoken);
    return xHigherPriorityTaskWoken == pdTRUE;
}

QuantumInfo detectQuantumBoundary(const ableton::Link::SessionState& state,
                                 const std::chrono::microseconds& time) {
    QuantumInfo info;

    info.sessionBeat = state.beatAtTime(time, LINK_QUANTUM);
    info.phaseWithinQuantum = state.phaseAtTime(time, LINK_QUANTUM);
    info.currentQuantumNumber = static_cast<int>(std::floor(info.sessionBeat / LINK_QUANTUM));
    info.beatInQuantum = static_cast<int>(std::floor(info.phaseWithinQuantum));
    info.beatFraction = info.phaseWithinQuantum - std::floor(info.phaseWithinQuantum);

    info.phaseWithinPhrase = state.phaseAtTime(time, PHRASE_BEATS);
    info.phraseBeat = state.beatAtTime(time, PHRASE_BEATS);
    info.currentPhraseNumber = static_cast<int>(std::floor(info.phraseBeat / PHRASE_BEATS));

    if (!s_quantum_baseline_captured) {
        s_quantum_baseline_captured = true;
        s_last_quantum_number = info.currentQuantumNumber;
        info.crossedQuantumBoundary = false;
    } else if (info.currentQuantumNumber != s_last_quantum_number) {
        s_last_quantum_number = info.currentQuantumNumber;
        info.crossedQuantumBoundary = true;
        ESP_LOGI(TAG_LINK, "Quantum boundary %d, beat %.2f", info.currentQuantumNumber, info.sessionBeat);
    } else {
        info.crossedQuantumBoundary = false;
    }

    const PhraseBoundaryStep phraseStep = stepPhraseBoundary(
        s_phrase_baseline_captured, s_last_phrase_number, info.currentPhraseNumber);
    s_phrase_baseline_captured = true;
    s_last_phrase_number = phraseStep.lastPhraseNumber;
    info.crossedPhraseBoundary = false;
    if (phraseStep.crossed) {
        info.crossedPhraseBoundary = true;
        ESP_LOGI(TAG_LINK, "Phrase boundary %d, beat %.2f", info.currentPhraseNumber, info.sessionBeat);
    }

    return info;
}

static esp_timer_handle_t s_led_off_timer = nullptr;

static void metronome_led_off_cb(void*) {
    gpio_set_level(METRONOME_LED, 0);
}

void init_link_timer(TaskHandle_t task_handle) {
    gptimer_config_t timer_config = {};
    timer_config.clk_src = GPTIMER_CLK_SRC_APB;
    timer_config.direction = GPTIMER_COUNT_UP;
    timer_config.resolution_hz = 1000000;
    timer_config.intr_priority = 3;
    timer_config.flags.intr_shared = 0;

    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &s_link_gptimer));

    gptimer_event_callbacks_t cbs = {
        .on_alarm = link_gptimer_callback,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_link_gptimer, &cbs, task_handle));

    ESP_ERROR_CHECK(gptimer_set_raw_count(s_link_gptimer, 0));
    gptimer_alarm_config_t alarm_config = {
        .alarm_count = LINK_TICK_PERIOD,
        .reload_count = 0,
        .flags = {
            .auto_reload_on_alarm = 1
        }
    };
    ESP_ERROR_CHECK(::gptimer_set_alarm_action(s_link_gptimer, &alarm_config));
    ESP_ERROR_CHECK(gptimer_enable(s_link_gptimer));
    ESP_ERROR_CHECK(gptimer_start(s_link_gptimer));
    ESP_LOGI(TAG_LINK, "Link GPTimer Initialized (Period: %d us)", LINK_TICK_PERIOD);

    gpio_config_t led_cfg = {};
    led_cfg.pin_bit_mask = 1ULL << static_cast<int>(METRONOME_LED);
    led_cfg.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    esp_timer_create_args_t led_timer_args = {};
    led_timer_args.callback = metronome_led_off_cb;
    led_timer_args.name = "led_off";
    ESP_ERROR_CHECK(esp_timer_create(&led_timer_args, &s_led_off_timer));

    esp_timer_create_args_t buzzer_timer_args = {};
    buzzer_timer_args.callback = buzzer_off_cb;
    buzzer_timer_args.name = "buzzer_off";
    ESP_ERROR_CHECK(esp_timer_create(&buzzer_timer_args, &s_buzzer_off_timer));

}

static void send_midi_bytes(const uint8_t* buf, size_t len) {
    if (len == 1 && buf[0] == MIDI_TIMING_CLOCK) {
        uart_write_bytes(MIDI_UART, (const char*)buf, len);
        return;
    }
    midi_bulk_enqueue(buf, len);
}

static void send_all_notes_off_all_channels() {
    for (uint8_t user_channel = MIDI_USER_CHANNEL_MIN; user_channel <= MIDI_USER_CHANNEL_MAX; ++user_channel) {
        const uint8_t cc[] = { (uint8_t)(MIDI_CC_CMD | midi_wire_channel_from_user_channel(user_channel)),
                               MIDI_CC_ALL_NOTES_OFF, 0 };
        send_midi_bytes(cc, sizeof(cc));
    }
}

void link_sync_send_boot_panic() {
    const uint8_t stop_msg = MIDI_STOP;
    send_midi_bytes(&stop_msg, 1);
    send_all_notes_off_all_channels();
}

static void send_song_position(double sessionBeat) {
    constexpr double kSppWrap = static_cast<double>(MIDI_SPP_UNITS_MASK) + 1.0;
    double units = std::fmod(sessionBeat * MIDI_SPP_UNITS_PER_BEAT, kSppWrap);
    if (units < 0.0) units += kSppWrap;
    const uint16_t spp_units = static_cast<uint16_t>(units);
    const uint8_t spp[] = { MIDI_SONG_POSITION_POINTER,
                            (uint8_t)(spp_units & MIDI_DATA_BYTE_MASK),
                            (uint8_t)((spp_units >> MIDI_DATA_BYTE_SHIFT) & MIDI_DATA_BYTE_MASK) };
    send_midi_bytes(spp, sizeof(spp));
}

static void metronome_accent_for_beat(double beat, uint32_t& freq, int& ms) {
    double pos = std::fmod(std::floor(beat), LINK_QUANTUM);
    if (pos < 0.0) pos += LINK_QUANTUM;
    const int b = static_cast<int>(pos);
    if (b == 0)          { freq = FREQ_16BEAT; ms = LENGTH_16BEAT; }
    else if (b % 8 == 0) { freq = FREQ_8BEAT;  ms = LENGTH_8BEAT;  }
    else if (b % 4 == 0) { freq = FREQ_4BEAT;  ms = LENGTH_4BEAT;  }
    else                 { freq = FREQ_NORMAL; ms = LENGTH_NORMAL; }
}

static constexpr int64_t MIDI_BYTE_TIME_US = 1000000 * 10 / MIDI_DIN_BAUD_RATE;
static constexpr int64_t MIDI_CLOCK_LEAD_MAX_US = 1000;
static constexpr bool MIDI_CLOCK_LEAD_COMPENSATION = true;
static constexpr int64_t METRONOME_FLASH_BEAT_US = 10000;
static constexpr int64_t METRONOME_FLASH_BAR_US = 25000;
static int64_t s_clock_lead_us = 0;
static constexpr int64_t MIDI_CLOCK_REPEAT_GUARD_US = MIDI_CLOCK_LEAD_MAX_US + MIDI_BYTE_TIME_US + LINK_TICK_PERIOD;
static constexpr int64_t MIDI_TRANSPORT_LEAD_US = 8000;
static int64_t s_sent_pulse = 0;
static int64_t s_sent_pulse_us = INT64_MIN / 2;

static int64_t s_evt_fire_us = 0;

static void arm_event_timer(int64_t dueEspUs) {
    const int64_t leadUs = MIDI_CLOCK_LEAD_COMPENSATION ? s_clock_lead_us + MIDI_BYTE_TIME_US : 0;
    s_evt_due_us = dueEspUs;
    s_evt_fire_us = dueEspUs - leadUs;
    s_evt_armed  = true;
}

static void schedule_next_event(const ableton::Link::SessionState& state) {
    const int64_t nowLink = g_link->clock().micros().count();
    const double beatNow = state.beatAtTime(std::chrono::microseconds(nowLink), LINK_QUANTUM);
    const int64_t dueNow = static_cast<int64_t>(std::floor(beatNow * MIDI_PULSES_PER_QUARTER_NOTE)) + 1;
    if (!s_next_pulse_valid) {
        s_next_pulse = dueNow;
        s_next_pulse_valid = true;
    } else if (s_next_pulse < dueNow) {
        if (dueNow - s_next_pulse > MIDI_CLOCK_RESYNC_THRESHOLD)
            ESP_LOGW(TAG_LINK, "clock %lld pulse(s) behind -- resyncing to beat %.2f (no burst)",
                     (long long)(dueNow - s_next_pulse), beatNow);
        s_next_pulse = dueNow;
    } else if (s_next_pulse - dueNow > 1) {
        ESP_LOGW(TAG_LINK, "clock %lld pulse(s) ahead of the timeline -- re-anchoring to beat %.2f",
                 (long long)(s_next_pulse - dueNow), beatNow);
        s_next_pulse = dueNow;
    }
    if (s_next_pulse == s_sent_pulse && nowLink - s_sent_pulse_us < MIDI_CLOCK_REPEAT_GUARD_US) s_next_pulse++;
    int64_t due = state.timeAtBeat((double)s_next_pulse / MIDI_PULSES_PER_QUARTER_NOTE, LINK_QUANTUM).count();
    for (int guard = 0; due <= nowLink && guard < MAX_CATCHUP_PULSES_PER_SCHEDULE; guard++) {
        s_next_pulse++;
        due = state.timeAtBeat((double)s_next_pulse / MIDI_PULSES_PER_QUARTER_NOTE, LINK_QUANTUM).count();
    }
    arm_event_timer(due);
}

static void link_event_cb(void*) {
    if (!g_link) { s_evt_armed = false; return; }
    const int64_t firedAt = esp_timer_get_time();
    const int64_t late    = firedAt - s_evt_due_us;
    s_evt_armed = false;
    s_last_fire_us = firedAt;
    s_fire_late_last_us = late;
    if (late > s_fire_late_worst_us) s_fire_late_worst_us = late;
    s_fire_count++;
    s_fire_late_sum_us += (double)late;
    s_fire_late_sq_us  += (double)late * (double)late;
    if (MIDI_CLOCK_LEAD_COMPENSATION) {
        s_clock_lead_us += (late + MIDI_BYTE_TIME_US) / 16;
        if (s_clock_lead_us < 0) s_clock_lead_us = 0;
        if (s_clock_lead_us > MIDI_CLOCK_LEAD_MAX_US) s_clock_lead_us = MIDI_CLOCK_LEAD_MAX_US;
    }

    if ((s_next_pulse % MIDI_PULSES_PER_QUARTER_NOTE) == 0) {
        const double beat = (double)s_next_pulse / MIDI_PULSES_PER_QUARTER_NOTE;
        if (beat >= 0.0) {
            set_buzzer_state(true, s_next_click_freq);
            esp_timer_stop(s_buzzer_off_timer);
            esp_timer_start_once(s_buzzer_off_timer, (uint64_t)s_next_click_ms * 1000);
            const bool barDownbeat = s_next_click_freq == FREQ_16BEAT;
            gpio_set_level(METRONOME_LED, 1);
            esp_timer_stop(s_led_off_timer);
            esp_timer_start_once(s_led_off_timer,
                static_cast<uint64_t>(barDownbeat ? METRONOME_FLASH_BAR_US : METRONOME_FLASH_BEAT_US));
        }
    }
    const int64_t firedPulse = s_next_pulse++;
    if (s_evt_enabled) {
        const uint8_t timing_msg = MIDI_TIMING_CLOCK;
        send_midi_bytes(&timing_msg, 1);
        s_sent_pulse = firedPulse;
        s_sent_pulse_us = firedAt;
        schedule_next_event(g_link->captureAppSessionState());
    } else {
        s_next_pulse_valid = false;
        set_buzzer_state(false);
    }
}

void link_service_clock(int64_t nowUs) {
    if (s_evt_armed && nowUs >= s_evt_fire_us) {
        link_event_cb(nullptr);
    }
}

struct LinkDiagSnapshot {
    int peers;
    double tempo;
    double beat;
};

static void link_diag_dump(const LinkDiagSnapshot& snap) {
extern volatile uint32_t g_link_send_hook_calls;
extern volatile uint32_t g_link_send_last_dstip;
extern volatile uint32_t g_link_send_last_dport;
extern volatile uint32_t g_link_scan_calls;
extern volatile uint32_t g_link_scan_last_ip;
extern volatile uint32_t g_link_scan_last_count;
extern volatile uint32_t g_link_gw_init_attempts;
extern volatile uint32_t g_link_gw_init_ok;
extern volatile uint32_t g_link_gw_init_fail;
extern volatile uint32_t g_link_rx_total;
extern volatile uint32_t g_link_rx_badmagic;
extern volatile uint32_t g_link_rx_alive;
extern volatile uint32_t g_link_rx_alive_ip;
extern volatile uint32_t g_link_rx_alive_port;
extern volatile uint32_t g_link_rx_response;
extern volatile uint32_t g_link_rx_byebye;
extern volatile uint32_t g_link_rx_unknown;
extern volatile uint32_t g_link_rx_self;
extern volatile uint32_t g_link_rx_group;
extern volatile uint32_t g_link_rx_state_ok;
extern volatile uint32_t g_link_rx_state_fail;
extern volatile uint32_t g_link_rx_last_ip;
extern volatile uint32_t g_link_rx_last_port;
extern volatile uint32_t g_link_rx_last_len;
extern volatile uint32_t g_link_rx_last_type;
extern char g_link_rx_fail_msg[64];
extern volatile uint32_t g_link_ping_rx;
extern volatile uint32_t g_link_ping_rx_ip;
extern volatile uint32_t g_link_ping_rx_port;
extern volatile uint32_t g_link_ping_rx_last_type;
extern volatile uint32_t g_link_ping_rx_last_len;
extern volatile uint32_t g_link_pong_tx;
extern volatile uint32_t g_link_pong_tx_fail;
extern volatile uint32_t g_link_pong_tx_ip;
extern volatile uint32_t g_link_pong_tx_port;
extern volatile uint32_t g_link_msr_rx;
extern volatile uint32_t g_link_msr_rx_last_type;
extern volatile uint32_t g_link_msr_rx_last_len;
extern volatile uint32_t g_link_msr_match;
extern volatile uint32_t g_link_msr_mismatch;
extern volatile uint32_t g_link_msr_parsefail;
extern volatile uint32_t g_link_msr_finish;
extern volatile uint32_t g_link_msr_fail;
extern volatile uint32_t g_link_msr_start;
extern volatile uint32_t g_link_msr_start_ip;
extern volatile uint32_t g_link_msr_start_port;
extern volatile uint32_t g_link_peer_mep_ip;
extern volatile uint32_t g_link_peer_mep_port;
extern volatile uint32_t g_link_peer_sess_lo;
extern volatile uint32_t g_link_peer_sess_hi;
extern volatile uint32_t g_link_self_sess_lo;
extern volatile uint32_t g_link_self_sess_hi;
extern volatile uint32_t g_link_msr_pings;
extern volatile uint32_t g_link_msr_ping_fail;
extern volatile uint32_t g_link_msr_rtt_last;
extern volatile uint32_t g_link_msr_rtt_max;
extern volatile uint32_t g_link_msr_rtt_count;
extern volatile uint32_t g_link_msr_datapoints;
extern volatile uint32_t g_link_msr_nodata;
extern volatile uint32_t g_link_msr_fail_pts_last;
extern volatile uint32_t g_link_msr_fail_pts_max;
extern char g_link_pong_fail_msg[64];
extern volatile uint32_t g_link_peer_mep_offlink;
extern volatile uint32_t g_link_peer_mep_offlink_ip;
extern volatile uint32_t g_link_peer_mep_offlink_port;
extern volatile uint32_t g_link_send_mc;
extern volatile uint32_t g_link_send_mc_20808;
extern volatile uint32_t g_link_send_uc;
extern volatile uint32_t g_link_send_dst_ip;
extern volatile uint32_t g_link_send_dst_port;
extern volatile uint32_t g_link_send_ok_first;
extern volatile uint32_t g_link_send_ok_retry;
extern volatile uint32_t g_link_send_fail_attempt;
extern volatile uint32_t g_link_send_giveup;
extern volatile uint32_t g_link_send_errno;
    uint32_t sip = g_link_scan_last_ip;
    ESP_LOGI(TAG_LINK, "Link diag: scanIP=%u.%u.%u.%u gw(try=%u ok=%u fail=%u) send-hook=%u dst=%u.%u.%u.%u:%u peers=%d bpm=%.2f beat=%.2f",
             sip & 0xff, (sip >> 8) & 0xff, (sip >> 16) & 0xff, (sip >> 24) & 0xff,
             g_link_gw_init_attempts, g_link_gw_init_ok, g_link_gw_init_fail,
             g_link_send_hook_calls,
             (g_link_send_last_dstip >> 24) & 0xff, (g_link_send_last_dstip >> 16) & 0xff,
             (g_link_send_last_dstip >> 8) & 0xff, g_link_send_last_dstip & 0xff,
             g_link_send_last_dport,
             snap.peers, snap.tempo, snap.beat);
    const MetroStats ms = metro_stats();
    ESP_LOGI(TAG_LINK, "Metro: fired=%u late last=%lldus worst=%lldus mean=%.0fus rms=%.0fus",
             (unsigned)ms.fired, (long long)ms.last, (long long)ms.worst, ms.mean, ms.rms);
    ESP_LOGI(TAG_LINK, "Link rx: total=%u bad=%u alive=%u resp=%u bye=%u unk=%u self=%u grp=%u ok=%u fail=%u",
             g_link_rx_total, g_link_rx_badmagic, g_link_rx_alive, g_link_rx_response,
             g_link_rx_byebye, g_link_rx_unknown, g_link_rx_self, g_link_rx_group,
             g_link_rx_state_ok, g_link_rx_state_fail);
    ESP_LOGI(TAG_LINK, "Link rx last: %u.%u.%u.%u:%u len=%u type=0x%x alivesrc=%u.%u.%u.%u:%u err=%s",
             (g_link_rx_last_ip >> 24) & 0xff, (g_link_rx_last_ip >> 16) & 0xff,
             (g_link_rx_last_ip >> 8) & 0xff, g_link_rx_last_ip & 0xff,
             g_link_rx_last_port, g_link_rx_last_len, g_link_rx_last_type,
             (g_link_rx_alive_ip >> 24) & 0xff, (g_link_rx_alive_ip >> 16) & 0xff,
             (g_link_rx_alive_ip >> 8) & 0xff, g_link_rx_alive_ip & 0xff,
             g_link_rx_alive_port, g_link_rx_fail_msg);
    ESP_LOGI(TAG_LINK, "Link msr: start=%u to=%u.%u.%u.%u:%u rx=%u type=%u len=%u match=%u mism=%u parse=%u fin=%u fail=%u",
             g_link_msr_start,
             (g_link_msr_start_ip >> 24) & 0xff, (g_link_msr_start_ip >> 16) & 0xff,
             (g_link_msr_start_ip >> 8) & 0xff, g_link_msr_start_ip & 0xff,
             g_link_msr_start_port,
             g_link_msr_rx, g_link_msr_rx_last_type, g_link_msr_rx_last_len,
             g_link_msr_match, g_link_msr_mismatch, g_link_msr_parsefail,
             g_link_msr_finish, g_link_msr_fail);
    ESP_LOGI(TAG_LINK, "Link ping: rx=%u last=%u.%u.%u.%u:%u type=%u len=%u pongtx=%u fail=%u to=%u.%u.%u.%u:%u",
             g_link_ping_rx,
             (g_link_ping_rx_ip >> 24) & 0xff, (g_link_ping_rx_ip >> 16) & 0xff,
             (g_link_ping_rx_ip >> 8) & 0xff, g_link_ping_rx_ip & 0xff,
             g_link_ping_rx_port, g_link_ping_rx_last_type, g_link_ping_rx_last_len,
             g_link_pong_tx, g_link_pong_tx_fail,
             (g_link_pong_tx_ip >> 24) & 0xff, (g_link_pong_tx_ip >> 16) & 0xff,
             (g_link_pong_tx_ip >> 8) & 0xff, g_link_pong_tx_ip & 0xff,
             g_link_pong_tx_port);
    ESP_LOGI(TAG_LINK, "Link msr2: pingtx=%u pingfail=%u rtt(n=%u last=%uus max=%uus) pts=%u nodata=%u failpts(last=%u max=%u) pongerr=%s",
             g_link_msr_pings, g_link_msr_ping_fail,
             g_link_msr_rtt_count, g_link_msr_rtt_last, g_link_msr_rtt_max,
             g_link_msr_datapoints, g_link_msr_nodata,
             g_link_msr_fail_pts_last, g_link_msr_fail_pts_max,
             g_link_pong_fail_msg);
    ESP_LOGI(TAG_LINK, "Link sess: self=%08x%08x peer=%08x%08x peer_mep=%u.%u.%u.%u:%u",
             (unsigned)g_link_self_sess_hi, (unsigned)g_link_self_sess_lo,
             (unsigned)g_link_peer_sess_hi, (unsigned)g_link_peer_sess_lo,
             (g_link_peer_mep_ip >> 24) & 0xff, (g_link_peer_mep_ip >> 16) & 0xff,
             (g_link_peer_mep_ip >> 8) & 0xff, g_link_peer_mep_ip & 0xff,
             g_link_peer_mep_port);
    ESP_LOGI(TAG_LINK, "Link offlink: drop=%u last=%u.%u.%u.%u:%u",
             g_link_peer_mep_offlink,
             (g_link_peer_mep_offlink_ip >> 24) & 0xff, (g_link_peer_mep_offlink_ip >> 16) & 0xff,
             (g_link_peer_mep_offlink_ip >> 8) & 0xff, g_link_peer_mep_offlink_ip & 0xff,
             g_link_peer_mep_offlink_port);
    ESP_LOGI(TAG_LINK, "Link send: last=%u.%u.%u.%u:%u mc=%u mc20808=%u uc=%u ok=%u okretry=%u fail=%u giveup=%u errno=%u heap=%u min=%u blk=%u",
             (g_link_send_dst_ip >> 24) & 0xff, (g_link_send_dst_ip >> 16) & 0xff,
             (g_link_send_dst_ip >> 8) & 0xff, g_link_send_dst_ip & 0xff,
             g_link_send_dst_port,
             g_link_send_mc, g_link_send_mc_20808, g_link_send_uc,
             g_link_send_ok_first, g_link_send_ok_retry, g_link_send_fail_attempt,
             g_link_send_giveup, g_link_send_errno,
             (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

static LinkDiagSnapshot s_diag_snapshot;
static TaskHandle_t s_diag_task = nullptr;

static void link_diag_task_run(void*) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        link_diag_dump(s_diag_snapshot);
    }
}

static void link_diag_request(int peers, double tempo, double beat) {
    s_diag_snapshot = LinkDiagSnapshot{peers, tempo, beat};
    if (s_diag_task == nullptr) {
        xTaskCreate(link_diag_task_run, "link_diag", 4096, nullptr, kLogTaskPriority, &s_diag_task);
    }
    xTaskNotifyGive(s_diag_task);
}

void handle_link_sync(bool& was_connected, int64_t& start_wait_time, bool& force_start,
                        bool& was_playing,
                        const ableton::Link::SessionState& state, const std::chrono::microseconds& time)
{
    static bool s_pending_realign = false;
    static bool s_transport_running = false;
    static int64_t s_peer_lost_at_us = 0;

    const int64_t lclkT0 = esp_timer_get_time();
    broadcast_link_clock(time.count());
    const int64_t lclkDt = esp_timer_get_time() - lclkT0;
    report_broadcast_cost(s_lclk_cost, lclkDt);
    const int64_t ttmpT0 = esp_timer_get_time();
    broadcast_ticker_timeline(state, time.count());
    const int64_t ttmpDt = esp_timer_get_time() - ttmpT0;
    report_broadcast_cost(s_ttmp_cost, ttmpDt);

    if (g_link) {
        LtmpRequest req = ltmpTakeSnapshot(s_ltmpRequest, s_ltmpGate);
        if (req.tempoPending || req.phasePending) {
            bool phaseApplied = false;
            auto ss = g_link->captureAppSessionState();
            if (req.tempoPending) {
                ss.setTempo(req.tempoBpm, g_link->clock().micros());
                ESP_LOGI(TAG_LINK, "Tempo set to %.2f BPM by looper (LTMP)", req.tempoBpm);
            }
            if (req.phasePending) {
                ss.forceBeatAtTime(0.0, std::chrono::microseconds(req.phaseBeat0Us), req.phaseQuantum);
                phaseApplied = true;
                ESP_LOGI(TAG_LINK, "Phase forced to loop downbeat (q=%.2f)", req.phaseQuantum);
            }
            g_link->commitAppSessionState(ss);
            if (s_evt_enabled) {
                s_next_pulse_valid = false;
                if (phaseApplied) s_pending_realign = true;
                schedule_next_event(g_link->captureAppSessionState());
            }
        }
    }

    bool is_connected = g_link->numPeers() > 0;
    if (!force_start && (esp_timer_get_time() - start_wait_time >= FORCE_START_AFTER_NO_PEERS_US)
        && (!is_connected || !g_link->captureAppSessionState().isPlaying())) {
        force_start = true;
        ESP_LOGW(TAG_LINK, "No Link transport for 8s (peers=%d), running local clock.",
                 g_link->numPeers());
    }

    extern volatile uint32_t g_link_send_hook_calls;
    extern volatile uint32_t g_link_send_last_dstip;
    extern volatile uint32_t g_link_send_last_dport;
    extern volatile uint32_t g_link_scan_calls;
    extern volatile uint32_t g_link_scan_last_ip;
    extern volatile uint32_t g_link_scan_last_count;
    extern volatile uint32_t g_link_gw_init_attempts;
    extern volatile uint32_t g_link_gw_init_ok;
    extern volatile uint32_t g_link_gw_init_fail;
    extern volatile uint32_t g_link_rx_total;
    extern volatile uint32_t g_link_rx_badmagic;
    extern volatile uint32_t g_link_rx_alive;
    extern volatile uint32_t g_link_rx_alive_ip;
    extern volatile uint32_t g_link_rx_alive_port;
    extern volatile uint32_t g_link_rx_response;
    extern volatile uint32_t g_link_rx_byebye;
    extern volatile uint32_t g_link_rx_unknown;
    extern volatile uint32_t g_link_rx_self;
    extern volatile uint32_t g_link_rx_group;
    extern volatile uint32_t g_link_rx_state_ok;
    extern volatile uint32_t g_link_rx_state_fail;
    extern volatile uint32_t g_link_rx_last_ip;
    extern volatile uint32_t g_link_rx_last_port;
    extern volatile uint32_t g_link_rx_last_len;
    extern volatile uint32_t g_link_rx_last_type;
    extern char g_link_rx_fail_msg[64];
    extern volatile uint32_t g_link_ping_rx;
    extern volatile uint32_t g_link_ping_rx_ip;
    extern volatile uint32_t g_link_ping_rx_port;
    extern volatile uint32_t g_link_ping_rx_last_type;
    extern volatile uint32_t g_link_ping_rx_last_len;
    extern volatile uint32_t g_link_pong_tx;
    extern volatile uint32_t g_link_pong_tx_fail;
    extern volatile uint32_t g_link_pong_tx_ip;
    extern volatile uint32_t g_link_pong_tx_port;
    extern volatile uint32_t g_link_msr_rx;
    extern volatile uint32_t g_link_msr_rx_last_type;
    extern volatile uint32_t g_link_msr_rx_last_len;
    extern volatile uint32_t g_link_msr_match;
    extern volatile uint32_t g_link_msr_mismatch;
    extern volatile uint32_t g_link_msr_parsefail;
    extern volatile uint32_t g_link_msr_finish;
    extern volatile uint32_t g_link_msr_fail;
    extern volatile uint32_t g_link_msr_start;
    extern volatile uint32_t g_link_msr_start_ip;
    extern volatile uint32_t g_link_msr_start_port;
    extern volatile uint32_t g_link_peer_mep_ip;
    extern volatile uint32_t g_link_peer_mep_port;
    extern volatile uint32_t g_link_peer_sess_lo;
    extern volatile uint32_t g_link_peer_sess_hi;
    extern volatile uint32_t g_link_self_sess_lo;
    extern volatile uint32_t g_link_self_sess_hi;
    extern volatile uint32_t g_link_msr_pings;
    extern volatile uint32_t g_link_msr_ping_fail;
    extern volatile uint32_t g_link_msr_rtt_last;
    extern volatile uint32_t g_link_msr_rtt_max;
    extern volatile uint32_t g_link_msr_rtt_count;
    extern volatile uint32_t g_link_msr_datapoints;
    extern volatile uint32_t g_link_msr_nodata;
    extern volatile uint32_t g_link_msr_fail_pts_last;
    extern volatile uint32_t g_link_msr_fail_pts_max;
    extern char g_link_pong_fail_msg[64];
    extern volatile uint32_t g_link_peer_mep_offlink;
    extern volatile uint32_t g_link_peer_mep_offlink_ip;
    extern volatile uint32_t g_link_peer_mep_offlink_port;
    extern volatile uint32_t g_link_send_mc;
    extern volatile uint32_t g_link_send_mc_20808;
    extern volatile uint32_t g_link_send_uc;
    extern volatile uint32_t g_link_send_dst_ip;
    extern volatile uint32_t g_link_send_dst_port;
    extern volatile uint32_t g_link_send_ok_first;
    extern volatile uint32_t g_link_send_ok_retry;
    extern volatile uint32_t g_link_send_fail_attempt;
    extern volatile uint32_t g_link_send_giveup;
    extern volatile uint32_t g_link_send_errno;
    static int64_t s_hookLogAt = 0;
    const int64_t nowH = esp_timer_get_time();
    if (nowH - s_hookLogAt > 5000000) {
        s_hookLogAt = nowH;
        link_diag_request(static_cast<int>(g_link->numPeers()), state.tempo(), state.beatAtTime(time, LINK_QUANTUM));
    }

    static LinkOriginWatch s_origin_watch;
    if (s_origin_watch.observe(state.beatAtTime(time, LINK_ORIGIN_WATCH_QUANTUM_BEATS), time.count(),
                               state.tempo(), LINK_ORIGIN_SHIFT_BEATS)) {
        s_pending_realign = true;
        s_phrase_baseline_captured = false;
        ESP_LOGI(TAG_LINK, "Link beat origin shifted -- realign at next phrase boundary");
    }

    static std::chrono::microseconds s_transport_time{0};
    int64_t transportLeadUs = 0;
    if (s_pending_realign && (state.isPlaying() || force_start)) {
        const int64_t pulseUs = (int64_t)(MICROS_PER_MINUTE / MIDI_PULSES_PER_QUARTER_NOTE / state.tempo());
        transportLeadUs = std::min(MIDI_TRANSPORT_LEAD_US, pulseUs * 3 / 4);
    }
    s_transport_time = std::max(s_transport_time, time + std::chrono::microseconds(transportLeadUs));
    QuantumInfo quantumInfo = detectQuantumBoundary(state, s_transport_time);

    if (is_connected != was_connected) {
        ESP_LOGI(TAG_LINK, "Link peers changed: %d", g_link->numPeers());
        if (is_connected) {
            if (s_peer_lost_at_us != 0) {
                ESP_LOGI(TAG_LINK, "Link peer back after %lld ms",
                         (long long)((esp_timer_get_time() - s_peer_lost_at_us) / 1000));
                s_peer_lost_at_us = 0;
            }
            ESP_LOGI(TAG_LINK, "Link connected -- beat=%.3f phase=%.3f quantum=%d phrase=%d",
                     quantumInfo.sessionBeat, quantumInfo.phaseWithinQuantum,
                     quantumInfo.currentQuantumNumber, quantumInfo.currentPhraseNumber);
            s_next_pulse_valid = false;
            s_pending_realign = true;
        } else {
            const uint8_t stop_msg[] = { MIDI_STOP };
            send_midi_bytes(stop_msg, 1);
            send_all_notes_off_all_channels();
            s_transport_running = false;
            s_pending_realign = true;
            s_peer_lost_at_us = esp_timer_get_time();
            wifi_log_peer_loss_state();
            ESP_LOGI(TAG_LINK, "Link peer lost -- sent Stop + All Notes Off.");
        }
        was_connected = is_connected;
    }

    const double sessionBeat = state.beatAtTime(time, LINK_QUANTUM);
    const bool crossedPhraseBoundary = quantumInfo.crossedPhraseBoundary;

    const bool clockEnabled = is_connected || force_start;
    if (clockEnabled != s_evt_enabled) {
        s_evt_enabled = clockEnabled;
        s_next_pulse_valid = false;
        s_evt_armed = false;
        if (clockEnabled) {
            s_pending_realign = true;
            metronome_accent_for_beat(std::floor(sessionBeat) + 1.0, s_next_click_freq, s_next_click_ms);
            prime_buzzer_freq(s_next_click_freq);
            schedule_next_event(state);
            ESP_LOGI(TAG_LINK, "Timeline events armed at beat %.1f", sessionBeat);
        } else {
            set_buzzer_state(false);
            ESP_LOGI(TAG_LINK, "Timeline events stopped");
        }
    }

    if (s_evt_enabled && !s_evt_armed) {
        const double bpm = state.tempo();
        const int64_t pulseUs = (int64_t)(MICROS_PER_MINUTE / MIDI_PULSES_PER_QUARTER_NOTE / (bpm > 1.0 ? bpm : FALLBACK_TEMPO_BPM));
        if (esp_timer_get_time() - s_last_fire_us > pulseUs * WATCHDOG_MISSED_PULSES + WATCHDOG_GRACE_US)
            schedule_next_event(state);
    }

    if (clockEnabled) {
        bool is_playing = state.isPlaying();

        if (was_playing != is_playing) {
            if (is_playing) {
                s_pending_realign = true;
            } else {
                const uint8_t msg = MIDI_STOP;
                send_midi_bytes(&msg, 1);
                send_all_notes_off_all_channels();
                s_transport_running = false;
                ESP_LOGI(TAG_LINK, "MIDI STOP at beat %.1f (+ All Notes Off)", sessionBeat);
            }
            was_playing = is_playing;
        }

        if (crossedPhraseBoundary) {
            send_song_position(quantumInfo.phraseBeat);
            if (s_pending_realign && (is_playing || force_start)) {
                const uint8_t start_msg = s_transport_running ? MIDI_CONTINUE : MIDI_START;
                send_midi_bytes(&start_msg, 1);
                s_transport_running = true;
                s_pending_realign = false;
                ESP_LOGI(TAG_LINK, "Phrase-aligned %s + SPP at beat %.1f",
                         start_msg == MIDI_START ? "START" : "CONTINUE", sessionBeat);
            }
        }

    }
}
