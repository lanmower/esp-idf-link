// Minimal Ableton Link device: join a Link session and emit 24 ppqn MIDI clock.
//
// This is the smallest firmware shape the link-esp component is meant for, e.g. a MIDI
// keyboard or groovebox that should follow a Link session:
//   - network: Wi-Fi STA (real hardware) or OpenCores Ethernet (QEMU, CI witness);
//   - Link runs on its own task (link-esp component), nothing to poll;
//   - the clock is hardware-scheduled: an esp_timer one-shot is armed at
//     SessionState::timeAtBeat() of the NEXT pulse, never derived from a periodic tick,
//     so pulse spacing follows Link's timeline exactly and a stall skips pulses
//     instead of bursting them;
//   - midi_out() is the only device-specific function: replace it with USB-MIDI,
//     BLE-MIDI or the keyboard's internal MIDI router.
//
// Serial console commands (one character): t = tempo +13 BPM, d = disable Link,
// e = enable Link, s = status now, b = beat now (one "beatnow" line).

#include <ableton/Link.hpp>

#include <driver/uart.h>
#include <esp_event.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#if CONFIG_LINK_MINIMAL_NET_OPENETH
#include <esp_eth.h>
#include <esp_eth_mac_openeth.h>
#else
#include <esp_wifi.h>
#endif

namespace
{

const char* TAG = "link_min";

constexpr double kQuantum = 4.0;
constexpr int kPulsesPerBeat = 24;
constexpr uint8_t kMidiClock = 0xF8;
constexpr uint8_t kMidiStart = 0xFA;
constexpr std::int64_t kPulsesPerBar = static_cast<std::int64_t>(kPulsesPerBeat * kQuantum);

ableton::Link* g_link = nullptr;
esp_timer_handle_t g_clock_timer = nullptr;
std::int64_t g_next_pulse = 0;          // pulse index of the armed deadline
std::int64_t g_next_deadline_us = 0;    // host time the armed deadline is for

// Clock quality, written by the clock callback, read and reset by the status task.
std::atomic<std::uint32_t> g_pulses{0};
std::atomic<std::uint32_t> g_skipped{0};
std::atomic<std::int32_t> g_late_max_us{0};
std::atomic<std::int64_t> g_late_sum_us{0};
// Pulse index (beatAtTime * 24) that MIDI Start went out with; -1 until it has.
std::atomic<std::int64_t> g_start_pulse{-1};

void midi_out(const uint8_t* bytes, size_t len)
{
#if CONFIG_LINK_MINIMAL_MIDI_UART
  uart_write_bytes(static_cast<uart_port_t>(CONFIG_LINK_MINIMAL_MIDI_UART_NUM), bytes, len);
#else
  (void)bytes;
  (void)len;
#endif
}

// Arms the one-shot for the first pulse strictly after `now`.
void arm_next_pulse(const ableton::Link::SessionState& state, std::int64_t now_us)
{
  const auto now = std::chrono::microseconds{now_us};
  const double beat = state.beatAtTime(now, kQuantum);
  auto pulse = static_cast<std::int64_t>(std::floor(beat * kPulsesPerBeat)) + 1;
  if (g_next_pulse != 0 && pulse > g_next_pulse + 1)
  {
    g_skipped.fetch_add(static_cast<std::uint32_t>(pulse - g_next_pulse - 1));
  }
  std::int64_t deadline =
    state.timeAtBeat(static_cast<double>(pulse) / kPulsesPerBeat, kQuantum).count();
  // Rounding at a pulse edge can land the deadline at or before now; take the next one.
  while (deadline <= now_us)
  {
    ++pulse;
    deadline = state.timeAtBeat(static_cast<double>(pulse) / kPulsesPerBeat, kQuantum).count();
  }
  g_next_pulse = pulse;
  g_next_deadline_us = deadline;
  esp_timer_start_once(g_clock_timer, static_cast<uint64_t>(deadline - now_us));
}

// The only real-time thread: the esp_timer task. captureAudioSessionState() is used
// here and nowhere else.
void clock_cb(void*)
{
  const std::int64_t now = g_link->clock().micros().count();
  const std::int32_t late =
    static_cast<std::int32_t>(std::max<std::int64_t>(0, now - g_next_deadline_us));
  // A clock follower (sequencer, arpeggiator) counts from Start: the clock that follows
  // Start is its first pulse. Start goes out once, with the first pulse on a Link bar
  // line (phase 0 of kQuantum), so the follower's bar 1 is the session's bar line.
  // Before that only F8 goes out, which followers use for tempo alone.
  if (g_start_pulse.load(std::memory_order_relaxed) < 0 && g_next_pulse % kPulsesPerBar == 0)
  {
    const uint8_t start_then_clock[2] = {kMidiStart, kMidiClock};
    midi_out(start_then_clock, sizeof start_then_clock);
    g_start_pulse.store(g_next_pulse, std::memory_order_relaxed);
  }
  else
  {
    midi_out(&kMidiClock, 1);
  }
  g_pulses.fetch_add(1);
  g_late_sum_us.fetch_add(late);
  std::int32_t prev = g_late_max_us.load();
  while (late > prev && !g_late_max_us.compare_exchange_weak(prev, late))
  {
  }
  arm_next_pulse(g_link->captureAudioSessionState(), now);
}

#if CONFIG_LINK_MINIMAL_NET_OPENETH
// QEMU: the harness sends "node <n>\n" on the console; the node gets 10.0.0.<n> and a
// matching MAC so two emulated devices on one virtual segment are distinct.
int read_node_id()
{
  char line[32] = {};
  size_t len = 0;
  ESP_LOGI(TAG, "waiting for 'node <n>' on the console");
  for (;;)
  {
    uint8_t c;
    if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(100)) == 1)
    {
      if (c == '\n' || c == '\r')
      {
        int n = 0;
        if (std::sscanf(line, "node %d", &n) == 1 && n > 1 && n < 255)
        {
          return n;
        }
        len = 0;
        std::memset(line, 0, sizeof line);
      }
      else if (len + 1 < sizeof line)
      {
        line[len++] = static_cast<char>(c);
      }
    }
  }
}

void start_network()
{
  const int node = read_node_id();
  esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
  base.flags = static_cast<esp_netif_flags_t>(base.flags & ~ESP_NETIF_DHCP_CLIENT);
  esp_netif_config_t cfg = {};
  cfg.base = &base;
  cfg.stack = ESP_NETIF_NETSTACK_DEFAULT_ETH;
  esp_netif_t* netif = esp_netif_new(&cfg);

  eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
  eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
  phy_config.autonego_timeout_ms = 100;
  esp_eth_mac_t* mac = esp_eth_mac_new_openeth(&mac_config);
  esp_eth_phy_t* phy = esp_eth_phy_new_generic(&phy_config);
  esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
  esp_eth_handle_t eth = nullptr;
  ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth));
  uint8_t addr[6] = {0x02, 0x00, 0x4c, 0x49, 0x4e, static_cast<uint8_t>(node)};
  ESP_ERROR_CHECK(esp_eth_ioctl(eth, ETH_CMD_S_MAC_ADDR, addr));
  ESP_ERROR_CHECK(esp_netif_attach(netif, esp_eth_new_netif_glue(eth)));

  esp_netif_ip_info_t ip = {};
  IP4_ADDR(&ip.ip, 10, 0, 0, node);
  IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
  IP4_ADDR(&ip.gw, 10, 0, 0, 1);
  ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip));
  ESP_ERROR_CHECK(esp_eth_start(eth));
  ESP_LOGI(TAG, "node %d up as 10.0.0.%d", node, node);
}
#else
void start_network()
{
  esp_netif_create_default_wifi_sta();
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  wifi_config_t sta = {};
  std::strncpy(reinterpret_cast<char*>(sta.sta.ssid), CONFIG_LINK_MINIMAL_WIFI_SSID,
               sizeof(sta.sta.ssid) - 1);
  std::strncpy(reinterpret_cast<char*>(sta.sta.password), CONFIG_LINK_MINIMAL_WIFI_PASSWORD,
               sizeof(sta.sta.password) - 1);
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
  // Power save delays multicast delivery to the DTIM interval (100s of ms): Link
  // discovery and ping/pong timing suffer. Keep the radio awake.
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_event_handler_register(
    WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
    [](void*, esp_event_base_t, int32_t, void*) { esp_wifi_connect(); }, nullptr));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_connect());
}
#endif

void handle_command(char c)
{
  switch (c)
  {
  case 't':
  {
    auto state = g_link->captureAppSessionState();
    const double bpm = state.tempo() + 13.0;
    state.setTempo(bpm, g_link->clock().micros());
    g_link->commitAppSessionState(state);
    ESP_LOGI(TAG, "cmd: tempo -> %.2f", bpm);
    break;
  }
  case 'd':
    g_link->enable(false);
    ESP_LOGI(TAG, "cmd: link disabled");
    break;
  case 'e':
    g_link->enable(true);
    ESP_LOGI(TAG, "cmd: link enabled");
    break;
  case 'b':
  {
    // Beat right now, for a phase comparison against another peer: printed straight
    // after it is computed, without the status task's 1 s cadence.
    const auto state = g_link->captureAppSessionState();
    const double beat = state.beatAtTime(g_link->clock().micros(), kQuantum);
    std::printf("beatnow beat=%.5f peers=%u bpm=%.3f\n", beat,
                static_cast<unsigned>(g_link->numPeers()), state.tempo());
    std::fflush(stdout);
    break;
  }
  default:
    break;
  }
}

void status_task(void*)
{
  TaskHandle_t link_task = nullptr;
  std::int64_t last = esp_timer_get_time();
  for (;;)
  {
    uint8_t c = 0;
    bool now_requested = false;
    if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(100)) == 1)
    {
      if (c != 's')
      {
        handle_command(static_cast<char>(c));
        continue;
      }
      now_requested = true;
    }
    const std::int64_t now = esp_timer_get_time();
    if (!now_requested && now - last < 1000000)
    {
      continue;
    }
    const std::int64_t interval_us = now - last;
    last = now;
    if (link_task == nullptr)
    {
      link_task = xTaskGetHandle("link");
    }
    const auto state = g_link->captureAppSessionState();
    const auto t = g_link->clock().micros();
    const std::uint32_t pulses = g_pulses.exchange(0);
    const std::int64_t late_sum = g_late_sum_us.exchange(0);
    ESP_LOGI(TAG,
             "status peers=%u bpm=%.2f beat=%.3f pulses=%" PRIu32 " skipped=%" PRIu32
             " late_max_us=%" PRId32 " late_mean_us=%" PRId64
             " link_stack_free=%u heap_free=%u interval_us=%" PRId64
             " start_pulse=%" PRId64,
             static_cast<unsigned>(g_link->numPeers()), state.tempo(),
             state.beatAtTime(t, kQuantum), pulses, g_skipped.exchange(0),
             g_late_max_us.exchange(0), pulses ? late_sum / pulses : 0,
             link_task ? static_cast<unsigned>(uxTaskGetStackHighWaterMark(link_task)) : 0u,
             static_cast<unsigned>(esp_get_free_heap_size()), interval_us,
             g_start_pulse.load(std::memory_order_relaxed));
  }
}

} // namespace

extern "C" void app_main()
{
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
  // Deliver every console byte at once (QEMU does not raise the UART RX timeout).
  ESP_ERROR_CHECK(uart_set_rx_full_threshold(UART_NUM_0, 1));

#if CONFIG_LINK_MINIMAL_MIDI_UART
  uart_config_t midi = {};
  midi.baud_rate = 31250;
  midi.data_bits = UART_DATA_8_BITS;
  midi.parity = UART_PARITY_DISABLE;
  midi.stop_bits = UART_STOP_BITS_1;
  midi.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  midi.source_clk = UART_SCLK_DEFAULT;
  const auto port = static_cast<uart_port_t>(CONFIG_LINK_MINIMAL_MIDI_UART_NUM);
  ESP_ERROR_CHECK(uart_param_config(port, &midi));
  ESP_ERROR_CHECK(uart_set_pin(port, CONFIG_LINK_MINIMAL_MIDI_TX_GPIO, UART_PIN_NO_CHANGE,
                               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  // A TX ring buffer: a clock byte never blocks the timer task behind a busy UART.
  ESP_ERROR_CHECK(uart_driver_install(port, 256, 256, 0, nullptr, 0));
#endif

  start_network();

  static ableton::Link link(120.0);
  g_link = &link;
  link.setNumPeersCallback(
    [](std::size_t peers) { ESP_LOGI(TAG, "peers changed: %u", static_cast<unsigned>(peers)); });
  link.setTempoCallback([](double bpm) { ESP_LOGI(TAG, "tempo changed: %.2f", bpm); });
  link.enable(true);

  esp_timer_create_args_t args = {};
  args.callback = &clock_cb;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "midi_clock";
  ESP_ERROR_CHECK(esp_timer_create(&args, &g_clock_timer));
  arm_next_pulse(link.captureAudioSessionState(), link.clock().micros().count());

  xTaskCreate(status_task, "status", 4096, nullptr, 3, nullptr);
}
