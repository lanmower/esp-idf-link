/* Copyright 2026. ESP-IDF build seam for Ableton Link. GPLv2+, as Link.
 *
 * Every place where the ESP fork of Link calls out of the library goes through the macros
 * in this header, so an application that does not care (a plain Link-to-MIDI-clock device)
 * builds the upstream behaviour with no extra symbols to define, and an application that
 * does (the ticker mesh) opts in from Kconfig:
 *
 *   CONFIG_LINK_ESP_DIAG_HOOKS  diagnostic tallies: wifi_link_* functions and g_link_*
 *                               counters the application defines (main/wifi_config.cpp).
 *                               Off: the calls are not compiled at all.
 *   CONFIG_LINK_ESP_SEND_HOOK   wifi_link_multicast_forward() after every successful send
 *                               and wifi_link_send_backoff() between send retries. The
 *                               ticker SoftAP needs the forward hook: an ESP32 SoftAP does
 *                               not carry multicast between the host and its stations.
 *
 * Tunables (Kconfig, or -D on a host build): LINK_ESP_SEND_ATTEMPTS,
 * LINK_ESP_MEASUREMENT_RETRIES, LINK_ESP_MEASUREMENT_RETRY_MS, LINK_ESP_TASK_STACK,
 * LINK_ESP_TASK_PRIORITY, LINK_ESP_DISPATCH_STACK, LINK_ESP_DISPATCH_PRIORITY.
 * LINK_ESP_TASK_CORE_ID comes from the component's CMakeLists.txt.
 */

#pragma once

#include <cstdint>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#else
#include <thread>
#endif

#ifndef LINK_ESP_DIAG
#if defined(CONFIG_LINK_ESP_DIAG_HOOKS)
#define LINK_ESP_DIAG 1
#else
#define LINK_ESP_DIAG 0
#endif
#endif

#ifndef LINK_ESP_SEND_HOOK
#if defined(CONFIG_LINK_ESP_SEND_HOOK)
#define LINK_ESP_SEND_HOOK 1
#else
#define LINK_ESP_SEND_HOOK 0
#endif
#endif

#ifndef LINK_ESP_SEND_ATTEMPTS
#if defined(CONFIG_LINK_ESP_SEND_ATTEMPTS)
#define LINK_ESP_SEND_ATTEMPTS CONFIG_LINK_ESP_SEND_ATTEMPTS
#else
#define LINK_ESP_SEND_ATTEMPTS 3
#endif
#endif

#ifndef LINK_ESP_MEASUREMENT_RETRIES
#if defined(CONFIG_LINK_ESP_MEASUREMENT_RETRIES)
#define LINK_ESP_MEASUREMENT_RETRIES CONFIG_LINK_ESP_MEASUREMENT_RETRIES
#else
#define LINK_ESP_MEASUREMENT_RETRIES 12
#endif
#endif

#ifndef LINK_ESP_MEASUREMENT_RETRY_MS
#if defined(CONFIG_LINK_ESP_MEASUREMENT_RETRY_MS)
#define LINK_ESP_MEASUREMENT_RETRY_MS CONFIG_LINK_ESP_MEASUREMENT_RETRY_MS
#else
#define LINK_ESP_MEASUREMENT_RETRY_MS 250
#endif
#endif

#ifndef LINK_ESP_TASK_STACK
#if defined(CONFIG_LINK_ESP_TASK_STACK)
#define LINK_ESP_TASK_STACK CONFIG_LINK_ESP_TASK_STACK
#else
#define LINK_ESP_TASK_STACK 8192
#endif
#endif

#ifndef LINK_ESP_TASK_PRIORITY
#if defined(CONFIG_LINK_ESP_TASK_PRIORITY)
#define LINK_ESP_TASK_PRIORITY CONFIG_LINK_ESP_TASK_PRIORITY
#else
#define LINK_ESP_TASK_PRIORITY 2
#endif
#endif

#ifndef LINK_ESP_DISPATCH_STACK
#if defined(CONFIG_LINK_ESP_DISPATCH_STACK)
#define LINK_ESP_DISPATCH_STACK CONFIG_LINK_ESP_DISPATCH_STACK
#else
#define LINK_ESP_DISPATCH_STACK 2048
#endif
#endif

#ifndef LINK_ESP_DISPATCH_PRIORITY
#if defined(CONFIG_LINK_ESP_DISPATCH_PRIORITY)
#define LINK_ESP_DISPATCH_PRIORITY CONFIG_LINK_ESP_DISPATCH_PRIORITY
#else
#define LINK_ESP_DISPATCH_PRIORITY 1
#endif
#endif

#ifndef LINK_ESP_TASK_CORE_ID
#if defined(ESP_PLATFORM)
#define LINK_ESP_TASK_CORE_ID tskNO_AFFINITY
#else
#define LINK_ESP_TASK_CORE_ID 0
#endif
#endif

// Experiment-only session admission log (CI input link_sess_experiment); 0 on main.
#ifndef LINK_SESS_HOOK
#define LINK_SESS_HOOK 0
#endif

// IPv4 address as a host-order integer, 0 for IPv6.
#define LINK_ESP_V4(addr) ((addr).is_v4() ? (addr).to_v4().to_uint() : 0u)

extern "C" {
// Functional (CONFIG_LINK_ESP_SEND_HOOK).
void wifi_link_multicast_forward(const std::uint8_t* data,
                                 unsigned len,
                                 unsigned dport,
                                 unsigned dstip);
void wifi_link_send_backoff(void);

// Diagnostic (CONFIG_LINK_ESP_DIAG_HOOKS).
void wifi_link_rx_datagram(unsigned srcip,
                           unsigned srcport,
                           unsigned len,
                           const std::uint8_t* data);
void wifi_link_send_dst(unsigned dstip, unsigned port);
void wifi_link_send_note(unsigned kind, unsigned err);
void wifi_link_rx_note(unsigned kind, unsigned srcip, unsigned srcport);
void wifi_link_rx_fail(const char* what);
void wifi_link_msr_rx(unsigned mtype, unsigned len);
void wifi_link_msr_rx_port(unsigned localPort);
void wifi_link_msr_note(unsigned kind);
void wifi_link_msr_start(unsigned ip, unsigned port);
void wifi_link_msr_rtt(unsigned micros);
void wifi_link_msr_ping(unsigned len);
void wifi_link_msr_fail_pts(unsigned n);
void wifi_link_peer_mep_offlink(unsigned ip, unsigned port);
void wifi_link_ping_rx(unsigned srcip, unsigned srcport, unsigned mtype, unsigned len);
void wifi_link_pong_tx(unsigned ok, unsigned dstip, unsigned dstport);
void wifi_link_pong_fail(const char* what);
void wifi_link_sess_note(unsigned kind,
                         const std::uint8_t* sessionId,
                         const std::uint8_t* currentId,
                         long long detail);
}

extern volatile std::uint32_t g_link_scan_calls;
extern volatile std::uint32_t g_link_scan_last_ip;
extern volatile std::uint32_t g_link_scan_last_count;
extern volatile std::uint32_t g_link_gw_init_attempts;
extern volatile std::uint32_t g_link_gw_init_ok;
extern volatile std::uint32_t g_link_gw_init_fail;

#if LINK_ESP_DIAG
#define LINK_ESP_DIAG_CALL(...)                                                          \
  do                                                                                     \
  {                                                                                      \
    __VA_ARGS__;                                                                         \
  } while (0)
#else
#define LINK_ESP_DIAG_CALL(...)                                                          \
  do                                                                                     \
  {                                                                                      \
  } while (0)
#endif

#if LINK_ESP_SEND_HOOK
#define LINK_ESP_SEND_HOOK_CALL(...)                                                     \
  do                                                                                     \
  {                                                                                      \
    __VA_ARGS__;                                                                         \
  } while (0)
#else
#define LINK_ESP_SEND_HOOK_CALL(...)                                                     \
  do                                                                                     \
  {                                                                                      \
  } while (0)
#endif

#if LINK_SESS_HOOK
#define LINK_SESS_NOTE(kind, sid, cur, detail)                                           \
  wifi_link_sess_note((kind), (sid), (cur), (detail))
#else
#define LINK_SESS_NOTE(kind, sid, cur, detail) ((void)0)
#endif

// Pause between two attempts of one send_to().
inline void link_esp_send_backoff()
{
#if LINK_ESP_SEND_HOOK
  wifi_link_send_backoff();
#elif defined(ESP_PLATFORM)
  vTaskDelay(1);
#else
  std::this_thread::yield();
#endif
}

// A gateway that cannot be created leaves that interface silent; always say why.
inline void link_esp_log_gateway_failure(const char* addr, const char* what)
{
#if defined(ESP_PLATFORM)
  ESP_LOGE("LINK_GW", "gateway init failed on %s: %s", addr, what);
#else
  (void)addr;
  (void)what;
#endif
}
