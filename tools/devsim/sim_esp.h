#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

extern int64_t  g_sim_now_us;
extern uint16_t g_sim_touch[10];
extern int      g_sim_adc[10];
struct SimByte { int64_t us; uint8_t byte; };
extern std::vector<SimByte> g_sim_uart;

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERROR_CHECK(x) do { (void)(x); } while (0)
inline const char* esp_err_to_name(esp_err_t) { return "err"; }

#define ESP_LOGE(tag, ...) do { (void)(tag); if (0) std::printf(__VA_ARGS__); } while (0)
#define ESP_LOGW(tag, ...) do { (void)(tag); if (0) std::printf(__VA_ARGS__); } while (0)
#define ESP_LOGI(tag, ...) do { (void)(tag); if (0) std::printf(__VA_ARGS__); } while (0)
#define ESP_LOGD(tag, ...) do { (void)(tag); if (0) std::printf(__VA_ARGS__); } while (0)
#define ESP_LOGV(tag, ...) do { (void)(tag); if (0) std::printf(__VA_ARGS__); } while (0)

#define IRAM_ATTR
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef void* TaskHandle_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) do { (void)(m); } while (0)
#define portEXIT_CRITICAL(m) do { (void)(m); } while (0)
enum eNotifyAction { eSetBits };
inline void vTaskDelay(TickType_t) {}
inline void vTaskDelete(void*) {}
inline BaseType_t xTaskCreate(void (*)(void*), const char*, uint32_t, void*, int, TaskHandle_t* out) { if (out) *out = (TaskHandle_t)1; return pdTRUE; }
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) { return 0; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline TaskHandle_t xTaskGetHandle(const char*) { return nullptr; }
inline uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 0; }
inline BaseType_t xTaskNotifyFromISR(TaskHandle_t, uint32_t, eNotifyAction, BaseType_t*) { return pdTRUE; }

typedef int gpio_num_t;
#define GPIO_NUM_13 13
#define GPIO_NUM_16 16
#define GPIO_NUM_17 17
#define GPIO_NUM_25 25
#define GPIO_MODE_OUTPUT 1
struct gpio_config_t { uint64_t pin_bit_mask; int mode; };
inline esp_err_t gpio_config(const gpio_config_t*) { return ESP_OK; }
inline esp_err_t gpio_set_level(int, int) { return ESP_OK; }

typedef int uart_port_t;
#define UART_NUM_2 2
#define UART_DATA_8_BITS 3
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 1
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_APB 1
#define UART_PIN_NO_CHANGE (-1)
struct uart_config_t { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, rx_flow_ctrl_thresh, source_clk; };
inline esp_err_t uart_param_config(int, const uart_config_t*) { return ESP_OK; }
inline esp_err_t uart_set_pin(int, int, int, int, int) { return ESP_OK; }
inline esp_err_t uart_driver_install(int, int, int, int, void*, int) { return ESP_OK; }
inline int uart_write_bytes(int, const void* data, size_t n) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < n; ++i) g_sim_uart.push_back({g_sim_now_us, p[i]});
    return static_cast<int>(n);
}

#define GPTIMER_CLK_SRC_APB 0
#define GPTIMER_COUNT_UP 0
typedef void* gptimer_handle_t;
struct gptimer_alarm_event_data_t {};
struct gptimer_config_t { int clk_src, direction; uint32_t resolution_hz; int intr_priority; struct { uint32_t intr_shared; } flags; };
struct gptimer_event_callbacks_t { bool (*on_alarm)(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*); };
struct gptimer_alarm_config_t { uint64_t alarm_count; uint64_t reload_count; struct { uint32_t auto_reload_on_alarm; } flags; };
inline esp_err_t gptimer_new_timer(const gptimer_config_t*, gptimer_handle_t*) { return ESP_OK; }
inline esp_err_t gptimer_register_event_callbacks(gptimer_handle_t, const gptimer_event_callbacks_t*, void*) { return ESP_OK; }
inline esp_err_t gptimer_set_raw_count(gptimer_handle_t, uint64_t) { return ESP_OK; }
inline esp_err_t gptimer_set_alarm_action(gptimer_handle_t, const gptimer_alarm_config_t*) { return ESP_OK; }
inline esp_err_t gptimer_enable(gptimer_handle_t) { return ESP_OK; }
inline esp_err_t gptimer_start(gptimer_handle_t) { return ESP_OK; }

struct SimTimer;
typedef SimTimer* esp_timer_handle_t;
struct esp_timer_create_args_t { void (*callback)(void*); void* arg; int dispatch_method; const char* name; };
struct SimTimer { void (*callback)(void*); void* arg; int64_t due; bool armed; };
extern std::vector<SimTimer*> g_sim_timers;
inline esp_err_t esp_timer_create(const esp_timer_create_args_t* a, esp_timer_handle_t* out) {
    static SimTimer pool[8];
    static int used = 0;
    SimTimer* t = &pool[used++];
    *t = {a->callback, a->arg, 0, false};
    g_sim_timers.push_back(t);
    *out = t;
    return ESP_OK;
}
inline esp_err_t esp_timer_stop(esp_timer_handle_t t) { t->armed = false; return ESP_OK; }
inline esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us) { t->armed = true; t->due = g_sim_now_us + (int64_t)us; return ESP_OK; }
inline int64_t esp_timer_get_time() { return g_sim_now_us; }

#define LEDC_HIGH_SPEED_MODE 0
#define LEDC_TIMER_10_BIT 10
#define LEDC_TIMER_0 0
#define LEDC_CHANNEL_0 0
#define LEDC_AUTO_CLK 0
#define LEDC_SLEEP_MODE_NO_ALIVE_NO_PD 0
struct ledc_timer_config_t { int speed_mode, duty_resolution, timer_num; uint32_t freq_hz; int clk_cfg; bool deconfigure; };
struct ledc_channel_config_t { int speed_mode, channel, timer_sel, gpio_num; uint32_t duty; int hpoint, sleep_mode; };
inline esp_err_t ledc_timer_config(const ledc_timer_config_t*) { return ESP_OK; }
inline esp_err_t ledc_channel_config(const ledc_channel_config_t*) { return ESP_OK; }
inline esp_err_t ledc_set_duty(int, int, uint32_t) { return ESP_OK; }
inline esp_err_t ledc_update_duty(int, int) { return ESP_OK; }

#define ADC_CHANNEL_0 0
#define ADC_CHANNEL_6 6
#define ADC_ATTEN_DB_12 3
#define ADC_BITWIDTH_DEFAULT 0
#define ADC_BITWIDTH_12 12
#define ADC_UNIT_1 1
#define ADC_RTC_CLK_SRC_DEFAULT 0
#define ADC_ULP_MODE_DISABLE 0
typedef int adc_channel_t;
typedef void* adc_oneshot_unit_handle_t;
struct adc_oneshot_unit_init_cfg_t { int unit_id, clk_src, ulp_mode; };
struct adc_oneshot_chan_cfg_t { int atten, bitwidth; };
inline esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t*, adc_oneshot_unit_handle_t* h) { *h = (void*)1; return ESP_OK; }
inline esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t, adc_channel_t, const adc_oneshot_chan_cfg_t*) { return ESP_OK; }
inline esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t c, int* v) { *v = g_sim_adc[c]; return ESP_OK; }

typedef int touch_pad_t;
#define TOUCH_PAD_NUM0 0
#define TOUCH_PAD_NUM5 5
#define TOUCH_PAD_NUM6 6
#define TOUCH_PAD_NUM7 7
#define TOUCH_HVOLT_2V7 0
#define TOUCH_LVOLT_0V5 0
#define TOUCH_HVOLT_ATTEN_1V 0
#define TOUCH_FSM_MODE_TIMER 0
#define TOUCH_PAD_SLOPE_7 7
#define TOUCH_PAD_TIE_OPT_HIGH 1
inline esp_err_t touch_pad_init() { return ESP_OK; }
inline esp_err_t touch_pad_set_voltage(int, int, int) { return ESP_OK; }
inline esp_err_t touch_pad_filter_start(int) { return ESP_OK; }
inline esp_err_t touch_pad_set_fsm_mode(int) { return ESP_OK; }
inline esp_err_t touch_pad_config(touch_pad_t, int) { return ESP_OK; }
inline esp_err_t touch_pad_set_cnt_mode(touch_pad_t, int, int) { return ESP_OK; }
inline esp_err_t touch_pad_read_filtered(touch_pad_t p, uint16_t* v) { *v = g_sim_touch[p]; return ESP_OK; }

struct esp_netif_t {};
struct esp_netif_ip_info_t { struct { uint32_t addr; } ip; };
inline esp_netif_t* esp_netif_next_unsafe(esp_netif_t*) { return nullptr; }
inline esp_err_t esp_netif_get_ip_info(esp_netif_t*, esp_netif_ip_info_t*) { return ESP_ERR_INVALID_ARG; }

#define MALLOC_CAP_8BIT 1
inline size_t heap_caps_get_largest_free_block(int) { return 0; }
inline uint32_t esp_get_free_heap_size() { return 0; }
inline uint32_t esp_get_minimum_free_heap_size() { return 0; }
