// Emulation only: touch pads and pots that the harness sets over UART0, and a stats report
// (heap, per-task stack high-water marks). QEMU has neither peripheral.
//
//   t <mask>      touched pads (bit 0 = pad 1, 1 = ARP, 2 = REV, 3 = FILT)
//   p <pot> <raw> pot 0/1, raw ADC 0..4095
//   r <0|1>       radio off / on
//   l <percent>   frame loss
//   g <0|1>       the SoftAP multicast gap
//   s             print stats
//   x             esp_restart()
#include "hal/wdt_hal.h"
#include "soc/timer_group_struct.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gptimer.h"
#include "driver/touch_pad.h"
#include "esp_attr.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "virtual_radio.h"

#define TOUCHED_VALUE 100
#define IDLE_VALUE 1500

static volatile unsigned s_touch_mask;
static volatile int s_pot_raw[2] = {2048, 2048};

esp_err_t __wrap_touch_pad_init(void) { return ESP_OK; }
esp_err_t __wrap_touch_pad_set_voltage(touch_high_volt_t h, touch_low_volt_t l, touch_volt_atten_t a) { return ESP_OK; }
esp_err_t __wrap_touch_pad_filter_start(uint32_t period_ms) { return ESP_OK; }
esp_err_t __wrap_touch_pad_set_fsm_mode(touch_fsm_mode_t mode) { return ESP_OK; }
esp_err_t __wrap_touch_pad_config(touch_pad_t pad, uint16_t threshold) { return ESP_OK; }
esp_err_t __wrap_touch_pad_set_cnt_mode(touch_pad_t pad, touch_cnt_slope_t slope, touch_tie_opt_t opt) { return ESP_OK; }

esp_err_t __wrap_touch_pad_read_filtered(touch_pad_t pad, uint16_t* value) {
    int bit = pad == TOUCH_PAD_NUM0 ? 0 : pad == TOUCH_PAD_NUM5 ? 1 : pad == TOUCH_PAD_NUM6 ? 2 : 3;
    *value = (s_touch_mask >> bit) & 1 ? TOUCHED_VALUE : IDLE_VALUE;
    return ESP_OK;
}

esp_err_t __wrap_adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* cfg, adc_oneshot_unit_handle_t* unit) {
    static int dummy;
    *unit = (adc_oneshot_unit_handle_t)&dummy;
    return ESP_OK;
}

esp_err_t __wrap_adc_oneshot_config_channel(adc_oneshot_unit_handle_t unit, adc_channel_t channel,
                                            const adc_oneshot_chan_cfg_t* cfg) {
    return ESP_OK;
}

esp_err_t __wrap_adc_oneshot_read(adc_oneshot_unit_handle_t unit, adc_channel_t channel, int* out) {
    *out = s_pot_raw[channel == ADC_CHANNEL_6 ? 0 : 1];
    return ESP_OK;
}

// QEMU's timer group raises an auto-reload alarm only once, so the application's periodic
// gptimer (the 4 kHz Link tick) is driven by an esp_timer in ISR dispatch instead.
static volatile uint32_t s_ticks, s_wakes;

// The tick task calls midi_bulk_pump() once per wake and the pacer counts calls, assuming
// one wake per 250 us tick. The emulated CPU is much slower than the chip and coalesces
// ticks, which would stall the paced MIDI queue; make up the missed calls.
void __real__Z14midi_bulk_pumpv(void);
void __wrap__Z14midi_bulk_pumpv(void) {
    static uint32_t pumped;
    s_wakes++;
    uint32_t due = s_ticks - pumped;
    if (due > 256) due = 256;
    pumped = s_ticks;
    do {
        __real__Z14midi_bulk_pumpv();
    } while (due-- > 1);
}

static gptimer_alarm_cb_t s_tick_cb;
static void* s_tick_arg;
static uint64_t s_tick_period_us;

static esp_timer_handle_t s_periodic;

static void IRAM_ATTR tick(void* unused) {
    s_ticks++;
    const gptimer_alarm_event_data_t event = {0};
    if (s_tick_cb(NULL, &event, s_tick_arg)) esp_timer_isr_dispatch_need_yield();
}

esp_err_t __wrap_gptimer_register_event_callbacks(gptimer_handle_t timer, const gptimer_event_callbacks_t* cbs, void* user) {
    s_tick_cb = cbs->on_alarm;
    s_tick_arg = user;
    return ESP_OK;
}

esp_err_t __wrap_gptimer_set_alarm_action(gptimer_handle_t timer, const gptimer_alarm_config_t* config) {
    s_tick_period_us = config->alarm_count;  // the application runs this timer at 1 MHz
    return ESP_OK;
}

esp_err_t __wrap_gptimer_start(gptimer_handle_t timer) {
    const esp_timer_create_args_t args = {.callback = tick, .dispatch_method = ESP_TIMER_ISR, .name = "vtick"};
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_periodic));
    return esp_timer_start_periodic(s_periodic, s_tick_period_us);
}

static void print_stats(void) {
    printf("QTICK %u %u\n", (unsigned)s_ticks, (unsigned)s_wakes);
    printf("QSTAT up_ms=%lld heap=%u min=%u blk=%u tasks=%u\n", (long long)(esp_timer_get_time() / 1000),
           (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), (unsigned)uxTaskGetNumberOfTasks());
    static TaskStatus_t tasks[40];
    const UBaseType_t n = uxTaskGetSystemState(tasks, 40, NULL);
    for (UBaseType_t i = 0; i < n; i++)
        printf("QTASK %s free=%u prio=%u\n", tasks[i].pcTaskName,
               (unsigned)tasks[i].usStackHighWaterMark, (unsigned)tasks[i].uxCurrentPriority);
    virtual_radio_print_state();
    printf("QSTAT end\n");
}

static void command(const char* line) {
    switch (line[0]) {
    case 't': s_touch_mask = (unsigned)strtoul(line + 1, NULL, 0); break;
    case 'p': {
        int pot = 0, raw = 0;
        if (sscanf(line + 1, "%d %d", &pot, &raw) == 2 && pot >= 0 && pot < 2) s_pot_raw[pot] = raw;
        break;
    }
    case 'r': virtual_radio_set_on(atoi(line + 1) != 0); break;
    case 'l': virtual_radio_set_loss(atoi(line + 1)); break;
    case 'g': virtual_radio_set_gap(atoi(line + 1) != 0); break;
    case 's': print_stats(); break;
    default: break;
    }
}

static void control_task(void* arg) {
    char line[48];
    size_t len = 0;
    for (;;) {
        char c;
        if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (c == '\n') {
            line[len] = 0;
            command(line);
            len = 0;
        } else if (len < sizeof line - 1) {
            line[len++] = c;
        }
    }
}

void virtual_inputs_start(void) {
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(UART_NUM_0, 1));  // QEMU has no RX timeout IRQ
    xTaskCreate(control_task, "vinputs", 3072, NULL, 3, NULL);
}

// A slow emulated boot can latch the MWDT0 interrupt, which QEMU then raises inside
// esp_task_wdt_init() before the handler has its state.
__attribute__((constructor(102))) static void qemu_quiet_timer_group_watchdog(void) {
    wdt_hal_context_t wdt = {.inst = WDT_MWDT0, .mwdt_dev = &TIMERG0};
    wdt_hal_write_protect_disable(&wdt);
    wdt_hal_disable(&wdt);
    wdt_hal_handle_intr(&wdt);
    wdt_hal_write_protect_enable(&wdt);
}

// Silicon leaves CP0 (the FPU) enabled when C++ constructors run (BassEngine's computes
// floats); QEMU resets CPENABLE to 0, so enable it before any constructor.
__attribute__((constructor(101))) static void qemu_enable_fpu_for_constructors(void) {
    uint32_t cpenable = 1;
    __asm__ volatile("wsr %0, cpenable\n rsync" :: "a"(cpenable));
}
