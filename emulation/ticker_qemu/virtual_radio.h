#pragma once
#include <stdbool.h>

// Harness knobs (virtual_inputs.c drives them from UART0).
void virtual_radio_set_on(bool on);
void virtual_radio_set_loss(int percent);
void virtual_radio_set_gap(bool gap);
void virtual_radio_print_state(void);
void virtual_inputs_start(void);
