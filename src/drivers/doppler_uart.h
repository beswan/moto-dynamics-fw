/*
 * doppler_uart.h - digital Doppler radar module that reports speed as text
 * over UART (see app/radar_parser.h for the accepted line formats).
 */
#ifndef MDF_DRIVERS_DOPPLER_UART_H
#define MDF_DRIVERS_DOPPLER_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/uart.h"

#include "../app/radar_parser.h"
#include "../app/speed_tracker.h"

typedef struct {
    uart_inst_t *uart;
    float unit_to_kmh;
    uint32_t timeout_ms;
    radar_parser_t parser;
    radar_meas_t pending;   /* newest line not yet consumed by the 10 Hz loop */
    bool has_pending;
    uint32_t n_bytes;
    uint32_t last_byte_ms;
    bool alive;
} doppler_uart_t;

void doppler_uart_init(doppler_uart_t *d, uart_inst_t *uart, uint tx_gpio, uint rx_gpio,
                       uint baud, float unit_to_kmh, uint32_t timeout_ms);

/* Call frequently (every ms); reads everything currently available. */
void doppler_uart_poll(doppler_uart_t *d, uint32_t now_ms);

/* Returns the pending measurement if it is fresh enough (and clears it). */
bool doppler_uart_take(doppler_uart_t *d, radar_meas_t *m, uint32_t now_ms);

#endif /* MDF_DRIVERS_DOPPLER_UART_H */
