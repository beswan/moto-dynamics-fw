#include "doppler_uart.h"

#include <string.h>

#include "hardware/gpio.h"

void doppler_uart_init(doppler_uart_t *d, uart_inst_t *uart, uint tx_gpio, uint rx_gpio,
                       uint baud, float unit_to_kmh, uint32_t timeout_ms)
{
    memset(d, 0, sizeof *d);
    d->uart = uart;
    d->unit_to_kmh = unit_to_kmh;
    d->timeout_ms = timeout_ms;
    radar_parser_reset(&d->parser);
    uart_init(uart, baud);
    uart_set_format(uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(uart, true);
    gpio_set_function(tx_gpio, GPIO_FUNC_UART);
    gpio_set_function(rx_gpio, GPIO_FUNC_UART);
    gpio_pull_up(rx_gpio);
}

void doppler_uart_poll(doppler_uart_t *d, uint32_t now_ms)
{
    while (uart_is_readable(d->uart)) {
        const char c = (char)uart_getc(d->uart);
        d->n_bytes++;
        d->last_byte_ms = now_ms;
        float kmh;
        if (radar_parser_feed(&d->parser, c, d->unit_to_kmh, &kmh)) {
            d->pending.speed_kmh = kmh;
            d->pending.valid = true;
            d->pending.snr_db = 0.0f;
            d->pending.t_ms = now_ms;
            d->has_pending = true;
        }
    }
}

bool doppler_uart_take(doppler_uart_t *d, radar_meas_t *m, uint32_t now_ms)
{
    d->alive = (now_ms - d->last_byte_ms) < 1000;
    if (!d->has_pending) {
        return false;
    }
    d->has_pending = false;
    if (now_ms - d->pending.t_ms > d->timeout_ms) {
        return false;
    }
    *m = d->pending;
    return true;
}
