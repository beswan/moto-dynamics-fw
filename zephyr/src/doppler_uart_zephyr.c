/*
 * doppler_uart_zephyr.c - digital Doppler radar over UART, Zephyr backend.
 *
 * Semantics mirror src/drivers/doppler_uart.c (Pico SDK): bytes are fed to
 * the (portable) line parser as soon as they arrive and the newest complete
 * line is handed to the 10 Hz loop while it is fresh. Here the bytes are
 * captured by the interrupt-driven Zephyr UART API into a ring buffer;
 * doppler_uart_poll() (called at 1 kHz from the control thread) drains that
 * ring and timestamps the traffic.
 */
#include "drivers/doppler_uart.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>

#define UART_RING_SIZE 128 /* power of two */

static uint8_t uart_ring[UART_RING_SIZE];
static volatile uint32_t ring_head; /* written from the ISR */
static uint32_t ring_tail;          /* drained from the control thread */

static void uart_rx_isr(const struct device *dev, void *user_data)
{
    ARG_UNUSED(user_data);
    uart_irq_update(dev);

    if (!uart_irq_rx_ready(dev)) {
        return;
    }
    uint8_t chunk[32];
    const int n = uart_fifo_read(dev, chunk, sizeof chunk);
    for (int i = 0; i < n; i++) {
        const uint32_t next = (ring_head + 1) & (UART_RING_SIZE - 1);
        if (next != ring_tail) {
            uart_ring[ring_head] = chunk[i];
            ring_head = next;
        }
        /* overflow bytes are dropped; radar lines repeat continuously */
    }
}

void doppler_uart_init(doppler_uart_t *d, uart_inst_t *uart, uint tx_gpio, uint rx_gpio,
                       uint baud, float unit_to_kmh, uint32_t timeout_ms)
{
    memset(d, 0, sizeof *d);
    d->uart = uart;
    d->unit_to_kmh = unit_to_kmh;
    d->timeout_ms = timeout_ms;
    radar_parser_reset(&d->parser);
    (void)tx_gpio; /* muxing comes from the devicetree (uart0 on D6/D7) */
    (void)rx_gpio;
    (void)baud;    /* set by the devicetree current-speed property */

    ring_head = 0;
    ring_tail = 0;

    uart_irq_callback_user_data_set(uart, uart_rx_isr, d);
    uart_irq_rx_enable(uart);
}

void doppler_uart_poll(doppler_uart_t *d, uint32_t now_ms)
{
    if (ring_tail != ring_head) {
        d->last_byte_ms = now_ms;
    }
    while (ring_tail != ring_head) {
        const char c = (char)uart_ring[ring_tail];
        ring_tail = (ring_tail + 1) & (UART_RING_SIZE - 1);
        d->n_bytes++;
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
