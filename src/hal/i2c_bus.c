#include "i2c_bus.h"

#include "hardware/gpio.h"
#include "pico/time.h"

#define I2CB_TIMEOUT_US 5000
#define I2CB_MAX_CONSECUTIVE 5

void i2cb_init(i2c_bus_t *b, i2c_inst_t *inst, uint sda_gpio, uint scl_gpio, uint baud)
{
    b->inst = inst;
    b->sda_gpio = sda_gpio;
    b->scl_gpio = scl_gpio;
    b->baud = baud;
    i2c_init(inst, baud);
    gpio_set_function(sda_gpio, GPIO_FUNC_I2C);
    gpio_set_function(scl_gpio, GPIO_FUNC_I2C);
    /* Weak pull-ups as a fallback; the XIAO RP2350 has none on D4/D5.
     * Modules with their own pull-ups simply override these. */
    gpio_pull_up(sda_gpio);
    gpio_pull_up(scl_gpio);
    gpio_set_drive_strength(sda_gpio, GPIO_DRIVE_STRENGTH_8MA);
    gpio_set_drive_strength(scl_gpio, GPIO_DRIVE_STRENGTH_8MA);
    b->broken = false;
    b->consecutive_fail = 0;
}

/* Nine clock pulses with SDA released clear a slave stuck mid-transaction. */
void i2cb_recover(i2c_bus_t *b)
{
    const uint sda = b->sda_gpio, scl = b->scl_gpio;
    gpio_set_function(sda, GPIO_FUNC_SIO);
    gpio_set_function(scl, GPIO_FUNC_SIO);
    gpio_set_dir(sda, GPIO_IN);
    gpio_pull_up(sda);
    gpio_set_dir(scl, GPIO_OUT);
    gpio_put(scl, 1);
    for (int i = 0; i < 9; i++) {
        if (gpio_get(sda)) {
            break;
        }
        gpio_put(scl, 0);
        busy_wait_us(5);
        gpio_put(scl, 1);
        busy_wait_us(5);
    }
    /* STOP condition */
    gpio_set_dir(sda, GPIO_OUT);
    gpio_put(sda, 0);
    busy_wait_us(5);
    gpio_put(sda, 1);
    busy_wait_us(5);
    gpio_set_dir(sda, GPIO_IN);
    gpio_disable_pulls(sda);
    i2c_deinit(b->inst);
    i2c_init(b->inst, b->baud);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    b->n_recovers++;
}

static bool attempt(i2c_bus_t *b, uint8_t addr, const uint8_t *w, size_t wl, uint8_t *r, size_t rl, bool nostop)
{
    bool ok = true;
    if (wl) {
        ok = i2c_write_timeout_us(b->inst, addr, w, wl, nostop, I2CB_TIMEOUT_US) == (int)wl;
    }
    if (ok && rl) {
        ok = i2c_read_timeout_us(b->inst, addr, r, rl, false, I2CB_TIMEOUT_US) == (int)rl;
    }
    if (!ok) {
        b->n_errors++;
        b->consecutive_fail++;
        i2cb_recover(b);
        /* One retry after recovery. */
        ok = true;
        if (wl) {
            ok = i2c_write_timeout_us(b->inst, addr, w, wl, nostop, I2CB_TIMEOUT_US) == (int)wl;
        }
        if (ok && rl) {
            ok = i2c_read_timeout_us(b->inst, addr, r, rl, false, I2CB_TIMEOUT_US) == (int)rl;
        }
        if (!ok) {
            b->consecutive_fail++;
        } else {
            b->consecutive_fail = 0;
        }
    } else {
        b->consecutive_fail = 0;
    }
    if (b->consecutive_fail > I2CB_MAX_CONSECUTIVE) {
        b->broken = true;
    } else if (b->consecutive_fail == 0) {
        b->broken = false;
    }
    return ok;
}

bool i2cb_write(i2c_bus_t *b, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[64];
    if (len > sizeof buf - 1) {
        return false;
    }
    buf[0] = reg;
    for (size_t i = 0; i < len; i++) {
        buf[1 + i] = data[i];
    }
    return attempt(b, addr, buf, len + 1, NULL, 0, false);
}

bool i2cb_read(i2c_bus_t *b, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    return attempt(b, addr, &reg, 1, buf, len, true);
}

bool i2cb_write_raw(i2c_bus_t *b, uint8_t addr, const uint8_t *data, size_t len)
{
    return attempt(b, addr, data, len, NULL, 0, false);
}

bool i2cb_probe(i2c_bus_t *b, uint8_t addr)
{
    const uint8_t probe = 0;
    const int rc = i2c_write_timeout_us(b->inst, addr, &probe, 1, false, I2CB_TIMEOUT_US);
    if (rc < 0) {
        i2cb_recover(b);
        return false;
    }
    return true;
}
