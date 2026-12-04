#include "lsm6ds3.h"

#include <string.h>

enum {
    REG_WHO_AM_I = 0x0F,
    REG_FIFO_CTRL1 = 0x06,
    REG_FIFO_CTRL2 = 0x07,
    REG_FIFO_CTRL3 = 0x08,
    REG_FIFO_CTRL4 = 0x09,
    REG_FIFO_CTRL5 = 0x0A,
    REG_CTRL1_XL = 0x10,
    REG_CTRL2_G = 0x11,
    REG_CTRL3_C = 0x12,
    REG_CTRL4_C = 0x13,
    REG_CTRL6_C = 0x15,
    REG_FIFO_STATUS1 = 0x3A,
    REG_FIFO_STATUS2 = 0x3B,
    REG_FIFO_DATA = 0x3E,
};

#define WHO_AM_I_VALUE 0x69

/* Configuration values (see ST lsm6ds3_reg.h for the field encodings). */
#define CTRL1_XL_VAL 0x7B  /* ODR 833 Hz, FS +/-4 g, LPF1 50 Hz */
#define CTRL2_G_VAL 0x78   /* ODR 833 Hz, FS +/-500 dps */
#define CTRL3_C_VAL 0x44   /* IF_INC (auto-increment), BDU */
#define CTRL4_C_VAL 0x01   /* STOP_ON_FTH: stop storing at the threshold instead of overwriting */
#define FIFO_CTRL5_VAL 0x06 /* continuous mode, no batching ODR */
#define FIFO_DEPTH_WORDS 1536 /* 1536 words = 256 accel+gyro patterns = ~307 ms */

static uint8_t rd(lsm6ds3_t *imu, uint8_t reg)
{
    uint8_t v = 0;
    i2cb_read(imu->bus, imu->addr, reg, &v, 1);
    return v;
}

static bool wr(lsm6ds3_t *imu, uint8_t reg, uint8_t val)
{
    return i2cb_write(imu->bus, imu->addr, reg, &val, 1);
}

bool lsm6ds3_init(lsm6ds3_t *imu, i2c_bus_t *bus)
{
    memset(imu, 0, sizeof *imu);
    imu->bus = bus;

    const uint8_t candidates[2] = { 0x6A, 0x6B };
    for (int i = 0; i < 2 && !imu->ok; i++) {
        if (i2cb_probe(bus, candidates[i])) {
            imu->addr = candidates[i];
            if (rd(imu, REG_WHO_AM_I) == WHO_AM_I_VALUE) {
                imu->ok = true;
            }
        }
    }
    if (!imu->ok) {
        return false;
    }

    /* Soft reset, then wait for it to complete. */
    wr(imu, REG_CTRL3_C, 0x01);
    uint8_t v;
    int tries = 0;
    do {
        v = rd(imu, REG_CTRL3_C);
    } while ((v & 0x01) && ++tries < 20);

    bool ok = true;
    ok &= wr(imu, REG_CTRL3_C, CTRL3_C_VAL);
    ok &= wr(imu, REG_FIFO_CTRL1, FIFO_DEPTH_WORDS & 0xFF);
    ok &= wr(imu, REG_FIFO_CTRL2, (FIFO_DEPTH_WORDS >> 8) & 0x0F);
    ok &= wr(imu, REG_FIFO_CTRL3, 0x00); /* no decimation */
    ok &= wr(imu, REG_FIFO_CTRL4, 0x00);
    ok &= wr(imu, REG_CTRL6_C, 0x00);    /* high-performance mode */
    ok &= wr(imu, REG_CTRL4_C, CTRL4_C_VAL);
    ok &= wr(imu, REG_CTRL1_XL, CTRL1_XL_VAL);
    ok &= wr(imu, REG_CTRL2_G, CTRL2_G_VAL);
    ok &= wr(imu, REG_FIFO_CTRL5, FIFO_CTRL5_VAL);
    imu->ok = ok;
    return ok;
}

int lsm6ds3_read(lsm6ds3_t *imu, imu_raw_t *out, int max)
{
    if (!imu->ok) {
        return 0;
    }
    uint8_t st[2];
    if (!i2cb_read(imu->bus, imu->addr, REG_FIFO_STATUS1, st, 2)) {
        imu->n_errors++;
        return -1;
    }
    uint16_t words = (uint16_t)(st[0] | ((st[1] & 0x0F) << 8));
    if (words == 0) {
        return 0;
    }
    /* Each pattern is 6 words: gyro XYZ then accel XYZ. */
    int patterns = words / 6;
    uint8_t buf[6 * 2 * 8];
    int n = 0;
    if (patterns > max) {
        /* Too many to hand over: drop the oldest ones first. */
        imu->n_overrun++;
        int skip = patterns - max;
        patterns = max;
        while (skip > 0) {
            int chunk = skip > 8 ? 8 : skip;
            i2cb_read(imu->bus, imu->addr, REG_FIFO_DATA, buf, (size_t)chunk * 12);
            skip -= chunk;
        }
    }
    while (n < patterns) {
        int chunk = patterns - n;
        if (chunk > 8) {
            chunk = 8;
        }
        if (!i2cb_read(imu->bus, imu->addr, REG_FIFO_DATA, buf, (size_t)chunk * 12)) {
            imu->n_errors++;
            return n;
        }
        for (int k = 0; k < chunk; k++, n++) {
            const uint8_t *p = buf + k * 12;
            for (int a = 0; a < 3; a++) {
                out[n].gyro[a] = (int16_t)(p[a * 2] | (p[a * 2 + 1] << 8));
                out[n].accel[a] = (int16_t)(p[6 + a * 2] | (p[6 + a * 2 + 1] << 8));
            }
        }
    }
    imu->n_samples += (uint32_t)n;
    return n;
}
