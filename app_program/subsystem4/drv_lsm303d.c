/* LSM303D port of blink/lsm303d.c for micro T-Kernel.
 * Short, bounded polled transfers; interrupts remain enabled. Only terrain_task
 * may call this driver. The kernel's generic I2C driver must remain disabled.
 */
#include "drv_lsm303d.h"
#include <tk/tkernel.h>
#include <sys/sysdef.h>
#include <config_device.h>
/* Reuse register definitions only, not the kernel driver's state or functions. */
#include "../../device/i2c/sysdepend/rp2040/i2c_sysdep.h"

#if DEVCNF_USE_IIC
#error "Subsystem 4 owns I2C1; do not also enable the kernel I2C driver"
#endif

#define ADDRESS 0x1eu
#define TIMEOUT_US 20000u
#define REG(offset) (I2C1_BASE + (offset))

static bool bus_ready;

static uint32_t now_ms(void)
{
    SYSTIM now;
    tk_get_otm(&now);
    return now.lo;
}

static bool expired(uint32_t start)
{
    return (uint32_t)(in_w(TIMER_TIMERAWL) - start) >= TIMEOUT_US;
}

static void reset_bus(void)
{
    /* RP2040 atomic SET alias: don't race another core resetting its device. */
    out_w(RESETS_RESET + 0x2000, RESETS_RESET_I2C1);
    bus_ready = false;
}

static bool configure_bus(void)
{
    reset_bus();
    out_w(RESETS_RESET + 0x3000, RESETS_RESET_I2C1); /* atomic CLEAR */
    uint32_t start = in_w(TIMER_TIMERAWL);
    while (!(in_w(RESETS_RESET_DONE) & RESETS_RESET_I2C1)) {
        if (expired(start)) return false;
    }
    for (unsigned pin = 2; pin <= 3; ++pin) {
        out_w(GPIO_CTRL(pin), GPIO_CTRL_FUNCSEL_I2C);
        out_w(GPIO(pin), GPIO_IE | GPIO_DRIVE_4MA | GPIO_PUE | GPIO_SHEMITT);
    }
    out_w(REG(I2Cx_ENABLE), 0);
    out_w(REG(I2Cx_CON), I2C_CON_MASTER_MODE | I2C_CON_SLAVE_DISABLE |
                         I2C_CON_RESTART_EN | I2C_CON_TX_EMPTY_CTRL |
                         I2C_CON_SPEED_FAST);
    /* Same 100 kHz timing calculation as Pico SDK hardware_i2c, clk_sys=125 MHz. */
    unsigned period = TMCLK_MHz * 1000000u / 100000u;
    unsigned low = period * 3 / 5;
    out_w(REG(I2Cx_FS_SCL_HCNT), period - low);
    out_w(REG(I2Cx_FS_SCL_LCNT), low);
    out_w(REG(I2Cx_FS_SPKLEN), low / 16);
    out_w(REG(I2Cx_SDA_HOLD), (TMCLK_MHz * 3u) / 10u + 1u);
    out_w(REG(I2Cx_INTR_MASK), 0); /* no IRQ handler; task polls raw status */
    out_w(REG(I2Cx_RX_TL), 0);
    out_w(REG(I2Cx_TX_TL), 0);
    bus_ready = true;
    return true;
}

/* All commands fit the 16-entry FIFO. A read uses a repeated START on the
 * first read command and STOP on the last, without disabling I2C in between.
 * A complete STOP (not just an empty TX FIFO) is required for success. */
static bool transfer(const uint8_t *tx, unsigned ntx, uint8_t *rx, unsigned nrx)
{
    if (!bus_ready || !ntx || ntx + nrx > 16) return false;
    uint32_t start = in_w(TIMER_TIMERAWL);
    out_w(REG(I2Cx_ENABLE), 0);
    while (in_w(REG(I2Cx_ENABLE_STATUS)) & 1u) {
        if (expired(start)) goto fail;
    }
    (void)in_w(REG(I2Cx_CLR_INTR));
    out_w(REG(I2Cx_TAR), ADDRESS);
    out_w(REG(I2Cx_ENABLE), 1);
    for (unsigned i = 0; i < ntx; ++i) {
        unsigned cmd = tx[i];
        if (i + 1 == ntx && !nrx) cmd |= I2C_DATA_CMD_STOP;
        out_w(REG(I2Cx_DATA_CMD), cmd);
    }
    for (unsigned i = 0; i < nrx; ++i) {
        unsigned cmd = I2C_DATA_CMD_CMD_READ;
        if (!i) cmd |= I2C_DATA_CMD_RESTART;
        if (i + 1 == nrx) cmd |= I2C_DATA_CMD_STOP;
        out_w(REG(I2Cx_DATA_CMD), cmd);
    }
    for (;;) {
        unsigned status = in_w(REG(I2Cx_RAW_INTR_STAT));
        if (status & (I2C_INT_TX_ABRT | I2C_INT_TX_OVER | I2C_INT_RX_OVER)) goto fail;
        if (expired(start)) goto fail;
        if (status & I2C_INT_STOP_DET) break;
    }
    if (in_w(REG(I2Cx_RXFLR)) != nrx) goto fail;
    for (unsigned i = 0; i < nrx; ++i) rx[i] = in_w(REG(I2Cx_DATA_CMD));
    (void)in_w(REG(I2Cx_CLR_STOP_DET));
    out_w(REG(I2Cx_ENABLE), 0);
    return true;
fail:
    reset_bus(); /* discard incomplete transfers; caller retries init in 1 s */
    return false;
}

static bool write_register(uint8_t reg, uint8_t value)
{
    const uint8_t bytes[] = {reg, value};
    return transfer(bytes, 2, NULL, 0);
}

bool lsm303d_init(void)
{
    if (!configure_bus()) return false;
    /* Do not program an LSM303DLHC magnetometer at the same 0x1e address.
     * The report names DLHC; the supplied application targets LSM303D. */
    const uint8_t who_am_i = 0x0f;
    uint8_t identity;
    if (!transfer(&who_am_i, 1, &identity, 1) || identity != 0x49) return false;
    return write_register(0x1f, 0x00) && /* FIFO disabled */
           write_register(0x21, 0x00) && /* +/-2 g, self-test disabled */
           write_register(0x26, 0x02) && /* preserve gravity, magnetometer off */
           write_register(0x20, 0x5f);   /* 50 Hz, XYZ, block data update */
}

bool lsm303d_read_acceleration(TerrainAccel *sample)
{
    const uint8_t reg = 0x28 | 0x80;
    uint8_t bytes[6];
    *sample = (TerrainAccel){.timestamp_ms = now_ms()};
    if (!transfer(&reg, 1, bytes, 6)) return false;
    float xyz[3];
    for (unsigned i = 0; i < 3; ++i) {
        int16_t raw = (int16_t)((uint16_t)bytes[2*i] | ((uint16_t)bytes[2*i+1] << 8));
        xyz[i] = raw * 0.000061f;
    }
    sample->x_g = xyz[0];
    sample->y_g = xyz[1];
    sample->z_g = xyz[2];
    sample->timestamp_ms = now_ms();
    sample->valid = true;
    return true;
}
