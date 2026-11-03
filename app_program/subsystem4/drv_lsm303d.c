/* LSM303D + DLHC/LIS3DH-compatible accelerometer driver for micro T-Kernel.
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

#define TIMEOUT_US 20000u
#define REG(offset) (I2C1_BASE + (offset))

static bool bus_ready;
static ImuDiagnostics diag;

const char *lsm303d_kind_name(uint8_t kind)
{
    static const char *names[] = {"NONE", "LSM303D", "DLHC/LIS3DH-compatible"};
    return kind <= IMU_DLHC_COMPAT ? names[kind] : "UNKNOWN";
}

const char *lsm303d_error_name(uint8_t error)
{
    static const char *names[] = {
        "OK", "NOT_PROBED", "RESET_TIMEOUT", "DISABLE_TIMEOUT", "TRANSFER_TIMEOUT",
        "ADDRESS_NACK", "DATA_NACK", "BUS_ABORT", "FIFO_ERROR", "SHORT_READ",
        "NO_SUPPORTED_ID", "CONFIG_READBACK_FAILED"
    };
    return error <= IMU_CONFIG_ERROR ? names[error] : "UNKNOWN";
}

void lsm303d_get_diagnostics(ImuDiagnostics *out)
{
    diag.pins = (in_w(GPIO_IN) >> 2) & 3u;
    *out = diag;
}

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
        if (expired(start)) {
            diag.error = IMU_RESET_TIMEOUT;
            return false;
        }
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
static bool transfer(uint8_t address, const uint8_t *tx, unsigned ntx,
                     uint8_t *rx, unsigned nrx)
{
    diag.error = IMU_OK;
    diag.abort_source = 0;
    if (!ntx || ntx + nrx > 16) {
        diag.error = IMU_FIFO_ERROR;
        return false;
    }
    if (!bus_ready && !configure_bus()) return false;
    uint32_t start = in_w(TIMER_TIMERAWL);
    out_w(REG(I2Cx_ENABLE), 0);
    while (in_w(REG(I2Cx_ENABLE_STATUS)) & 1u) {
        if (expired(start)) {
            diag.error = IMU_DISABLE_TIMEOUT;
            goto fail;
        }
    }
    (void)in_w(REG(I2Cx_CLR_INTR));
    out_w(REG(I2Cx_TAR), address);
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
        if (status & I2C_INT_TX_ABRT) {
            // Capture before reset clears the controller's reason register.
            diag.abort_source = in_w(REG(I2Cx_TX_ABRT_SOURCE));
            diag.error = (diag.abort_source & 1u) ? IMU_ADDRESS_NACK :
                         (diag.abort_source & 8u) ? IMU_DATA_NACK : IMU_BUS_ABORT;
            goto fail;
        }
        if (status & (I2C_INT_TX_OVER | I2C_INT_RX_OVER)) {
            diag.error = IMU_FIFO_ERROR;
            goto fail;
        }
        if (expired(start)) {
            diag.error = IMU_TRANSFER_TIMEOUT;
            goto fail;
        }
        if (status & I2C_INT_STOP_DET) break;
    }
    if (in_w(REG(I2Cx_RXFLR)) != nrx) {
        diag.error = IMU_SHORT_READ;
        goto fail;
    }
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
    return transfer(diag.address, bytes, 2, NULL, 0);
}

static bool verify_register(uint8_t reg, uint8_t expected)
{
    uint8_t value;
    if (!transfer(diag.address, &reg, 1, &value, 1)) return false;
    if (value == expected) return true;
    diag.error = IMU_CONFIG_ERROR;
    return false;
}

bool lsm303d_init(void)
{
    uint16_t attempts = diag.attempts + 1u;
    diag = (ImuDiagnostics){.attempts = attempts};
    for (unsigned i = 0; i < 4; ++i) diag.probe_error[i] = IMU_NOT_PROBED;
    if (!configure_bus()) return false;
    const uint8_t addresses[] = {0x1e, 0x1d, 0x19, 0x18};
    const uint8_t who_am_i = 0x0f;
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t identity = 0;
        bool ok = transfer(addresses[i], &who_am_i, 1, &identity, 1);
        diag.probe_error[i] = diag.error;
        if (!ok) continue;
        diag.probe_id[i] = identity;
        uint8_t kind = i < 2 && identity == 0x49 ? IMU_LSM303D :
                       i >= 2 && identity == 0x33 ? IMU_DLHC_COMPAT : IMU_NONE;
        if (!diag.kind && kind) {
            diag.kind = kind;
            diag.address = addresses[i];
        }
    }
    if (!diag.kind) {
        diag.error = IMU_NO_MATCH;
        return false;
    }
    /* Register 0x0f == 0x33 at 0x19 is ST's DLHC accelerometer ID;
     * compatible LIS3DH parts may also use 0x18. Never treat the DLHC
     * magnetometer at 0x1e as an LSM303D, or configure an unknown identity.
     * References: STMicroelectronics/stm32-lsm303dlhc and pololu/lsm303-arduino. */
    if (diag.kind == IMU_DLHC_COMPAT) {
        return write_register(0x20, 0x00) && // Stop before changing data format.
               write_register(0x21, 0x00) && // No high-pass filter: keep gravity.
               write_register(0x23, 0x88) && // BDU, little-endian, +/-2 g, 12-bit HR.
               write_register(0x24, 0x00) && // FIFO disabled.
               write_register(0x20, 0x47) && // 50 Hz, normal power, XYZ enabled.
               verify_register(0x20, 0x47) && verify_register(0x23, 0x88);
    }
    return write_register(0x1f, 0x00) && // FIFO disabled.
           write_register(0x21, 0x00) && // +/-2 g, self-test disabled.
           write_register(0x26, 0x02) && // Preserve gravity, magnetometer off.
           write_register(0x20, 0x5f) && // 50 Hz, XYZ, block data update.
           verify_register(0x20, 0x5f) && verify_register(0x21, 0x00);
}

bool lsm303d_read_acceleration(TerrainAccel *sample)
{
    const uint8_t reg = 0x28 | 0x80;
    uint8_t bytes[6];
    *sample = (TerrainAccel){.timestamp_ms = now_ms()};
    if (!diag.kind || !transfer(diag.address, &reg, 1, bytes, 6)) return false;
    float xyz[3];
    // DLHC HR: left-aligned 12-bit, 1 mg/count; D: 16-bit, 0.061 mg/count.
    float scale = diag.kind == IMU_DLHC_COMPAT ? 0.001f / 16.0f : 0.000061f;
    for (unsigned i = 0; i < 3; ++i) {
        int16_t raw = (int16_t)((uint16_t)bytes[2*i] | ((uint16_t)bytes[2*i+1] << 8));
        xyz[i] = raw * scale;
    }
    sample->x_g = xyz[0];
    sample->y_g = xyz[1];
    sample->z_g = xyz[2];
    sample->timestamp_ms = now_ms();
    sample->valid = true;
    return true;
}
