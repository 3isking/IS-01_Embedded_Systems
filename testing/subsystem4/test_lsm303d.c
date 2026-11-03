/* Real IMU driver against fake RP2040 registers; no board or Arm toolchain. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* Suppress hardware-only header bodies; use the real I2C register definitions. */
#define __TK_TKERNEL_H__
#define __SYS_SYSDEF_H__
#define __DEV_CONFIG_H__
#define DEVCNF_USE_IIC 0
#define TMCLK_MHz 125u
#define RESETS_RESET 0x4000c000u
#define RESETS_RESET_DONE (RESETS_RESET + 8u)
#define RESETS_RESET_I2C1 0x10u
#define TIMER_TIMERAWL 0x40054028u
#define GPIO_IN 0xd0000004u
#define GPIO_CTRL(n) (0x40014004u + (n) * 8u)
#define GPIO(n) (0x4001c004u + (n) * 4u)
#define GPIO_CTRL_FUNCSEL_I2C 3u
#define GPIO_IE (1u << 6)
#define GPIO_DRIVE_4MA (1u << 4)
#define GPIO_PUE (1u << 3)
#define GPIO_SHEMITT (1u << 1)
#include "../../device/i2c/sysdepend/rp2040/i2c_sysdep.h"

static uint8_t registers[128][128], present[128], rx[16];
static unsigned target, pointer, rx_count, rx_next, writes, pin_mux;
static uint32_t timer_us, interrupts, abort_reason, enabled;
static bool first_command, increment, reset_stuck, disable_stuck, short_read;
static bool ignore_ctrl4, data_nack;
static unsigned timeout_address;
static uint32_t pin_levels;
typedef struct { uint32_t lo, hi; } SYSTIM;
static void tk_get_otm(SYSTIM *now) { now->lo = timer_us / 1000; now->hi = 0; }

static uint32_t in_w(uint32_t address)
{
    if (address == TIMER_TIMERAWL) return timer_us += 100;
    if (address == RESETS_RESET_DONE) return reset_stuck ? 0 : RESETS_RESET_I2C1;
    if (address == GPIO_IN) return pin_levels;
    if (address == I2C1_BASE + I2Cx_ENABLE_STATUS) return disable_stuck ? 1 : enabled;
    if (address == I2C1_BASE + I2Cx_RAW_INTR_STAT) return interrupts;
    if (address == I2C1_BASE + I2Cx_TX_ABRT_SOURCE) return abort_reason;
    if (address == I2C1_BASE + I2Cx_RXFLR)
        return rx_count - rx_next - (short_read && rx_count > 1 ? 1 : 0);
    if (address == I2C1_BASE + I2Cx_DATA_CMD) {
        assert(rx_next < rx_count);
        return rx[rx_next++];
    }
    if (address == I2C1_BASE + I2Cx_CLR_INTR ||
        address == I2C1_BASE + I2Cx_CLR_STOP_DET) {
        interrupts = abort_reason = 0;
        return 0;
    }
    assert(!"Unexpected register read");
    return 0;
}

static void out_w(uint32_t address, uint32_t value)
{
    if (address == RESETS_RESET + 0x2000 || address == RESETS_RESET + 0x3000) {
        enabled = interrupts = abort_reason = 0;
        rx_count = rx_next = 0;
        return;
    }
    for (unsigned pin = 2; pin <= 3; ++pin) {
        if (address == GPIO_CTRL(pin)) {
            assert(value == GPIO_CTRL_FUNCSEL_I2C);
            pin_mux |= 1u << pin;
            return;
        }
        if (address == GPIO(pin)) return;
    }
    assert(address >= I2C1_BASE && address < I2C1_BASE + 0x100);
    unsigned offset = address - I2C1_BASE;
    if (offset == I2Cx_ENABLE) {
        enabled = value;
        if (value) { first_command = true; rx_count = rx_next = 0; }
    } else if (offset == I2Cx_TAR) {
        target = value;
        assert(target < 128);
    } else if (offset == I2Cx_DATA_CMD) {
        assert(enabled);
        if (target == timeout_address) return;
        if (!present[target]) {
            interrupts = I2C_INT_TX_ABRT;
            abort_reason = 1; // Address not acknowledged.
            return;
        }
        if (interrupts & I2C_INT_TX_ABRT) return;
        if (value & I2C_DATA_CMD_CMD_READ) {
            assert(!first_command && rx_count < sizeof(rx));
            rx[rx_count++] = registers[target][pointer];
            if (increment) ++pointer;
        } else if (first_command) {
            pointer = value & 0x7f;
            increment = (value & 0x80) != 0;
            first_command = false;
        } else {
            if (data_nack) {
                interrupts = I2C_INT_TX_ABRT;
                abort_reason = 8;
                return;
            }
            ++writes;
            if (!(ignore_ctrl4 && pointer == 0x23)) registers[target][pointer] = value & 0xff;
        }
        if (value & I2C_DATA_CMD_STOP) interrupts |= I2C_INT_STOP_DET;
    }
}

#include "../../app_program/subsystem4/drv_lsm303d.c"

static void reset_fake(void)
{
    memset(registers, 0, sizeof(registers));
    memset(present, 0, sizeof(present));
    writes = pin_mux = timer_us = interrupts = abort_reason = enabled = 0;
    rx_count = rx_next = 0;
    reset_stuck = disable_stuck = short_read = ignore_ctrl4 = data_nack = false;
    timeout_address = 0xff;
    pin_levels = (1u << 2) | (1u << 3);
    bus_ready = false;
    diag = (ImuDiagnostics){0};
}

static void device(unsigned address, uint8_t id)
{
    present[address] = true;
    registers[address][0x0f] = id;
}

static void axis(unsigned address, unsigned index, int16_t raw)
{
    registers[address][0x28 + index * 2] = (uint16_t)raw & 0xff;
    registers[address][0x29 + index * 2] = (uint16_t)raw >> 8;
}

int main(void)
{
    const unsigned addresses[] = {0x1e, 0x1d, 0x19, 0x18};
    for (unsigned i = 0; i < 4; ++i) {
        reset_fake();
        unsigned addr = addresses[i];
        bool dl = i >= 2;
        device(addr, dl ? 0x33 : 0x49);
        if (dl) device(0x1e, 0x3c); // Magnetometer must NOT be programmed as a D.
        assert(lsm303d_init());
        ImuDiagnostics d;
        lsm303d_get_diagnostics(&d);
        assert(d.kind == (dl ? IMU_DLHC_COMPAT : IMU_LSM303D));
        assert(d.address == addr && d.error == IMU_OK && d.pins == 3);
        assert(d.probe_id[i] == (dl ? 0x33 : 0x49));
        assert(d.probe_error[i] == IMU_OK && d.attempts == 1);
        assert(pin_mux == ((1u << 2) | (1u << 3)));
        assert(registers[addr][0x20] == (dl ? 0x47 : 0x5f));
        if (dl) {
            assert(registers[addr][0x23] == 0x88);
            assert(registers[addr][0x21] == 0); // Gravity retained, not high-pass.
            assert(registers[0x1e][0x20] == 0);
        }
        axis(addr, 0, dl ? -8000 : -8192);
        axis(addr, 1, 0);
        axis(addr, 2, dl ? 16000 : 16384);
        TerrainAccel a;
        assert(lsm303d_read_acceleration(&a) && a.valid);
        assert(fabsf(a.x_g + 0.5f) < 0.001f && a.y_g == 0);
        assert(fabsf(a.z_g - 1) < 0.001f);

        present[addr] = false; // Disconnect: no stale values may be marked valid.
        assert(!lsm303d_read_acceleration(&a) && !a.valid);
        lsm303d_get_diagnostics(&d);
        assert(d.error == IMU_ADDRESS_NACK && d.abort_source == 1);
        present[addr] = true;
        assert(lsm303d_init());
        assert(lsm303d_read_acceleration(&a) && a.valid);
    }

    reset_fake();
    assert(!lsm303d_init() && writes == 0);
    ImuDiagnostics d;
    lsm303d_get_diagnostics(&d);
    assert(d.kind == IMU_NONE && d.error == IMU_NO_MATCH);
    for (unsigned i = 0; i < 4; ++i) assert(d.probe_error[i] == IMU_ADDRESS_NACK);
    pin_levels = 1u << 3;
    lsm303d_get_diagnostics(&d);
    assert(d.pins == 2); // SDA held low is visible in serial diagnostics.

    reset_fake();
    device(0x1e, 0x3c);
    device(0x19, 0xab); // ACK is insufficient: reject unknown identities.
    assert(!lsm303d_init() && writes == 0);
    lsm303d_get_diagnostics(&d);
    assert(d.probe_id[0] == 0x3c && d.probe_id[2] == 0xab);
    assert(d.probe_error[0] == IMU_OK && d.probe_error[2] == IMU_OK);

    reset_fake();
    device(0x19, 0x33);
    ignore_ctrl4 = true;
    assert(!lsm303d_init());
    lsm303d_get_diagnostics(&d);
    assert(d.error == IMU_CONFIG_ERROR);

    reset_fake();
    device(0x19, 0x33);
    data_nack = true;
    assert(!lsm303d_init());
    lsm303d_get_diagnostics(&d);
    assert(d.error == IMU_DATA_NACK && d.abort_source == 8);

    reset_fake();
    device(0x1e, 0x49);
    assert(lsm303d_init());
    short_read = true;
    TerrainAccel a;
    assert(!lsm303d_read_acceleration(&a) && !a.valid);
    lsm303d_get_diagnostics(&d);
    assert(d.error == IMU_SHORT_READ);

    reset_fake();
    timeout_address = 0x1e;
    assert(!lsm303d_init());
    lsm303d_get_diagnostics(&d);
    assert(d.probe_error[0] == IMU_TRANSFER_TIMEOUT && writes == 0);
    assert(timer_us < 100000); // Missing STOP cannot hang indefinitely.

    reset_fake();
    reset_stuck = true;
    assert(!lsm303d_init());
    lsm303d_get_diagnostics(&d);
    assert(d.error == IMU_RESET_TIMEOUT && writes == 0);

    reset_fake();
    disable_stuck = true;
    assert(!lsm303d_init());
    lsm303d_get_diagnostics(&d);
    assert(d.probe_error[0] == IMU_DISABLE_TIMEOUT && writes == 0);
    puts("IMU driver tests passed (D/DLHC-compatible detection, scaling, diagnostics, faults/reconnect).");
}
