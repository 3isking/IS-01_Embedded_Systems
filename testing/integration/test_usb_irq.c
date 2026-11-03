/* Real USB SDK shim AND real ARMv6-M BSP priority setter, fake word-only
 * NVIC MMIO. The former byte-array stub hid the hardware access-width bug. */
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <tk/tkernel.h>
#include <hardware/structs/timer.h>
static uint32_t nvic_enable, nvic_clear, nvic_priority_words[8];
static UW masked;
static unsigned priority_writes;
#define NVIC_ISER0 nvic_enable
#define NVIC_ICER0 nvic_clear
#define NVIC_IPR_WORD(num) nvic_priority_words[(num) / 4u]
#define NVIC_IPR(offset) (0xe000e400u + (offset))
#define NVIC_ISER(irq) (0xe000e100u + ((irq) / 32u) * 4u)
#define INTPRI_GROUP(pri, subpri) (((UW)(pri) << 6) | (subpri))
#define DI(saved) ((saved) = disint())
#define EI(saved) set_primask(saved)
static UW get_primask(void) { return masked; }
static void set_primask(UW value) { masked = value; }
UW in_w(UW address)
{
    assert((address & 3u) == 0); /* byte offsets must never reach PPB access */
    if (address >= NVIC_IPR(0) && address < NVIC_IPR(32))
        return nvic_priority_words[(address - NVIC_IPR(0)) / 4u];
    assert(address == NVIC_ISER(0));
    return nvic_enable;
}
static void out_w(UW address, UW value)
{
    assert(masked == 1 && (address & 3u) == 0);
    if (address >= NVIC_IPR(0) && address < NVIC_IPR(32)) {
        ++priority_writes;
        /* Hardware implements only bits 7:6 in each packed priority field. */
        nvic_priority_words[(address - NVIC_IPR(0)) / 4u] = value & 0xc0c0c0c0u;
    } else {
        assert(address == NVIC_ISER(0));
        nvic_enable |= value;
    }
}
#define CPU_CORE_ARMV6M 1
#define __LIBTK_INT_ARMV6M_H__ /* inline disable/check helpers are not used here */
#include "../../lib/libtk/sysdepend/cpu/core/armv6m/int_armv6m.c"

timer_hw_t host_timer;
#include "../../lib/libtm/sysdepend/pico_rp2040/usb/usb_sdk_compat.c"
static mtk_dint_t registered;
static unsigned wakeups, handlers;
int32_t tk_def_int(uint32_t irq, const mtk_dint_t *definition)
{
    assert(irq == USBCTRL_IRQ);
    if (definition) registered = *definition;
    return 0;
}
int32_t tk_wup_tsk(int32_t id)
{
    assert(id == 12);
    ++wakeups;
    host_timer.timerawl += 3;
    return 0;
}
static void fake_handler(void)
{
    ++handlers;
    host_timer.timerawl += 50;
}
int main(void)
{
    /* Every packed byte lane/bank/priority, preserving neighbouring fields
     * and the caller's interrupt mask. These calls execute the real BSP. */
    for (unsigned irq = 0; irq < 32; ++irq)
        for (unsigned level = 0; level < 4; ++level) {
            for (unsigned i = 0; i < 8; ++i) nvic_priority_words[i] = 0x8040c000u;
            UW shift = (irq % 4u) * 8u;
            UW expected = (0x8040c000u & ~(0xffu << shift)) | (level << (shift + 6u));
            masked = irq & 1u;
            EnableInt_nvic(irq, (INT)level);
            assert(masked == (irq & 1u));
            assert(nvic_priority_words[irq / 4u] == expected);
            assert(nvic_enable & (1u << irq));
            for (unsigned i = 0; i < 8; ++i)
                if (i != irq / 4u) assert(nvic_priority_words[i] == 0x8040c000u);
        }
    assert(priority_writes == 128);
    masked = 0;
    nvic_enable = 0;
    for (unsigned i = 0; i < 8; ++i) nvic_priority_words[i] = 0;
    EnableInt_nvic(13, 2);
    assert(nvic_priority_words[3] == 0x00008000u); /* GPIO priority really 2 */
    irq_add_shared_handler(USBCTRL_IRQ, fake_handler, 0);
    assert(registered.intatr == MTK_TA_HLNG && registered.inthdr == (mtk_fp_t)usb_irq_dispatch);
    assert(tm_usb_def_int_ercd == 0);
    irq_set_enabled(USBCTRL_IRQ, true);
    assert(nvic_enable & (1u << USBCTRL_IRQ));
    assert(nvic_priority_words[USBCTRL_IRQ / 4u] == 0x0000c000u);
    assert(tm_usb_irq_priority == 3 && tm_usb_nvic_enabled == 1 && !masked);
    assert(nvic_priority_words[3] == 0x00008000u); /* USB does not alter GPIO */
    nvic_enable = 0; /* emulate ISER after a write-one-to-clear */
    irq_set_enabled(USBCTRL_IRQ, false);
    assert(nvic_clear == (1u << USBCTRL_IRQ) && tm_usb_nvic_enabled == 0);
    nvic_priority_words[USBCTRL_IRQ / 4u] = 0x804000c0u;
    irq_set_enabled(USBCTRL_IRQ, true);
    assert(tm_usb_irq_priority == 3); /* TinyUSB re-enable restores priority */
    assert(nvic_priority_words[USBCTRL_IRQ / 4u] == 0x8040c0c0u);
    irq_set_enabled(7, true);
    assert(nvic_priority_words[1] == 0x8040c0c0u); /* unrelated IRQs untouched */

    tm_usb_service_tskid = 12;
    host_timer.timerawl = UINT32_MAX - 20;
    usb_irq_dispatch(USBCTRL_IRQ);
    assert(handlers == 1 && wakeups == 1 && tm_usb_irq_count == 1);
    assert(tm_usb_irq_max_us == 53); /* includes wakeup, handles timer wrap */
    tm_usb_service_tskid = 0;
    usb_irq_dispatch(USBCTRL_IRQ);
    assert(handlers == 2 && wakeups == 1 && tm_usb_irq_max_us == 53);
    puts("NVIC/USB IRQ passed (real word-only BSP, all packed lanes, mask/neighbor preservation, priority/readback).");
    return 0;
}
