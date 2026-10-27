#include "encoder.h"
#include "buddy4_kernel.h"
#include "robot_hardware.h"
#include "barcode.h"
#include "ultrasonic.h"
#include <stdatomic.h>

#define IO_BASE UINT32_C(0x40014000)
#define PADS_BASE UINT32_C(0x4001c000)
#define SIO_IN UINT32_C(0xd0000004)
#define IRQ_BANK0 13U
_Static_assert(ROBOT_ENCODER_LEFT_POLARITY == 1 || ROBOT_ENCODER_LEFT_POLARITY == -1,
               "Left encoder polarity must be +1 or -1");
_Static_assert(ROBOT_ENCODER_RIGHT_POLARITY == 1 || ROBOT_ENCODER_RIGHT_POLARITY == -1,
               "Right encoder polarity must be +1 or -1");
_Static_assert((uint64_t)ROBOT_ENCODER_LEFT_COUNTS_PER_METRE <= UINT32_MAX &&
                   (uint64_t)ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE <= UINT32_MAX,
               "Encoder calibration must fit uint32_t");
static EncoderCounter left_counter, right_counter;
static atomic_uint epoch;
/* Each exchanged field is atomic; the sequence retry makes the pair coherent.
 * No task mutex, kernel call, logging or floating point in the ISR. */
static atomic_uint left_count, right_count;
static atomic_ushort left_invalid, right_invalid;
static uint32_t irq_masks[4];

static uint8_t read_ab(uint32_t pins, unsigned a, unsigned b)
{
    return (uint8_t)((((pins >> a) & 1U) << 1U) | ((pins >> b) & 1U));
}
uint8_t encoder_gpio_levels(void)
{
    uint32_t pins = in_w(SIO_IN);
    return (uint8_t)(read_ab(pins, ROBOT_ENCODER_LEFT_A_PIN, ROBOT_ENCODER_LEFT_B_PIN) |
                     (read_ab(pins, ROBOT_ENCODER_RIGHT_A_PIN, ROBOT_ENCODER_RIGHT_B_PIN) << 2U));
}
static void encoder_interrupt(UINT intno)
{
    (void)intno;
    /* Clear only encoder edge latches, never another GPIO's pending bits. */
    uint32_t pending[4];
    for (unsigned i = 0; i < 4; ++i)
    {
        pending[i] = in_w(IO_BASE + 0xf0U + 4U * i) & irq_masks[i];
        if (pending[i])
        {
            out_w(IO_BASE + 0xf0U + 4U * i, pending[i]);
        }
    }
    uint32_t pins = in_w(SIO_IN);
    encoder_counter_step(&left_counter,
                         read_ab(pins, ROBOT_ENCODER_LEFT_A_PIN, ROBOT_ENCODER_LEFT_B_PIN),
                         ROBOT_ENCODER_LEFT_POLARITY);
    encoder_counter_step(&right_counter,
                         read_ab(pins, ROBOT_ENCODER_RIGHT_A_PIN, ROBOT_ENCODER_RIGHT_B_PIN),
                         ROBOT_ENCODER_RIGHT_POLARITY);
    /* Sequentially consistent atomic operations prevent C data races and
     * reordering across the sequence markers on both RP2040 cores. */
    unsigned seq = atomic_load(&epoch);
    atomic_store(&epoch, seq + 1U);
    atomic_store(&left_count, left_counter.count);
    atomic_store(&right_count, right_counter.count);
    atomic_store(&left_invalid, left_counter.invalid_transitions);
    atomic_store(&right_invalid, right_counter.invalid_transitions);
    atomic_store(&epoch, seq + 2U);
    uint32_t now = in_w(UINT32_C(0x40054028));
    if (pending[BARCODE_PIN / 8U] & (0xcU << (4U * (BARCODE_PIN % 8U))))
    {
        barcode_capture_edge(now, (pins & (1U << BARCODE_PIN)) != 0U, left_counter.count,
                             right_counter.count);
    }
    if (pending[ULTRASONIC_ECHO_PIN / 8U] & (0xcU << (4U * (ULTRASONIC_ECHO_PIN % 8U))))
    {
        ultrasonic_echo_edge(now, (pins & (1U << ULTRASONIC_ECHO_PIN)) != 0U);
    }
}
bool encoder_init(void)
{
    static const uint8_t pins[] = {ROBOT_ENCODER_LEFT_A_PIN,
                                   ROBOT_ENCODER_LEFT_B_PIN,
                                   ROBOT_ENCODER_RIGHT_A_PIN,
                                   ROBOT_ENCODER_RIGHT_B_PIN,
                                   BARCODE_PIN,
                                   ULTRASONIC_ECHO_PIN};
    if (!ROBOT_ENCODERS_ENABLED)
    {
        return false;
    }
    unsigned core = in_w(UINT32_C(0xd0000000)) & 1U;
    /* Per-core GPIO interrupt control; only this core enables the NVIC line. */
    uint32_t inte = IO_BASE + (core ? 0x130U : 0x100U);
    for (unsigned i = 0; i < sizeof(pins); ++i)
    {
        unsigned pin = pins[i];
        irq_masks[pin / 8U] |= 0xcU << (4U * (pin % 8U));
        out_w(IO_BASE + 8U * pin + 4U, 5U);              /* SIO input */
        out_w(PADS_BASE + 4U + 4U * pin, 0x4aU);         /* IE, Schmitt, pull-up */
        out_w(UINT32_C(0xd0000028), UINT32_C(1) << pin); /* OE_CLR */
    }
    uint32_t levels = in_w(SIO_IN);
    encoder_counter_init(&left_counter,
                         read_ab(levels, ROBOT_ENCODER_LEFT_A_PIN, ROBOT_ENCODER_LEFT_B_PIN));
    encoder_counter_init(&right_counter,
                         read_ab(levels, ROBOT_ENCODER_RIGHT_A_PIN, ROBOT_ENCODER_RIGHT_B_PIN));
    T_DINT spec = {0};
    spec.intatr = TA_HLNG;
    spec.inthdr = (FP)encoder_interrupt;
    if (tk_def_int(IRQ_BANK0, &spec) < E_OK)
    {
        return false;
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        if (irq_masks[i])
        {
            out_w(IO_BASE + 0xf0U + 4U * i, irq_masks[i]);
        }
    }
    /* Atomic peripheral SET aliases preserve all other GPIO enables. */
    for (unsigned i = 0; i < 4; ++i)
    {
        if (irq_masks[i])
        {
            out_w(inte + 4U * i + 0x2000U, irq_masks[i]);
        }
    }
    /* Priority 2 of 4, then clear and enable IRQ 13 on this core. */
    uint32_t priority_address = UINT32_C(0xe000e400) + (IRQ_BANK0 & ~3U);
    uint32_t shift = (IRQ_BANK0 & 3U) * 8U;
    out_w(priority_address, (in_w(priority_address) & ~(0xffU << shift)) | (0x80U << shift));
    out_w(UINT32_C(0xe000e280), 1U << IRQ_BANK0);
    out_w(UINT32_C(0xe000e100), 1U << IRQ_BANK0);
    return true;
}
void encoder_read(EncoderReading *out)
{
    for (;;)
    {
        unsigned before = atomic_load(&epoch);
        if (before & 1U)
        {
            continue;
        }
        out->left_count = atomic_load(&left_count);
        out->right_count = atomic_load(&right_count);
        out->left_invalid = atomic_load(&left_invalid);
        out->right_invalid = atomic_load(&right_invalid);
        if (before == atomic_load(&epoch))
        {
            return;
        }
    }
}
