#include "config_store.h"
#include "config_record.h"

#if defined(__arm__)
#include "buddy4_kernel.h"
#include "motor.h"
#include "robot_state.h"
#include <string.h>

#define FLASH_XIP_BASE UINT32_C(0x10000000)
#define FLASH_CONFIG_OFFSET UINT32_C(0x001fe000)
#define FLASH_SECTOR_SIZE 4096U
#define REG32(address) (*(volatile uint32_t *)(uintptr_t)(address))
#define RAM_FUNCTION __attribute__((section(".ramfunc.config"), noinline))

static ID park_semaphore;
static uint32_t boot2_copy[64];
static uint8_t staging[CONFIG_RECORD_PROGRAM_SIZE] __attribute__((aligned(4)));
/* Native aligned atomic containers: only bit zero is meaningful. */
static volatile uint32_t park_requested;
static volatile uint32_t park_acknowledged;
static bool initialized;

typedef void (*rom_void_fn)(void);
typedef void (*rom_erase_fn)(uint32_t, size_t, uint32_t, uint8_t);
typedef void (*rom_program_fn)(uint32_t, const uint8_t *, size_t);
typedef void *(*rom_lookup_fn)(const uint16_t *, uint32_t);
typedef struct
{
    rom_void_fn connect, exit_xip, flush, enter_xip;
    rom_erase_fn erase;
    rom_program_fn program;
} FlashFunctions;

static void *rom_function(char first, char second)
{
    const uint16_t *table =
        (const uint16_t *)(uintptr_t)*(volatile const uint16_t *)(uintptr_t)0x14U;
    rom_lookup_fn lookup = (rom_lookup_fn)(uintptr_t)*(volatile const uint16_t *)(uintptr_t)0x18U;
    return lookup(table, (uint32_t)(uint8_t)first | (uint32_t)(uint8_t)second << 8U);
}

static const uint8_t *slot_address(unsigned slot)
{
    return (const uint8_t *)(uintptr_t)(FLASH_XIP_BASE + FLASH_CONFIG_OFFSET +
                                        slot * FLASH_SECTOR_SIZE);
}

/* Entire peer wait is in SRAM; no C library, kernel, flash loads or FIFO use. */
static RAM_FUNCTION void park_in_sram(void)
{
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i" : "=r"(primask)::"memory");
    if (park_requested != 0U)
    {
        park_acknowledged = 1U;
        __asm__ volatile("dmb" ::: "memory");
        while (park_requested != 0U)
        {
            __asm__ volatile("nop" ::: "memory");
        }
        park_acknowledged = 0U;
        __asm__ volatile("dmb" ::: "memory");
    }
    __asm__ volatile("msr primask, %0" ::"r"(primask) : "memory");
}

static void park_task(INT code, void *argument)
{
    (void)code;
    (void)argument;
    for (;;)
    {
        if (tk_wai_sem(park_semaphore, 1, TMO_FEVR) == E_OK)
        {
            park_in_sram();
        }
    }
}

/* The closure and all referenced bytes are SRAM/boot ROM while XIP is off.
 * This mirrors the RP2040 SDK's ROM erase/program + saved boot2 sequence. */
static RAM_FUNCTION void flash_program_sector(const FlashFunctions *functions, uint32_t offset)
{
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i" : "=r"(primask)::"memory");
    functions->connect();
    functions->exit_xip();
    functions->erase(offset, FLASH_SECTOR_SIZE, FLASH_SECTOR_SIZE, 0x20U);
    functions->program(offset, staging, CONFIG_RECORD_PROGRAM_SIZE);
    functions->flush();
    functions->enter_xip();
    /* Release the peer before restoring our IRQs: a higher-priority task on
     * this core must not leave the peer parked while this task is descheduled. */
    park_requested = 0U;
    __asm__ volatile("dmb" ::: "memory");
    __asm__ volatile("msr primask, %0" ::"r"(primask) : "memory");
}

bool config_store_init(void)
{
    if (initialized)
    {
        return false;
    }
    for (unsigned index = 0; index < 64U; ++index)
    {
        boot2_copy[index] = ((volatile const uint32_t *)(uintptr_t)FLASH_XIP_BASE)[index];
    }
#if TK_SUPPORT_SMP
    T_CSEM semaphore = {0};
    semaphore.isemcnt = 0;
    semaphore.maxsem = 1;
    park_semaphore = tk_cre_sem(&semaphore);
    if (park_semaphore <= 0)
    {
        return false;
    }
    T_CTSK task = {0};
    task.tskatr = TA_HLNG | TA_RNG3 | TA_ASSPRC;
    task.task = park_task;
    task.itskpri = 2;
    task.stksz = 1024;
    task.assprc = TP_PRC2;
    ID id = tk_cre_tsk(&task);
    if (id <= 0 || tk_sta_tsk(id, 0) < E_OK)
    {
        return false;
    }
#endif
    initialized = true;
    return true;
}

bool config_store_load(void *out, size_t capacity, size_t *length)
{
    if (out == NULL || length == NULL)
    {
        return false;
    }
    int selected = config_record_select(slot_address(0), slot_address(1), FLASH_SECTOR_SIZE);
    uint32_t generation;
    size_t size;
    if (selected < 0 ||
        !config_record_read(slot_address((unsigned)selected), FLASH_SECTOR_SIZE, &generation,
                            &size) ||
        size > capacity)
    {
        return false;
    }
    memcpy(out, slot_address((unsigned)selected) + CONFIG_RECORD_HEADER_SIZE, size);
    *length = size;
    return true;
}

bool config_store_save(const void *data, size_t length)
{
    if (!initialized || data == NULL || length == 0U || length > CONFIG_RECORD_PAYLOAD_MAX ||
        REG32(0xd0000000U) != 0U)
    {
        return false;
    }
    robot_state_lock();
    int8_t left, right;
    motor_get_command(&left, &right);
    const RobotState *state = robot_state_get();
    if (state->is_running || state->manual_override || !state->motor_stopped || left != 0 ||
        right != 0)
    {
        robot_state_unlock();
        return false;
    }
    int selected = config_record_select(slot_address(0), slot_address(1), FLASH_SECTOR_SIZE);
    uint32_t generation = 0U;
    size_t previous_length = 0U;
    if (selected >= 0)
    {
        (void)config_record_read(slot_address((unsigned)selected), FLASH_SECTOR_SIZE, &generation,
                                 &previous_length);
        if (previous_length == length &&
            memcmp(slot_address((unsigned)selected) + CONFIG_RECORD_HEADER_SIZE, data, length) == 0)
        {
            robot_state_unlock();
            return true; /* explicit identical save does not wear flash */
        }
    }
    unsigned target = selected == 0 ? 1U : 0U;
    if (!config_record_encode(staging, data, length, generation + 1U))
    {
        robot_state_unlock();
        return false;
    }
    FlashFunctions functions;
    functions.connect = (rom_void_fn)rom_function('I', 'F');
    functions.exit_xip = (rom_void_fn)rom_function('E', 'X');
    functions.erase = (rom_erase_fn)rom_function('R', 'E');
    functions.program = (rom_program_fn)rom_function('R', 'P');
    functions.flush = (rom_void_fn)rom_function('F', 'C');
    functions.enter_xip = (rom_void_fn)((uintptr_t)boot2_copy | 1U);
    if (!functions.connect || !functions.exit_xip || !functions.erase || !functions.program ||
        !functions.flush)
    {
        robot_state_unlock();
        return false;
    }
#if TK_SUPPORT_SMP
    if (park_acknowledged != 0U)
    {
        robot_state_unlock();
        return false;
    }
    park_requested = 1U;
    __asm__ volatile("dmb" ::: "memory");
    if (tk_sig_sem(park_semaphore, 1) < E_OK)
    {
        park_requested = 0U;
        robot_state_unlock();
        return false;
    }
    uint32_t started = REG32(0x40054028U);
    while (park_acknowledged == 0U)
    {
        if ((uint32_t)(REG32(0x40054028U) - started) > 100000U)
        {
            park_requested = 0U;
            __asm__ volatile("dmb" ::: "memory");
            robot_state_unlock();
            return false;
        }
    }
    __asm__ volatile("dmb" ::: "memory");
#endif
    flash_program_sector(&functions, FLASH_CONFIG_OFFSET + target * FLASH_SECTOR_SIZE);
    park_requested = 0U;
    __asm__ volatile("dmb" ::: "memory");
    uint32_t checked_generation;
    size_t checked_length;
    bool success = config_record_read(slot_address(target), FLASH_SECTOR_SIZE, &checked_generation,
                                      &checked_length) &&
                   checked_generation == generation + 1U && checked_length == length &&
                   memcmp(slot_address(target) + CONFIG_RECORD_HEADER_SIZE, data, length) == 0;
    robot_state_unlock();
    return success;
}
#else
/* Native host runs test the record/transaction logic, never device registers. */
bool config_store_init(void)
{
    return true;
}
bool config_store_load(void *out, size_t capacity, size_t *length)
{
    (void)out;
    (void)capacity;
    (void)length;
    return false;
}
bool config_store_save(const void *data, size_t length)
{
    (void)data;
    (void)length;
    return false;
}
#endif
