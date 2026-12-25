/* crash_dump.c - see crash_dump.h. Author: Mahad Faisal* (2026) */
#include "app/logging/crash_dump.h"

#if ECU_CRASH_DUMP
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "app/app.h"
#include "freertos_crash_places.h"
#include "main.h"
#include "CrashCatcher.h"
#include "CrashCatcherPriv.h"

#define DUMP_MAGIC 0x504D4431u
#define MAIN_STACK_MAX 4096u
#define PLACES (CRASH_PLACES_MAX + 4u)

static struct
{
    uint32_t magic;
    uint32_t size;
    uint32_t sum;
    uint32_t left_out;      /* bytes that did not fit */
    uint8_t data[CRASH_DUMP_MAX];
} dump __attribute__((section(".noinit"), aligned(32)));

/* Filled in by the four handlers below; the address is in their code. */
CrashCatcherExceptionRegisters crash_dump_registers;
uint32_t crash_dump_floats[33];     /* s0-s31, FPSCR: the compiler uses them in C code */
static volatile bool busy;
extern uint32_t _estack;

/* r0-r3, r12, lr, pc and psr are on the stack already. LR and the stack pointer stay
 * as they are for the C handler. */
#define SAVE_REGISTERS(name, next) \
__attribute__((naked)) void name(void) \
{ \
    __asm volatile( \
        "movw r0, #:lower16:crash_dump_registers\n" \
        "movt r0, #:upper16:crash_dump_registers\n" \
        "mrs r1, msp\n" \
        "mrs r2, psp\n" \
        "mrs r3, xpsr\n" \
        "stmia r0, {r1-r11, lr}\n" \
        "movw r0, #:lower16:crash_dump_floats\n" \
        "movt r0, #:upper16:crash_dump_floats\n" \
        "vmrs r1, fpscr\n" \
        "vstmia.32 r0!, {s0-s31}\n" \
        "str r1, [r0]\n" \
        "b.w " #next "\n"); \
}
SAVE_REGISTERS(HardFault_Handler, HardFault_after_registers)
SAVE_REGISTERS(MemManage_Handler, MemManage_after_registers)
SAVE_REGISTERS(BusFault_Handler, BusFault_after_registers)
SAVE_REGISTERS(UsageFault_Handler, UsageFault_after_registers)

/* For CrashCatcher.c, in place of its CrashCatcher_armv7m.S. */
void CrashCatcher_CopyAllFloatingPointRegisters(uint32_t *buffer)
{
    memcpy(buffer, crash_dump_floats, 33u * sizeof(uint32_t));
}
void CrashCatcher_CopyUpperFloatingPointRegisters(uint32_t *buffer)
{
    memcpy(buffer, &crash_dump_floats[16], 16u * sizeof(uint32_t));
}

static uint32_t sum(void)
{
    uint32_t total = DUMP_MAGIC ^ dump.size;
    for(uint32_t i = 0u; i < dump.size; i += 4u)
    {
        uint32_t word;
        memcpy(&word, &dump.data[i], sizeof(word));
        total = (total << 1u) + (total >> 31u) + word;
    }
    return total;
}

static bool in_ram(uint32_t address, uint32_t size)
{
    return ((address & 3u) == 0u) && (address >= RAMDTCM_BASE) &&
           (address <= (uint32_t)(uintptr_t)&_estack) &&
           (size <= ((uint32_t)(uintptr_t)&_estack - address));
}

bool crash_dump_busy(void) { return busy; }

void crash_dump_save(void)
{
    const CrashCatcherExceptionRegisters *const r = &crash_dump_registers;
    if(r->exceptionLR == 0u) return;
    if(!in_ram(((r->exceptionLR & LR_PSP) != 0u) ? r->psp : r->msp, sizeof(CrashCatcherStackedRegisters)) ||
       ((SCB->CFSR & (SCB_CFSR_MSTKERR_Msk | SCB_CFSR_STKERR_Msk)) != 0u)) return;
    busy = true;
    CrashCatcher_Entry(r);
    busy = false;
}

void CrashCatcher_DumpStart(const CrashCatcherInfo *info)
{
    (void)info;
    dump.magic = 0u;
    dump.size = 0u;
    dump.left_out = 0u;
}

/* The parts of CrashCatcher.c are whole words, and so are the places below. */
void CrashCatcher_DumpMemory(const void *memory, CrashCatcherElementSizes element, size_t count)
{
    const uint32_t size = (uint32_t)element * (uint32_t)count;
    if(size > (CRASH_DUMP_MAX - dump.size))
    {
        dump.left_out += size;
        return;
    }
    if(element == CRASH_CATCHER_WORD) /* registers of the CPU: only whole words */
    {
        for(uint32_t i = 0u; i < count; i++)
        {
            const uint32_t word = ((const volatile uint32_t *)memory)[i];
            memcpy(&dump.data[dump.size + (4u * i)], &word, sizeof(word));
        }
    }
    else memcpy(&dump.data[dump.size], memory, size);
    dump.size += size;
}

CrashCatcherReturnCodes CrashCatcher_DumpEnd(void)
{
    dump.sum = sum();
    dump.magic = DUMP_MAGIC;
    __DSB();
    /* The D-cache is on: a reset would lose what only the cache holds. */
    SCB_CleanDCache_by_Addr((uint32_t *)&dump, (int32_t)sizeof(dump));
    return CRASH_CATCHER_EXIT;
}

/* A place goes in whole or not at all, the most useful first: the file has the address
 * of each. Room for the fault registers, which CrashCatcher adds last. */
const CrashCatcherMemoryRegion *CrashCatcher_GetMemoryRegions(void)
{
    static CrashCatcherMemoryRegion list[PLACES + 1u];
    static crash_place_t from[PLACES];
    uint32_t count = 0u;
    uint32_t room = CRASH_DUMP_MAX - dump.size - 64u;
    const uint32_t main_stack = crash_dump_registers.msp;
    const uint32_t end = (uint32_t)(uintptr_t)&_estack;

    if(in_ram(main_stack, 0u))
    {
        from[count++] = (crash_place_t){ main_stack,
            ((end - main_stack) < MAIN_STACK_MAX) ? (end - main_stack) : MAIN_STACK_MAX };
    }
    from[count++] = (crash_place_t){ (uint32_t)(uintptr_t)&app, sizeof(app) };
    count += freertos_crash_places(&from[count], PLACES - count);

    uint32_t used = 0u;
    for(uint32_t i = 0u; i < count; i++)
    {
        const uint32_t size = (from[i].size + 3u) & ~3u;
        if((size == 0u) || !in_ram(from[i].address, size)) continue;
        if((size + 8u) > room)
        {
            dump.left_out += size;
            continue;
        }
        room -= size + 8u;
        list[used++] = (CrashCatcherMemoryRegion){ from[i].address, from[i].address + size, CRASH_CATCHER_BYTE };
    }
    list[used] = (CrashCatcherMemoryRegion){ 0xFFFFFFFFu, 0xFFFFFFFFu, CRASH_CATCHER_BYTE };
    return list;
}

const uint8_t *crash_dump_waiting(uint32_t *size)
{
    if((dump.magic != DUMP_MAGIC) || (dump.size == 0u) || (dump.size > CRASH_DUMP_MAX) ||
       ((dump.size & 3u) != 0u) || (dump.sum != sum())) return NULL;
    *size = dump.size;
    return dump.data;
}

void crash_dump_done(void)
{
    dump.magic = 0u;
    __DSB();
    SCB_CleanDCache_by_Addr((uint32_t *)&dump, 32);
}
#endif
