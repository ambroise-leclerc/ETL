/*
 * @file include/etlstd/platform.h
 * @brief Platform hooks of the ETL Standard Library: a versioned C ABI, usable from C and C++.
 *
 * The runtime reaches the hardware only through these functions. ETLStd ships weak AVR defaults in
 * libetlstd_platform_avr.a; a program replaces any of them with an ordinary (strong) definition in one of its
 * object files. See libstd/platform.md.
 */
#ifndef ETLSTD_PLATFORM_H
#define ETLSTD_PLATFORM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Incremented when the signature or the meaning of an existing hook changes. */
#define ETLSTD_PLATFORM_ABI_VERSION 1

#ifdef __cplusplus
#define ETLSTD_NOEXCEPT noexcept
extern "C" {
#else
#define ETLSTD_NOEXCEPT
#endif

/* Why the program cannot continue. Values are stable: new reasons are appended. */
typedef uint8_t etlstd_panic_reason_t;
#define ETLSTD_PANIC_UNSPECIFIED 0
#define ETLSTD_PANIC_TERMINATE 1 /* std::terminate(), after the terminate handler if it returned */

/* Interrupt state saved by etlstd_critical_enter(): SREG on AVR. */
typedef uint8_t etlstd_irq_state_t;

/* A block of at least size (> 0) bytes aligned on alignment (a power of two), or NULL. */
void* etlstd_allocate(size_t size, size_t alignment) ETLSTD_NOEXCEPT;
/* Releases a block of etlstd_allocate(), with the alignment it was allocated with. NULL is ignored. */
void etlstd_deallocate(void* ptr, size_t alignment) ETLSTD_NOEXCEPT;
/* Stops the program. Must not return. */
__attribute__((__noreturn__)) void etlstd_panic(etlstd_panic_reason_t reason) ETLSTD_NOEXCEPT;
/* Ticks per second of the monotonic clock, 0 when the platform provides none. */
uint32_t etlstd_ticks_per_second(void) ETLSTD_NOEXCEPT;
/* Monotonic tick count, wrapping around; 0 when the platform counts none. */
uint32_t etlstd_ticks(void) ETLSTD_NOEXCEPT;
/* Waits at least ticks ticks. false, without waiting, when the platform cannot. */
bool etlstd_sleep_ticks(uint32_t ticks) ETLSTD_NOEXCEPT;
/* Masks interrupts and returns the previous state. Sections nest. */
etlstd_irq_state_t etlstd_critical_enter(void) ETLSTD_NOEXCEPT;
/* Restores the state returned by the matching etlstd_critical_enter(). */
void etlstd_critical_leave(etlstd_irq_state_t state) ETLSTD_NOEXCEPT;

#ifdef __cplusplus
}
#endif

#endif /* ETLSTD_PLATFORM_H */
