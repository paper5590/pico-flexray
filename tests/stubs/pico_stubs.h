// Minimal stand-ins for the Pico SDK pieces the injector and CAN-FD link touch, so
// their real sources can be compiled and exercised on a host (see tests/run_tests.sh).
#ifndef PICO_STUBS_H
#define PICO_STUBS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef unsigned int uint;

#define __time_critical_func(x) x
#define __no_inline_not_in_flash_func(x) x
#define __not_in_flash_func(x) x

// --- time ---
extern uint32_t stub_now_us;
static inline uint32_t time_us_32(void) { return stub_now_us; }
typedef uint64_t absolute_time_t;
#define nil_time ((absolute_time_t)0)
static inline absolute_time_t get_absolute_time(void) { return (absolute_time_t)stub_now_us; }
static inline int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) { return (int64_t)(b - a); }
static inline absolute_time_t make_timeout_time_ms(uint32_t ms) { return get_absolute_time() + (uint64_t)ms * 1000u; }
static inline bool time_reached(absolute_time_t t) { return get_absolute_time() >= t; }
static inline uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000u); }
static inline void sleep_ms(uint32_t ms) { (void)ms; }

// --- PIO ---
typedef struct { volatile uint32_t txf[4]; } pio_hw_t;
typedef pio_hw_t *PIO;
typedef struct { int dummy; } pio_program_t;
static const pio_program_t flexray_forwarder_with_injector_program = {0};
static inline uint pio_add_program(PIO pio, const pio_program_t *p) { (void)pio; (void)p; return 0; }
static inline uint pio_claim_unused_sm(PIO pio, bool req) { (void)pio; (void)req; static uint n; return n++; }
static inline uint pio_get_dreq(PIO pio, uint sm, bool tx) { (void)pio; (void)sm; (void)tx; return 0; }
static inline void flexray_forwarder_with_injector_program_init(PIO pio, uint sm, uint off, uint rx, uint tx)
{ (void)pio; (void)sm; (void)off; (void)rx; (void)tx; }
void pio_sm_put(PIO pio, uint sm, uint32_t data);
uint pio_sm_get_tx_fifo_level(PIO pio, uint sm);
void pio_sm_clear_fifos(PIO pio, uint sm);

// --- DMA ---
typedef struct { uint32_t ctrl; } dma_channel_config;
typedef struct { volatile uint32_t transfer_count; } dma_channel_hw_t;
static inline uint dma_claim_unused_channel(bool req) { (void)req; static uint n; return n++; }
static inline dma_channel_config dma_channel_get_default_config(uint c) { (void)c; dma_channel_config d = {0}; return d; }
static inline void channel_config_set_transfer_data_size(dma_channel_config *c, int s) { (void)c; (void)s; }
static inline void channel_config_set_bswap(dma_channel_config *c, bool b) { (void)c; (void)b; }
static inline void channel_config_set_read_increment(dma_channel_config *c, bool b) { (void)c; (void)b; }
static inline void channel_config_set_write_increment(dma_channel_config *c, bool b) { (void)c; (void)b; }
static inline void channel_config_set_dreq(dma_channel_config *c, uint d) { (void)c; (void)d; }
static inline void dma_channel_set_config(uint ch, const dma_channel_config *c, bool t) { (void)ch; (void)c; (void)t; }
static inline void dma_channel_set_write_addr(uint ch, volatile void *a, bool t) { (void)ch; (void)a; (void)t; }
#define DMA_SIZE_32 2
void dma_channel_set_read_addr(uint ch, const volatile void *addr, bool trigger);
void dma_channel_set_trans_count(uint ch, uint32_t count, bool trigger);
bool dma_channel_is_busy(uint ch);
void dma_channel_abort(uint ch);
dma_channel_hw_t *dma_channel_hw_addr(uint ch);

// --- misc used by canfd_link.c ---
static inline bool gpio_get(uint pin) { (void)pin; return true; }
static inline void watchdog_reboot(uint32_t a, uint32_t b, uint32_t c) { (void)a; (void)b; (void)c; }

#endif
