// Host stand-ins for the hardware drivers canfd_link.c and the injector call into.
#include <string.h>
#include "pico_stubs.h"
#include "../../src/box_state.h"
#include "../../src/inventory.h"
#include "../../src/log_stream.h"
#include "../../src/ota.h"
#include "../../src/tcan4550.h"

uint32_t stub_now_us;
volatile int dma_inject_chan_to_fr1;
volatile int dma_inject_chan_to_fr2;
volatile uint32_t core1_alive_counter;

// --- PIO / DMA: record what the injector hands to the forwarder ---
#define STUB_MAX_INJECTIONS 64
typedef struct {
    uint sm;
    uint32_t len;
    uint8_t bytes[264];
} stub_injection_t;
stub_injection_t stub_injections[STUB_MAX_INJECTIONS];
int stub_injection_count;
uint stub_tx_fifo_level;   // what pio_sm_get_tx_fifo_level reports (0 = everything sent)
static uint last_put_sm;
static uint32_t last_put_len;
static const uint8_t *last_read_addr;

void pio_sm_put(PIO pio, uint sm, uint32_t data) { (void)pio; last_put_sm = sm; last_put_len = data + 1u; }
uint pio_sm_get_tx_fifo_level(PIO pio, uint sm) { (void)pio; (void)sm; return stub_tx_fifo_level; }
void pio_sm_clear_fifos(PIO pio, uint sm) { (void)pio; (void)sm; stub_tx_fifo_level = 0; }

void dma_channel_set_read_addr(uint ch, const volatile void *addr, bool trigger)
{
    (void)ch; (void)trigger;
    last_read_addr = (const uint8_t *)addr;
}

void dma_channel_set_trans_count(uint ch, uint32_t count, bool trigger)
{
    (void)ch; (void)count; (void)trigger;
    if (stub_injection_count < STUB_MAX_INJECTIONS) {
        stub_injection_t *s = &stub_injections[stub_injection_count++];
        s->sm = last_put_sm;
        s->len = last_put_len;
        memcpy(s->bytes, last_read_addr, last_put_len);
    }
}

bool dma_channel_is_busy(uint ch) { (void)ch; return false; }
void dma_channel_abort(uint ch) { (void)ch; }
static dma_channel_hw_t stub_dma_hw;
dma_channel_hw_t *dma_channel_hw_addr(uint ch) { (void)ch; return &stub_dma_hw; }

// --- box state ---
bypass_reason_t box_bypass_reason(void) { return BYPASS_REASON_NONE; }
void box_enter_bypass(bypass_reason_t reason) { (void)reason; }
uint32_t box_enter_mitm(void) { return 0; }
bool box_errn_fr1_ok(void) { return true; }
bool box_errn_fr2_ok(void) { return true; }
bool box_fr_ecu_active(void) { return true; }
bool box_fr_veh_active(void) { return true; }
bool box_is_mitm(void) { return true; }
uint32_t box_last_self_check(void) { return 0; }
void box_note_fr_activity(bool from_vehicle, bool from_ecu) { (void)from_vehicle; (void)from_ecu; }
uint32_t box_reset_reason_raw(void) { return 0; }

// --- inventory / log / OTA ---
uint8_t inventory_build_frame(uint8_t source, uint16_t *next_id, uint8_t out[64])
{ (void)source; *next_id = 0; memset(out, 0, 64); return 0; }
void inventory_clear(void) {}
uint16_t inventory_count(uint8_t source) { (void)source; return 0; }
bool inventory_source_valid(uint8_t source) { (void)source; return true; }
uint8_t log_stream_level(void) { return 0; }
uint8_t log_stream_next_frame(uint8_t *out) { (void)out; return 0; }
void log_stream_set_level(uint8_t level) { (void)level; }
void log_stream_suppress_capture(bool suppress) { (void)suppress; }
int ota_boot_partition(void) { return 0; }
bool ota_buy_pending(void) { return false; }
void ota_do_reboot(void) {}
uint8_t ota_handle_ctrl(const uint8_t *data, uint8_t len, uint8_t *reply) { (void)data; (void)len; (void)reply; return 0; }
uint8_t ota_handle_data(const uint8_t *data, uint8_t len, uint8_t *reply) { (void)data; (void)len; (void)reply; return 0; }
bool ota_last_update_reverted(void) { return false; }
bool ota_reboot_requested(void) { return false; }
bool ota_session_active(void) { return false; }
uint8_t ota_task(bool a, bool b, uint8_t *reply) { (void)a; (void)b; (void)reply; return 0; }

// --- TCAN4550 ---
void tcan_get_status(tcan_status_t *out) { memset(out, 0, sizeof(*out)); }
bool tcan_init(void) { return true; }
bool tcan_priority_buffer_free(void) { return true; }
bool tcan_ready(void) { return true; }
bool tcan_receive(tcan_frame_t *out) { (void)out; return false; }
bool tcan_send(bool p, uint32_t id, bool ext, bool fd, bool brs, const uint8_t *data, uint8_t len)
{ (void)p; (void)id; (void)ext; (void)fd; (void)brs; (void)data; (void)len; return true; }
bool tcan_service(void) { return false; }
bool tcan_set_auto_retransmit(bool enabled) { (void)enabled; return true; }
bool tcan_set_data_rate(tcan_data_rate_t rate) { (void)rate; return true; }
uint8_t tcan_tx_fifo_free(void) { return 32; }
