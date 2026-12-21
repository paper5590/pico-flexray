#include <stdint.h>
#include <string.h>
#include "hardware/dma.h"
#include "flexray_frame.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/timer.h"
#include "pico/time.h"

#include "flexray_forwarder_with_injector.pio.h"
#include "flexray_forwarder_with_injector.h"

// ===========================================================================
// Adjacency-triggered whole-frame injection
//
// A channel replaces one FlexRay frame (target_id) relayed from one side with a
// whole frame built from the host's payload. It is armed at the end of the frame
// in the slot before it (trigger_id, same cycle): the forwarder toward the other
// side takes the frame from its TX FIFO and sends it, from header byte 0, in place
// of the next frame it relays, which is the genuine target. Nothing is spliced
// mid-frame: the time from the trigger's end to the target's start (at least the
// rest of the trigger's slot) is far more than building the frame and CRC takes.
//
// Requirements on the bus schedule (checked by the host against the inventory):
// the trigger is the last frame before the target in the target's cycles, and no
// other frame arrives on the target's source side between them.
//
// Host payloads (CAN ID = the channel's payload_id, target_id unless configured
// otherwise) are prepared on core0 for the next matching cycle after the genuine
// frame they were built from, used at most once, and only in that cycle. The
// cycle-matched frame is built and handed to the DMA in the streamer's frame-end
// interrupt on core1.
//
// Several channels may share a target_id (a multiplexed frame whose phases are
// modified independently) if their cycle sets are disjoint. Each has its own
// payload_id, payload slot, cached genuine frame (from its own cycles only), arm
// state and counters, so a payload can only go out in its own channel's cycles.
// ===========================================================================

static PIO pio_forwarder_with_injector;
static uint sm_forwarder_with_injector_to_fr1;
static uint sm_forwarder_with_injector_to_fr2;

extern volatile int dma_inject_chan_to_fr1;
extern volatile int dma_inject_chan_to_fr2;
static dma_channel_config injector_to_fr1_dc;
static dma_channel_config injector_to_fr2_dc;

#define INJECT_FRAME_BYTES (MAX_FRAME_PAYLOAD_BYTES + 8)
#define INJECT_FRAME_PADDED_BYTES ((INJECT_FRAME_BYTES + 3) & ~3)
_Static_assert((INJECT_FRAME_PADDED_BYTES % sizeof(uint32_t)) == 0,
               "DMA frame storage must be padded to 32-bit words");

#define INJECT_TEMPLATE_MAX_AGE_US 100000u
#define INJECT_PAYLOAD_MAX_AGE_US 100000u
#define INJECT_ARM_TIMEOUT_US 1000u
#define INJECT_TX_FIFO_WORDS 8u

// Off at boot: the box starts as a pure relay and only injects once the comma
// explicitly enables it (CMD_INJECTOR_ENABLE).
static volatile bool injector_enabled = false;

typedef struct {
    uint8_t payload[MAX_FRAME_PAYLOAD_BYTES];
    uint16_t len;
    uint8_t cycle;          // the only cycle this payload may go out in
    uint32_t time_us;
} prepared_payload_t;

typedef struct {
    // --- Runtime config (injection_channel_configure()) ---
    bool configured;
    uint16_t payload_id;   // 11-bit CAN ID the host sends this channel's payloads on (unique)
    uint16_t target_id;
    uint16_t trigger_id;
    uint8_t source_mask;   // FROM_FR1 / FROM_FR2: the side the genuine target arrives on
    uint8_t direction;     // INJECT_DIRECTION_TO_FR1/2: the side it is injected toward
    uint8_t cycle_mask;
    uint8_t cycle_base;
    bool gate_enabled;
    uint8_t gate_byte_offset;
    uint8_t gate_mask;
    uint8_t gate_expect;

    // --- Last genuine target (core0 writes, core1 reads; seqlock: odd = mid-write) ---
    volatile uint32_t template_seq;
    bool template_valid;
    uint8_t template_header[5];
    uint16_t template_payload_len;
    uint8_t template_payload[MAX_FRAME_PAYLOAD_BYTES];
    uint8_t template_cycle;
    uint32_t template_time_us;

    // --- Host payloads (core0 fills prepared[(seq + 1) & 1], then bumps prepared_seq) ---
    prepared_payload_t prepared[2];
    volatile uint32_t prepared_seq;
    uint32_t prepared_used_seq;     // core1: the last one claimed by a trigger

    // --- Frame handed to the DMA (core1 only) and its arm state ---
    uint8_t inject_buf[INJECT_FRAME_PADDED_BYTES] __attribute__((aligned(4)));
    bool armed;
    uint32_t armed_at_us;
    uint32_t armed_words;           // count word + frame words queued for the forwarder

    // --- Last injected frame, published to core0 for forwarding to the comma
    // (seqlock: odd fired_seq = core1 mid-write) ---
    volatile uint32_t fired_seq;
    uint16_t fired_len;
    uint8_t fired_frame[5 + MAX_FRAME_PAYLOAD_BYTES + 3];

    // --- Diagnostics ---
    uint32_t trigger_count;     // trigger frames seen (any cycle)
    uint32_t full_match_count;  // ...in a target cycle with the injector on
    uint32_t not_armed_count;   // ...but no fresh target template / gate closed / no new payload
    uint32_t stale_count;       // ...a payload, but for a different cycle (late or early) or too old
    uint32_t aborted_count;     // fired, but the forwarder never started it (withdrawn)
    uint32_t inject_fire_count;
    uint32_t last_fire_time_us;
    bool last_fire_time_valid;
    uint32_t payload_rx_count;          // core0: payloads accepted on payload_id
    uint32_t payload_overwritten_count; // core0: accepted while the previous one was still unclaimed
    uint32_t payload_rejected_count;    // core0: received but refused (no genuine frame yet / too long)
} injection_channel_state_t;

static injection_channel_state_t injection_channels[MAX_INJECTION_CHANNELS];

static void inject_frame(uint8_t *full_frame, uint16_t len, uint8_t direction)
{
    uint sm;
    int dma_chan;

    switch (direction) {
    case INJECT_DIRECTION_TO_FR1:
        sm = sm_forwarder_with_injector_to_fr1;
        dma_chan = dma_inject_chan_to_fr1;
        break;
    case INJECT_DIRECTION_TO_FR2:
        sm = sm_forwarder_with_injector_to_fr2;
        dma_chan = dma_inject_chan_to_fr2;
        break;
    default:
        return;
    }

    pio_sm_put(pio_forwarder_with_injector, sm, len - 1);
    dma_channel_set_read_addr((uint)dma_chan, (const void *)full_frame, false);
    dma_channel_set_trans_count((uint)dma_chan, (len + 3) / 4, true);
}

static void setup_inject_dma_channel(volatile int *chan, dma_channel_config *dc, uint sm)
{
    *chan = (int)dma_claim_unused_channel(true);
    *dc = dma_channel_get_default_config((uint)*chan);
    channel_config_set_transfer_data_size(dc, DMA_SIZE_32);
    channel_config_set_bswap(dc, true);
    channel_config_set_read_increment(dc, true);
    channel_config_set_write_increment(dc, false);
    channel_config_set_dreq(dc, pio_get_dreq(pio_forwarder_with_injector, sm, true));
    dma_channel_set_config((uint)*chan, dc, false);
    dma_channel_set_write_addr((uint)*chan, (void *)&pio_forwarder_with_injector->txf[sm], false);
}

static void setup_dma(void){
    setup_inject_dma_channel(&dma_inject_chan_to_fr1, &injector_to_fr1_dc, sm_forwarder_with_injector_to_fr1);
    setup_inject_dma_channel(&dma_inject_chan_to_fr2, &injector_to_fr2_dc, sm_forwarder_with_injector_to_fr2);
}

void injector_set_enabled(bool enabled)
{
    injector_enabled = enabled;
}

bool injector_is_enabled(void)
{
    return injector_enabled;
}

bool injection_channel_route_valid(uint8_t source_mask, uint8_t direction)
{
    // This board has only the FR1/FR2 pair, and the injected frame goes out on the
    // side opposite the one the genuine target arrives on: it replaces that relay.
    return (source_mask == FROM_FR1 && direction == INJECT_DIRECTION_TO_FR2) ||
           (source_mask == FROM_FR2 && direction == INJECT_DIRECTION_TO_FR1);
}

static int injection_channel_find_payload(uint16_t payload_id)
{
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        if (injection_channels[i].configured && injection_channels[i].payload_id == payload_id) {
            return i;
        }
    }
    return -1;
}

bool injection_cycle_sets_intersect(uint8_t mask_a, uint8_t base_a, uint8_t mask_b, uint8_t base_b)
{
    // The sets {c : (c & m) == b} of 6-bit cycles meet iff the bases agree on every bit both masks constrain
    return ((base_a ^ base_b) & mask_a & mask_b & 0x3Fu) == 0;
}

injection_cfg_result_t injection_channel_configure(uint16_t payload_id, uint16_t target_id, uint16_t trigger_id,
                                                   uint8_t source_mask, uint8_t direction,
                                                   uint8_t cycle_mask, uint8_t cycle_base,
                                                   bool gate_enabled, uint8_t gate_byte_offset,
                                                   uint8_t gate_mask, uint8_t gate_expect, uint8_t *slot_out)
{
    if (gate_enabled && gate_byte_offset >= MAX_FRAME_PAYLOAD_BYTES) {
        return INJ_CFG_BAD_ARG;
    }
    if (!injection_channel_route_valid(source_mask, direction) || trigger_id == target_id ||
        target_id == 0 || target_id > 2047 || trigger_id == 0 || trigger_id > 2047 ||
        payload_id == 0 || payload_id > 0x7FF || (cycle_base & ~(cycle_mask & 0x3Fu)) != 0) {
        return INJ_CFG_BAD_ARG;
    }
    cycle_mask &= 0x3F;

    // Same payload_id and target_id: reconfigure that channel; same payload_id, other target: taken
    int slot = injection_channel_find_payload(payload_id);
    if (slot >= 0 && injection_channels[slot].target_id != target_id) {
        return INJ_CFG_ID_IN_USE;
    }
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        const injection_channel_state_t *o = &injection_channels[i];
        if (!o->configured || i == slot) {
            continue;
        }
        if (o->target_id == target_id) {
            if (injection_cycle_sets_intersect(o->cycle_mask, o->cycle_base, cycle_mask, cycle_base)) {
                return INJ_CFG_CYCLE_OVERLAP;
            }
        } else if (payload_id == o->target_id || target_id == o->payload_id) {
            // An 11-bit ID that already stands for another frame's channel(s) would
            // make payload routing and UNCONFIGURE ambiguous
            return INJ_CFG_ID_IN_USE;
        }
    }
    if (slot < 0) {
        for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
            if (!injection_channels[i].configured) {
                slot = i;
                break;
            }
        }
    }
    if (slot < 0) {
        return INJ_CFG_NO_SPACE;
    }

    injection_channel_state_t *ch = &injection_channels[slot];
    ch->configured = false;   // the trigger interrupt skips the channel while it is rewritten
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ch->template_valid = false;
    ch->prepared_used_seq = ch->prepared_seq;
    ch->payload_id = payload_id;
    ch->target_id = target_id;
    ch->trigger_id = trigger_id;
    ch->source_mask = source_mask;
    ch->direction = direction;
    ch->cycle_mask = cycle_mask;
    ch->cycle_base = cycle_base;
    ch->gate_enabled = gate_enabled;
    ch->gate_byte_offset = gate_byte_offset;
    ch->gate_mask = gate_mask;
    ch->gate_expect = gate_expect;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ch->configured = true;
    if (slot_out) {
        *slot_out = (uint8_t)slot;
    }
    return INJ_CFG_OK;
}

uint8_t injection_channel_unconfigure(uint16_t id)
{
    int slot = injection_channel_find_payload(id);
    if (slot >= 0) {
        injection_channels[slot].configured = false;
        return 1;
    }
    uint8_t removed = 0;
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        if (injection_channels[i].configured && injection_channels[i].target_id == id) {
            injection_channels[i].configured = false;
            removed++;
        }
    }
    return removed;
}

static uint8_t next_matching_cycle(const injection_channel_state_t *ch, uint8_t cycle)
{
    for (int i = 0; i < 64; i++) {
        cycle = (uint8_t)((cycle + 1u) & 0x3Fu);
        if ((cycle & ch->cycle_mask) == ch->cycle_base) {
            break;
        }
    }
    return cycle;
}

// Core0: a genuine (non-null) frame was received from source in cycle_count.
void injection_channel_observe_frame(uint8_t source, uint16_t frame_id, uint8_t cycle_count,
                                     uint16_t frame_length, const uint8_t *captured_bytes)
{
    if (frame_length < (uint16_t)(5 + 2 + 3) || frame_length > (uint16_t)(5 + MAX_FRAME_PAYLOAD_BYTES + 3)) {
        return;
    }
    uint16_t payload_len = (uint16_t)(frame_length - 8);
    // Each channel on this target whose cycle set includes this cycle caches it (at
    // most one per source side: channels sharing a target have disjoint cycle sets).
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        injection_channel_state_t *ch = &injection_channels[i];
        if (!ch->configured || ch->target_id != frame_id || (source & ch->source_mask) == 0 ||
            (cycle_count & ch->cycle_mask) != ch->cycle_base) {
            continue;
        }
        ch->template_seq++;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        memcpy(ch->template_header, captured_bytes, 5);
        memcpy(ch->template_payload, captured_bytes + 5, payload_len);
        ch->template_payload_len = payload_len;
        ch->template_cycle = cycle_count;
        ch->template_time_us = time_us_32();
        ch->template_valid = true;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        ch->template_seq++;
    }
}

// Core0: the host's payload on payload_id, for the next frame in that channel's
// cycles after the genuine one it was built from (the latest template). Bytes past
// len come from that genuine frame.
bool injection_channel_submit_payload(uint16_t payload_id, const uint8_t *payload, uint16_t len)
{
    int slot = injection_channel_find_payload(payload_id);
    if (slot < 0) {
        return false;
    }
    injection_channel_state_t *ch = &injection_channels[slot];
    if (payload == NULL || len > MAX_FRAME_PAYLOAD_BYTES || !ch->template_valid) {
        ch->payload_rejected_count++;
        return false;
    }
    uint32_t seq = ch->prepared_seq;
    if (seq != ch->prepared_used_seq) {
        ch->payload_overwritten_count++;   // the previous one was never claimed by a trigger
    }
    prepared_payload_t *p = &ch->prepared[(seq + 1u) & 1u];
    uint16_t full = ch->template_payload_len;
    uint16_t n = len < full ? len : full;
    memcpy(p->payload, payload, n);
    if (n < full) {
        memcpy(p->payload + n, ch->template_payload + n, (size_t)(full - n));
    }
    p->len = full;
    p->cycle = next_matching_cycle(ch, ch->template_cycle);
    p->time_us = time_us_32();
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ch->prepared_seq = seq + 1u;
    ch->payload_rx_count++;
    return true;
}

static inline bool header_crc_ok(const uint8_t *header)
{
    uint16_t embedded = (uint16_t)(((uint16_t)(header[2] & 0x01) << 10) |
                                    ((uint16_t)header[3] << 2) |
                                    ((header[4] >> 6) & 0x03));
    return calculate_flexray_header_crc(header) == embedded;
}

// Core1: a channel's frame is still queued toward this side. Re-pointing the shared
// DMA channel / TX FIFO now would corrupt it.
static bool direction_busy(uint8_t direction)
{
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        if (injection_channels[i].armed && injection_channels[i].direction == direction) {
            return true;
        }
    }
    return false;
}

// Core1, streamer frame-end interrupt: a frame with this 5-byte header just ended.
void __time_critical_func(injection_on_frame_end)(const uint8_t *header_in)
{
    uint16_t frame_id = (uint16_t)(((uint16_t)(header_in[0] & 0x07) << 8) | header_in[1]);
    uint8_t cycle_count = header_in[4] & 0x3F;
    int header_checked = -1;   // the CRC only for a frame that is someone's trigger
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        injection_channel_state_t *ch = &injection_channels[i];
        if (!ch->configured || ch->trigger_id != frame_id) {
            continue;
        }
        if (header_checked < 0) {
            header_checked = header_crc_ok(header_in) ? 1 : 0;
        }
        if (!header_checked) {
            continue;
        }
        ch->trigger_count++;
        // The target follows its trigger in the same cycle.
        if (!injector_enabled || (cycle_count & ch->cycle_mask) != ch->cycle_base || ch->armed) {
            continue;
        }
        ch->full_match_count++;
        if (direction_busy(ch->direction)) {
            ch->not_armed_count++;
            continue;
        }
        uint32_t now = time_us_32();

        // Header and gate from the latest genuine target, consistently.
        uint32_t s1 = ch->template_seq;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        bool usable = (s1 & 1u) == 0 && ch->template_valid &&
                      (uint32_t)(now - ch->template_time_us) <= INJECT_TEMPLATE_MAX_AGE_US &&
                      (!ch->gate_enabled ||
                       (ch->template_payload[ch->gate_byte_offset] & ch->gate_mask) == ch->gate_expect);
        uint8_t header[5];
        memcpy(header, ch->template_header, 5);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (!usable || ch->template_seq != s1) {
            ch->not_armed_count++;
            continue;
        }

        uint32_t seq = ch->prepared_seq;
        if (seq == ch->prepared_used_seq) {
            ch->not_armed_count++;
            continue;
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        ch->prepared_used_seq = seq;   // claimed: used here or not at all
        const prepared_payload_t *p = &ch->prepared[seq & 1u];
        if (p->cycle != cycle_count || (uint32_t)(now - p->time_us) > INJECT_PAYLOAD_MAX_AGE_US) {
            ch->stale_count++;
            continue;
        }

        uint8_t *buf = ch->inject_buf;
        uint16_t frame_len = (uint16_t)(5 + p->len + 3);
        memcpy(buf, header, 5);
        buf[4] = (uint8_t)((buf[4] & 0xC0) | (cycle_count & 0x3F));
        memcpy(buf + 5, p->payload, p->len);
        fix_flexray_frame_crc(buf, frame_len);
        inject_frame(buf, frame_len, ch->direction);
        ch->armed = true;
        ch->armed_at_us = now;
        ch->armed_words = 1u + (frame_len + 3u) / 4u;

        // Publish what went out
        ch->fired_seq++;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        ch->fired_len = frame_len;
        memcpy(ch->fired_frame, buf, frame_len);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        ch->fired_seq++;

        ch->inject_fire_count++;
        ch->last_fire_time_us = now;
        ch->last_fire_time_valid = true;
    }
}

// Core1 main loop: clears the arm once the forwarder has sent the frame, or withdraws
// a frame it never started (the target's slot stayed empty) before it can land on a
// later frame.
void __time_critical_func(injection_guard_task)(void)
{
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        injection_channel_state_t *ch = &injection_channels[i];
        if (!ch->armed) {
            continue;
        }
        bool to_fr1 = ch->direction == INJECT_DIRECTION_TO_FR1;
        uint sm = to_fr1 ? sm_forwarder_with_injector_to_fr1 : sm_forwarder_with_injector_to_fr2;
        uint chan = (uint)(to_fr1 ? dma_inject_chan_to_fr1 : dma_inject_chan_to_fr2);
        // TRANS_COUNT's top nibble is the RP2350 DMA trigger mode, not part of the count.
        uint32_t queued = pio_sm_get_tx_fifo_level(pio_forwarder_with_injector, sm) +
                          (dma_channel_is_busy(chan) ? (dma_channel_hw_addr(chan)->transfer_count & 0x0FFFFFFFu) : 0u);
        if (queued == 0u) {
            ch->armed = false;   // sent
            continue;
        }
        if ((uint32_t)(time_us_32() - ch->armed_at_us) <= INJECT_ARM_TIMEOUT_US) {
            continue;
        }
        if (queued >= ch->armed_words) {
            // Nothing taken: the forwarder never entered injector mode. Withdraw it.
            dma_channel_abort(chan);
            pio_sm_clear_fifos(pio_forwarder_with_injector, sm);
            ch->aborted_count++;
            ch->armed = false;
        }
        // Otherwise it is mid-frame; let it finish.
    }
}

void injection_channel_get_funnel(uint8_t idx, injection_channel_funnel_t *out)
{
    if (idx >= MAX_INJECTION_CHANNELS) {
        *out = (injection_channel_funnel_t){0};
        return;
    }
    injection_channel_state_t *ch = &injection_channels[idx];
    out->configured = ch->configured;
    out->payload_id = ch->payload_id;
    out->target_id = ch->target_id;
    out->cycle_mask = ch->cycle_mask;
    out->cycle_base = ch->cycle_base;
    out->source_mask = ch->source_mask;
    out->direction = ch->direction;
    out->gate_enabled = ch->gate_enabled;
    out->payload_rx = ch->payload_rx_count;
    out->payload_overwritten = ch->payload_overwritten_count;
    out->payload_rejected = ch->payload_rejected_count;
    out->trigger_id = ch->trigger_id;
    out->trigger = ch->trigger_count;
    out->full_match = ch->full_match_count;
    out->not_armed = ch->not_armed_count;
    out->stale = ch->stale_count;
    out->aborted = ch->aborted_count;
    out->inject_fire = ch->inject_fire_count;
    out->last_fire_time_valid = ch->last_fire_time_valid;
    out->last_fire_time_us = ch->last_fire_time_us;
}

bool injection_channel_take_fired(uint8_t idx, uint8_t *frame_out, uint16_t *len_out, uint32_t *last_seq)
{
    if (idx >= MAX_INJECTION_CHANNELS) {
        return false;
    }
    injection_channel_state_t *ch = &injection_channels[idx];
    uint32_t s1 = ch->fired_seq;
    if ((s1 & 1u) || s1 == *last_seq) {
        return false;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint16_t len = ch->fired_len;
    if (len > sizeof(ch->fired_frame)) {
        return false;
    }
    memcpy(frame_out, ch->fired_frame, len);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (ch->fired_seq != s1) {
        return false;   // core1 overwrote it mid-copy; the next one will come through
    }
    *last_seq = s1;
    *len_out = len;
    return true;
}

void setup_forwarder_with_injector(PIO pio,
    uint rx_pin_from_fr1, uint tx_pin_to_fr2,
    uint rx_pin_from_fr2, uint tx_pin_to_fr1)
{
    pio_forwarder_with_injector = pio;
    uint offset = pio_add_program(pio, &flexray_forwarder_with_injector_program);
    sm_forwarder_with_injector_to_fr1 = pio_claim_unused_sm(pio, true);
    sm_forwarder_with_injector_to_fr2 = pio_claim_unused_sm(pio, true);

    flexray_forwarder_with_injector_program_init(pio, sm_forwarder_with_injector_to_fr2, offset, rx_pin_from_fr1, tx_pin_to_fr2);
    flexray_forwarder_with_injector_program_init(pio, sm_forwarder_with_injector_to_fr1, offset, rx_pin_from_fr2, tx_pin_to_fr1);
    setup_dma();
}
