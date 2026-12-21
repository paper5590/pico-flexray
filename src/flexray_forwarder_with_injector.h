#ifndef FLEXRAY_FORWARDER_WITH_INJECTOR_H
#define FLEXRAY_FORWARDER_WITH_INJECTOR_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "flexray_injection_channels.h"

#define INJECT_DIRECTION_TO_FR1 0
#define INJECT_DIRECTION_TO_FR2 1

void setup_forwarder_with_injector(PIO pio,
    uint rx_pin_from_fr1, uint tx_pin_to_fr2,
    uint rx_pin_from_fr2, uint tx_pin_to_fr1);

// Top-level kill switch for all channels (CMD_INJECTOR_ENABLE).
void injector_set_enabled(bool enabled);
bool injector_is_enabled(void);

// ===========================================================================
// Adjacency-triggered whole-frame injection channels
//
// A channel replaces genuine target_id frames relayed from source_mask's side, in
// cycles where (cycle & cycle_mask) == cycle_base, with whole frames built from the
// host's payload (sent on the channel's payload_id). It fires at the end of
// trigger_id, the frame in the slot before the target, in the same cycle. Channels
// sharing a target_id must have disjoint cycle sets (one per phase of a multiplexed
// frame); each has its own payload slot.
// ===========================================================================

// The only source/direction pairs a channel can use: genuine frame from FR1 injected
// toward FR2, or from FR2 toward FR1.
bool injection_channel_route_valid(uint8_t source_mask, uint8_t direction);

// True if some cycle c satisfies both (c & mask_a) == base_a and (c & mask_b) == base_b.
bool injection_cycle_sets_intersect(uint8_t mask_a, uint8_t base_a, uint8_t mask_b, uint8_t base_b);

typedef enum {
    INJ_CFG_OK = 0,
    INJ_CFG_BAD_ARG = 1,        // bad route / IDs / cycle_base outside cycle_mask / gate offset
    INJ_CFG_CYCLE_OVERLAP = 2,  // another channel on this target_id shares a cycle
    INJ_CFG_ID_IN_USE = 3,      // payload_id taken by another target's channel, or it / target_id
                                // is an ID another target's channel already stands for
    INJ_CFG_NO_SPACE = 4,       // all MAX_INJECTION_CHANNELS in use
} injection_cfg_result_t;

// Configure (or reconfigure) a channel. Channels are keyed by payload_id (the 11-bit
// CAN ID the host sends payloads on): an existing channel with the same payload_id and
// target_id is reconfigured in place. Several channels may share a target_id if their
// cycle sets are disjoint. Reconfiguring drops the cached genuine frame and any pending
// payload. *slot_out (optional) gets the channel index on success.
injection_cfg_result_t injection_channel_configure(uint16_t payload_id, uint16_t target_id, uint16_t trigger_id,
                                                   uint8_t source_mask, uint8_t direction,
                                                   uint8_t cycle_mask, uint8_t cycle_base,
                                                   bool gate_enabled, uint8_t gate_byte_offset,
                                                   uint8_t gate_mask, uint8_t gate_expect, uint8_t *slot_out);

// Removes the channel whose payload_id == id; if there is none, every channel whose
// target_id == id. Returns how many were removed.
uint8_t injection_channel_unconfigure(uint16_t id);

// Core0: the host's payload on payload_id (bytes past len are taken from the genuine
// frame). Used at most once, only in the next cycle of that channel's cycle set after
// the genuine frame it was built from. False if no channel has this payload_id, no
// genuine frame has been seen in the channel's cycles yet, or len is out of range.
bool injection_channel_submit_payload(uint16_t payload_id, const uint8_t *payload, uint16_t len);

// Core0: called for every valid non-null parsed frame, so channels cache the genuine
// target's header (for the injected frame) and payload (gate, padding).
void injection_channel_observe_frame(uint8_t source, uint16_t frame_id, uint8_t cycle_count,
                                     uint16_t frame_length, const uint8_t *captured_bytes);

// Core1: from the streamer's frame-end interrupt, with the ended frame's header.
void injection_on_frame_end(const uint8_t *header);

// Core1: from the main loop; finishes or withdraws armed injections.
void injection_guard_task(void);

// Per-channel diagnostic counters. idx must be < MAX_INJECTION_CHANNELS.
typedef struct {
    bool configured;
    uint16_t payload_id;
    uint16_t target_id;
    uint16_t trigger_id;
    uint8_t cycle_mask;
    uint8_t cycle_base;
    uint8_t source_mask;
    uint8_t direction;
    bool gate_enabled;
    uint32_t trigger;      // trigger frames seen
    uint32_t full_match;   // ...in a target cycle with the injector on
    uint32_t not_armed;    // ...no fresh genuine target, gate closed, no new payload, or
                           //    another channel's frame still queued toward the same side
    uint32_t stale;        // ...a payload, but for another cycle or too old
    uint32_t aborted;      // fired but never started by the forwarder (withdrawn)
    uint32_t inject_fire;
    bool last_fire_time_valid;
    uint32_t last_fire_time_us;
    uint32_t payload_rx;           // payloads accepted on payload_id
    uint32_t payload_overwritten;  // ...that replaced one no trigger had claimed yet
    uint32_t payload_rejected;     // received on payload_id but refused (no genuine frame yet / too long)
} injection_channel_funnel_t;

void injection_channel_get_funnel(uint8_t idx, injection_channel_funnel_t *out);

// Core0: fetch the most recent frame (header + payload + CRC) channel idx injected, if
// it is newer than *last_seq (updated on success). Used to forward injected frames to
// the comma so logs show what the car really received.
bool injection_channel_take_fired(uint8_t idx, uint8_t *frame_out, uint16_t *len_out, uint32_t *last_seq);

#endif // FLEXRAY_FORWARDER_WITH_INJECTOR_H
