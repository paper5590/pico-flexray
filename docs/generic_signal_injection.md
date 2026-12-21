### Generic signal injection

Beyond passive forwarding, this firmware can replace a FlexRay frame with one
built from a host-supplied payload, without knowing anything about the signal's
meaning. This is aimed at commanding a real vehicle from an external controller
(e.g. openpilot) rather than just observing it — **read the safety notes below
before using this on a vehicle you're driving.**

#### How it works: adjacency-triggered whole frames

Up to `MAX_INJECTION_CHANNELS` (default 4, see `src/flexray_injection_channels.h`)
independent channels can be configured at runtime, each replacing one FlexRay
frame ID (`target_id`) relayed from one side, in the cycles where
`(cycle & cycle_mask) == cycle_base`. Several channels can share a target if
their cycle sets are disjoint: one per phase of a multiplexed frame, each with
its own payload ID and payload slot. Nothing vehicle-specific is compiled in. For
a configured channel, the firmware:
1. Caches the latest genuine (non-null) target frame from the channel's source
   side, in the channel's cycles: its header is reused for the injected frame,
   its payload pads a short host payload and feeds the gate check.
2. Prepares each host payload (CAN ID = the channel's `payload_id`, `target_id`
   unless configured otherwise) for the next matching cycle
   after that genuine frame, i.e. the frame the host built it from.
3. At the end of `trigger_id` — the frame in the slot before the target, same
   cycle — in a matching cycle, with a payload prepared for exactly this cycle,
   builds the whole frame (header with this cycle, the payload, frame CRC) and
   hands it to the forwarder relaying toward the other side. The forwarder sends
   it from header byte 0 in place of the next frame it relays, the genuine
   target. There is no mid-frame splice and no byte race: the time from the
   trigger's end to the target's start is at least the rest of the trigger's
   slot.

The schedule has to cooperate: the trigger must be the last frame before the
target in those cycles, and no other frame may arrive from the target's side in
between (the host checks this against the inventory). As guards, a channel only
fires if the genuine target was seen in the last 100 ms, each payload is used at
most once and only in its cycle, and a frame the forwarder hasn't started within
1 ms is withdrawn so it can't land on a later frame.

The host owns the entire payload's content and meaning — multiplexing,
counters, checksums, bit-packing, everything. Firmware never parses any of it.
Adding or changing a spoofed signal is a host-side (e.g. openpilot
car-interface) change, never a firmware rebuild.

#### Transport on the harness box: CAN-FD (primary) and USB (bench)

In a car the comma talks to the box only over CAN-FD on panda bus 1: injection
payloads are ordinary CAN frames addressed to the channel's 11-bit payload ID
(by default the mirrored FlexRay ID), and
channel configuration etc. are `CMD` frames -- see
[`docs/canfd_protocol.md`](docs/canfd_protocol.md). The USB operations below remain
for bench tooling; `0x91`/`0x92`/`0x94` now go through the same command handler as
CAN-FD (so enabling the injector over USB is likewise refused unless the box is in
MITM and has a fresh host heartbeat -- panda.py's normal heartbeat counts), and
`0x95`/`0x96` pass a raw `CMD` frame in and read its `CMD_ACK` back.

##### Transport: EP3 OUT is real panda CAN packets; everything else is a control transfer

The vendor bulk endpoints (EP3 OUT / EP1 IN) match real panda's endpoint
numbers **and** wire format exactly — `CANPACKET_HEAD_SIZE`-byte header
(`(dlc<<4)|(bus<<1)|fd`, little-endian address, XOR checksum) plus data, the
same framing `panda/python/__init__.py`'s `pack_can_buffer`/
`unpack_can_buffer` produce/consume. This means **boardd/panda.py's normal
`can_send()` works against this device unmodified**: a packet whose address
matches a configured channel's `payload_id` (by default its `target_id`) is routed straight into
`injection_channel_submit_payload()` — submitting an override looks exactly
like sending a normal CAN message to the mirrored ID, no FlexRay-specific
protocol knowledge needed on the host's normal CAN-send path.

One consequence: since real panda's wire protocol only supports a fixed set
of DLC-coded lengths (`0,1,2,...,8,12,16,20,24,32,48,64`), a DBC message
representing a FlexRay-mirrored channel's payload must be sized to exactly
one of those — pad or trim as needed, there's no way to send an arbitrary
length like 33 bytes through this path.

Everything that *isn't* "submit a payload for a configured channel" —
channel configuration and a manual/debug submit path — goes over **vendor control transfers** (control endpoint 0)
instead, so it can't collide with real CAN packet bytes on EP3. All
multi-byte integers are little-endian.

```
PANDA_FLEXRAY_CHANNEL_CONFIGURE (bRequest 0x92): Configure (or reconfigure) a channel
  data: [u8 version][u8 field_len][field_len bytes of fields]

  version: high nibble = major, low nibble = minor.
    - Major must be 2 or 3; anything else rejects the whole message.
    - Minor is informational only (logged), never blocks parsing.
  fields (major version 2, 12 bytes):
    u16 target_id       -- FlexRay frame ID to replace
    u16 trigger_id      -- the frame in the slot before target_id (same cycle)
    u8  source_mask      -- FROM_FR1/FROM_FR2: the side the genuine target arrives on
    u8  direction         -- INJECT_DIRECTION_TO_FR1/2: the other side, where the
                              injected frame goes out
    u8  cycle_mask
    u8  cycle_base        -- match when (cycle_count & cycle_mask) == cycle_base
    u8  gate_enabled       -- 0/1
    u8  gate_byte_offset   -- payload byte to check (only if gate_enabled)
    u8  gate_mask
    u8  gate_expect        -- channel only fires when
                              (last_genuine_payload[gate_byte_offset] & gate_mask) == gate_expect
  fields (major version 3, 14 bytes): the 12 above, then
    u16 payload_id      -- 11-bit CAN ID this channel's payloads arrive on
                           (0 = target_id; v2 always uses target_id)
  If field_len is longer than the version's size (a future minor version's
  added fields), the extra trailing bytes are ignored by firmware that doesn't
  know them. Rules for sharing a target and for payload_id: docs/canfd_protocol.md,
  "CHANNEL_CONFIGURE".

PANDA_FLEXRAY_CHANNEL_SUBMIT (bRequest 0x93): Submit a channel's payload manually
  data: [u16 payload_id][u16 len][len bytes payload]
  Manual/debug path only -- the primary path for a real openpilot
  integration is a normal CAN send on EP3 (see above), which reaches
  injection_channel_submit_payload() automatically without this op. Useful
  for bench-test tooling that doesn't want to speak the full real-panda CAN
  packet format. No schema/version. Same rules as a CAN-sent payload: for the
  next matching cycle after the last genuine frame, used at most once.

PANDA_FLEXRAY_CHANNEL_UNCONFIGURE (bRequest 0x94): Remove a channel's configuration
  wValue = payload_id (or a target_id: removes all of its channels), no data stage

PANDA_FLEXRAY_INJECTOR_ENABLE (bRequest 0x91): Enable/disable the injector
  wValue = enabled (0/1), no data stage

(bRequest 0x90, the old compiled-in trigger table's override push, is retired.)
```

A channel only ever fires when: it's configured, the injector is enabled, its
trigger frame just ended in a matching cycle, a genuine target was seen in the
last 100 ms (its header and length are reused), a payload prepared for exactly
this cycle is waiting, and its gate condition (if any) passes against the latest
genuine frame.

