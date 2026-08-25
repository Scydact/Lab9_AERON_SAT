# Image downlink protocol v2

Sender: [common/hepta_image_tx_v2.h](../../common/hepta_image_tx_v2.h) /
[hepta_image_tx_v2.cpp](../../common/hepta_image_tx_v2.cpp), used via
`HeptaComBase::downlink_image_file_v2()`. v1 ([hepta_image_tx.h](../../common/hepta_image_tx.h),
`downlink_image_file()`) is unchanged and still available.

## Why v2 exists

v1's loss tolerance (one whole-image XOR parity packet, fixed 64-byte
payload, fixed 10 ms inter-packet delay) targets a **weak-signal** link. It
does little for a **contended** link — many XBee pairs sharing a room and,
even on separate PANs, contending for the same RF channel. Under contention
you lose packets to collisions, not marginal SNR, and you tend to lose more
than one per image. v2 targets that failure mode specifically:

| Change | Why it helps under contention |
|---|---|
| Tunable `payload_max` (default 80 B, above v1's fixed 64 B — see [below](#tuning-heptaimagetxv2config) for why) | Per-packet RF overhead (MAC header, ACK round-trip, inter-frame spacing) is roughly fixed regardless of payload size, so a *smaller* payload mostly just means *more packets paying that fixed cost* — more independent chances to collide. A larger payload keeps packet count down without giving up recovery, since recovery now comes from the group size, not the payload size. |
| Grouped XOR parity (default one group per 4 DATA packets) instead of one global parity packet | Recovers one loss **per group**, not one loss total — tolerates several losses spread across an image |
| Fixed inter-packet delay by default (`jitter_ms=0`); jitter available (`inter_packet_delay_jitter_ms>0`) if needed | A fixed gap is enough when packet count itself is already back near v1's level (see below); turn jitter on only if a deployment's losses show a periodic pattern suggesting synchronized collisions with another fixed-cadence sender |

**A smaller `payload_max` is not automatically "more hardened."** The first
version of this doc recommended `payload_max=32`/`parity_group_size=8`, on
the theory that a shorter frame has a smaller collision window. Measured
against a real transfer, that config sent **~2.2x v1's packet count and took
~4.5x as long** for the same image — packet count matters more than
per-packet duration once per-packet fixed overhead dominates, so
fragmenting further made total RF exposure worse, not better. The current
defaults instead spend the redundancy budget on a smaller *parity group*
(cheap: one packet per group) rather than a smaller *payload* (expensive:
doubles DATA packet count outright), landing near v1's packet count while
still recovering more loss than v1 ever could. See
[Tuning](#tuning-heptaimagetxv2config) for the numbers.

None of this replaces getting the RF link itself right first — unicast
addressing (not broadcast), a channel not shared with a dozen other pairs,
and TX power sized to the actual range (lower, not higher, at very short
range) all still matter more than any of the above. v2 is what's left to
harden once those are already correct.

## Wire format

Same packet framing as v1 — nothing below is a breaking change to the
header:

```
MAGIC(2)='H','P'  TYPE(1)  SEQ(2 LE)  TOTAL(2 LE)  LEN(2 LE)  CRC16(2 LE)  PAYLOAD(LEN)
```

CRC16 is CRC-16/CCITT-FALSE over `TYPE+SEQ+TOTAL+LEN+PAYLOAD` (identical
algorithm and input construction as v1 — see
[HeptaImageTx::crc16_ccitt_false](../../common/hepta_image_tx.h)).

### Packet types

| Type | Value | v1 | v2 |
|---|---|---|---|
| START | `0x01` | yes | yes, extended payload (below) |
| DATA | `0x02` | yes | yes, unchanged |
| END | `0x03` | yes | yes, unchanged |
| ERROR | `0x04` | yes | yes, unchanged (protocol-version-agnostic) |
| PARITY (whole-image XOR) | `0x05` | yes | **not used** |
| GROUP\_PARITY (per-group XOR) | `0x06` | — | yes, v2-only |

A stream is IMG\_BEGIN\n ... IMG\_END\n, exactly as v1.

### START payload (18 bytes; v1 readers see the first 11 and ignore the rest)

| Offset | Bytes | Field | Notes |
|---:|---:|---|---|
| 0 | 1 | `format` | `0x01` = JPEG (same as v1) |
| 1 | 2 | `image_id` | LE16 |
| 3 | 4 | `image_size` | LE32, total JPEG bytes |
| 7 | 2 | `image_crc16` | LE16, CRC of the whole image |
| 9 | 2 | `data_payload_size` | LE16 = `payload_max` used for this transfer |
| 11 | 1 | `protocol_version` | `2` |
| 12 | 2 | `parity_group_size` | LE16, DATA packets per group |
| 14 | 2 | `group_count` | LE16, total GROUP\_PARITY packets to expect |
| 16 | 2 | `nominal_interval_ms` | LE16, `base + jitter/2` — see [Progress/ETA](#progress-bar--eta) |

A v1 parser (`payload.length >= 11`, reads only offsets 0–10) decodes this
unchanged. It just never sees offsets 11–17, so it has no way to know
GROUP\_PARITY packets exist.

### DATA payload

Unchanged from v1: up to `payload_max` bytes of the image, `SEQ` = 1-based
chunk index. **Byte offset of chunk `SEQ` is `(SEQ-1) * payload_max`** —
this holds regardless of any GROUP\_PARITY packets interleaved in the
stream, because DATA's SEQ numbering is independent of GROUP\_PARITY's (see
[Sequence numbering](#sequence-numbering-important) below).

### GROUP\_PARITY payload (`6 + payload_max` bytes)

Self-describing, so a receiver can attempt recovery even without having
seen this group's START or all of its DATA packets:

| Offset | Bytes | Field |
|---:|---:|---|
| 0 | 2 | `group_index` (LE16, 1-based) |
| 2 | 2 | `first_data_seq` (LE16, inclusive) |
| 4 | 2 | `last_data_seq` (LE16, inclusive) |
| 6 | `payload_max` | XOR of every DATA payload in `[first_data_seq, last_data_seq]`, zero-padded per packet the same way v1's whole-image parity is (a short final packet only affects the first `len` parity bytes) |

`SEQ` in the packet header equals `group_index` for this packet; `TOTAL` is
the same stream-wide total every other packet in the transfer carries.

### Sequence numbering (important)

DATA and GROUP\_PARITY have **independent** SEQ spaces that both start at 1
— e.g. GROUP\_PARITY packet with header `SEQ=1` is not related to DATA
packet `SEQ=1` except by coincidence of numbering. Always disambiguate by
`TYPE` first:

- `TYPE=DATA, SEQ=n` → the `n`th image chunk, byte offset `(n-1)*payload_max`.
- `TYPE=GROUP_PARITY, SEQ=g` → the `g`th parity group; its own payload's
  `first_data_seq`/`last_data_seq` say which DATA SEQs it covers.

A receiver counting **distinct packets received** for progress purposes
must key on the `(TYPE, SEQ)` pair, not `SEQ` alone — v1 didn't need this
(its one PARITY packet had a SEQ value, `data_count+1`, that never
collided with any DATA SEQ), but v2's GROUP\_PARITY SEQ range does overlap
DATA's.

### `TOTAL`

Every packet in the stream carries the same `TOTAL`, computed as:

```
TOTAL = 1 (START, counted once even though sent start_repeat_count times)
      + data_packet_count
      + group_count
      + 1 (END)
```

This is the number of **distinct** `(TYPE, SEQ)` frames the receiver should
expect to see (excluding the redundant extra START sends) — use it directly
as the denominator for a progress bar.

## Loss recovery (receiver-side algorithm, not yet implemented anywhere)

For each group `g` with `[first_data_seq, last_data_seq]`:

1. If all DATA packets in the range and the group's GROUP\_PARITY packet
   were received: no recovery needed, but you may use the parity as an
   integrity check (recompute the XOR and compare).
2. If exactly one DATA packet in the range is missing and the GROUP\_PARITY
   packet was received: recovered payload = GROUP\_PARITY payload XOR every
   other received DATA payload in the range (byte-by-byte, per v1's
   existing recovery logic — see the viewer's `image_assembler.js`, whose
   single-group case this generalizes).
3. If 2+ DATA packets in the range are missing, or the GROUP\_PARITY packet
   itself is missing: that group is unrecoverable — same "damaged image"
   outcome v1 already has, just scoped to one group's byte range instead of
   the whole image.

This lets a partially-lossy transfer recover several groups' worth of loss
instead of at most one packet total.

## Preparation for progress bar / ETA / live preview (viewer-side, not yet implemented)

None of these need further firmware changes — the fields above already
carry what's needed. This section documents the intended approach for
whoever implements it (likely in the
[HEPTA-SAT-Serial_Monitor](https://github.com/HEPTA-SAT-TRAINING/HEPTA-SAT-Serial_Monitor)
viewer's `packet.js` / `image_assembler.js`).

### Progress bar

Track a `Set` of `"${type}:${seq}"` keys as frames arrive (excluding a
second identical START). Progress = `set.size / TOTAL` (from the first
START seen). Optionally break it down as "`data_received`/`data_packet_count`
DATA, `groups_received`/`group_count` parity groups" for a more informative
display than one bar.

### Estimated time left

Two-stage estimate, so the bar has a number from packet 1 instead of only
after several samples:

1. **Before you've timed anything**: `remaining_ms = (TOTAL - received) * nominal_interval_ms`, straight from the extended START payload (`nominal_interval_ms` is already the sender's `base + jitter/2`, i.e. its own expected average gap).
2. **Once a few packets have arrived**: replace `nominal_interval_ms` with a
   measured moving average of actual inter-packet arrival time, which will
   naturally track real conditions (e.g. link retries stretching the
   effective rate) better than the static nominal value.

### Live preview

DATA payload is contiguous image bytes at a known offset
(`(seq-1)*payload_max`), independent of arrival order — so a receiver can
maintain a growing `Uint8Array` (or a sparse one, writing each DATA payload
directly to its offset as it arrives, out-of-order-safe) sized to
`image_size` from START, and periodically (e.g. every N newly-arrived DATA
packets, or every ~500 ms) attempt to decode the bytes received *so far* as
a JPEG for a rough live preview. Two caveats worth documenting up front so
the eventual implementation doesn't have to rediscover them:

- A truncated baseline JPEG typically decodes the top portion of the image
  and errors or garbles the rest — browsers vary in how gracefully they
  handle this. Treat a preview decode failure as "not enough data yet", not
  an error, until the final full-image decode (which already has its own
  damaged-image handling in the current viewer).
- Don't attempt a preview decode on every single packet — image decode is
  not free, and doing it on every single DATA packet would compete with the
  tight serial read/render loop the viewer already runs. Throttle it.

## Tuning `HeptaImageTxV2Config`

Measured for a ~20 KB image (physical packets = `start_repeat_count` +
`data_packet_count` + `group_count` + 1 END; "time" is inter-packet delay
only, not counting actual UART/RF transmit time):

| Config | Packets | Bytes over the air | Transfer time |
|---|---:|---:|---:|
| v1 (`payload=64`, whole-image parity) | 324 | 24,130 (1.18x) | 3.2 s |
| v2, first draft (`payload=32`, `group=8`, `base=15`, `jitter=10`) | 724 | 31,538 (1.54x) | 14.5 s |
| **v2, current defaults** (`payload=80`, `group=4`, `base=10`, `jitter=0`) | **324** | 29,602 (1.45x) | **~3.2 s** (fixed 10 ms gap, no jitter) |

The current defaults land at v1's packet count (so v1's collision exposure)
while recovering one loss per 4 DATA packets instead of v1's one loss
*total* — strictly better loss tolerance for less RF exposure than the
first-draft config. The extra ~1.45x bytes (vs. v1's 1.18x) is the actual
cost of that recovery capability — the GROUP\_PARITY packets — not
fragmentation waste.

Tune from here based on what you actually observe, not by shrinking
`payload_max` first:

```cpp
HeptaImageTxV2Config config;
config.payload_max = 80;                    // packet count ~ v1's; raise
                                              // toward kMaxPayloadCap (96) to
                                              // shave a few more packets off
config.parity_group_size = 4;                // lower = more recovery power,
                                              // one more packet per group
config.inter_packet_delay_base_ms = 10;
config.inter_packet_delay_jitter_ms = 0;      // set >0 only if losses show a
                                              // periodic pattern suggesting
                                              // synchronized collisions
config.start_repeat_count = 3;

com.downlink_image_file_v2("/picture_dl.jpg", /*image_id=*/0, config);
```

If losses are still frequent at these defaults, prefer lowering
`parity_group_size` over lowering `payload_max` — it buys more recovery for
one extra packet per group, instead of doubling DATA packet count outright.

## Compatibility

- A v1-only receiver still correctly reconstructs the image body from a v2
  stream's DATA packets (same framing, same byte-offset rule) — it just
  can't recover any loss (GROUP\_PARITY is an unrecognized TYPE to it) and
  never sees the v2 START extension fields. It will *not* misbehave; it
  simply degrades to "no recovery," same as an unusually lossy v1 transfer.
- ERROR packets (`downlink_image_file_v2` failing before any data is sent)
  are byte-for-byte identical to v1's — `HeptaImageTxV2::send_error()`
  delegates to `HeptaImageTx::send_error()` rather than reimplementing them.
- v1 and v2 are separate library entry points (`downlink_image_file()` vs.
  `downlink_image_file_v2()`); nothing in this codebase switches between
  them automatically. [Lab6_satellite_integration_program.ino](../../../Lab6_satellite_integration_program.ino)
  exposes both side by side: `'1'` calls v1, `'2'` calls v2 (both downlink
  whatever picture `'p'` last captured, capturing one first if none exists).
