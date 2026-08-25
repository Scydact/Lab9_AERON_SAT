/**
 * @file hepta_image_tx_v2.h
 * @brief HP binary image downlink protocol v2 -- hardened for a lossy,
 * contended RF environment (many co-located XBee links, not just weak
 * signal).
 *
 * v2 reuses v1's packet framing (MAGIC 'H','P' + TYPE + SEQ + TOTAL + LEN +
 * CRC16, see hepta_image_tx.h) but changes three things that matter under
 * channel contention rather than a weak link:
 *
 *  - Smaller, tunable DATA payload (Config::payload_max) -- shorter airtime
 *    per frame means a smaller collision window.
 *  - Grouped XOR parity (Config::parity_group_size) -- one GROUP_PARITY
 *    packet per N DATA packets instead of v1's single whole-image parity
 *    packet, so more than one lost DATA packet per image is recoverable as
 *    long as no single group loses more than one.
 *  - Jittered inter-packet delay (Config::inter_packet_delay_*_ms) -- breaks
 *    up repeatable, fixed-cadence collisions with other senders.
 *
 * The START payload is v1's 11 bytes plus 7 trailing bytes (protocol
 * version, parity group size/count, nominal inter-packet interval). A
 * v1-only parser reads just the first 11 bytes and ignores the rest, so a
 * v2 stream's START/DATA/END packets still decode on an unmodified v1
 * receiver -- only GROUP_PARITY packets (an unknown TYPE) and the loss
 * recovery they provide are v2-only. The extra fields exist so a v2-aware
 * receiver can seed a progress bar / ETA display immediately, before it has
 * timed anything itself. Full wire format and receiver-side guidance
 * (including how to derive progress/ETA and a live preview from this
 * stream) are in docs/protocols/image-tx-v2.md.
 *
 * Sketches do not include this header directly; use
 * HeptaComBase::downlink_image_file_v2().
 */

#ifndef HEPTA_IMAGE_TX_V2_H
#define HEPTA_IMAGE_TX_V2_H

#include <Arduino.h>
#include <SD.h>

// Forward-declared, not included: HeptaImageTxV2's methods only take a
// HeptaComBase&, which doesn't need the full class definition here. This
// lets HeptaComBase's own header include this one (for Config's default
// argument) without a circular #include.
class HeptaComBase;

// Hard upper bound on HeptaImageTxV2Config::payload_max, used to size stack
// buffers. Not "kept small" on purpose -- see the defaults' rationale below,
// where a payload well above v1's fixed 64 bytes turned out to matter.
static constexpr uint16_t kHeptaImageTxV2MaxPayloadCap = 96;

/**
 * @brief Tunables for hardening a v2 image transfer against a noisy/
 * contended RF environment. Defaults favor reliability over throughput;
 * out-of-range values are clamped rather than causing a failed transfer.
 *
 * File-scope (not nested in HeptaImageTxV2): a nested struct's default
 * member initializers cannot back a default argument on its own enclosing
 * class's methods (the enclosing class isn't complete yet at that point).
 *
 * Defaults were re-tuned after measurement showed the original smaller-
 * payload/larger-group defaults (payload_max=32, parity_group_size=8) sent
 * ~2.2x v1's packet count and took ~4.5x as long to transmit for the same
 * image -- fragmenting further didn't shrink RF exposure, because per-packet
 * overhead (MAC header, ACK round-trip, inter-frame spacing) is roughly
 * fixed regardless of payload size, so halving payload_max roughly doubled
 * packet count for no real benefit, and grouped parity added packets v1
 * never sent at all. The current defaults instead trade a *larger* payload
 * (fewer, bigger packets -- packet count back near v1's level) for a
 * *smaller* parity group (more recovery power per packet actually spent)
 * -- both fewer total packets than the original defaults and stronger
 * recovery than v1's single whole-image parity. See
 * docs/protocols/image-tx-v2.md's "Tuning" section for the numbers this was
 * based on and for tuning it further against your own RF conditions.
 */
struct HeptaImageTxV2Config {
  // DATA payload bytes per packet (1..kHeptaImageTxV2MaxPayloadCap).
  uint16_t payload_max = 80;

  // DATA packets per XOR parity group. One lost DATA packet per group is
  // recoverable; 2+ losses in the same group are not. Smaller groups
  // recover more total loss, at the cost of one extra GROUP_PARITY packet
  // (and its airtime) per group.
  uint16_t parity_group_size = 4;

  // Delay after each packet is base + a uniformly random extra in
  // [0, inter_packet_delay_jitter_ms]. Jitter (when non-zero) exists to
  // desynchronize repeatable collisions against other senders running a
  // similar fixed-cadence loop; defaulted off (0) since packet count is
  // already back near v1's level (see the struct's rationale above) and a
  // plain fixed delay is fine for this deployment. Set jitter_ms > 0 if
  // transfers later show a periodic loss pattern suggesting synchronized
  // collisions with another sender.
  uint32_t inter_packet_delay_base_ms   = 10;
  uint32_t inter_packet_delay_jitter_ms = 0;

  // Redundant START sends. START is idempotent -- it only carries metadata
  // (image id/size/CRC, v2 parameters) -- and is needed to even begin
  // decoding, so it's worth resending a couple of times.
  uint8_t start_repeat_count = 3;
};


class HeptaImageTxV2 {
  public:
    static constexpr uint8_t ERROR_IMAGE_NOT_AVAILABLE   = 0x01;
    static constexpr uint8_t ERROR_CAMERA_CAPTURE_FAILED = 0x02;
    static constexpr uint8_t ERROR_IMAGE_SIZE_TOO_LARGE  = 0x03;
    static constexpr uint8_t ERROR_INTERNAL_BUFFER       = 0x04;

    static constexpr uint16_t kMaxPayloadCap = kHeptaImageTxV2MaxPayloadCap;
    using Config = HeptaImageTxV2Config;

    /** @brief Send an image already in RAM. */
    static bool send_jpeg_buffer(HeptaComBase& com,
                                 const uint8_t* data,
                                 uint32_t size,
                                 uint16_t image_id = 0,
                                 const Config& config = Config());

    /** @brief Send an image from an open SD file (seeked to start, read in
     *  Config::payload_max chunks; does not close the file). */
    static bool send_jpeg_file(HeptaComBase& com,
                               File& file,
                               uint16_t image_id = 0,
                               const Config& config = Config());

    /** @brief Send an IMG_BEGIN/ERROR/IMG_END sequence. Format is shared
     *  with v1 -- unchanged by protocol version. */
    static void send_error(HeptaComBase& com, uint8_t error_code);

    /** @brief Send a tiny built-in JPEG for protocol testing without a
     *  camera. */
    static bool send_test_jpeg(HeptaComBase& com, const Config& config = Config());
};

#endif /* HEPTA_IMAGE_TX_V2_H */
