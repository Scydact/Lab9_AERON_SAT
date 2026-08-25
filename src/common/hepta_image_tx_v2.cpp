#include "hepta_image_tx_v2.h"

#include "hepta_com_base.h"
#include "hepta_image_tx.h"

#include <string.h>


namespace {

constexpr uint8_t kMagic0 = 0x48;  // 'H'
constexpr uint8_t kMagic1 = 0x50;  // 'P'

constexpr uint8_t kPacketTypeStart       = 0x01;
constexpr uint8_t kPacketTypeData        = 0x02;
constexpr uint8_t kPacketTypeEnd         = 0x03;
constexpr uint8_t kPacketTypeError       = 0x04;
// v1's whole-image parity (0x05) is not used by v2 -- v2 streams only ever
// carry GROUP_PARITY packets.
constexpr uint8_t kPacketTypeGroupParity = 0x06;

constexpr uint8_t kFormatJpeg = 0x01;
constexpr uint8_t kProtocolVersion = 2;

constexpr size_t kHeaderSize = 11;
constexpr uint32_t kImageMarkerSettleMs = 20;

// START payload: v1's 11 bytes (format, image id, image size, image CRC16,
// data payload size) plus v2's extension fields. A v1-only parser reads
// just the first 11 and ignores the rest.
constexpr size_t kStartPayloadV1Size = 11;
constexpr size_t kStartPayloadV2Size = 18;  // +1 version, +2 group_size,
                                             // +2 group_count,
                                             // +2 nominal_interval_ms

// GROUP_PARITY payload: a 6-byte self-describing header (group index, first
// and last DATA seq covered) followed by the XOR bytes. Self-describing so
// a receiver can attempt recovery even if it never saw this group's START
// or some of its DATA packets in order.
constexpr size_t kGroupParityDescriptorSize = 6;
constexpr size_t kMaxPacketPayload = kGroupParityDescriptorSize + HeptaImageTxV2::kMaxPayloadCap;

// Minimal valid 1x1 grey JPEG for protocol testing without a camera (same
// fixture as HeptaImageTx's v1 test image).
static const uint8_t kTestJpeg[] = {
  0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01,
  0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43,
  0x00, 0x08, 0x06, 0x06, 0x07, 0x06, 0x05, 0x08, 0x07, 0x07, 0x07, 0x09,
  0x09, 0x08, 0x0A, 0x0C, 0x14, 0x0D, 0x0C, 0x0B, 0x0B, 0x0C, 0x19, 0x12,
  0x13, 0x0F, 0x14, 0x1D, 0x1A, 0x1F, 0x1E, 0x1D, 0x1A, 0x1C, 0x1C, 0x20,
  0x24, 0x2E, 0x27, 0x20, 0x22, 0x2C, 0x23, 0x1C, 0x1C, 0x28, 0x37, 0x29,
  0x2C, 0x30, 0x31, 0x34, 0x34, 0x34, 0x1F, 0x27, 0x39, 0x3D, 0x38, 0x32,
  0x3C, 0x2E, 0x33, 0x34, 0x32, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x00, 0x01,
  0x00, 0x01, 0x01, 0x01, 0x11, 0x00, 0xFF, 0xC4, 0x00, 0x14, 0x00, 0x01,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x08, 0xFF, 0xC4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3F, 0x00,
  0x7F, 0xFF, 0xD9
};

bool g_random_seeded = false;

void ensure_random_seeded(void) {
  if (!g_random_seeded) {
    randomSeed(micros());
    g_random_seeded = true;
  }
}

void write_le16(uint8_t* buf, uint16_t value) {
  buf[0] = static_cast<uint8_t>(value & 0xFF);
  buf[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

void write_le32(uint8_t* buf, uint32_t value) {
  buf[0] = static_cast<uint8_t>(value & 0xFF);
  buf[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
  buf[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
  buf[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

HeptaImageTxV2::Config sanitize_config(const HeptaImageTxV2::Config& config) {
  HeptaImageTxV2::Config c = config;
  if (c.payload_max == 0 || c.payload_max > HeptaImageTxV2::kMaxPayloadCap) {
    c.payload_max = HeptaImageTxV2::kMaxPayloadCap;
  }
  if (c.parity_group_size == 0) {
    c.parity_group_size = 1;
  }
  if (c.start_repeat_count == 0) {
    c.start_repeat_count = 1;
  }
  return c;
}

uint16_t calc_packet_crc(uint8_t type,
                         uint16_t seq,
                         uint16_t total,
                         uint16_t len,
                         const uint8_t* payload) {
  uint8_t crc_buf[1 + 2 + 2 + 2 + kMaxPacketPayload];
  size_t offset = 0;

  crc_buf[offset++] = type;
  write_le16(crc_buf + offset, seq);
  offset += 2;
  write_le16(crc_buf + offset, total);
  offset += 2;
  write_le16(crc_buf + offset, len);
  offset += 2;

  if (payload != nullptr && len > 0) {
    memcpy(crc_buf + offset, payload, len);
    offset += len;
  }

  return HeptaImageTx::crc16_ccitt_false(crc_buf, offset);
}

bool send_image_packet(HeptaComBase& com,
                       uint8_t type,
                       uint16_t seq,
                       uint16_t total,
                       const uint8_t* payload,
                       uint16_t len,
                       const HeptaImageTxV2::Config& config) {
  if (len > kMaxPacketPayload) {
    return false;
  }

  uint16_t crc = calc_packet_crc(type, seq, total, len, payload);

  uint8_t header[kHeaderSize];
  header[0] = kMagic0;
  header[1] = kMagic1;
  header[2] = type;
  write_le16(header + 3, seq);
  write_le16(header + 5, total);
  write_le16(header + 7, len);
  write_le16(header + 9, crc);

  if (!com.send(header, sizeof(header))) {
    return false;
  }

  if (payload != nullptr && len > 0) {
    if (!com.send(payload, len)) {
      return false;
    }
  }

  // Transparent-mode XBee has no flow control on this board. Jitter on top
  // of the base gap avoids sustained UART bursts overrunning either radio's
  // buffer and desynchronizes repeatable collisions with other senders.
  ensure_random_seeded();
  uint32_t jitter_ms = config.inter_packet_delay_jitter_ms > 0
      ? static_cast<uint32_t>(random(0, static_cast<long>(config.inter_packet_delay_jitter_ms) + 1))
      : 0;
  delay(config.inter_packet_delay_base_ms + jitter_ms);
  return true;
}

bool send_start_packet(HeptaComBase& com,
                       uint16_t total_packet_count,
                       uint16_t image_id,
                       uint32_t image_size,
                       uint16_t image_crc,
                       uint16_t group_count,
                       const HeptaImageTxV2::Config& config) {
  uint8_t payload[kStartPayloadV2Size];
  payload[0] = kFormatJpeg;
  write_le16(payload + 1, image_id);
  write_le32(payload + 3, image_size);
  write_le16(payload + 7, image_crc);
  write_le16(payload + 9, config.payload_max);

  // v2 extension, ignored by a v1-only parser (which reads only the first
  // 11 bytes): protocol version + enough of the v2 plan for a receiver to
  // seed a progress bar / ETA before it has measured anything itself.
  payload[kStartPayloadV1Size] = kProtocolVersion;
  write_le16(payload + kStartPayloadV1Size + 1, config.parity_group_size);
  write_le16(payload + kStartPayloadV1Size + 3, group_count);
  uint16_t nominal_interval_ms = static_cast<uint16_t>(
      config.inter_packet_delay_base_ms + config.inter_packet_delay_jitter_ms / 2);
  write_le16(payload + kStartPayloadV1Size + 5, nominal_interval_ms);

  return send_image_packet(com, kPacketTypeStart, 0, total_packet_count,
                           payload, sizeof(payload), config);
}

uint16_t data_packet_count_for_size(uint32_t image_size, uint16_t payload_max) {
  return static_cast<uint16_t>((image_size + payload_max - 1) / payload_max);
}

uint16_t group_count_for_data_packets(uint16_t data_packet_count, uint16_t group_size) {
  return static_cast<uint16_t>((data_packet_count + group_size - 1) / group_size);
}

// Sends `data_seq`'s current parity group's GROUP_PARITY packet if the
// group just completed (either it's full, or this was the image's last
// DATA packet), then clears `parity` and advances `*group_start_seq` ready
// for the next group. `group_index` is the running 1-based group counter.
bool maybe_flush_parity_group(HeptaComBase& com,
                              uint8_t* parity,
                              uint16_t data_seq,
                              uint16_t* group_start_seq,
                              uint16_t* group_index,
                              bool is_last_data_packet,
                              uint16_t total_packet_count,
                              const HeptaImageTxV2::Config& config) {
  bool group_full = (data_seq - *group_start_seq + 1) >= config.parity_group_size;
  if (!group_full && !is_last_data_packet) {
    return true;
  }

  (*group_index)++;
  write_le16(parity + 0, *group_index);
  write_le16(parity + 2, *group_start_seq);
  write_le16(parity + 4, data_seq);

  if (!send_image_packet(com, kPacketTypeGroupParity, *group_index, total_packet_count,
                         parity, static_cast<uint16_t>(kGroupParityDescriptorSize + config.payload_max),
                         config)) {
    return false;
  }

  memset(parity, 0, kMaxPacketPayload);
  *group_start_seq = data_seq + 1;
  return true;
}

bool send_data_and_parity_from_buffer(HeptaComBase& com,
                                      const uint8_t* data,
                                      uint32_t image_size,
                                      uint16_t total_packet_count,
                                      uint16_t data_packet_count,
                                      const HeptaImageTxV2::Config& config) {
  uint8_t parity[kMaxPacketPayload] = {0};
  uint16_t group_start_seq = 1;
  uint16_t group_index = 0;

  for (uint16_t i = 0; i < data_packet_count; i++) {
    uint32_t offset = static_cast<uint32_t>(i) * config.payload_max;
    uint16_t len = config.payload_max;
    if (offset + len > image_size) {
      len = static_cast<uint16_t>(image_size - offset);
    }

    uint16_t data_seq = i + 1;
    for (uint16_t j = 0; j < len; j++) {
      parity[kGroupParityDescriptorSize + j] ^= data[offset + j];
    }

    if (!send_image_packet(com, kPacketTypeData, data_seq, total_packet_count,
                           data + offset, len, config)) {
      return false;
    }

    if (!maybe_flush_parity_group(com, parity, data_seq, &group_start_seq, &group_index,
                                  i + 1 == data_packet_count, total_packet_count, config)) {
      return false;
    }
  }

  return true;
}

bool send_data_and_parity_from_file(HeptaComBase& com,
                                    File& file,
                                    uint32_t image_size,
                                    uint16_t total_packet_count,
                                    uint16_t data_packet_count,
                                    const HeptaImageTxV2::Config& config) {
  uint8_t buf[HeptaImageTxV2::kMaxPayloadCap];
  uint8_t parity[kMaxPacketPayload] = {0};
  uint16_t group_start_seq = 1;
  uint16_t group_index = 0;

  if (!file.seek(0)) {
    return false;
  }

  for (uint16_t i = 0; i < data_packet_count; i++) {
    uint32_t offset = static_cast<uint32_t>(i) * config.payload_max;
    uint16_t len = config.payload_max;
    if (offset + len > image_size) {
      len = static_cast<uint16_t>(image_size - offset);
    }

    size_t read_len = file.read(buf, len);
    if (read_len != len) {
      return false;
    }

    uint16_t data_seq = i + 1;
    for (uint16_t j = 0; j < len; j++) {
      parity[kGroupParityDescriptorSize + j] ^= buf[j];
    }

    if (!send_image_packet(com, kPacketTypeData, data_seq, total_packet_count,
                           buf, len, config)) {
      return false;
    }

    if (!maybe_flush_parity_group(com, parity, data_seq, &group_start_seq, &group_index,
                                  i + 1 == data_packet_count, total_packet_count, config)) {
      return false;
    }
  }

  return true;
}

bool send_end_and_footer(HeptaComBase& com,
                         uint16_t total_packet_count,
                         const HeptaImageTxV2::Config& config) {
  if (!send_image_packet(com, kPacketTypeEnd, total_packet_count - 1, total_packet_count,
                         nullptr, 0, config)) {
    return false;
  }

  com.send("\nIMG_END\n");
  return true;
}

bool send_picture_from_buffer(HeptaComBase& com,
                              const uint8_t* data,
                              uint32_t image_size,
                              uint16_t image_crc,
                              uint16_t image_id,
                              const HeptaImageTxV2::Config& raw_config) {
  HeptaImageTxV2::Config config = sanitize_config(raw_config);
  uint16_t data_packet_count = data_packet_count_for_size(image_size, config.payload_max);
  uint16_t group_count = group_count_for_data_packets(data_packet_count, config.parity_group_size);
  uint16_t total_packet_count = static_cast<uint16_t>(1 + data_packet_count + group_count + 1);

  com.send("IMG_BEGIN\n");
  delay(kImageMarkerSettleMs);

  for (uint8_t i = 0; i < config.start_repeat_count; i++) {
    if (!send_start_packet(com, total_packet_count, image_id, image_size, image_crc,
                           group_count, config)) {
      return false;
    }
  }

  if (!send_data_and_parity_from_buffer(com, data, image_size, total_packet_count,
                                        data_packet_count, config)) {
    return false;
  }

  return send_end_and_footer(com, total_packet_count, config);
}

bool send_picture_from_file(HeptaComBase& com,
                            File& file,
                            uint32_t image_size,
                            uint16_t image_crc,
                            uint16_t image_id,
                            const HeptaImageTxV2::Config& raw_config) {
  HeptaImageTxV2::Config config = sanitize_config(raw_config);
  uint16_t data_packet_count = data_packet_count_for_size(image_size, config.payload_max);
  uint16_t group_count = group_count_for_data_packets(data_packet_count, config.parity_group_size);
  uint16_t total_packet_count = static_cast<uint16_t>(1 + data_packet_count + group_count + 1);

  com.send("IMG_BEGIN\n");
  delay(kImageMarkerSettleMs);

  for (uint8_t i = 0; i < config.start_repeat_count; i++) {
    if (!send_start_packet(com, total_packet_count, image_id, image_size, image_crc,
                           group_count, config)) {
      return false;
    }
  }

  if (!send_data_and_parity_from_file(com, file, image_size, total_packet_count,
                                      data_packet_count, config)) {
    return false;
  }

  return send_end_and_footer(com, total_packet_count, config);
}

bool crc16_file_contents(File& file, uint16_t* out_crc) {
  uint8_t buf[HeptaImageTxV2::kMaxPayloadCap];
  uint16_t crc = 0xFFFF;

  if (!file.seek(0)) {
    return false;
  }

  while (true) {
    int read_len = file.read(buf, sizeof(buf));
    if (read_len < 0) {
      return false;
    }
    if (read_len == 0) {
      break;
    }
    crc = HeptaImageTx::crc16_ccitt_false_update(crc, buf, static_cast<size_t>(read_len));
  }

  *out_crc = crc;
  return true;
}

}  // namespace


bool HeptaImageTxV2::send_jpeg_buffer(HeptaComBase& com,
                                      const uint8_t* data,
                                      uint32_t size,
                                      uint16_t image_id,
                                      const Config& config) {
  if (data == nullptr || size == 0) {
    send_error(com, ERROR_IMAGE_NOT_AVAILABLE);
    return false;
  }

  uint16_t image_crc = HeptaImageTx::crc16_ccitt_false(data, size);
  return send_picture_from_buffer(com, data, size, image_crc, image_id, config);
}

bool HeptaImageTxV2::send_jpeg_file(HeptaComBase& com,
                                    File& file,
                                    uint16_t image_id,
                                    const Config& config) {
  if (!file) {
    send_error(com, ERROR_IMAGE_NOT_AVAILABLE);
    return false;
  }

  uint32_t image_size = file.size();
  if (image_size == 0) {
    send_error(com, ERROR_IMAGE_NOT_AVAILABLE);
    return false;
  }

  uint16_t image_crc = 0;
  if (!crc16_file_contents(file, &image_crc)) {
    send_error(com, ERROR_INTERNAL_BUFFER);
    return false;
  }

  return send_picture_from_file(com, file, image_size, image_crc, image_id, config);
}

void HeptaImageTxV2::send_error(HeptaComBase& com, uint8_t error_code) {
  // ERROR packet framing is unchanged by protocol version.
  HeptaImageTx::send_error(com, error_code);
}

bool HeptaImageTxV2::send_test_jpeg(HeptaComBase& com, const Config& config) {
  return send_jpeg_buffer(com, kTestJpeg, sizeof(kTestJpeg), 0, config);
}
