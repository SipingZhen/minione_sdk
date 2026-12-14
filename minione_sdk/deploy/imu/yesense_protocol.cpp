#include "yesense_protocol.hpp"

#include <algorithm>

namespace yesense {
namespace {

// Yesense standard binary output, as used by livelybot_hardware_sdk's yesense_imu.
constexpr std::array<std::uint8_t, 2> kHeader{0x59, 0x53};
constexpr std::size_t kPayloadLengthOffset = 4;
constexpr std::size_t kPayloadOffset = 5;
constexpr std::size_t kFrameOverhead = kPayloadOffset + 2;
constexpr std::uint8_t kAccelerationId = 0x10;
constexpr std::uint8_t kAngularVelocityId = 0x20;
constexpr std::uint8_t kEulerId = 0x40;
constexpr std::uint8_t kQuaternionId = 0x41;

// All four supported fields use signed little-endian integers scaled by 1e-6.
template <std::size_t N>
std::array<double, N> decode_values(const std::uint8_t* data) {
  std::array<double, N> values{};
  for (std::size_t axis = 0; axis < N; ++axis, data += 4) {
    const auto bits = std::uint32_t{data[0]} | (std::uint32_t{data[1]} << 8) |
                      (std::uint32_t{data[2]} << 16) | (std::uint32_t{data[3]} << 24);
    std::int64_t value = bits;
    if (bits & 0x80000000u) {
      value -= 0x100000000LL;
    }
    values[axis] = value * 1e-6;
  }
  return values;
}

bool checksum_matches(const std::uint8_t* frame, std::size_t payload_size) {
  const std::size_t checksum_offset = kPayloadOffset + payload_size;
  std::uint8_t ck1 = 0;
  std::uint8_t ck2 = 0;
  for (std::size_t index = kHeader.size(); index < checksum_offset; ++index) {
    ck1 += frame[index];
    ck2 += ck1;
  }
  return ck1 == frame[checksum_offset] && ck2 == frame[checksum_offset + 1];
}

std::optional<Sample> decode_payload(const std::uint8_t* data, std::size_t size) {
  Sample sample;
  while (size > 0) {
    if (size < 2 || data[1] > size - 2) {
      return std::nullopt;
    }

    const auto id = data[0];
    const auto field_size = data[1];
    const auto* field = data + 2;
    if (id == kAccelerationId && field_size == 12) {
      sample.acceleration = decode_values<3>(field);
    } else if (id == kAngularVelocityId && field_size == 12) {
      sample.angular_velocity_deg = decode_values<3>(field);
    } else if (id == kEulerId && field_size == 12) {
      sample.pitch_roll_yaw_deg = decode_values<3>(field);
    } else if (id == kQuaternionId && field_size == 16) {
      sample.quaternion_wxyz = decode_values<4>(field);
    }
    data += 2 + field_size;
    size -= 2 + field_size;
  }

  if (sample.acceleration || sample.angular_velocity_deg || sample.pitch_roll_yaw_deg ||
      sample.quaternion_wxyz) {
    return sample;
  }
  return std::nullopt;
}

}  // namespace

std::vector<Sample> FrameDecoder::consume(const std::uint8_t* data, std::size_t size) {
  std::vector<Sample> samples;
  if (size == 0) {
    return samples;
  }
  pending_.insert(pending_.end(), data, data + size);
  auto cursor = pending_.cbegin();
  const auto end = pending_.cend();

  while (cursor != end) {
    const auto header = std::search(cursor, end, kHeader.begin(), kHeader.end());
    if (header == end) {
      // Keep a possible first header byte for the next read.
      cursor = pending_.back() == kHeader.front() ? end - 1 : end;
      break;
    }
    cursor = header;
    if (end - cursor < static_cast<std::ptrdiff_t>(kFrameOverhead)) {
      break;
    }

    const auto* frame = &*cursor;
    const std::size_t payload_size = frame[kPayloadLengthOffset];
    const auto frame_size = static_cast<std::ptrdiff_t>(kFrameOverhead + payload_size);
    if (end - cursor < frame_size) {
      break;
    }
    if (!checksum_matches(frame, payload_size)) {
      ++checksum_errors_;
      ++cursor;
      continue;
    }

    if (auto sample = decode_payload(frame + kPayloadOffset, payload_size)) {
      sample->sequence = frame[2] | (std::uint16_t{frame[3]} << 8);
      samples.push_back(*sample);
    }
    cursor += frame_size;
  }

  pending_.erase(pending_.cbegin(), cursor);
  return samples;
}

}  // namespace yesense
