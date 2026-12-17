#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <limits>

namespace dice_roller
{

inline std::array<uint8_t, 8> encode_float32_le(const float value)
{
  static_assert(sizeof(float) == sizeof(uint32_t), "float must be 32-bit");
  static_assert(std::numeric_limits<float>::is_iec559, "float must be IEEE 754");

  uint32_t bits = 0U;
  std::memcpy(&bits, &value, sizeof(bits));

  std::array<uint8_t, 8> data{};
  data[0] = static_cast<uint8_t>((bits >> 0U) & 0xFFU);
  data[1] = static_cast<uint8_t>((bits >> 8U) & 0xFFU);
  data[2] = static_cast<uint8_t>((bits >> 16U) & 0xFFU);
  data[3] = static_cast<uint8_t>((bits >> 24U) & 0xFFU);
  return data;
}

inline float decode_float32_le(const std::array<uint8_t, 8> & data)
{
  static_assert(sizeof(float) == sizeof(uint32_t), "float must be 32-bit");
  static_assert(std::numeric_limits<float>::is_iec559, "float must be IEEE 754");

  const uint32_t bits =
    static_cast<uint32_t>(data[0]) |
    (static_cast<uint32_t>(data[1]) << 8U) |
    (static_cast<uint32_t>(data[2]) << 16U) |
    (static_cast<uint32_t>(data[3]) << 24U);
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

}  // namespace dice_roller
