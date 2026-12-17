#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "dice_roller/can_codec.hpp"

TEST(CanCodec, EncodesAndDecodesFloat32LittleEndian)
{
  const auto data = dice_roller::encode_float32_le(90.0F);
  EXPECT_EQ(data[0], 0x00U);
  EXPECT_EQ(data[1], 0x00U);
  EXPECT_EQ(data[2], 0xB4U);
  EXPECT_EQ(data[3], 0x42U);
  EXPECT_FLOAT_EQ(dice_roller::decode_float32_le(data), 90.0F);
}

TEST(CanCodec, PreservesNegativeValues)
{
  const auto data = dice_roller::encode_float32_le(-90.0F);
  EXPECT_FLOAT_EQ(dice_roller::decode_float32_le(data), -90.0F);
}

TEST(CanCodec, UsesOnlyTheFirstFourBytes)
{
  auto data = dice_roller::encode_float32_le(12.5F);
  data[4] = 0xAAU;
  data[5] = 0xBBU;
  data[6] = 0xCCU;
  data[7] = 0xDDU;
  EXPECT_FLOAT_EQ(dice_roller::decode_float32_le(data), 12.5F);
}
