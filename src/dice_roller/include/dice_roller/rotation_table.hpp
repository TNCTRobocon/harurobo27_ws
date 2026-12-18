#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <utility>

namespace dice_roller
{

enum class ExtraOperation : uint8_t
{
  NONE = 0U,
  FRONT = 1U,
  BACK = 2U
};

struct RotationPlan
{
  float angle_delta_deg;
  ExtraOperation extra_operation;
};

using FacePair = std::pair<uint8_t, uint8_t>;  // {right_face, left_face}

inline const std::map<FacePair, RotationPlan> & rotation_table()
{
  static const std::map<FacePair, RotationPlan> table{
    {{1U, 2U}, { 90.0F, ExtraOperation::BACK}},
    {{1U, 3U}, { 90.0F, ExtraOperation::BACK}},
    {{1U, 4U}, { 90.0F, ExtraOperation::BACK}},
    {{1U, 5U}, { 90.0F, ExtraOperation::BACK}},

    {{2U, 1U}, {-90.0F, ExtraOperation::BACK}},
    {{2U, 3U}, {  0.0F, ExtraOperation::NONE}},
    {{2U, 4U}, {180.0F, ExtraOperation::NONE}},
    {{2U, 6U}, { 90.0F, ExtraOperation::FRONT}},

    {{3U, 1U}, {-90.0F, ExtraOperation::BACK}},
    {{3U, 2U}, {180.0F, ExtraOperation::NONE}},
    {{3U, 5U}, {  0.0F, ExtraOperation::NONE}},
    {{3U, 6U}, { 90.0F, ExtraOperation::FRONT}},

    {{4U, 1U}, {-90.0F, ExtraOperation::BACK}},
    {{4U, 2U}, {  0.0F, ExtraOperation::NONE}},
    {{4U, 5U}, {180.0F, ExtraOperation::NONE}},
    {{4U, 6U}, { 90.0F, ExtraOperation::FRONT}},

    {{5U, 1U}, {-90.0F, ExtraOperation::BACK}},
    {{5U, 3U}, {180.0F, ExtraOperation::NONE}},
    {{5U, 4U}, {  0.0F, ExtraOperation::NONE}},
    {{5U, 6U}, { 90.0F, ExtraOperation::FRONT}},

    {{6U, 2U}, {-90.0F, ExtraOperation::FRONT}},
    {{6U, 3U}, {-90.0F, ExtraOperation::FRONT}},
    {{6U, 4U}, {-90.0F, ExtraOperation::FRONT}},
    {{6U, 5U}, {-90.0F, ExtraOperation::FRONT}},
  };
  return table;
}

inline std::optional<RotationPlan> find_rotation_plan(
  const uint8_t right_face, const uint8_t left_face)
{
  const auto it = rotation_table().find({right_face, left_face});
  if (it == rotation_table().end()) {
    return std::nullopt;
  }
  return it->second;
}

}  // namespace dice_roller
