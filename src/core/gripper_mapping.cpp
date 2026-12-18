#include "g2/core/gripper_mapping.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g2 {

GripperMapping::GripperMapping(const GripperConfig& config)
    : table_(config.opening_table), open_position_(config.open_position), closed_position_(config.closed_position) {
  if (table_.size() < 2) throw std::invalid_argument("GripperMapping: opening table needs at least 2 rows");
  std::sort(table_.begin(), table_.end());
  for (size_t i = 1; i < table_.size(); ++i) {
    if (table_[i].first == table_[i - 1].first) {
      throw std::invalid_argument("GripperMapping: duplicate positions in the opening table");
    }
  }
  for (const auto& row : table_) max_opening_ = std::max(max_opening_, row.second);
}

double GripperMapping::positionToOpening(double position) const {
  if (position <= table_.front().first) return table_.front().second;
  if (position >= table_.back().first) return table_.back().second;
  for (size_t i = 1; i < table_.size(); ++i) {
    if (position <= table_[i].first) {
      const auto& [p0, w0] = table_[i - 1];
      const auto& [p1, w1] = table_[i];
      const double s = (position - p0) / (p1 - p0);
      return w0 + s * (w1 - w0);
    }
  }
  return table_.back().second;
}

double GripperMapping::openingToPosition(double opening) const {
  // The opening decreases monotonically from the open position to the closed position.
  opening = std::clamp(opening, 0.0, max_opening_);
  double best_pos = table_.back().first;
  for (size_t i = 1; i < table_.size(); ++i) {
    const auto& [p0, w0] = table_[i - 1];
    const auto& [p1, w1] = table_[i];
    const double lo = std::min(w0, w1);
    const double hi = std::max(w0, w1);
    if (opening >= lo && opening <= hi) {
      if (hi - lo < 1e-12) return p0;
      const double s = (opening - w0) / (w1 - w0);
      return p0 + s * (p1 - p0);
    }
  }
  // Outside the table range: pick the closest end.
  const double front_err = std::abs(table_.front().second - opening);
  const double back_err = std::abs(table_.back().second - opening);
  best_pos = front_err < back_err ? table_.front().first : table_.back().first;
  return best_pos;
}

}  // namespace g2
