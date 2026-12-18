// Conversion between the GDK gripper position (left_tool, -0.785 open .. 0 closed) and the
// finger opening in metres (piecewise-linear table from the OmniPicker kinematics).
#pragma once

#include "g2/core/config.hpp"

#include <utility>
#include <vector>

namespace g2 {

class GripperMapping {
 public:
  explicit GripperMapping(const GripperConfig& config);

  double positionToOpening(double position) const;
  double openingToPosition(double opening) const;
  double maxOpening() const { return max_opening_; }
  double openPosition() const { return open_position_; }
  double closedPosition() const { return closed_position_; }

 private:
  std::vector<std::pair<double, double>> table_;  // sorted by position
  double max_opening_ = 0.0;
  double open_position_ = 0.0;
  double closed_position_ = 0.0;
};

}  // namespace g2
