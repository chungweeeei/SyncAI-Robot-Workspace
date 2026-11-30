// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SYNCAI_MPPI_CONTROLLER__MOTION_MODELS_HPP_
#define SYNCAI_MPPI_CONTROLLER__MOTION_MODELS_HPP_

#include <xtensor/xmasked_view.hpp>
#include <xtensor/xmath.hpp>
#include <xtensor/xnoalias.hpp>
#include <xtensor/xview.hpp>

#include <cstdint>
#include <string>

#include "syncai_mppi_controller/models/control_sequence.hpp"
#include "syncai_mppi_controller/models/state.hpp"
#include "syncai_mppi_controller/tools/parameters_handler.hpp"
#include "syncai_util/yaw_response.hpp"

namespace mppi
{

/**
 * @class mppi::MotionModel
 * @brief Abstract motion model for modeling a vehicle
 */
class MotionModel
{
public:
  /**
    * @brief Constructor for mppi::MotionModel
    */
  MotionModel() = default;

  /**
    * @brief Destructor for mppi::MotionModel
    */
  virtual ~MotionModel() = default;

  /**
   * @brief With input velocities, find the vehicle's output velocities
   * @param state Contains control velocities to use to populate vehicle velocities
   */
  virtual void predict(models::State & state)
  {
    using namespace xt::placeholders;  // NOLINT
    xt::noalias(xt::view(state.vx, xt::all(), xt::range(1, _))) =
      xt::view(state.cvx, xt::all(), xt::range(0, -1));

    xt::noalias(xt::view(state.wz, xt::all(), xt::range(1, _))) =
      xt::view(state.cwz, xt::all(), xt::range(0, -1));

    // Not upstream (2026-11-27): the yaw rate the body turns at for each
    // commanded one (syncai_util/yaw_response.hpp has why). The commands
    // (cwz) are what goes out; the trajectories are integrated from what the
    // gait makes of them, so a correction inside the dead band is predicted
    // to turn nothing. Column 0 is the measured rate and stays.
    if (yaw_response_.active()) {
      auto realised = xt::view(state.wz, xt::all(), xt::range(1, _));
      for (auto & w : realised) {
        w = static_cast<float>(yaw_response_.rate(w));
      }
    }

    if (isHolonomic()) {
      xt::noalias(xt::view(state.vy, xt::all(), xt::range(1, _))) =
        xt::view(state.cvy, xt::all(), xt::range(0, -1));
    }
  }

  /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
  virtual bool isHolonomic() = 0;

  /**
   * @brief Apply hard vehicle constraints to a control sequence
   * @param control_sequence Control sequence to apply constraints to
   */
  virtual void applyConstraints(models::ControlSequence & /*control_sequence*/) {}

  /**
   * @brief The gait's measured yaw response predict() maps the commands through
   * (empty: the identity, upstream's assumption)
   */
  void setYawResponse(const syncai_util::YawResponse & response) { yaw_response_ = response; }

  const syncai_util::YawResponse & yawResponse() const { return yaw_response_; }

protected:
  syncai_util::YawResponse yaw_response_;
};

/**
 * @class mppi::DiffDriveMotionModel
 * @brief Differential drive motion model
 */
class DiffDriveMotionModel : public MotionModel
{
public:
  /**
    * @brief Constructor for mppi::DiffDriveMotionModel
    */
  DiffDriveMotionModel() = default;

  /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
  bool isHolonomic() override
  {
    return false;
  }
};

// DiffDrive is the only model (2026-10-28): upstream's Omni and Ackermann
// were never configured. isHolonomic() and the vy paths behind it stay, so
// restoring Omni (the quadruped can strafe; see the README's motion_model
// row) is a subclass returning true plus its branch in
// Optimizer::setMotionModel().

}  // namespace mppi

#endif  // SYNCAI_MPPI_CONTROLLER__MOTION_MODELS_HPP_
