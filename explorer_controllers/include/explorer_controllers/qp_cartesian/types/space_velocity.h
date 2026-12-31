/*
 *  space_velocity.h
 *  Copyright (C) 2022 Orthopus
 *  All rights reserved.
 */
#ifndef CARTESIAN_CONTROLLER_SPACE_VELOCITY_H
#define CARTESIAN_CONTROLLER_SPACE_VELOCITY_H

#include "explorer_controllers/qp_cartesian/types/space_base.h"
#include "rclcpp/rclcpp.hpp"

namespace explorer_controllers
{
class SpaceVelocity : public SpaceBase
{
public:
  SpaceVelocity() : SpaceBase() {};
  SpaceVelocity(double (&raw_data)[7]) : SpaceBase(raw_data) {};

private:
};
}  // namespace explorer_controllers
#endif
