/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Logivations GmbH.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the conditions of the
 *  BSD license of this package are met.
 *
 * Notes:
 * The following class is derived from a class defined by the
 * g2o-framework. g2o is licensed under the terms of the BSD License.
 * Refer to the base class source for detailed licensing information.
 *********************************************************************/

#ifndef EDGE_FIELD_SPEED_LIMIT_H_
#define EDGE_FIELD_SPEED_LIMIT_H_

#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/g2o_types/vertex_timediff.h"
#include "teb_local_planner/g2o_types/base_teb_edges.h"
#include "teb_local_planner/field_speed_limit.h"
#include "teb_local_planner/teb_config.h"
#include "teb_local_planner/misc.h"

#include <cmath>

namespace teb_local_planner
{

/**
 * @class EdgeFieldSpeedLimit
 * @brief Edge limiting the drive-wheel speed of a car-like robot by steering angle (collision monitor field ladder).
 *
 * The edge depends on three vertices \f$ \mathbf{s}_i, \mathbf{s}_{ip1}, \Delta T_i \f$ and minimizes: \n
 * \f$ \min \textrm{penaltyAbove}( s_w, limit(\delta) ) \cdot weight \f$. \n
 * \e v and \e omega are computed like in EdgeVelocity (difference quotients, exact_arc_length option). \n
 * \e delta = atan2(L*omega, |v|) is the steering angle and \e s_w = sqrt(v^2 + (L*omega)^2) the speed of
 * the steered drive wheel at distance L = wheelbase from base_link. \n
 * \e limit is the continuous forward ladder (see field_speed_limit::forwardLimit()) when the robot moves
 * forward (motion projected on the heading of the first pose >= 0, the sign EdgeVelocity uses) and the
 * backward cap otherwise. \n
 * \e weight can be set using setInformation(). \n
 * The dimension of the error / cost vector is 1.
 * @see TebOptimalPlanner::AddEdgesFieldSpeedLimit, FieldSpeedLimitConfig
 * @remarks Do not forget to call setTebConfig()
 */
class EdgeFieldSpeedLimit : public BaseTebMultiEdge<1, double>
{
public:

  /**
   * @brief Construct edge.
   */
  EdgeFieldSpeedLimit()
  {
    this->resize(3); // Since we derive from a g2o::BaseMultiEdge, set the desired number of vertices
  }

  /**
   * @brief Actual cost function
   */
  void computeError()
  {
    TEB_ASSERT_MSG(cfg_, "You must call setTebConfig on EdgeFieldSpeedLimit()");
    const VertexPose* conf1 = static_cast<const VertexPose*>(_vertices[0]);
    const VertexPose* conf2 = static_cast<const VertexPose*>(_vertices[1]);
    const VertexTimeDiff* deltaT = static_cast<const VertexTimeDiff*>(_vertices[2]);

    const Eigen::Vector2d deltaS = conf2->estimate().position() - conf1->estimate().position();

    double dist = deltaS.norm();
    const double angle_diff = g2o::normalize_theta(conf2->theta() - conf1->theta());
    if (cfg_->trajectory.exact_arc_length && angle_diff != 0)
    {
      double radius = dist/(2*sin(angle_diff/2));
      dist = fabs( angle_diff * radius ); // actual arg length!
    }

    // direction of motion as in EdgeVelocity (there smoothed by fast_sigmoid); the magnitude is not scaled
    // by the sigmoid, so the wheel speed is not underestimated for short steps
    const double proj = deltaS.x()*cos(conf1->theta()) + deltaS.y()*sin(conf1->theta());
    const double vel = (proj >= 0 ? dist : -dist) / deltaT->estimate();
    const double omega = angle_diff / deltaT->estimate();

    _error[0] = field_speed_limit::penalty(cfg_->field_speed_limit, vel, omega, cfg_->robot.wheelbase, cfg_->optim.penalty_epsilon);

    TEB_ASSERT_MSG(std::isfinite(_error[0]), "EdgeFieldSpeedLimit::computeError() _error[0]=%f\n", _error[0]);
  }

public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

};

} // end namespace

#endif // EDGE_FIELD_SPEED_LIMIT_H_
