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
 * @brief Speed and turn rate of the segment conf1 -> conf2 as the field speed limit edges see them.
 *
 * Difference quotients like EdgeVelocity (exact_arc_length option); the direction of motion is the sign of
 * the motion projected on the heading of conf1 (EdgeVelocity smooths it by fast_sigmoid); the magnitude is
 * not scaled by the sigmoid, so the wheel speed is not underestimated for short steps.
 */
inline void fieldSegmentVelocity(const VertexPose* conf1, const VertexPose* conf2, const VertexTimeDiff* deltaT,
                                 const TebConfig& cfg, double& vel, double& omega)
{
  const Eigen::Vector2d deltaS = conf2->estimate().position() - conf1->estimate().position();

  double dist = deltaS.norm();
  const double angle_diff = g2o::normalize_theta(conf2->theta() - conf1->theta());
  if (cfg.trajectory.exact_arc_length && angle_diff != 0)
  {
    double radius = dist/(2*sin(angle_diff/2));
    dist = fabs( angle_diff * radius ); // actual arg length!
  }

  const double proj = deltaS.x()*cos(conf1->theta()) + deltaS.y()*sin(conf1->theta());
  vel = (proj >= 0 ? dist : -dist) / deltaT->estimate();
  omega = angle_diff / deltaT->estimate();
}

/**
 * @class EdgeFieldSpeedLimit
 * @brief Edge limiting the drive-wheel speed of a car-like robot by steering angle (collision monitor field ladder).
 *
 * The edge depends on three vertices \f$ \mathbf{s}_i, \mathbf{s}_{ip1}, \Delta T_i \f$ and minimizes: \n
 * \f$ \min \textrm{penaltyAbove}( s_w, limit(\delta) ) \cdot weight \f$. \n
 * \e v and \e omega are computed like in EdgeVelocity (see fieldSegmentVelocity()). \n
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
    double vel, omega;
    fieldSegmentVelocity(static_cast<const VertexPose*>(_vertices[0]), static_cast<const VertexPose*>(_vertices[1]),
                         static_cast<const VertexTimeDiff*>(_vertices[2]), *cfg_, vel, omega);

    _error[0] = field_speed_limit::penalty(cfg_->field_speed_limit, vel, omega, cfg_->robot.wheelbase, cfg_->optim.penalty_epsilon);

    TEB_ASSERT_MSG(std::isfinite(_error[0]), "EdgeFieldSpeedLimit::computeError() _error[0]=%f\n", _error[0]);
  }

public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

};

/**
 * @class EdgeFieldSpeedLimitAnticipation
 * @brief The speed of segment i against the steering of a later segment j (field_speed_limit.anticipation_s).
 *
 * The drive brakes late and the wheel turns at a limited rate, while the collision monitor checks the
 * commanded steering against the measured (still high) drive-wheel speed. With only EdgeFieldSpeedLimit TEB
 * brakes and turns in at the same moment and the monitor holds the wheel and cuts the speed (kauf-amr3
 * 2026-12-11 06:17:47). This edge asks the speed of segment i to fit the steering of segment j already,
 * see field_speed_limit::anticipatedPenalty(). \n
 * Vertices: pose i, pose i+1, dt i, [pose j,] pose j+1, dt j (pose j is pose i+1 for j = i+1 and is then
 * not repeated: g2o needs distinct vertices per edge). Use setSegments(). \n
 * The dimension of the error / cost vector is 1.
 * @see TebOptimalPlanner::AddEdgesFieldSpeedLimit
 * @remarks Do not forget to call setTebConfig()
 */
class EdgeFieldSpeedLimitAnticipation : public BaseTebMultiEdge<1, double>
{
public:

  EdgeFieldSpeedLimitAnticipation()
  {
    this->resize(6);
  }

  /**
   * @brief Set the vertices of segment i (pose_i -> pose_i1, dt_i) and segment j (pose_j -> pose_j1, dt_j), j > i.
   */
  void setSegments(VertexPose* pose_i, VertexPose* pose_i1, VertexTimeDiff* dt_i, VertexPose* pose_j,
                   VertexPose* pose_j1, VertexTimeDiff* dt_j)
  {
    adjacent_ = pose_j == pose_i1;
    this->resize(adjacent_ ? 5 : 6);
    this->setVertex(0, pose_i);
    this->setVertex(1, pose_i1);
    this->setVertex(2, dt_i);
    int k = 3;
    if (!adjacent_)
      this->setVertex(k++, pose_j);
    this->setVertex(k++, pose_j1);
    this->setVertex(k, dt_j);
  }

  /**
   * @brief Actual cost function
   */
  void computeError()
  {
    TEB_ASSERT_MSG(cfg_, "You must call setTebConfig on EdgeFieldSpeedLimitAnticipation()");
    const VertexPose* pose_i = static_cast<const VertexPose*>(_vertices[0]);
    const VertexPose* pose_i1 = static_cast<const VertexPose*>(_vertices[1]);
    const VertexTimeDiff* dt_i = static_cast<const VertexTimeDiff*>(_vertices[2]);
    const int k = adjacent_ ? 2 : 3;
    const VertexPose* pose_j = adjacent_ ? pose_i1 : static_cast<const VertexPose*>(_vertices[3]);
    const VertexPose* pose_j1 = static_cast<const VertexPose*>(_vertices[k + 1]);
    const VertexTimeDiff* dt_j = static_cast<const VertexTimeDiff*>(_vertices[k + 2]);

    double v_i, omega_i, v_j, omega_j;
    fieldSegmentVelocity(pose_i, pose_i1, dt_i, *cfg_, v_i, omega_i);
    fieldSegmentVelocity(pose_j, pose_j1, dt_j, *cfg_, v_j, omega_j);

    _error[0] = field_speed_limit::anticipatedPenalty(cfg_->field_speed_limit, v_i, v_j, omega_j, cfg_->robot.wheelbase,
                                                      cfg_->optim.penalty_epsilon);

    TEB_ASSERT_MSG(std::isfinite(_error[0]), "EdgeFieldSpeedLimitAnticipation::computeError() _error[0]=%f\n", _error[0]);
  }

private:
  bool adjacent_ = false;  //!< segment j directly follows segment i (shares pose i+1)

public:

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

};

} // end namespace

#endif // EDGE_FIELD_SPEED_LIMIT_H_
