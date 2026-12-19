/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016,
 *  TU Dortmund - Institute of Control Theory and Systems Engineering.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the institute nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christoph Rösmann
 *********************************************************************/

#ifndef DISTANCE_CALCULATIONS_H
#define DISTANCE_CALCULATIONS_H

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <Eigen/StdVector>
#include "teb_local_planner/misc.h"


namespace teb_local_planner
{
  
//! Abbrev. for a container storing 2d points
typedef std::vector< Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> > Point2dContainer;

  
/**
 * @brief Helper function to obtain the closest point on a line segment w.r.t. a reference point
 * @param point 2D point
 * @param line_start 2D point representing the start of the line segment
 * @param line_end 2D point representing the end of the line segment
 * @return Closest point on the line segment
 */
inline Eigen::Vector2d closest_point_on_line_segment_2d(const Eigen::Ref<const Eigen::Vector2d>& point, const Eigen::Ref<const Eigen::Vector2d>& line_start, const Eigen::Ref<const Eigen::Vector2d>& line_end)
{
  Eigen::Vector2d diff = line_end - line_start;
  double sq_norm = diff.squaredNorm();
  
  if (sq_norm == 0)
    return line_start;

  double u = ((point.x() - line_start.x()) * diff.x() + (point.y() - line_start.y())*diff.y()) / sq_norm;
  
  if (u <= 0) return line_start;
  else if (u >= 1) return line_end;
  
  return line_start + u*diff;
}
  
/**
 * @brief Helper function to calculate the distance between a line segment and a point
 * @param point 2D point
 * @param line_start 2D point representing the start of the line segment
 * @param line_end 2D point representing the end of the line segment
 * @return minimum distance to a given line segment
 */
inline double distance_point_to_segment_2d(const Eigen::Ref<const Eigen::Vector2d>& point, const Eigen::Ref<const Eigen::Vector2d>& line_start, const Eigen::Ref<const Eigen::Vector2d>& line_end)
{
  return  (point - closest_point_on_line_segment_2d(point, line_start, line_end)).norm(); 
}
  
/**
 * @brief Helper function to check whether two line segments intersects
 * @param line1_start 2D point representing the start of the first line segment
 * @param line1_end 2D point representing the end of the first line segment
 * @param line2_start 2D point representing the start of the second line segment
 * @param line2_end 2D point representing the end of the second line segment
 * @param[out] intersection [optional] Write intersection point to destination (the value is only written, if both lines intersect, e.g. if the function returns \c true)
 * @return \c true if both line segments intersect
 */  
inline bool check_line_segments_intersection_2d(const Eigen::Ref<const Eigen::Vector2d>& line1_start, const Eigen::Ref<const Eigen::Vector2d>& line1_end, 
                                                const Eigen::Ref<const Eigen::Vector2d>& line2_start, const Eigen::Ref<const Eigen::Vector2d>& line2_end, Eigen::Vector2d* intersection = NULL)
{
  // http://stackoverflow.com/questions/563198/how-do-you-detect-where-two-line-segments-intersect
  double s_numer, t_numer, denom, t;
  Eigen::Vector2d line1 = line1_end - line1_start;
  Eigen::Vector2d line2 = line2_end - line2_start;
  
  denom = line1.x() * line2.y() - line2.x() * line1.y();
  if (denom == 0) return false; // Collinear
  bool denomPositive = denom > 0;

  Eigen::Vector2d aux = line1_start - line2_start;
  
  s_numer = line1.x() * aux.y() - line1.y() * aux.x();
  if ((s_numer < 0) == denomPositive)  return false; // No collision

  t_numer = line2.x() * aux.y() - line2.y() * aux.x();
  if ((t_numer < 0) == denomPositive)  return false; // No collision

  if (((s_numer > denom) == denomPositive) || ((t_numer > denom) == denomPositive)) return false; // No collision
  
  // Otherwise collision detected
  t = t_numer / denom;
  if (intersection)
  {
    *intersection = line1_start + t * line1;
  }

  return true;
}
  
  
/**
 * @brief Helper function to calculate the smallest distance between two line segments
 * @param line1_start 2D point representing the start of the first line segment
 * @param line1_end 2D point representing the end of the first line segment
 * @param line2_start 2D point representing the start of the second line segment
 * @param line2_end 2D point representing the end of the second line segment
 * @return smallest distance between both segments
*/  
inline double distance_segment_to_segment_2d(const Eigen::Ref<const Eigen::Vector2d>& line1_start, const Eigen::Ref<const Eigen::Vector2d>& line1_end, 
                                             const Eigen::Ref<const Eigen::Vector2d>& line2_start, const Eigen::Ref<const Eigen::Vector2d>& line2_end)
{
  // TODO more efficient implementation
  
  // check if segments intersect
  if (check_line_segments_intersection_2d(line1_start, line1_end, line2_start, line2_end))
    return 0;
  
  // check all 4 combinations
  std::array<double,4> distances;
  
  distances[0] = distance_point_to_segment_2d(line1_start, line2_start, line2_end);
  distances[1] = distance_point_to_segment_2d(line1_end, line2_start, line2_end);
  distances[2] = distance_point_to_segment_2d(line2_start, line1_start, line1_end);
  distances[3] = distance_point_to_segment_2d(line2_end, line1_start, line1_end);
  
  return *std::min_element(distances.begin(), distances.end());
}
  
  
/**
 * @brief Helper function to calculate the smallest distance between a point and a closed polygon
 * @param point 2D point
 * @param vertices Vertices describing the closed polygon (the first vertex is not repeated at the end)
 * @return smallest distance between point and polygon
*/    
inline double distance_point_to_polygon_2d(const Eigen::Vector2d& point, const Point2dContainer& vertices)
{
  double dist = HUGE_VAL;
    
  // the polygon is a point
  if (vertices.size() == 1)
  {
    return (point - vertices.front()).norm();
  }
    
  // check each polygon edge
  for (int i=0; i<(int)vertices.size()-1; ++i)
  {
      double new_dist = distance_point_to_segment_2d(point, vertices.at(i), vertices.at(i+1));
//       double new_dist = calc_distance_point_to_segment( position,  vertices.at(i), vertices.at(i+1));
      if (new_dist < dist)
        dist = new_dist;
  }

  if (vertices.size()>2) // if not a line close polygon
  {
    double new_dist = distance_point_to_segment_2d(point, vertices.back(), vertices.front()); // check last edge
    if (new_dist < dist)
      return new_dist;
  }
  
  return dist;
}  

/**
 * @brief Helper function to calculate the smallest distance between a line segment and a closed polygon
 * @param line_start 2D point representing the start of the line segment
 * @param line_end 2D point representing the end of the line segment
 * @param vertices Vertices describing the closed polygon (the first vertex is not repeated at the end)
 * @return smallest distance between point and polygon
*/    
inline double distance_segment_to_polygon_2d(const Eigen::Vector2d& line_start, const Eigen::Vector2d& line_end, const Point2dContainer& vertices)
{
  double dist = HUGE_VAL;
    
  // the polygon is a point
  if (vertices.size() == 1)
  {
    return distance_point_to_segment_2d(vertices.front(), line_start, line_end);
  }
    
  // check each polygon edge
  for (int i=0; i<(int)vertices.size()-1; ++i)
  {
      double new_dist = distance_segment_to_segment_2d(line_start, line_end, vertices.at(i), vertices.at(i+1));
//       double new_dist = calc_distance_point_to_segment( position,  vertices.at(i), vertices.at(i+1));
      if (new_dist < dist)
        dist = new_dist;
  }

  if (vertices.size()>2) // if not a line close polygon
  {
    double new_dist = distance_segment_to_segment_2d(line_start, line_end, vertices.back(), vertices.front()); // check last edge
    if (new_dist < dist)
      return new_dist;
  }
  
  return dist;
}

/**
 * @brief Bounding boxes of runs of consecutive edges of a closed polygon
 *
 * For distance_polygon_to_polygon_2d(): a run of edges whose box is out of reach is skipped with one
 * comparison instead of one per edge. Computed once per polygon (PolygonObstacle::finalizePolygon()).
 */
class PolygonEdgeBoxes
{
public:
  static constexpr int kEdgesPerBox = 8; //!< edges i*kEdgesPerBox .. (i+1)*kEdgesPerBox-1 share box i

  struct Box
  {
    double min_x, min_y, max_x, max_y;
  };

  /**
   * @brief Compute the boxes of a closed polygon (more than two vertices, otherwise there are none)
   * @param vertices Vertices describing the closed polygon (the first vertex is not repeated at the end)
   */
  void update(const Point2dContainer& vertices)
  {
    boxes_.clear();
    const int n = (int)vertices.size();
    if (n <= 2)
      return;
    for (int first=0; first<n; first+=kEdgesPerBox)
    {
      // edges first .. last-1 run over the vertices first .. last (the last edge ends at vertex 0)
      const int last = std::min(first + kEdgesPerBox, n);
      Box box{vertices[first].x(), vertices[first].y(), vertices[first].x(), vertices[first].y()};
      for (int i=first+1; i<=last; ++i)
      {
        const Eigen::Vector2d& vertex = vertices[i < n ? i : 0];
        box.min_x = std::min(box.min_x, vertex.x());
        box.min_y = std::min(box.min_y, vertex.y());
        box.max_x = std::max(box.max_x, vertex.x());
        box.max_y = std::max(box.max_y, vertex.y());
      }
      boxes_.push_back(box);
    }
  }

  //! Box of the run that starts with this edge (an index that is a multiple of kEdgesPerBox)
  const Box& boxOfRunFrom(int edge) const {return boxes_[edge / kEdgesPerBox];}

  //! Whether the boxes belong to a polygon of this many vertices
  bool matches(int no_vertices) const {return no_vertices > 2 && (int)boxes_.size() == (no_vertices + kEdgesPerBox - 1) / kEdgesPerBox;}

private:
  std::vector<Box> boxes_;
};

/**
 * @brief Helper function to calculate the smallest distance between two closed polygons, exact below a bound
 *
 * The value is the smallest distance_segment_to_segment_2d() over all pairs of edges (0 if two edges
 * intersect). Every vertex is tested once against the edges of the other polygon instead of once per
 * adjacent edge, and an edge of the second polygon that lies farther from the bounding box of the first
 * one than the smallest distance found so far (at the start: \c max_dist) is skipped: it cannot shorten it.
 * The sooner the closest edge is looked at, the more edges are skipped: \c closest_edge2 names the edge to
 * start with and returns the closest one, for the next call with nearly the same polygons (the numeric
 * Jacobian of an obstacle penalty asks seven times for poses 1e-9 apart). The value does not depend on it.
 * @param vertices1 Vertices describing the first closed polygon (the first vertex is not repeated at the end)
 * @param vertices2 Vertices describing the second closed polygon (the first vertex is not repeated at the end)
 * @param max_dist distances from this value on do not have to be exact
 * @param[in,out] closest_edge2 [optional] index of the first vertex of the edge of the second polygon to start
 *                with (any value: out of range starts with the first edge); set to the closest edge if an edge
 *                closer than \c max_dist was found
 * @param edge_boxes2 [optional] boxes of the edges of the second polygon, to skip runs of edges at once
 * @return smallest distance between the polygons if it is below \c max_dist, otherwise a value >= \c max_dist
*/
inline double distance_polygon_to_polygon_2d(const Point2dContainer& vertices1, const Point2dContainer& vertices2, double max_dist,
                                             int* closest_edge2 = nullptr, const PolygonEdgeBoxes* edge_boxes2 = nullptr)
{
  const int n1 = (int)vertices1.size();
  const int n2 = (int)vertices2.size();

  if (n1 < 2 || n2 < 2)
  {
    // a point (or nothing) on one side: no pairs of edges
    if (n1 == 0)
      return HUGE_VAL;
    if (n1 == 1)
      return distance_point_to_polygon_2d(vertices1.front(), vertices2);
    double dist = HUGE_VAL;
    for (int i=0; i<n1-1; ++i)
      dist = std::min(dist, distance_segment_to_polygon_2d(vertices1[i], vertices1[i+1], vertices2));
    if (n1 > 2)
      dist = std::min(dist, distance_segment_to_polygon_2d(vertices1.back(), vertices1.front(), vertices2));
    return dist;
  }

  if (max_dist <= 0)
    return max_dist; // every distance is >= max_dist

  // bounding box of the first polygon
  double min1_x = vertices1[0].x(), max1_x = min1_x, min1_y = vertices1[0].y(), max1_y = min1_y;
  for (int i=1; i<n1; ++i)
  {
    min1_x = std::min(min1_x, vertices1[i].x());
    max1_x = std::max(max1_x, vertices1[i].x());
    min1_y = std::min(min1_y, vertices1[i].y());
    max1_y = std::max(max1_y, vertices1[i].y());
  }

  // a polygon of two vertices is a single segment, otherwise the last vertex connects to the first one
  const int edges1 = n1 > 2 ? n1 : 1;
  const int edges2 = n2 > 2 ? n2 : 1;

  if (edge_boxes2 && !edge_boxes2->matches(n2))
    edge_boxes2 = nullptr;

  // the edges of the second polygon once around, from the hinted one
  const int first_edge2 = (closest_edge2 && *closest_edge2 > 0 && *closest_edge2 < edges2) ? *closest_edge2 : 0;

  double dist = max_dist;
  int closest = -1;
  bool start_vertex_done = false; // the start vertex of this edge was the end vertex of the previous (not skipped) edge
  bool first_edge_done = false;   // the first edge was not skipped: its start vertex ends the last edge
  for (int k=0; k<edges2; ++k)
  {
    const int j = first_edge2 + k < edges2 ? first_edge2 + k : first_edge2 + k - edges2;

    if (edge_boxes2 && j % PolygonEdgeBoxes::kEdgesPerBox == 0)
    {
      // a run of edges starts here: all of them out of reach?
      const PolygonEdgeBoxes::Box& box = edge_boxes2->boxOfRunFrom(j);
      const double run_gap_x = std::max(0.0, std::max(box.min_x - max1_x, min1_x - box.max_x));
      const double run_gap_y = std::max(0.0, std::max(box.min_y - max1_y, min1_y - box.max_y));
      if (run_gap_x*run_gap_x + run_gap_y*run_gap_y >= dist*dist*(1.0 + 1e-9))
      {
        // the rest of the run, or what is left of the round (it started within this run)
        const int run = std::min(std::min(PolygonEdgeBoxes::kEdgesPerBox, edges2 - j), edges2 - k);
        k += run - 1;
        start_vertex_done = false;
        continue;
      }
    }

    const Eigen::Vector2d& start2 = vertices2[j];
    const Eigen::Vector2d& end2 = vertices2[j+1 < n2 ? j+1 : 0];

    // Lower bound of the distance of this edge to the first polygon: bounding box to bounding box.
    // The factor keeps the skip on the safe side of the rounding of the two distance formulas.
    const double gap_x = std::max(0.0, std::max(std::min(start2.x(), end2.x()) - max1_x, min1_x - std::max(start2.x(), end2.x())));
    const double gap_y = std::max(0.0, std::max(std::min(start2.y(), end2.y()) - max1_y, min1_y - std::max(start2.y(), end2.y())));
    if (gap_x*gap_x + gap_y*gap_y >= dist*dist*(1.0 + 1e-9))
    {
      start_vertex_done = false;
      continue;
    }

    const double dist_before = dist;

    // vertices of the first polygon to this edge
    for (int i=0; i<n1; ++i)
      dist = std::min(dist, distance_point_to_segment_2d(vertices1[i], start2, end2));

    // vertices of this edge to the edges of the first polygon, and the intersections
    const bool end_vertex_done = first_edge_done && k == edges2-1 && n2 > 2;
    for (int i=0; i<edges1; ++i)
    {
      const Eigen::Vector2d& start1 = vertices1[i];
      const Eigen::Vector2d& end1 = vertices1[i+1 < n1 ? i+1 : 0];
      if (check_line_segments_intersection_2d(start1, end1, start2, end2))
      {
        if (closest_edge2)
          *closest_edge2 = j;
        return 0;
      }
      if (!start_vertex_done)
        dist = std::min(dist, distance_point_to_segment_2d(start2, start1, end1));
      if (!end_vertex_done)
        dist = std::min(dist, distance_point_to_segment_2d(end2, start1, end1));
    }
    if (dist < dist_before)
      closest = j;
    if (k == 0)
      first_edge_done = true;
    start_vertex_done = true;
  }

  if (closest_edge2 && closest >= 0)
    *closest_edge2 = closest;
  return dist;
}

/**
 * @brief Helper function to calculate the smallest distance between two closed polygons
 * @param vertices1 Vertices describing the first closed polygon (the first vertex is not repeated at the end)
 * @param vertices2 Vertices describing the second closed polygon (the first vertex is not repeated at the end)
 * @return smallest distance between point and polygon
*/    
inline double distance_polygon_to_polygon_2d(const Point2dContainer& vertices1, const Point2dContainer& vertices2)
{
  return distance_polygon_to_polygon_2d(vertices1, vertices2, HUGE_VAL);
}
  
  
  
  
// Further distance calculations:


// The Distance Calculations are mainly copied from http://geomalgorithms.com/a07-_distance.html
// Copyright 2001 softSurfer, 2012 Dan Sunday
// This code may be freely used and modified for any purpose
// providing that this copyright notice is included with it.
// SoftSurfer makes no warranty for this code, and cannot be held
// liable for any real or imagined damage resulting from its use.
// Users of this code must verify correctness for their application.

inline double calc_distance_line_to_line_3d(const Eigen::Ref<const Eigen::Vector3d>& x1, Eigen::Ref<const Eigen::Vector3d>& u,
              const Eigen::Ref<const Eigen::Vector3d>& x2, Eigen::Ref<const Eigen::Vector3d>& v)
{
  Eigen::Vector3d   w = x2 - x1;
  double a = u.squaredNorm();         // dot(u,u) always >= 0
  double b = u.dot(v);
  double c = v.squaredNorm();         // dot(v,v) always >= 0
  double d = u.dot(w);
  double e = v.dot(w);
  double D = a*c - b*b;        // always >= 0
  double sc, tc;

  // compute the line parameters of the two closest points
  if (D < SMALL_NUM) {          // the lines are almost parallel
    sc = 0.0;
    tc = (b>c ? d/b : e/c);    // use the largest denominator
  }
  else {
    sc = (b*e - c*d) / D;
    tc = (a*e - b*d) / D;
  }

  // get the difference of the two closest points
  Eigen::Vector3d dP = w + (sc * u) - (tc * v);  // =  L1(sc) - L2(tc)

  return dP.norm();   // return the closest distance
}





inline double calc_distance_segment_to_segment3D(const Eigen::Ref<const Eigen::Vector3d>& line1_start, Eigen::Ref<const Eigen::Vector3d>& line1_end,
             const Eigen::Ref<const Eigen::Vector3d>& line2_start, Eigen::Ref<const Eigen::Vector3d>& line2_end)
{
  Eigen::Vector3d u = line1_end - line1_start;
  Eigen::Vector3d v = line2_end - line2_start;
  Eigen::Vector3d w = line2_start - line1_start;
  double a = u.squaredNorm();         // dot(u,u) always >= 0
  double b = u.dot(v);
  double c = v.squaredNorm();         // dot(v,v) always >= 0
  double d = u.dot(w);
  double e = v.dot(w);
  double D = a*c - b*b;        // always >= 0
  double sc, sN, sD = D;       // sc = sN / sD, default sD = D >= 0
  double tc, tN, tD = D;       // tc = tN / tD, default tD = D >= 0

  // compute the line parameters of the two closest points
  if (D < SMALL_NUM) 
  { // the lines are almost parallel
    sN = 0.0;         // force using point P0 on segment S1
    sD = 1.0;         // to prevent possible division by 0.0 later
    tN = e;
    tD = c;
  }
  else 
  {       // get the closest points on the infinite lines
    sN = (b*e - c*d);
    tN = (a*e - b*d);
    if (sN < 0.0)
    {        // sc < 0 => the s=0 edge is visible
      sN = 0.0;
      tN = e;
      tD = c;
    }
    else if (sN > sD)
    {  // sc > 1  => the s=1 edge is visible
      sN = sD;
      tN = e + b;
      tD = c;
    }
  }

  if (tN < 0.0) 
  {   // tc < 0 => the t=0 edge is visible
    tN = 0.0;
    // recompute sc for this edge
    if (-d < 0.0)
      sN = 0.0;
    else if (-d > a)
      sN = sD;
    else 
    {
      sN = -d;
      sD = a;
    }
  }
  else if (tN > tD)
  {      // tc > 1  => the t=1 edge is visible
    tN = tD;
    // recompute sc for this edge
    if ((-d + b) < 0.0)
      sN = 0;
    else if ((-d + b) > a)
      sN = sD;
    else
    {
      sN = (-d +  b);
      sD = a;
    }
  }
  // finally do the division to get sc and tc
  sc = (abs(sN) < SMALL_NUM ? 0.0 : sN / sD);
  tc = (abs(tN) < SMALL_NUM ? 0.0 : tN / tD);

  // get the difference of the two closest points
  Eigen::Vector3d dP = w + (sc * u) - (tc * v);  // =  S1(sc) - S2(tc)

  return dP.norm();   // return the closest distance
}




template <typename VectorType>
double calc_closest_point_to_approach_time(const VectorType& x1, const VectorType& vel1, const VectorType& x2, const VectorType& vel2)
{
  VectorType dv = vel1 - vel2;

  double dv2 = dv.squaredNorm(); // dot(v,v)
  if (dv2 < SMALL_NUM)      // the  tracks are almost parallel
    return 0.0;             // any time is ok.  Use time 0.

  VectorType w0 = x1 - x2;
  double cpatime = -w0.dot(dv) / dv2;

  return cpatime;             // time of CPA
}

template <typename VectorType>
double calc_closest_point_to_approach_distance(const VectorType& x1, const VectorType& vel1, const VectorType& x2, const VectorType& vel2, double bound_cpa_time = 0)
{
  double ctime = calc_closest_point_to_approach_time<VectorType>(x1, vel1, x2, vel2);
  if (bound_cpa_time!=0 && ctime > bound_cpa_time) ctime = bound_cpa_time;
  VectorType P1 = x1 + (ctime * vel1);
  VectorType P2 = x2 + (ctime * vel2);

  return (P2-P1).norm(); // distance at CPA
}



// dist_Point_to_Line(): get the distance of a point to a line
//     Input:  a Point P and a Line L (in any dimension)
//     Return: the shortest distance from P to L
template <typename VectorType>
double calc_distance_point_to_line( const VectorType& point, const VectorType& line_base, const VectorType& line_dir)
{
  VectorType w = point - line_base;

  double c1 = w.dot(line_dir);
  double c2 = line_dir.dot(line_dir);
  double b = c1 / c2;

  VectorType Pb = line_base + b * line_dir;
  return (point-Pb).norm();
}
//===================================================================


// dist_Point_to_Segment(): get the distance of a point to a segment
//     Input:  a Point P and a Segment S (in any dimension)
//     Return: the shortest distance from P to S
template <typename VectorType>
double calc_distance_point_to_segment( const VectorType& point, const VectorType& line_start, const VectorType& line_end)
{
  VectorType v = line_end - line_start;
  VectorType w = point - line_start;

  double c1 = w.dot(v);
  if ( c1 <= 0 )
    return w.norm();

  double c2 = v.dot(v);
  if ( c2 <= c1 )
    return (point-line_end).norm();

  double b = c1 / c2;
  VectorType Pb = line_start + b * v;
  return (point-Pb).norm();
}

  
  
} // namespace teb_local_planner

#endif /* DISTANCE_CALCULATIONS_H */
