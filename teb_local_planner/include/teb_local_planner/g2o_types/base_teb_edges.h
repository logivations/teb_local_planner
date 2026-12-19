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
 * Notes:
 * The following class is derived from a class defined by the
 * g2o-framework. g2o is licensed under the terms of the BSD License.
 * Refer to the base class source for detailed licensing information.
 *
 * Author: Christoph Rösmann
 *********************************************************************/

#ifndef _BASE_TEB_EDGES_H_
#define _BASE_TEB_EDGES_H_

#include "teb_local_planner/teb_config.h"

#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/base_multi_edge.h>
#include <g2o/core/base_fixed_sized_edge.h>

#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/g2o_types/vertex_timediff.h"

#include <tuple>
#include <utility>

namespace teb_local_planner
{

namespace internal
{
// step and restore of the numeric differentiation for the TEB vertices: what oplus() and push() / pop() do,
// without the stack of estimates and the cache update (TEB vertices have no caches)
inline void numericStep(VertexPose* v, const double* step) { v->VertexPose::oplusImpl(step); }
inline void numericStep(VertexTimeDiff* v, const double* step) { v->VertexTimeDiff::oplusImpl(step); }
template <typename V> inline void numericStep(V* v, const double* step) { v->oplus(step); }
inline void numericRestore(VertexPose* v, const PoseSE2& estimate) { v->pose() = estimate; }
inline void numericRestore(VertexTimeDiff* v, double estimate) { v->dt() = estimate; }
template <typename V, typename T> inline void numericRestore(V* v, const T& estimate) { v->setEstimate(estimate); }
} // namespace internal

/**
 * @brief Numeric Jacobians of g2o::BaseFixedSizedEdge::linearizeOplus(), same steps and same arithmetic, without
 * its per-step overhead.
 *
 * g2o pushes the vertex estimate onto a stack and pops it again around every +-1e-9 step, and updates the vertex
 * caches after every step and every pop. Here the estimate is kept in a local and written back, the step is the
 * vertex's own oplusImpl(). The edge errors at the steps and the Jacobian columns are the same to the last bit.
 */
template <typename G2oEdge>
class TebNumericDiffEdge : public G2oEdge
{
public:
  using typename G2oEdge::ErrorVector;

  void linearizeOplus() override
  {
    if (this->allVerticesFixed())
      return;
    const ErrorVector error_before_numeric = this->_error;
    linearizeOplusNs(std::make_index_sequence<G2oEdge::_nr_of_vertices>());
    this->_error = error_before_numeric;
  }

private:
  template <std::size_t... Ints>
  void linearizeOplusNs(std::index_sequence<Ints...>)
  {
    (void(linearizeOplusN<Ints>()), ...);
  }

  template <int N>
  void linearizeOplusN()
  {
    auto vertex = this->template vertexXn<N>();
    if (vertex->fixed())
      return;
    using VertexType = typename G2oEdge::template VertexXnType<N>;
    static_assert(VertexType::Dimension > 0, "numeric differentiation of fixed-size vertices only");
    auto& jacobian = std::get<N>(this->_jacobianOplus);

    constexpr double delta = 1e-9;
    constexpr double scalar = 1 / (2 * delta);
    const auto estimate = vertex->estimate();
    double step[VertexType::Dimension] = {};
    for (int d = 0; d < VertexType::Dimension; ++d)
    {
      step[d] = delta;
      internal::numericStep(vertex, step);
      this->computeError();
      ErrorVector error_diff = this->_error;
      internal::numericRestore(vertex, estimate);
      step[d] = -delta;
      internal::numericStep(vertex, step);
      this->computeError();
      error_diff -= this->_error;
      internal::numericRestore(vertex, estimate);
      step[d] = 0.0;

      jacobian.col(d) = scalar * error_diff;
    }
  }
};
    
    
/**
 * @class BaseTebUnaryEdge
 * @brief Base edge connecting a single vertex in the TEB optimization problem
 * 
 * This edge defines a base edge type for the TEB optimization problem.
 * It is derived from the corresponding g2o base classes augmented with additional information for the dedicated TEB problem (e.g. config).
 * The destructor erases the edge in all attached vertices in order to allow keeping the vertices valid in subsequent g2o optimization calls.
 * Memory of edges should be freed by calling the clearEdge method of the g2o optimizer class.
 * @see BaseTebMultiEdge, BaseTebBinaryEdge, g2o::BaseBinaryEdge, g2o::BaseUnaryEdge, g2o::BaseMultiEdge
 */   
template <int D, typename E, typename VertexXi>
class BaseTebUnaryEdge : public TebNumericDiffEdge<g2o::BaseUnaryEdge<D, E, VertexXi>>
{
public:
            
  using typename g2o::BaseUnaryEdge<D, E, VertexXi>::ErrorVector;
  using g2o::BaseUnaryEdge<D, E, VertexXi>::computeError;
    
  /**
  * @brief Compute and return error / cost value.
  * 
  * This method is called by TebOptimalPlanner::computeCurrentCost to obtain the current cost.
  * @return 2D Cost / error vector [nh cost, backward drive dir cost]^T
  */     
  ErrorVector& getError()
  {
    computeError();
    return _error;
  }
  
  /**
   * @brief Read values from input stream
   */  	
  virtual bool read(std::istream& is)
  {
    // TODO generic read
    return true;
  }

  /**
   * @brief Write values to an output stream
   */    
  virtual bool write(std::ostream& os) const
  {
    // TODO generic write
    return os.good();
  }

  /**
   * @brief Assign the TebConfig class for parameters.
   * @param cfg TebConfig class
   */ 
  void setTebConfig(const TebConfig& cfg)
  {
    cfg_ = &cfg;
  }
    
protected:
    
  using g2o::BaseUnaryEdge<D, E, VertexXi>::_error;
  using g2o::BaseUnaryEdge<D, E, VertexXi>::_vertices;
  
  const TebConfig* cfg_{nullptr}; //!< Store TebConfig class for parameters
  
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW   
};

/**
 * @class BaseTebBinaryEdge
 * @brief Base edge connecting two vertices in the TEB optimization problem
 * 
 * This edge defines a base edge type for the TEB optimization problem.
 * It is derived from the corresponding g2o base classes augmented with additional information for the dedicated TEB problem (e.g. config).
 * The destructor erases the edge in all attached vertices in order to allow keeping the vertices valid in subsequent g2o optimization calls.
 * Memory of edges should be freed by calling the clearEdge method of the g2o optimizer class.
 * @see BaseTebMultiEdge, BaseTebUnaryEdge, g2o::BaseBinaryEdge, g2o::BaseUnaryEdge, g2o::BaseMultiEdge
 */    
template <int D, typename E, typename VertexXi, typename VertexXj>
class BaseTebBinaryEdge : public TebNumericDiffEdge<g2o::BaseBinaryEdge<D, E, VertexXi, VertexXj>>
{
public:
    
  using typename g2o::BaseBinaryEdge<D, E, VertexXi, VertexXj>::ErrorVector;
  using g2o::BaseBinaryEdge<D, E, VertexXi, VertexXj>::computeError;

  /**
  * @brief Compute and return error / cost value.
  * 
  * This method is called by TebOptimalPlanner::computeCurrentCost to obtain the current cost.
  * @return 2D Cost / error vector [nh cost, backward drive dir cost]^T
  */     
  ErrorVector& getError()
  {
    computeError();
    return _error;
  }
  
  /**
   * @brief Read values from input stream
   */  	
  virtual bool read(std::istream& is)
  {
    // TODO generic read
    return true;
  }

  /**
   * @brief Write values to an output stream
   */    
  virtual bool write(std::ostream& os) const
  {
    // TODO generic write
    return os.good();
  }

  /**
   * @brief Assign the TebConfig class for parameters.
   * @param cfg TebConfig class
   */ 
  void setTebConfig(const TebConfig& cfg)
  {
    cfg_ = &cfg;
  }
  
protected:
  
  using g2o::BaseBinaryEdge<D, E, VertexXi, VertexXj>::_error;
  using g2o::BaseBinaryEdge<D, E, VertexXi, VertexXj>::_vertices;
    
  const TebConfig* cfg_{nullptr}; //!< Store TebConfig class for parameters
  
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW   
};


/**
 * @class BaseTebFixedSizedEdge
 * @brief Base edge connecting a fixed set of vertices (more than two) in the TEB optimization problem
 *
 * As BaseTebMultiEdge, for edges whose number and types of vertices are known at compile time (e.g. two
 * poses and their time difference): g2o then keeps the Jacobians and the blocks of the quadratic form in
 * fixed-size matrices instead of dynamic ones, which takes a fraction of the time per linearization.
 * @see BaseTebMultiEdge, g2o::BaseFixedSizedEdge
 */
template <int D, typename E, typename... VertexTypes>
class BaseTebFixedSizedEdge : public TebNumericDiffEdge<g2o::BaseFixedSizedEdge<D, E, VertexTypes...>>
{
public:

  using typename g2o::BaseFixedSizedEdge<D, E, VertexTypes...>::ErrorVector;
  using g2o::BaseFixedSizedEdge<D, E, VertexTypes...>::computeError;

  ErrorVector& getError()
  {
    computeError();
    return _error;
  }

  virtual bool read(std::istream& is)
  {
    // TODO generic read
    return true;
  }

  virtual bool write(std::ostream& os) const
  {
    // TODO generic write
    return os.good();
  }

  void setTebConfig(const TebConfig& cfg)
  {
    cfg_ = &cfg;
  }

protected:

  using g2o::BaseFixedSizedEdge<D, E, VertexTypes...>::_error;
  using g2o::BaseFixedSizedEdge<D, E, VertexTypes...>::_vertices;

  const TebConfig* cfg_{nullptr}; //!< Store TebConfig class for parameters

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};


/**
 * @class BaseTebMultiEdge
 * @brief Base edge connecting multiple vertices in the TEB optimization problem
 * 
 * This edge defines a base edge type for the TEB optimization problem.
 * It is derived from the corresponding g2o base classes augmented with additional information for the dedicated TEB problem (e.g. config).
 * The destructor erases the edge in all attached vertices in order to allow keeping the vertices valid in subsequent g2o optimization calls.
 * Memory of edges should be freed by calling the clearEdge method of the g2o optimizer class.
 * @see BaseTebBinaryEdge, BaseTebUnaryEdge, g2o::BaseBinaryEdge, g2o::BaseUnaryEdge, g2o::BaseMultiEdge
 */    
template <int D, typename E>
class BaseTebMultiEdge : public g2o::BaseMultiEdge<D, E>
{
public:
  
  using typename g2o::BaseMultiEdge<D, E>::ErrorVector;
  using g2o::BaseMultiEdge<D, E>::computeError;
    
  // Overwrites resize() from the parent class
  virtual void resize(size_t size)
  {
      g2o::BaseMultiEdge<D, E>::resize(size);
      
      for(std::size_t i=0; i<_vertices.size(); ++i)
        _vertices[i] = NULL;
  }

  /**
  * @brief Compute and return error / cost value.
  * 
  * This method is called by TebOptimalPlanner::computeCurrentCost to obtain the current cost.
  * @return 2D Cost / error vector [nh cost, backward drive dir cost]^T
  */     
  ErrorVector& getError()
  {
    computeError();
    return _error;
  }
  
  /**
   * @brief Read values from input stream
   */  	
  virtual bool read(std::istream& is)
  {
    // TODO generic read
    return true;
  }

  /**
   * @brief Write values to an output stream
   */    
  virtual bool write(std::ostream& os) const
  {
    // TODO generic write
    return os.good();
  }

  /**
   * @brief Assign the TebConfig class for parameters.
   * @param cfg TebConfig class
   */ 
  void setTebConfig(const TebConfig& cfg)
  {
    cfg_ = &cfg;
  }
  
protected:
    
  using g2o::BaseMultiEdge<D, E>::_error;
  using g2o::BaseMultiEdge<D, E>::_vertices;
  
  const TebConfig* cfg_{nullptr}; //!< Store TebConfig class for parameters
  
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW   
};






} // end namespace

#endif
