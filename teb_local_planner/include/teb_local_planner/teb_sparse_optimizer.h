#ifndef TEB_SPARSE_OPTIMIZER_H_
#define TEB_SPARSE_OPTIMIZER_H_

#include <g2o/core/sparse_optimizer.h>

namespace teb_local_planner
{

/**
 * @brief g2o::SparseOptimizer whose initializeOptimization() over the whole graph does without temporary sets.
 *
 * g2o's initializeOptimization(level) puts all vertices into a std::set, collects the edges of each vertex into
 * another std::set and searches every vertex of every edge in the first one. TEB calls it after every graph build.
 * The active edges and vertices are the same (edges of the level whose vertices are all in the graph and not all
 * fixed, sorted by insertion; vertices of these edges, sorted by id), found by one pass over the edges.
 */
class TebSparseOptimizer : public g2o::SparseOptimizer
{
public:
  bool initializeOptimization(int level = 0) override;
  using g2o::SparseOptimizer::initializeOptimization;
};

} // namespace teb_local_planner

#endif /* TEB_SPARSE_OPTIMIZER_H_ */
