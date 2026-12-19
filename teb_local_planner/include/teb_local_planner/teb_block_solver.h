#ifndef TEB_BLOCK_SOLVER_H_
#define TEB_BLOCK_SOLVER_H_

#include <g2o/core/block_solver.h>

#include <memory>
#include <vector>

namespace teb_local_planner
{

/**
 * @brief g2o::BlockSolverX that keeps the Hessian blocks while the structure of the graph stays the same.
 *
 * TEB builds a new graph in every outer iteration, and g2o's buildStructure() allocates all Hessian blocks anew
 * each time (one heap block per pose / time difference pair and a map node for it). Mostly the band and the
 * obstacle association did not change: same vertex dimensions in the same Hessian order, same vertices per edge.
 * Then the existing blocks are mapped into the new vertices and edges as buildStructure() would map new ones.
 * buildSystem() zeroes all blocks before it accumulates the edges, so the system is the same to the last bit.
 */
class TebBlockSolver : public g2o::BlockSolverX
{
public:
  explicit TebBlockSolver(std::unique_ptr<LinearSolverType> linear_solver) : g2o::BlockSolverX(std::move(linear_solver)) {}

  bool buildStructure(bool zero_blocks = false) override;

  //! number of buildStructure() calls that allocated new blocks
  int allocations() const { return allocations_; }

private:
  std::vector<int> structure_;  //!< structure of the graph the blocks were allocated for
  std::vector<int> scratch_;
  int allocations_{0};
};

} // namespace teb_local_planner

#endif /* TEB_BLOCK_SOLVER_H_ */
