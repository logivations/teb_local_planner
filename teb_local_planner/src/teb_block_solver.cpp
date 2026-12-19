#include "teb_local_planner/teb_block_solver.h"

#include <g2o/core/sparse_optimizer.h>

namespace teb_local_planner
{

bool TebBlockSolver::buildStructure(bool zero_blocks)
{
  // structure: dimension of each vertex in Hessian order, then the Hessian index of each vertex of each edge
  scratch_.clear();
  bool marginalized = false;
  for (const g2o::OptimizableGraph::Vertex* v : _optimizer->indexMapping())
  {
    scratch_.push_back(v->dimension());
    marginalized |= v->marginalized();
  }
  scratch_.push_back(-2);
  for (const g2o::OptimizableGraph::Edge* e : _optimizer->activeEdges())
  {
    scratch_.push_back(-3 - static_cast<int>(e->vertices().size()));
    for (const g2o::HyperGraph::Vertex* v : e->vertices())
      scratch_.push_back(static_cast<const g2o::OptimizableGraph::Vertex*>(v)->hessianIndex());
  }

  if (!_Hpp || marginalized || _doSchur || scratch_ != structure_)
  {
    structure_.swap(scratch_);
    ++allocations_;
    return g2o::BlockSolverX::buildStructure(zero_blocks);
  }

  // the blocks of the same structure are there: map them as BlockSolver::buildStructure() maps new ones
  // (no marginalized vertices, no Schur complement)
  int size_poses = 0;
  for (size_t i = 0; i < _optimizer->indexMapping().size(); ++i)
  {
    g2o::OptimizableGraph::Vertex* v = _optimizer->indexMapping()[i];
    v->setColInHessian(size_poses);
    size_poses += v->dimension();
    PoseMatrixType* m = _Hpp->block(i, i);
    if (zero_blocks)
      m->setZero();
    v->mapHessianMemory(m->data());
  }
  for (g2o::OptimizableGraph::Edge* e : _optimizer->activeEdges())
  {
    for (size_t vi = 0; vi < e->vertices().size(); ++vi)
    {
      int ind1 = static_cast<g2o::OptimizableGraph::Vertex*>(e->vertex(vi))->hessianIndex();
      if (ind1 == -1)
        continue;
      const int ind1_bak = ind1;
      for (size_t vj = vi + 1; vj < e->vertices().size(); ++vj)
      {
        int ind2 = static_cast<g2o::OptimizableGraph::Vertex*>(e->vertex(vj))->hessianIndex();
        if (ind2 == -1)
          continue;
        ind1 = ind1_bak;
        const bool transposed = ind1 > ind2;
        if (transposed)
          std::swap(ind1, ind2);
        PoseMatrixType* m = _Hpp->block(ind1, ind2);
        if (zero_blocks)
          m->setZero();
        e->mapHessianMemory(m->data(), vi, vj, transposed);
      }
    }
  }
  return true;
}

} // namespace teb_local_planner
