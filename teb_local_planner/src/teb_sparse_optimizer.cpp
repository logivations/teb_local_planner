#include "teb_local_planner/teb_sparse_optimizer.h"

#include <algorithm>

namespace teb_local_planner
{

// SparseOptimizer::initializeOptimization(int) and initializeOptimization(VertexSet&, int) of libg2o 1.0.0
// with the set of all vertices
bool TebSparseOptimizer::initializeOptimization(int level)
{
  if (edges().empty())
    return g2o::SparseOptimizer::initializeOptimization(level);  // warns, returns false

  preIteration(-1);
  _jacobianWorkspace.allocate();
  clearIndexMapping();
  _activeVertices.clear();
  _activeEdges.clear();

  for (g2o::HyperGraph::Edge* he : edges())
  {
    auto* e = static_cast<g2o::OptimizableGraph::Edge*>(he);
    if (level >= 0 && e->level() != level)
      continue;
    bool all_vertices_in_graph = true;
    for (g2o::HyperGraph::Vertex* v : e->vertices())
    {
      const auto it = vertices().find(v->id());
      if (it == vertices().end() || it->second != v)
      {
        all_vertices_in_graph = false;
        break;
      }
    }
    if (!all_vertices_in_graph || e->allVerticesFixed())
      continue;
    _activeEdges.push_back(e);
    for (g2o::HyperGraph::Vertex* v : e->vertices())
      _activeVertices.push_back(static_cast<g2o::OptimizableGraph::Vertex*>(v));
  }
  std::sort(_activeVertices.begin(), _activeVertices.end(), g2o::OptimizableGraph::VertexIDCompare());
  _activeVertices.erase(std::unique(_activeVertices.begin(), _activeVertices.end()), _activeVertices.end());

  sortVectorContainers();
  const bool index_mapping_status = buildIndexMapping(_activeVertices);
  postIteration(-1);
  return index_mapping_status;
}

} // namespace teb_local_planner
