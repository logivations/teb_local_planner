#ifndef LINEAR_SOLVER_TEB_H_
#define LINEAR_SOLVER_TEB_H_

#include <g2o/core/eigen_types.h>
#include <g2o/core/linear_solver.h>
#include <g2o/core/sparse_block_matrix.h>

#include <vector>

namespace teb_local_planner
{

/**
 * @brief Sparse Cholesky solver for the TEB Hessian: g2o's LinearSolverCSparse with block ordering, computed
 * with the same operations in the same order, but with all work that depends only on the sparsity pattern done
 * once per pattern.
 *
 * LinearSolverCSparse copies the Hessian into a compressed column matrix, permutes it (cs_symperm, allocating a
 * new matrix), searches the nonzero pattern of every row of the factor (cs_ereach) and allocates the factor on
 * every solve, and computes the AMD ordering and the symbolic factorization again after every init() (once per
 * optimizer run). Here the ordering (cs_amd on the block structure), the permuted pattern, the elimination tree,
 * the pattern of the factor and the order in which cs_chol visits the rows are computed when the block pattern
 * of the Hessian differs from the one of the previous analysis; a solve only gathers the values from the Hessian
 * blocks into the permuted matrix and runs the arithmetic of cs_chol, cs_lsolve and cs_ltsolve.
 *
 * Like LinearSolverCSparse it expects the Hessian blocks to stay in place between two init() calls (the block
 * solver allocates them in buildStructure(), before the first solve after init()).
 */
class LinearSolverTeb : public g2o::LinearSolverCCS<g2o::MatrixX>
{
public:
  bool init() override;

  bool solve(const g2o::SparseBlockMatrix<g2o::MatrixX>& A, double* x, double* b) override;

  //! number of symbolic analyses so far (each one a block pattern that differed from the previous one)
  int analyses() const { return analyses_; }

protected:
  //! marginal covariances (computeMarginals()) are not supported
  bool solveBlocks_impl(const g2o::SparseBlockMatrix<g2o::MatrixX>&,
                        std::function<void(g2o::MarginalCovarianceCholesky&)>) override
  {
    return false;
  }

private:
  //! block pattern (upper triangle, CCS of blocks) and block sizes of A
  void blockPattern(const g2o::SparseBlockMatrix<g2o::MatrixX>& A, std::vector<int>& col_blocks, std::vector<int>& bp,
                    std::vector<int>& bi) const;
  bool analyze(const g2o::SparseBlockMatrix<g2o::MatrixX>& A);
  //! pointers to the Hessian values of the permuted matrix, after the blocks were (re)allocated
  void collectValueSources(const g2o::SparseBlockMatrix<g2o::MatrixX>& A);

  bool values_current_{false};  //!< value_src_ points into the current blocks of A
  bool analyzed_{false};
  int analyses_{0};

  // block pattern of the last analysis
  std::vector<int> col_blocks_, block_p_, block_i_;
  // scratch for the pattern comparison
  std::vector<int> scratch_col_blocks_, scratch_block_p_, scratch_block_i_;

  int n_{0};
  std::vector<int> pinv_;          //!< scalar permutation: row k of A is row pinv_[k] of C
  std::vector<int> a_entry_of_c_;  //!< for each entry of C: index of the entry in the upper CCS of A (fillCCS order)
  std::vector<int> c_p_, c_i_;     //!< pattern of C = triu(P A P')
  std::vector<const double*> value_src_;  //!< for each entry of C: its value in the Hessian blocks
  std::vector<double> c_x_;
  std::vector<int> l_p_, l_i_;     //!< pattern of the factor L (column k starts with the diagonal)
  std::vector<double> l_x_;
  //! row k of L, in the order cs_chol computes it: for reach_p_[k] <= r < reach_p_[k+1], L(k, reach_i_[r]) is
  //! stored at reach_pos_[r]
  std::vector<int> reach_p_, reach_i_, reach_pos_;
  std::vector<double> work_;
};

} // namespace teb_local_planner

#endif /* LINEAR_SOLVER_TEB_H_ */
