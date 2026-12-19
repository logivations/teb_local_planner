#include "teb_local_planner/linear_solver_teb.h"

#include <cs.h>

#include <cmath>
#include <cstring>

namespace teb_local_planner
{

bool LinearSolverTeb::init()
{
  // the block solver allocates new Hessian blocks before the next solve; the analysis stays as long as
  // their pattern stays the same
  values_current_ = false;
  return true;
}

void LinearSolverTeb::blockPattern(const g2o::SparseBlockMatrix<g2o::MatrixX>& A, std::vector<int>& col_blocks,
                                   std::vector<int>& bp, std::vector<int>& bi) const
{
  col_blocks = A.colBlockIndices();
  bp.clear();
  bi.clear();
  // as SparseBlockMatrix::fillBlockStructure() (the input of the AMD ordering of LinearSolverCSparse)
  for (int c = 0; c < static_cast<int>(A.blockCols().size()); ++c)
  {
    bp.push_back(static_cast<int>(bi.size()));
    for (const auto& row_block : A.blockCols()[c])
      if (row_block.first <= c)
        bi.push_back(row_block.first);
  }
  bp.push_back(static_cast<int>(bi.size()));
}

// LinearSolverCSparse::computeSymbolicDecomposition() with block ordering, CSparse::analyze_p() and the pattern
// part of cs_chol_workspace() (csparse_extension.cpp of libg2o 1.0.0)
bool LinearSolverTeb::analyze(const g2o::SparseBlockMatrix<g2o::MatrixX>& A)
{
  analyzed_ = false;
  ++analyses_;
  col_blocks_ = scratch_col_blocks_;
  block_p_ = scratch_block_p_;
  block_i_ = scratch_block_i_;
  const int n = A.cols();
  n_ = n;

  // AMD ordering of the block structure, expanded to the scalar rows
  cs block_structure;
  block_structure.nzmax = static_cast<int>(block_i_.size());
  block_structure.m = block_structure.n = static_cast<int>(A.blockCols().size());
  block_structure.p = block_p_.data();
  block_structure.i = block_i_.data();
  block_structure.x = nullptr;
  block_structure.nz = -1;
  int* block_permutation_cs = cs_amd(1, &block_structure);
  if (!block_permutation_cs)
    return false;
  g2o::VectorXI block_permutation = g2o::VectorXI::Map(block_permutation_cs, block_structure.m);
  cs_free(block_permutation_cs);
  g2o::VectorXI scalar_permutation;
  blockToScalarPermutation(A, block_permutation, scalar_permutation);
  int* pinv = cs_pinv(scalar_permutation.data(), n);
  if (!pinv)
    return false;
  pinv_.assign(pinv, pinv + n);
  cs_free(pinv);

  // pattern of the upper triangle of A in the order of SparseBlockMatrixCCS::fillCCS(..., true); the value of
  // each entry is its index, so that the permuted matrix tells where its entries come from
  std::vector<int> a_p, a_i;
  std::vector<double> a_x;
  for (size_t bc = 0; bc < A.blockCols().size(); ++bc)
  {
    const int cstart = A.colBaseOfBlock(bc);
    const int csize = A.colsOfBlock(bc);
    for (int c = 0; c < csize; ++c)
    {
      a_p.push_back(static_cast<int>(a_i.size()));
      for (const auto& row_block : A.blockCols()[bc])
      {
        int rstart = A.rowBaseOfBlock(row_block.first);
        int elems = row_block.second->rows();
        if (rstart == cstart)
          elems = c + 1;
        for (int r = 0; r < elems; ++r)
        {
          a_x.push_back(static_cast<double>(a_i.size()));
          a_i.push_back(rstart++);
        }
      }
    }
  }
  a_p.push_back(static_cast<int>(a_i.size()));
  cs a;
  a.nzmax = static_cast<int>(a_i.size());
  a.m = a.n = n;
  a.p = a_p.data();
  a.i = a_i.data();
  a.x = a_x.data();
  a.nz = -1;

  cs* c = cs_symperm(&a, pinv_.data(), 1);
  if (!c)
    return false;
  c_p_.assign(c->p, c->p + n + 1);
  c_i_.assign(c->i, c->i + c_p_[n]);
  a_entry_of_c_.resize(c_p_[n]);
  for (int q = 0; q < c_p_[n]; ++q)
    a_entry_of_c_[q] = static_cast<int>(c->x[q]);
  c_x_.resize(c_p_[n]);

  // elimination tree and column counts of L
  int* parent = cs_etree(c, 0);
  int* post = parent ? cs_post(parent, n) : nullptr;
  int* counts = post ? cs_counts(c, parent, post, 0) : nullptr;
  cs_free(post);
  if (!counts)
  {
    cs_free(parent);
    cs_free(counts);
    cs_spfree(c);
    return false;
  }
  l_p_.resize(n + 1);
  const double lnz = cs_cumsum(l_p_.data(), counts, n);
  cs_free(counts);
  if (lnz < 0)
  {
    cs_free(parent);
    cs_spfree(c);
    return false;
  }
  l_i_.resize(l_p_[n]);
  l_x_.resize(l_p_[n]);

  // rows of L in the order cs_chol computes them: the pattern of row k (cs_ereach) and where each entry goes
  std::vector<int> next(l_p_.begin(), l_p_.end() - 1);  // the column pointers "c" of cs_chol
  std::vector<int> mark(n, 0), stack(n);
  reach_p_.assign(1, 0);
  reach_i_.clear();
  reach_pos_.clear();
  for (int k = 0; k < n; ++k)
  {
    for (int top = cs_ereach(c, k, parent, stack.data(), mark.data()); top < n; ++top)
    {
      const int i = stack[top];
      const int pos = next[i]++;
      l_i_[pos] = k;
      reach_i_.push_back(i);
      reach_pos_.push_back(pos);
    }
    reach_p_.push_back(static_cast<int>(reach_i_.size()));
    l_i_[next[k]++] = k;  // the diagonal, first entry of column k
  }
  cs_free(parent);
  cs_spfree(c);

  work_.assign(n, 0.0);
  analyzed_ = true;
  return true;
}

void LinearSolverTeb::collectValueSources(const g2o::SparseBlockMatrix<g2o::MatrixX>& A)
{
  // the values of the upper CCS of A in the order of fillCCS(..., true)
  std::vector<const double*> a_src;
  a_src.reserve(a_entry_of_c_.size());
  for (size_t bc = 0; bc < A.blockCols().size(); ++bc)
  {
    const int cstart = A.colBaseOfBlock(bc);
    const int csize = A.colsOfBlock(bc);
    for (int c = 0; c < csize; ++c)
    {
      for (const auto& row_block : A.blockCols()[bc])
      {
        const g2o::MatrixX* block = row_block.second;
        int elems = block->rows();
        if (A.rowBaseOfBlock(row_block.first) == cstart)
          elems = c + 1;
        for (int r = 0; r < elems; ++r)
          a_src.push_back(block->data() + c * block->rows() + r);
      }
    }
  }
  value_src_.resize(a_entry_of_c_.size());
  for (size_t q = 0; q < a_entry_of_c_.size(); ++q)
    value_src_[q] = a_src[a_entry_of_c_[q]];
}

// LinearSolverCSparse::solve() -> CSparse::solve() -> cs_cholsolsymb() -> cs_chol_workspace(), cs_ipvec(),
// cs_lsolve(), cs_ltsolve(), cs_pvec(): the same arithmetic in the same order
bool LinearSolverTeb::solve(const g2o::SparseBlockMatrix<g2o::MatrixX>& A, double* x, double* b)
{
  if (!values_current_)
  {
    blockPattern(A, scratch_col_blocks_, scratch_block_p_, scratch_block_i_);
    if (!analyzed_ || scratch_col_blocks_ != col_blocks_ || scratch_block_p_ != block_p_ || scratch_block_i_ != block_i_)
    {
      if (!analyze(A))
        return false;
    }
    collectValueSources(A);
    values_current_ = true;
  }

  const int n = n_;
  if (x != b)
    std::memcpy(x, b, n * sizeof(double));

  for (size_t q = 0; q < c_x_.size(); ++q)
    c_x_[q] = *value_src_[q];

  // numeric Cholesky factorization C = L L' (cs_chol)
  double* w = work_.data();
  const int* cp = c_p_.data();
  const int* ci = c_i_.data();
  const double* cx = c_x_.data();
  const int* lp = l_p_.data();
  const int* li = l_i_.data();
  double* lx = l_x_.data();
  for (int k = 0; k < n; ++k)
  {
    w[k] = 0;
    for (int p = cp[k]; p < cp[k + 1]; ++p)  // w = full(triu(C(:,k)))
    {
      if (ci[p] <= k)
        w[ci[p]] = cx[p];
    }
    double d = w[k];  // d = C(k,k)
    w[k] = 0;
    for (int r = reach_p_[k]; r < reach_p_[k + 1]; ++r)  // solve L(0:k-1,0:k-1) * w = C(:,k)
    {
      const int i = reach_i_[r];
      const int end = reach_pos_[r];
      const double lki = w[i] / lx[lp[i]];  // L(k,i) = w(i) / L(i,i)
      w[i] = 0;
      for (int p = lp[i] + 1; p < end; ++p)
        w[li[p]] -= lx[p] * lki;
      d -= lki * lki;
      lx[end] = lki;
    }
    if (d <= 0)
      return false;  // not positive definite; x holds b as after a failed cs_cholsolsymb
    lx[lp[k]] = std::sqrt(d);
  }

  // x = P' (L' \ (L \ (P x)))
  for (int k = 0; k < n; ++k)
    w[pinv_[k]] = x[k];
  for (int j = 0; j < n; ++j)
  {
    w[j] /= lx[lp[j]];
    for (int p = lp[j] + 1; p < lp[j + 1]; ++p)
      w[li[p]] -= lx[p] * w[j];
  }
  for (int j = n - 1; j >= 0; --j)
  {
    for (int p = lp[j] + 1; p < lp[j + 1]; ++p)
      w[j] -= lx[p] * w[li[p]];
    w[j] /= lx[lp[j]];
  }
  for (int k = 0; k < n; ++k)
    x[k] = w[pinv_[k]];
  return true;
}

} // namespace teb_local_planner
