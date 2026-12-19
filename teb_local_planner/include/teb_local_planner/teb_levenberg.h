#ifndef TEB_LEVENBERG_H_
#define TEB_LEVENBERG_H_

#include <g2o/core/optimization_algorithm_levenberg.h>

#include <memory>

namespace teb_local_planner
{

/**
 * @brief g2o's Levenberg-Marquardt step without the error evaluations whose result is already known.
 *
 * Same steps, same arithmetic and same results as g2o::OptimizationAlgorithmLevenberg::solve(), but
 * the edge errors are evaluated only once per trial step: g2o evaluates all of them again at the
 * start of every iteration, although the last iteration ended with the errors of the current
 * estimate (an accepted step is evaluated after the update, a rejected one is undone), and
 * SparseOptimizer::optimize() evaluates them a third time per iteration for its batch statistics.
 * Here the errors are evaluated at the start of the first iteration only. After an iteration that
 * ends with a rejected step the edges hold the errors of the rejected step: with
 * setKeepErrorsCurrent(true) (what g2o's batch statistics or verbose output do) they are evaluated
 * again for the restored estimate right away, otherwise at the start of the next iteration (as g2o
 * does; computeCurrentCost() reads what the edges hold after the last one). chi2() is the chi2 of
 * the current estimate, the value g2o's batch statistics record for the iteration (use it instead
 * of them, see TebOptimalPlanner::hasDiverged()).
 */
class TebLevenberg : public g2o::OptimizationAlgorithmLevenberg
{
public:
  explicit TebLevenberg(std::unique_ptr<g2o::Solver> solver) : g2o::OptimizationAlgorithmLevenberg(std::move(solver)) {}

  SolverResult solve(int iteration, bool online = false) override;

  //! chi2 of the current estimate after the last solve()
  double chi2() const { return chi2_; }

  //! evaluate the errors of the restored estimate after a rejected step at the end of solve()
  void setKeepErrorsCurrent(bool keep) { keep_errors_current_ = keep; }

private:
  double chi2_{0.0};
  bool keep_errors_current_{true};
  bool errors_stale_{false};  //!< the edges hold the errors of a rejected step
};

} // namespace teb_local_planner

#endif /* TEB_LEVENBERG_H_ */
