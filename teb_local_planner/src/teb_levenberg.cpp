#include "teb_local_planner/teb_levenberg.h"

#include <g2o/core/solver.h>
#include <g2o/core/sparse_optimizer.h>

#include <cmath>
#include <iostream>
#include <limits>

namespace teb_local_planner
{

// g2o::OptimizationAlgorithmLevenberg::solve() of libg2o 1.0.0 without the error evaluations of the
// current estimate (see the header) and without the batch statistics timers
g2o::OptimizationAlgorithm::SolverResult TebLevenberg::solve(int iteration, bool online)
{
  if (iteration == 0 && !online)  // build up the CCS structure
  {
    if (!_solver.buildStructure())
    {
      std::cerr << "TebLevenberg: failure while building CCS structure" << std::endl;
      return g2o::OptimizationAlgorithm::Fail;
    }
  }

  if (iteration == 0 || errors_stale_)
  {
    _optimizer->computeActiveErrors();
    chi2_ = _optimizer->activeRobustChi2();
    errors_stale_ = false;
  }
  // else: the edges hold the errors of the current estimate since the last solve()
  double currentChi = chi2_;

  _solver.buildSystem();

  // core part of the Levenberg algorithm
  if (iteration == 0)
  {
    _currentLambda = computeLambdaInit();
    _ni = 2;
  }

  double rho = 0;
  bool accepted = false;
  int& qmax = _levenbergIterations;
  qmax = 0;
  do
  {
    _optimizer->push();
    // update the diagonal of the system matrix
    _solver.setLambda(_currentLambda, true);
    bool ok2 = _solver.solve();
    _optimizer->update(_solver.x());

    // restore the diagonal
    _solver.restoreDiagonal();

    _optimizer->computeActiveErrors();
    double tempChi = _optimizer->activeRobustChi2();

    if (!ok2)
      tempChi = std::numeric_limits<double>::max();

    rho = (currentChi - tempChi);
    double scale = ok2 ? computeScale() + 1e-3 : 1;  // make sure it's non-zero :)
    rho /= scale;

    if (rho > 0 && std::isfinite(tempChi) && ok2)  // last step was good
    {
      double alpha = 1. - pow((2 * rho - 1), 3);
      // crop lambda between minimum and maximum factors
      alpha = (std::min)(alpha, _goodStepUpperScale);
      double scaleFactor = (std::max)(_goodStepLowerScale, alpha);
      _currentLambda *= scaleFactor;
      _ni = 2;
      currentChi = tempChi;
      _optimizer->discardTop();
      accepted = true;
    }
    else
    {
      _currentLambda *= _ni;
      _ni *= 2;
      _optimizer->pop();  // restore the last state before trying to optimize
      accepted = false;
      if (!std::isfinite(_currentLambda))
        break;
    }
    qmax++;
  } while (rho < 0 && qmax < _maxTrialsAfterFailure->value() && !_optimizer->terminate());

  // the edges hold the errors of the rejected step; the restored estimate is the one of the start of
  // this iteration, its chi2 is still currentChi
  if (!accepted)
  {
    if (keep_errors_current_)
      _optimizer->computeActiveErrors();
    else
      errors_stale_ = true;
  }
  chi2_ = currentChi;

  if (qmax == _maxTrialsAfterFailure->value() || rho == 0 || !std::isfinite(_currentLambda))
    return Terminate;
  return OK;
}

} // namespace teb_local_planner
