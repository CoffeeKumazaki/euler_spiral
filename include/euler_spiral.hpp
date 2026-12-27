#pragma once

#include <cstddef>

namespace es {

struct SpiralPoint {
  double x = 0.0;
  double y = 0.0;
  double t = 0.0;
};

struct SpiralParameter {
  double length    = 0.0;
  double initCurv  = 0.0;
  double dCurv     = 0.0;
};

struct SpiralFitResult {
  SpiralParameter param;
  bool converged         = false;
  double residual        = 0.0; // distance between the end of the curve and the goal position
  std::size_t iterations = 0;
};

enum ShapeType
{
  LINE,
  ARC,
  BIARC,
  INVALID = -1
};

// Returns the start pose unchanged if length, dCurv or initCurv is not finite.
SpiralPoint getEndPoint(double length, double dCurv, double initCurv = 0.0, double initX = 0.0, double initY = 0.0, double initTheta = 0.0);
// Returns the start pose unchanged if length is not positive or not finite.
SpiralPoint getEndPointFromCurvature(double length, double curvStart, double curvEnd, double initX = 0.0, double initY = 0.0, double initTheta = 0.0);

// Fits an Euler spiral between two poses. Headings are given from the x axis and are
// equivalent modulo 2*pi. The total turning angle is the difference of the headings
// after each is normalized to (-pi, pi] around the direction from start to goal.
// If the inputs are not finite, the positions coincide but the headings differ,
// or maxItrNum is exhausted, converged is false.
SpiralFitResult fitParameter(const SpiralPoint& start, const SpiralPoint& goal, std::size_t maxItrNum = 100);

// Same as fitParameter() without the convergence information.
// init receives the biarc-based estimate (chord length if no biarc exists).
SpiralParameter getParameter(const SpiralPoint& start, const SpiralPoint& goal, SpiralParameter* init = nullptr, std::size_t maxItrNum = 100000);

// Connects two poses with two arcs. Both outputs are zero when INVALID is returned.
ShapeType calcBiarcSolution(const SpiralPoint &start, const SpiralPoint &goal, SpiralParameter &p1, SpiralParameter &p2);

} // namespace es
