#include <euler_spiral.hpp>
#include <fresnel_integral.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace es
{

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-10;
// Tolerance of the lateral offset for a unit chord.
constexpr double kConvergenceThreshold = 1.0e-12;
// Bound of A in fitParameter(); solutions stay far below it.
constexpr double kMaxSharpness = 1.0e3;
// Heading change caused by dCurv below which the curve equals an arc in double precision.
constexpr double kArcLimit = 1.0e-15;
// The Fresnel form loses digits by subtracting close values when the heading change by
// dCurv is small, and by subtracting large phases when initCurv^2 / dCurv is large.
constexpr double kMinFresnelTurn = 1.0;
constexpr double kMaxFresnelPhase = 1.0e3;
// Upper bound of the heading change handled by quadrature, which costs O(heading change).
constexpr double kMaxQuadratureTurn = 1.0e5;

bool isNearZero(double v) {
  return std::fabs(v) < kEpsilon;
}

bool isFinite(const SpiralPoint& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.t);
}

double sinc(double x) {
  return std::fabs(x) < 1.0e-4 ? 1.0 - x * x / 6.0 : std::sin(x) / x;
}

// Integrals over s in [0, 1] of the heading a*s^2/2 + b*s + c.
struct HeadingIntegral {
  double cosine = 0.0;
  double sine = 0.0;
  double slope = 0.0; // derivative of sine when a/2 = A and b = delta - A, with respect to A
};

// Composite 8-point Gauss-Legendre quadrature, at most ~1 rad per panel.
HeadingIntegral integrateHeading(double a, double b, double c) {

  static const double nodes[] = {0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363};
  static const double weights[] = {0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763};

  const int panels = 1 + static_cast<int>(std::max(std::fabs(b), std::fabs(a + b)));
  const double half = 0.5 / panels;

  HeadingIntegral res;
  for (int i = 0; i < panels; i++) {
    const double center = (2 * i + 1) * half;
    for (int j = 0; j < 8; j++) {
      const double s = center + (j % 2 ? half : -half) * nodes[j / 2];
      const double w = half * weights[j / 2];
      const double theta = (0.5 * a * s + b) * s + c;
      res.cosine += w * std::cos(theta);
      res.sine += w * std::sin(theta);
      res.slope += w * std::cos(theta) * s * (s - 1.0);
    }
  }
  return res;
}

// Heading relative to the chord, in (-pi, pi] within kEpsilon. Values around -pi are
// moved by a full turn to around pi, without changing the direction, so that equivalent headings give the same curve despite rounding errors.
double relativeHeading(double heading, double chordAngle) {
  double t = std::remainder(heading - chordAngle, 2.0 * kPi);
  return t < -kPi + kEpsilon ? t + 2.0 * kPi : t;
}

// Arc given by its signed chord (negative: the chord points backward) and turning angle.
SpiralParameter arcFromChord(double chord, double turn) {

  const double turns = std::round(turn / (2.0 * kPi));
  if (std::fmod(turns, 2.0) != 0.0) chord = -chord;
  const double half = 0.5 * (turn - 2.0 * kPi * turns);

  SpiralParameter p;
  p.initCurv = 2.0 * std::sin(half) / chord;
  if (chord >= 0.0) {
    p.length = chord / sinc(half);
  }
  else {
    // Going the other way around; impossible for a straight line.
    p.length = isNearZero(half) ? std::numeric_limits<double>::infinity()
                                : -chord * (kPi - std::fabs(half)) / std::sin(std::fabs(half));
  }
  return p;
}

} // anonymous namespace

SpiralPoint getEndPointFromCurvature(double length, double curvStart, double curvEnd, double initX /*= 0.0*/, double initY /*= 0.0*/, double initTheta /*= 0.0*/) {

  if (length <= 0.0 || !std::isfinite(length)) {
    return SpiralPoint{initX, initY, initTheta};
  }

  return getEndPoint(length, (curvEnd - curvStart) / length, curvStart, initX, initY, initTheta);
}

SpiralPoint getEndPoint(double length, double dCurv, double initCurv /*= 0.0*/, double initX /*= 0.0*/, double initY /*= 0.0*/, double initTheta /*= 0.0*/) {

  if (!std::isfinite(length) || !std::isfinite(dCurv) || !std::isfinite(initCurv)) {
    return SpiralPoint{initX, initY, initTheta};
  }

  // Heading changes caused by initCurv and dCurv. The approximation is selected with
  // these dimensionless values because its error depends on the length as well.
  const double turn = initCurv * length;
  const double dTurn = dCurv * length * length;

  SpiralPoint pos;

  if (std::fabs(dTurn) < kArcLimit) {
    // Straight line or arc.
    const double chord = length * sinc(0.5 * turn);
    pos.x = chord * std::cos(initTheta + 0.5 * turn);
    pos.y = chord * std::sin(initTheta + 0.5 * turn);
  }
  else if (std::fabs(turn) < kMaxQuadratureTurn &&
           (std::fabs(dTurn) < kMinFresnelTurn || turn * turn > kMaxFresnelPhase * std::fabs(dTurn))) {
    const HeadingIntegral integral = integrateHeading(dTurn, turn, initTheta);
    pos.x = length * integral.cosine;
    pos.y = length * integral.sine;
  }
  else {
    double a = 1.0 / std::sqrt(kPi * std::fabs(dCurv));

    double x = fresnel_cos_integral((initCurv + dCurv * length) * a) - fresnel_cos_integral(initCurv * a);
    double y = fresnel_sin_integral((initCurv + dCurv * length) * a) - fresnel_sin_integral(initCurv * a);

    double theta = initTheta - initCurv * initCurv * 0.5 / dCurv;
    if (dCurv < 0.0) x *= -1.0;
    pos.x = kPi * a * (x * std::cos(theta) - y * std::sin(theta));
    pos.y = kPi * a * (x * std::sin(theta) + y * std::cos(theta));
  }

  pos.x += initX;
  pos.y += initY;
  pos.t = 0.5 * dTurn + turn + initTheta;

  return pos;
}

ShapeType calcBiarcSolution(const SpiralPoint& start, const SpiralPoint& goal, SpiralParameter& p1, SpiralParameter& p2) {

  p1 = SpiralParameter();
  p2 = SpiralParameter();

  if (!isFinite(start) || !isFinite(goal)) {
    return INVALID;
  }

  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double L = std::hypot(dx, dy);

  // Same point: a zero-length line, which cannot change the heading.
  if (isNearZero(L)) {
    return isNearZero(std::remainder(goal.t - start.t, 2.0 * kPi)) ? LINE : INVALID;
  }

  const double angle = std::atan2(dy, dx);
  const double t0 = relativeHeading(start.t, angle);
  const double t1 = relativeHeading(goal.t, angle);

  if (isNearZero(t0) && isNearZero(t1)) {
    p1.length = p2.length = 0.5 * L;
    return LINE;
  }

  // There are two biarcs whose arcs have chords of the same length. The headings
  // at their joints are -(t0 + t1) / 2 and the opposite direction.
  const double turn1 = -0.5 * (3.0 * t0 + t1);
  const double turn2 = 0.5 * (t0 + 3.0 * t1);
  const double quarter = 0.25 * (t1 - t0);
  const double chordA = 0.5 * L / std::cos(quarter);
  const double chordB = 0.5 * L / std::sin(quarter);

  const SpiralParameter a1 = arcFromChord(chordA, turn1);
  const SpiralParameter a2 = arcFromChord(chordA, turn2);
  const SpiralParameter b1 = arcFromChord(chordB, turn1 + kPi);
  const SpiralParameter b2 = arcFromChord(-chordB, turn2 - kPi);

  const double lengthA = a1.length + a2.length;
  const double lengthB = b1.length + b2.length;
  const bool validA = std::isfinite(lengthA);
  const bool validB = !isNearZero(std::sin(quarter)) && std::isfinite(lengthB);

  if (validA && (!validB || lengthA <= lengthB)) {
    p1 = a1;
    p2 = a2;
    return isNearZero(t0 + t1) ? ARC : BIARC;
  }
  if (validB) {
    p1 = b1;
    p2 = b2;
    return BIARC;
  }
  return INVALID;
}

SpiralFitResult fitParameter(const SpiralPoint& start, const SpiralPoint& goal, std::size_t maxItrNum) {

  SpiralFitResult res;

  if (!isFinite(start) || !isFinite(goal)) {
    res.residual = std::numeric_limits<double>::infinity();
    return res;
  }

  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double L = std::hypot(dx, dy);

  if (isNearZero(L)) {
    res.converged = isNearZero(std::remainder(goal.t - start.t, 2.0 * kPi));
    res.residual = L;
    return res;
  }

  const double angle = std::atan2(dy, dx);
  const double t0 = relativeHeading(start.t, angle);
  const double t1 = relativeHeading(goal.t, angle);
  const double delta = t1 - t0;

  // E. Bertolazzi and M. Frego, "G1 fitting with clothoids" (2015).
  // For a unit-length curve with the heading A*s^2 + (delta - A)*s + t0, which satisfies
  // both headings for any A, find A such that the end point is on the chord.
  double A = 3.0 * (t0 + t1);
  HeadingIntegral h = integrateHeading(2.0 * A, delta - A, t0);
  while (std::fabs(h.sine) >= kConvergenceThreshold && res.iterations < maxItrNum) {
    const double next = A - h.sine / h.slope;
    if (!(std::fabs(next) < kMaxSharpness)) break; // diverged
    A = next;
    h = integrateHeading(2.0 * A, delta - A, t0);
    res.iterations++;
  }

  res.param.length = L / h.cosine;
  res.param.initCurv = (delta - A) / res.param.length;
  res.param.dCurv = 2.0 * A / res.param.length / res.param.length;

  const SpiralPoint end = getEndPoint(res.param.length, res.param.dCurv, res.param.initCurv, start.x, start.y, start.t);
  res.residual = std::hypot(end.x - goal.x, end.y - goal.y);
  res.converged = std::fabs(h.sine) < kConvergenceThreshold && h.cosine > 0.0;
  return res;
}

SpiralParameter getParameter(const SpiralPoint& start, const SpiralPoint& goal, SpiralParameter* init, std::size_t maxItrNum) {

  if (init) {
    SpiralParameter p2;
    if (calcBiarcSolution(start, goal, *init, p2) == INVALID && isFinite(start) && isFinite(goal)) {
      init->length = std::hypot(goal.x - start.x, goal.y - start.y);
    }
    init->length += p2.length;
  }

  return fitParameter(start, goal, maxItrNum).param;
}

} // namespace es
