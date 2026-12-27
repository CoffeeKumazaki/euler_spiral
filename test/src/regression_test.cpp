#include <euler_spiral.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#undef NDEBUG
#include <cassert>

static constexpr double kTol = 1.0e-6;

static bool near(double a, double b) {
  return std::fabs(a - b) < kTol;
}

// Checks that the two arcs connect the poses.
static void assert_biarc_reaches(const es::SpiralPoint& start, const es::SpiralPoint& goal,
                                 const es::SpiralParameter& p1, const es::SpiralParameter& p2, double tol = kTol) {
  assert(std::isfinite(p1.length) && p1.length >= 0);
  assert(std::isfinite(p2.length) && p2.length >= 0);
  es::SpiralPoint mid = es::getEndPoint(p1.length, p1.dCurv, p1.initCurv, start.x, start.y, start.t);
  es::SpiralPoint end = es::getEndPoint(p2.length, p2.dCurv, p2.initCurv, mid.x, mid.y, mid.t);
  assert(std::hypot(end.x - goal.x, end.y - goal.y) < tol);
  assert(near(std::remainder(end.t - goal.t, 2.0 * M_PI), 0.0));
}

static void assert_spiral_reaches(const es::SpiralPoint& start, const es::SpiralPoint& goal,
                                  const es::SpiralParameter& p, double tol = kTol) {
  assert(std::isfinite(p.length) && p.length > 0);
  es::SpiralPoint end = es::getEndPoint(p.length, p.dCurv, p.initCurv, start.x, start.y, start.t);
  assert(std::hypot(end.x - goal.x, end.y - goal.y) < tol);
  assert(near(std::remainder(end.t - goal.t, 2.0 * M_PI), 0.0));
}

static void test_biarc_angle_equivalence() {
  // 0 and 2π should produce the same result
  es::SpiralPoint start = {0, 0, 0};
  es::SpiralPoint goal_0 = {1, 0, 0};
  es::SpiralPoint goal_2pi = {1, 0, 2.0 * M_PI};

  es::SpiralParameter p1a, p2a, p1b, p2b;
  es::ShapeType ta = es::calcBiarcSolution(start, goal_0, p1a, p2a);
  es::ShapeType tb = es::calcBiarcSolution(start, goal_2pi, p1b, p2b);

  assert(ta == tb);
  assert(near(p1a.length, p1b.length));
  assert(near(p1a.initCurv, p1b.initCurv));
  assert(near(p2a.length, p2b.length));
  assert(near(p2a.initCurv, p2b.initCurv));
}

static void test_biarc_pi_neg_pi_equivalence() {
  // π and -π should produce the same result
  es::SpiralPoint start = {0, 0, M_PI};
  es::SpiralPoint goal_pi = {-1, 0, M_PI};
  es::SpiralPoint goal_neg_pi = {-1, 0, -M_PI};

  es::SpiralParameter p1a, p2a, p1b, p2b;
  es::ShapeType ta = es::calcBiarcSolution(start, goal_pi, p1a, p2a);
  es::ShapeType tb = es::calcBiarcSolution(start, goal_neg_pi, p1b, p2b);

  assert(ta == tb);
  assert(near(p1a.length, p1b.length));
  assert(near(p1a.initCurv, p1b.initCurv));
}

static void test_biarc_equal_heading() {
  // start.t == goal.t with y != 0 (biarc case)
  es::SpiralPoint start = {0, 0, 0};
  es::SpiralPoint goal = {5, 3, 0};

  es::SpiralParameter p1, p2;
  es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);

  // Should produce valid (non-negative, non-inf) lengths
  assert(type != es::INVALID);
  assert(p1.length >= 0 && std::isfinite(p1.length));
  assert(p2.length >= 0 && std::isfinite(p2.length));
}

static void test_getParameter_angle_equivalence() {
  // getParameter should give equivalent results for 0 and 2π
  es::SpiralPoint start = {0, 0, 0};
  es::SpiralPoint goal_0 = {10, 5, 0};
  es::SpiralPoint goal_2pi = {10, 5, 2.0 * M_PI};

  es::SpiralParameter pa = es::getParameter(start, goal_0);
  es::SpiralParameter pb = es::getParameter(start, goal_2pi);

  assert(near(pa.length, pb.length));
  assert(near(pa.initCurv, pb.initCurv));
  assert(near(pa.dCurv, pb.dCurv));
}

static void test_getParameter_pi_neg_pi() {
  // getParameter should give equivalent results for π and -π goal heading
  es::SpiralPoint start = {0, 0, M_PI / 4.0};
  es::SpiralPoint goal_pi = {5, 5, M_PI};
  es::SpiralPoint goal_neg_pi = {5, 5, -M_PI};

  es::SpiralParameter pa = es::getParameter(start, goal_pi);
  es::SpiralParameter pb = es::getParameter(start, goal_neg_pi);

  assert(near(pa.length, pb.length));
  assert(near(pa.initCurv, pb.initCurv));
  assert(near(pa.dCurv, pb.dCurv));
}

static void test_getParameter_arbitrary_offset() {
  // a and a+2πn should be equivalent
  es::SpiralPoint start = {0, 0, 1.2};
  es::SpiralPoint goal_a = {8, 3, 0.5};
  es::SpiralPoint goal_a2pi = {8, 3, 0.5 + 2.0 * M_PI};

  es::SpiralParameter pa = es::getParameter(start, goal_a);
  es::SpiralParameter pb = es::getParameter(start, goal_a2pi);

  assert(near(pa.length, pb.length));
  assert(near(pa.initCurv, pb.initCurv));
  assert(near(pa.dCurv, pb.dCurv));
}

static void test_biarc_negative_angle_line() {
  // start.t == goal.t == -π/2 going downward should be a line
  es::SpiralPoint start = {0, 0, -M_PI / 2.0};
  es::SpiralPoint goal = {0, -1, -M_PI / 2.0};

  es::SpiralParameter p1, p2;
  es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);

  assert(type == es::LINE);
  assert(std::isfinite(p1.length) && p1.length >= 0);
  assert(std::isfinite(p2.length) && p2.length >= 0);
}

static void test_biarc_start_offset_2pi() {
  // start.t and start.t+2π should produce the same result
  es::SpiralPoint start_0 = {0, 0, 0.5};
  es::SpiralPoint start_2pi = {0, 0, 0.5 + 2.0 * M_PI};
  es::SpiralPoint goal = {5, 3, 1.0};

  es::SpiralParameter p1a, p2a, p1b, p2b;
  es::ShapeType ta = es::calcBiarcSolution(start_0, goal, p1a, p2a);
  es::ShapeType tb = es::calcBiarcSolution(start_2pi, goal, p1b, p2b);

  assert(ta == tb);
  assert(near(p1a.length, p1b.length));
  assert(near(p1a.initCurv, p1b.initCurv));
}

static void test_biarc_both_offset_2pi() {
  // Both start and goal shifted by 2π should produce the same result
  es::SpiralPoint start_a = {0, 0, 0.3};
  es::SpiralPoint goal_a = {4, 2, 1.0};
  es::SpiralPoint start_b = {0, 0, 0.3 + 2.0 * M_PI};
  es::SpiralPoint goal_b = {4, 2, 1.0 + 2.0 * M_PI};

  es::SpiralParameter p1a, p2a, p1b, p2b;
  es::ShapeType ta = es::calcBiarcSolution(start_a, goal_a, p1a, p2a);
  es::ShapeType tb = es::calcBiarcSolution(start_b, goal_b, p1b, p2b);

  assert(ta == tb);
  assert(near(p1a.length, p1b.length));
  assert(near(p1a.initCurv, p1b.initCurv));
}

static void test_getParameter_negative_angle_finite() {
  // getParameter with negative angles should return finite results
  es::SpiralPoint start = {0, 0, -M_PI / 2.0};
  es::SpiralPoint goal = {0, -5, -M_PI / 2.0};

  es::SpiralParameter p = es::getParameter(start, goal);

  assert(std::isfinite(p.length) && p.length > 0);
  assert(std::isfinite(p.initCurv));
  assert(std::isfinite(p.dCurv));
}

static void test_biarc_no_negative_lengths() {
  // Biarc solution should never produce negative arc lengths
  es::SpiralPoint start = {0, 0, 0.2781149521};
  es::SpiralPoint goal = {7.4889861886, -2.6621585768, 3.0670451954};

  es::SpiralParameter p1, p2;
  es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);

  assert(type != es::INVALID);
  assert(std::isfinite(p1.length) && p1.length >= 0);
  assert(std::isfinite(p2.length) && p2.length >= 0);

  // Verify the two arcs actually reach the goal (x, y, and heading)
  es::SpiralPoint mid = es::getEndPoint(p1.length, 0.0, p1.initCurv, start.x, start.y, start.t);
  es::SpiralPoint end = es::getEndPoint(p2.length, 0.0, p2.initCurv, mid.x, mid.y, mid.t);
  assert(near(end.x, goal.x));
  assert(near(end.y, goal.y));
  assert(std::fabs(std::remainder(end.t - goal.t, 2.0 * M_PI)) < kTol);
}

static void test_biarc_joint_heading_wrap() {
  // The turning angle of an arc has to be wrapped by more than one revolution here.
  es::SpiralPoint start = {0, 0, -1.7080956023};
  es::SpiralPoint goal = {9.0608287469, 1.1228083212, -3.7515748164};

  es::SpiralParameter p1, p2;
  es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);

  assert(type == es::BIARC);
  assert_biarc_reaches(start, goal, p1, p2);
}

static void test_biarc_infinity_sentinel_rejected() {
  // Both headings are opposite to the chord, which no biarc with equal chords can connect.
  es::SpiralPoint start = {0, 0, M_PI};
  es::SpiralPoint goal = {1, 0, M_PI};  // chord angle = 0, heading = π

  es::SpiralParameter p1, p2;
  es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);

  assert(type == es::INVALID);
}

static void test_getParameter_invalid_biarc() {
  // getParameter should converge even when no biarc exists for the initial estimate
  es::SpiralPoint start = {0, 0, M_PI};
  es::SpiralPoint goal = {10, 0, M_PI};

  es::SpiralParameter init;
  es::SpiralParameter p = es::getParameter(start, goal, &init);

  assert(near(init.length, 10.0));
  assert(near(init.initCurv, 0.0));
  assert(near(init.dCurv, 0.0));
  assert_spiral_reaches(start, goal, p);
}

static void test_single_arc() {
  // Symmetric headings around chords of all directions
  for (int i = 0; i < 8; i++) {
    double chord = i * M_PI / 4.0;
    for (double half : {0.1, 0.5, M_PI / 2.0, 3.0 * M_PI / 4.0}) {
      for (double sign : {-1.0, 1.0}) {
        es::SpiralPoint start = {1, 2, chord - sign * half};
        es::SpiralPoint goal = {1 + 10 * std::cos(chord), 2 + 10 * std::sin(chord), chord + sign * half};
        double length = 10.0 * half / std::sin(half);

        es::SpiralParameter p1, p2;
        es::ShapeType type = es::calcBiarcSolution(start, goal, p1, p2);
        assert(type == es::ARC);
        assert(near(p1.length + p2.length, length));
        assert_biarc_reaches(start, goal, p1, p2);

        es::SpiralParameter p = es::getParameter(start, goal);
        assert(near(p.length, length));
        assert(near(p.dCurv, 0.0));
        assert_spiral_reaches(start, goal, p);
      }
    }
  }
}

static void test_line_and_arc() {
  // One of the arcs degenerates to a line
  es::SpiralPoint start = {0, 0, -0.1};
  es::SpiralPoint goal = {10, 0, 0.3};
  es::SpiralParameter p1, p2;
  assert(es::calcBiarcSolution(start, goal, p1, p2) == es::BIARC);
  assert(near(p1.initCurv, 0.0));
  assert(p1.length + p2.length < 10.1);
  assert_biarc_reaches(start, goal, p1, p2);

  start.t = -0.3;
  goal.t = 0.1;
  assert(es::calcBiarcSolution(start, goal, p1, p2) == es::BIARC);
  assert(near(p2.initCurv, 0.0));
  assert(p1.length + p2.length < 10.1);
  assert_biarc_reaches(start, goal, p1, p2);
}

static void test_half_turn_equivalence() {
  // Headings which differ by 2π have to give the same curve for a half turn, too
  es::SpiralPoint start = {0, 0, M_PI / 2.0};
  for (double heading : {-M_PI / 2.0, 3.0 * M_PI / 2.0}) {
    es::SpiralPoint goal = {10, 0, heading};
    es::SpiralParameter p = es::getParameter(start, goal);
    assert(near(p.length, 5.0 * M_PI));
    assert(near(p.initCurv, -0.2));
  }
  es::SpiralParameter a = es::getParameter({0, 0, 0}, {5, 5, M_PI});
  es::SpiralParameter b = es::getParameter({0, 0, 0}, {5, 5, -M_PI});
  assert(near(a.length, b.length));
  assert(near(a.initCurv, b.initCurv));
}

static void test_output_is_overwritten() {
  es::SpiralParameter p1, p2;
  p1.dCurv = p2.dCurv = 7.0;
  assert(es::calcBiarcSolution({0, 0, 0}, {5, 3, 0}, p1, p2) == es::BIARC);
  assert(p1.dCurv == 0.0 && p2.dCurv == 0.0);
}

static void test_random_poses() {
  // Every pose has to be reached at any scale and without unnecessary loops
  std::mt19937 gen(1);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (double scale : {0.1, 1.0, 10.0, 100.0, 1000.0}) {
    for (int i = 0; i < 2000; i++) {
      es::SpiralPoint start = {scale * u(gen), scale * u(gen), 2.0 * M_PI * u(gen)};
      es::SpiralPoint goal = {scale * u(gen), scale * u(gen), 2.0 * M_PI * u(gen)};
      double chord = std::hypot(goal.x - start.x, goal.y - start.y);
      double angle = std::atan2(goal.y - start.y, goal.x - start.x);
      double t0 = std::remainder(start.t - angle, 2.0 * M_PI);
      double t1 = std::remainder(goal.t - angle, 2.0 * M_PI);

      es::SpiralParameter p1, p2;
      assert(es::calcBiarcSolution(start, goal, p1, p2) != es::INVALID);
      assert_biarc_reaches(start, goal, p1, p2, 1.0e-8 * scale);

      es::SpiralFitResult fit = es::fitParameter(start, goal);
      assert(fit.converged);
      assert(fit.residual < 1.0e-8 * scale);
      assert_spiral_reaches(start, goal, fit.param, 1.0e-8 * scale);

      if (std::fabs(t0) < M_PI / 4.0 && std::fabs(t1) < M_PI / 4.0) {
        assert(p1.length + p2.length < 1.5 * chord);
        assert(fit.param.length < 1.5 * chord);
      }
    }
  }
}

static void test_fit_failure() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : {nan, inf}) {
    assert(!es::fitParameter({0, 0, bad}, {1, 0, 0}).converged);
    assert(!es::fitParameter({0, 0, 0}, {bad, 0, 0}).converged);
    es::SpiralParameter p1, p2;
    assert(es::calcBiarcSolution({0, 0, bad}, {1, 0, 0}, p1, p2) == es::INVALID);
  }

  // Same position
  es::SpiralParameter p1, p2;
  assert(es::fitParameter({1, 1, 0.5}, {1, 1, 0.5}).converged);
  assert(es::calcBiarcSolution({1, 1, 0.5}, {1, 1, 0.5}, p1, p2) == es::LINE);
  assert(!es::fitParameter({1, 1, 0.5}, {1, 1, 1.5}).converged);
  assert(es::calcBiarcSolution({1, 1, 0.5}, {1, 1, 1.5}, p1, p2) == es::INVALID);

  // Not enough iterations
  assert(!es::fitParameter({0, 0, 1}, {5, 3, 0.5}, 0).converged);
}

static void test_end_point_accuracy() {
  // Compare with the midpoint rule extrapolated once, including the regions
  // where the implementation switches the approximation
  for (double length : {-10.0, 1.0, 100.0, 1000.0, 10000.0}) {
    for (double turn : {0.0, 1.0e-9, 1.0e-6, 1.0, 20.0}) {
      for (double dTurn : {0.0, 9.9e-16, 1.01e-15, 1.0e-12, 1.0e-6, 0.39, 0.41, 0.99, 1.01, -5.0, -40.0}) {
        double sum[2][2] = {{0, 0}, {0, 0}};
        for (int k = 0; k < 2; k++) {
          const int n = 20000 << k;
          for (int i = 0; i < n; i++) {
            double s = (i + 0.5) / n;
            double theta = 0.3 + turn * s + 0.5 * dTurn * s * s;
            sum[k][0] += std::cos(theta) / n;
            sum[k][1] += std::sin(theta) / n;
          }
        }
        double x = length * (4.0 * sum[1][0] - sum[0][0]) / 3.0;
        double y = length * (4.0 * sum[1][1] - sum[0][1]) / 3.0;

        es::SpiralPoint p = es::getEndPoint(length, dTurn / length / length, turn / length, 1, 2, 0.3);
        assert(std::hypot(p.x - 1 - x, p.y - 2 - y) < 1.0e-12 * std::fabs(length));
        assert(near(p.t, 0.3 + turn + 0.5 * dTurn));
      }
    }
  }
}

int main() {
  test_biarc_angle_equivalence();
  test_biarc_pi_neg_pi_equivalence();
  test_biarc_equal_heading();
  test_getParameter_angle_equivalence();
  test_getParameter_pi_neg_pi();
  test_getParameter_arbitrary_offset();
  test_biarc_negative_angle_line();
  test_biarc_start_offset_2pi();
  test_biarc_both_offset_2pi();
  test_getParameter_negative_angle_finite();
  test_biarc_no_negative_lengths();
  test_biarc_joint_heading_wrap();
  test_biarc_infinity_sentinel_rejected();
  test_getParameter_invalid_biarc();
  test_single_arc();
  test_line_and_arc();
  test_half_turn_equivalence();
  test_output_is_overwritten();
  test_random_poses();
  test_fit_failure();
  test_end_point_accuracy();

  std::cout << "All regression tests passed." << std::endl;
  return 0;
}
