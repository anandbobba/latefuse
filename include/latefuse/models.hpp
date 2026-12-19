// The robots. Only this file knows about sound, radar, cameras or wheels.
#pragma once
#include <cmath>

#include "latefuse/filter.hpp"

namespace latefuse {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kGate2 = 9.21;   // chi-square 99%, 2 values
constexpr double kGate3 = 11.34;  // chi-square 99%, 3 values

// ---------------------------------------------------------------------------
// 1. A robot that moves on a plane: underwater robot, boat, warehouse robot...
//    State  : x, y, heading, gyro bias
//    Inputs : its own speed (DVL or wheels) and turn rate (gyro)
//    Three kinds of position reading, see Kind.
// ---------------------------------------------------------------------------
struct PlanarModel {
  static constexpr int N = 4;
  struct Input {
    double surge = 0, sway = 0, gyro = 0;  // m/s forward, m/s to the left, rad/s
  };
  enum class Kind {
    XY,       // a = x, b = y                            (GPS, UWB, AMCL, motion capture)
    Polar,    // a = range, b = bearing FROM (px, py)    (USBL: a ship looks at the robot)
    Landmark  // a = range, b = bearing TO (px, py), seen from the robot (camera, lidar)
  };
  struct Measurement {
    double stamp = 0;
    Kind kind = Kind::XY;
    double a = 0, b = 0;
    double sigma_a = 1, sigma_b = 1;
    double px = 0, py = 0;
  };

  double speed_noise = 0.03;        // m/s, one input sample
  double gyro_noise = 0.05 * kDeg;  // rad/s, one input sample
  double input_dt = 0.1;            // s, time between input samples
  double bias_walk = 1e-14;         // (rad/s)^2 per second
  double lost_position = 300;       // m, used by forget()
  double lost_heading = 30 * kDeg;  // rad, used by forget()

  void predict(Vec<N>& x, Mat<N, N>& P, const Input& u, double dt) const {
    const double c = std::cos(x[2]), s = std::sin(x[2]);
    auto F = Mat<N, N>::identity();
    F(0, 2) = (-u.surge * s - u.sway * c) * dt;
    F(1, 2) = (u.surge * c - u.sway * s) * dt;
    F(2, 3) = -dt;
    x[0] += (u.surge * c - u.sway * s) * dt;
    x[1] += (u.surge * s + u.sway * c) * dt;
    x[2] = wrap(x[2] + (u.gyro - x[3]) * dt);
    P = F * P * F.t();
    // Noise is constant inside one input period, so variance grows with dt * period.
    P(0, 0) += speed_noise * speed_noise * input_dt * dt;
    P(1, 1) += speed_noise * speed_noise * input_dt * dt;
    P(2, 2) += gyro_noise * gyro_noise * input_dt * dt;
    P(3, 3) += bias_walk * dt;
  }

  bool correct(Vec<N>& x, Mat<N, N>& P, const Measurement& m, Bad bad) const {
    Vec<2> y;
    Mat<2, N> H;
    if (m.kind == Kind::XY) {
      y[0] = m.a - x[0];
      y[1] = m.b - x[1];
      H(0, 0) = H(1, 1) = 1;
    } else {
      // d points from the sensor to the robot (Polar) or from the robot to the mark (Landmark).
      const double side = m.kind == Kind::Polar ? 1 : -1;
      const double dx = side * (x[0] - m.px), dy = side * (x[1] - m.py);
      const double r = std::fmax(std::hypot(dx, dy), 1e-6);
      const double own_heading = m.kind == Kind::Landmark ? x[2] : 0;
      y[0] = m.a - r;
      y[1] = wrap(m.b - (std::atan2(dy, dx) - own_heading));
      H(0, 0) = side * dx / r;
      H(0, 1) = side * dy / r;
      H(1, 0) = side * -dy / (r * r);
      H(1, 1) = side * dx / (r * r);
      if (m.kind == Kind::Landmark) H(1, 2) = -1;
    }
    Mat<2, 2> R;
    R(0, 0) = m.sigma_a * m.sigma_a;
    R(1, 1) = m.sigma_b * m.sigma_b;
    const bool surprising = kalman_correct<N, 2>(x, P, y, H, R, bad, kGate2);
    x[2] = wrap(x[2]);
    return surprising;
  }

  bool fixes_position(const Measurement& m) const { return m.kind != Kind::Landmark; }

  void forget(Mat<N, N>& P) const {
    P(0, 0) += lost_position * lost_position;
    P(1, 1) += lost_position * lost_position;
    P(2, 2) += lost_heading * lost_heading;
  }
};

// ---------------------------------------------------------------------------
// 2. A flying drone, followed from the ground at (0,0,0).
//    Nobody tells us its commands, so the model is "constant speed + surprises".
//    Radar  : distance, direction, height angle. Slow, good distance.
//    Camera : direction, height angle only. Fast, very good angles.
// ---------------------------------------------------------------------------
struct DroneModel {
  static constexpr int N = 6;  // position, velocity
  struct Input {};
  struct Measurement {
    double stamp = 0;
    bool radar = false;
    double range = 0, azimuth = 0, elevation = 0;
  };

  double accel = 4.0;                 // m/s^2, size of the surprises
  double accel_time = 1.0;            // s, how long one surprise lasts
  double radar_range = 3.0;           // m
  double radar_angle = 1.0 * kDeg;    // rad
  double camera_angle = 0.1 * kDeg;   // rad

  void predict(Vec<N>& x, Mat<N, N>& P, const Input&, double dt) const {
    auto F = Mat<N, N>::identity();
    for (int i = 0; i < 3; ++i) {
      F(i, i + 3) = dt;
      x[i] += x[i + 3] * dt;
    }
    P = F * P * F.t();
    const double q = accel * accel * accel_time;
    for (int i = 0; i < 3; ++i) {
      P(i, i) += q * dt * dt * dt / 3;
      P(i, i + 3) += q * dt * dt / 2;
      P(i + 3, i) += q * dt * dt / 2;
      P(i + 3, i + 3) += q * dt;
    }
  }

  bool correct(Vec<N>& x, Mat<N, N>& P, const Measurement& m, Bad bad) const {
    const double g2 = std::fmax(x[0] * x[0] + x[1] * x[1], 1e-6), g = std::sqrt(g2);
    const double r2 = g2 + x[2] * x[2], r = std::sqrt(r2);
    const double y_az = wrap(m.azimuth - std::atan2(x[1], x[0]));
    const double y_el = wrap(m.elevation - std::atan2(x[2], g));
    Mat<3, N> H;  // rows: azimuth, elevation, range
    H(0, 0) = -x[1] / g2;
    H(0, 1) = x[0] / g2;
    H(1, 0) = -x[0] * x[2] / (r2 * g);
    H(1, 1) = -x[1] * x[2] / (r2 * g);
    H(1, 2) = g / r2;
    for (int i = 0; i < 3; ++i) H(2, i) = x[i] / r;

    if (m.radar) {
      Vec<3> y;
      y[0] = y_az;
      y[1] = y_el;
      y[2] = m.range - r;
      Mat<3, 3> R;
      R(0, 0) = R(1, 1) = radar_angle * radar_angle;
      R(2, 2) = radar_range * radar_range;
      return kalman_correct<N, 3>(x, P, y, H, R, bad, kGate3);
    }
    Vec<2> y;
    y[0] = y_az;
    y[1] = y_el;
    Mat<2, N> Hc;
    for (int i = 0; i < 2 * N; ++i) Hc[i] = H[i];
    Mat<2, 2> R;
    R(0, 0) = R(1, 1) = camera_angle * camera_angle;
    return kalman_correct<N, 2>(x, P, y, Hc, R, bad, kGate2);
  }

  bool fixes_position(const Measurement& m) const { return m.radar; }  // a camera has no distance

  void forget(Mat<N, N>& P) const {
    for (int i = 0; i < 3; ++i) {
      P(i, i) += 200.0 * 200.0;
      P(i + 3, i + 3) += 15.0 * 15.0;
    }
  }
};

}  // namespace latefuse
