// Makes the fake world: the true path, and sensor data that is late, wrong or missing.
#pragma once
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "latefuse/models.hpp"

namespace latefuse {

struct Faults {
  double delay_s = 0;   // extra waiting time before a reading arrives
  double outlier = 0;   // share of readings that are wrong (0..1)
  double dropout = 0;   // share of readings that never arrive (0..1)
};

template <class Model>
struct Arrival {
  double arrives;
  typename Model::Measurement m;
};

template <class Model>
struct Run {
  Model model;                                   // noise sizes the filter believes
  double dt;                                     // time between steps
  Vec<Model::N> x0;                              // the filter's first guess
  Mat<Model::N, Model::N> P0;                    // and how unsure it is
  std::vector<typename Model::Input> inputs;     // one per step
  std::vector<Vec<3>> truth;                     // true position at each step
  std::vector<Arrival<Model>> data;              // sorted by arrival time
};

using Rng = std::mt19937_64;

inline double gauss(Rng& g, double sigma) { return std::normal_distribution<double>(0, sigma)(g); }
inline double uniform(Rng& g, double a, double b) {
  return std::uniform_real_distribution<double>(a, b)(g);
}

template <class Model>
void sort_by_arrival(Run<Model>& run) {
  std::stable_sort(run.data.begin(), run.data.end(),
                   [](const auto& a, const auto& b) { return a.arrives < b.arrives; });
}

// AUV: 15 minutes of "mowing the lawn" at 1.5 m/s, 300 to 800 m away from the ship.
// The fix is made every 5 s. Sound needs time: 1500 m/s, down and up again.
inline Run<PlanarModel> make_auv(std::uint64_t seed, const Faults& f) {
  constexpr double kDt = 0.1, kEnd = 900, kSpeed = 1.5, kSound = 1500;
  Rng g(seed);
  Run<PlanarModel> run;
  run.model.input_dt = kDt;
  const double range_noise = 0.5, bearing_noise = 0.5 * kDeg;
  run.dt = kDt;

  double x = 300, y = -150, psi = 90 * kDeg;
  const double bias = gauss(g, 20.0 * kDeg / 3600);  // a slowly wrong gyro: 20 deg per hour
  run.x0 = {{x + gauss(g, 3), y + gauss(g, 3), wrap(psi + gauss(g, 2 * kDeg)), 0}};
  run.P0(0, 0) = run.P0(1, 1) = 9;
  run.P0(2, 2) = 4 * kDeg * kDeg;
  run.P0(3, 3) = std::pow(20.0 * kDeg / 3600, 2);

  const int steps = static_cast<int>(kEnd / kDt);
  for (int k = 0; k <= steps; ++k) {
    const double t = k * kDt;
    run.truth.push_back({{x, y, 0}});
    // 200 s straight, then a 180 degree turn in 30 s: left, right, left...
    const double in_leg = std::fmod(t, 230.0);
    const int leg = static_cast<int>(t / 230.0);
    const double rate = in_leg < 200 ? 0 : (leg % 2 ? 1 : -1) * 6 * kDeg;
    const double sway = 0.1 * std::sin(0.05 * t);

    run.inputs.push_back({kSpeed + gauss(g, run.model.speed_noise), sway + gauss(g, run.model.speed_noise),
                          rate + bias + gauss(g, run.model.gyro_noise)});

    if (k > 0 && k % 50 == 0) {
      const double r = std::hypot(x, y);
      const double range = r + gauss(g, range_noise);
      const double bearing = wrap(std::atan2(y, x) + gauss(g, bearing_noise));
      PlanarModel::Measurement m{
          t, PlanarModel::Kind::Polar, range, bearing, range_noise, bearing_noise, 0, 0};
      const bool bad = uniform(g, 0, 1) < f.outlier;
      const double echo = uniform(g, 10, 80), twist = gauss(g, 5 * kDeg);
      if (bad) {  // the sound bounced: the path is always LONGER, the direction is off
        m.a += echo;
        m.b = wrap(m.b + twist);
      }
      const bool lost = uniform(g, 0, 1) < f.dropout;
      if (!lost) run.data.push_back({t + 2 * r / kSound + f.delay_s, m});
    }

    x += (kSpeed * std::cos(psi) - sway * std::sin(psi)) * kDt;
    y += (kSpeed * std::sin(psi) + sway * std::cos(psi)) * kDt;
    psi = wrap(psi + rate * kDt);
  }
  sort_by_arrival(run);
  return run;
}

// Drone: 60 s of flight at 12 to 20 m/s with random turns, starting 600 to 900 m away.
inline Run<DroneModel> make_drone(std::uint64_t seed, const Faults& f) {
  constexpr double kDt = 0.05, kEnd = 60;
  Rng g(seed);
  Run<DroneModel> run;
  run.dt = kDt;

  const double from = uniform(g, -180, 180) * kDeg, dist = uniform(g, 600, 900);
  double p[3] = {dist * std::cos(from), dist * std::sin(from), uniform(g, 80, 150)};
  const double speed = uniform(g, 12, 20);
  // It flies past us, not over our heads.
  double psi = wrap(from + 180 * kDeg + (uniform(g, 0, 1) < 0.5 ? 1 : -1) * uniform(g, 40, 70) * kDeg);
  double turn = 0, climb = 0;

  for (int i = 0; i < 3; ++i) {
    const double v = i == 0 ? speed * std::cos(psi) : i == 1 ? speed * std::sin(psi) : 0;
    run.x0[i] = p[i] + gauss(g, 15);
    run.x0[i + 3] = v + gauss(g, 5);
    run.P0(i, i) = 15 * 15;
    run.P0(i + 3, i + 3) = 5 * 5;
  }

  const int steps = static_cast<int>(kEnd / kDt);
  for (int k = 0; k <= steps; ++k) {
    const double t = k * kDt;
    if (k % 60 == 0) {  // every 3 s the pilot does something new
      turn = uniform(g, -15, 15) * kDeg;
      climb = uniform(g, -2, 2);
    }
    run.truth.push_back({{p[0], p[1], p[2]}});
    run.inputs.push_back({});

    const double ground = std::hypot(p[0], p[1]);
    const double az = std::atan2(p[1], p[0]), el = std::atan2(p[2], ground);
    const double r = std::hypot(ground, p[2]);

    auto sense = [&](bool radar, double own_delay) {
      const double s = radar ? run.model.radar_angle : run.model.camera_angle;
      DroneModel::Measurement m{t, radar, radar ? r + gauss(g, run.model.radar_range) : 0,
                                wrap(az + gauss(g, s)), el + gauss(g, s)};
      const bool bad = uniform(g, 0, 1) < f.outlier;
      const double a = gauss(g, 5 * kDeg), b = gauss(g, 3 * kDeg), c = uniform(g, -150, 150);
      if (bad) {  // a bird, a cloud edge, a radar ghost
        m.azimuth = wrap(m.azimuth + a);
        m.elevation += b;
        if (radar) m.range += c;
      }
      const bool lost = uniform(g, 0, 1) < f.dropout;
      if (!lost) run.data.push_back({t + own_delay + f.delay_s, m});
    };
    if (k > 0 && k % 10 == 0) sense(true, 0.05);  // radar, 2 per second
    if (k > 0 && k % 2 == 0) sense(false, 0.0);   // camera, 10 per second

    p[0] += speed * std::cos(psi) * kDt;
    p[1] += speed * std::sin(psi) * kDt;
    p[2] = std::clamp(p[2] + climb * kDt, 50.0, 200.0);
    psi = wrap(psi + turn * kDt);
  }
  sort_by_arrival(run);
  return run;
}

}  // namespace latefuse
