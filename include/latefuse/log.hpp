// Read, change and replay robot logs in a simple CSV format (see docs/LOG_FORMAT.md).
#pragma once
#include <algorithm>
#include <iomanip>
#include <istream>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "latefuse/scenarios.hpp"

namespace latefuse {

struct Log {
  struct TimedInput {
    double t;
    PlanarModel::Input u;
  };
  struct Truth {
    double t, x, y;
  };
  PlanarModel model;
  double t0 = 0;
  Vec<4> x0;
  Mat<4, 4> P0;
  std::vector<TimedInput> inputs;
  std::vector<Arrival<PlanarModel>> data;
  std::vector<Truth> truth;

  void sort() {
    std::stable_sort(inputs.begin(), inputs.end(), [](auto& a, auto& b) { return a.t < b.t; });
    std::stable_sort(truth.begin(), truth.end(), [](auto& a, auto& b) { return a.t < b.t; });
    std::stable_sort(data.begin(), data.end(),
                     [](auto& a, auto& b) { return a.arrives < b.arrives; });
  }
};

inline Log read_log(std::istream& in) {
  using Kind = PlanarModel::Kind;
  Log log;
  bool has_init = false;
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    if (line.empty() || line[0] == '#' || line[0] == '\r') continue;
    std::stringstream ss(line);
    std::string type, cell;
    std::getline(ss, type, ',');
    std::vector<double> v;
    auto fail = [&](const std::string& why) {
      throw std::runtime_error("line " + std::to_string(number) + " (" + type + "): " + why);
    };
    while (std::getline(ss, cell, ',')) {
      try {
        v.push_back(std::stod(cell));
      } catch (const std::exception&) {
        fail("'" + cell + "' is not a number");
      }
      if (!std::isfinite(v.back())) fail("numbers must be finite");
    }
    auto need = [&](std::size_t n) {
      if (v.size() != n) fail("needs " + std::to_string(n) + " numbers, has " + std::to_string(v.size()));
    };
    auto reading = [&](Kind kind, double px, double py) {
      if (v[4] <= 0 || v[5] <= 0) fail("sigma must be more than 0");
      if (v[1] < v[0]) fail("a reading cannot arrive before it was taken");
      log.data.push_back({v[1], {v[0], kind, v[2], v[3], v[4], v[5], px, py}});
    };
    if (type == "noise") {
      need(4);
      log.model.speed_noise = v[0];
      log.model.gyro_noise = v[1];
      log.model.input_dt = v[2];
      log.model.bias_walk = v[3];
    } else if (type == "init") {
      need(7);
      log.t0 = v[0];
      log.x0 = {{v[1], v[2], v[3], 0}};
      log.P0 = {};
      log.P0(0, 0) = log.P0(1, 1) = v[4] * v[4];
      log.P0(2, 2) = v[5] * v[5];
      log.P0(3, 3) = v[6] * v[6];
      has_init = true;
    } else if (type == "input") {
      need(4);
      log.inputs.push_back({v[0], {v[1], v[2], v[3]}});
    } else if (type == "xy") {
      need(6);
      reading(Kind::XY, 0, 0);
    } else if (type == "polar") {
      need(8);
      reading(Kind::Polar, v[6], v[7]);
    } else if (type == "landmark") {
      need(8);
      reading(Kind::Landmark, v[6], v[7]);
    } else if (type == "truth") {
      need(3);
      log.truth.push_back({v[0], v[1], v[2]});
    } else {
      fail("unknown row type");
    }
  }
  if (!has_init) throw std::runtime_error("the log has no 'init' row");
  if (log.inputs.empty()) throw std::runtime_error("the log has no 'input' rows");
  log.sort();
  return log;
}

inline void write_log(std::ostream& out, const Run<PlanarModel>& run) {
  out << std::setprecision(17);
  const PlanarModel& m = run.model;
  out << "# simulated by latefuse\n";
  out << "noise," << m.speed_noise << ',' << m.gyro_noise << ',' << m.input_dt << ',' << m.bias_walk << '\n';
  out << "init,0," << run.x0[0] << ',' << run.x0[1] << ',' << run.x0[2] << ',' << std::sqrt(run.P0(0, 0))
      << ',' << std::sqrt(run.P0(2, 2)) << ',' << std::sqrt(run.P0(3, 3)) << '\n';
  for (std::size_t k = 0; k < run.inputs.size(); ++k) {
    const auto& u = run.inputs[k];
    out << "input," << k * run.dt << ',' << u.surge << ',' << u.sway << ',' << u.gyro << '\n';
    if (k % 10 == 0) out << "truth," << k * run.dt << ',' << run.truth[k][0] << ',' << run.truth[k][1] << '\n';
  }
  for (const auto& d : run.data)
    out << "polar," << d.m.stamp << ',' << d.arrives << ',' << d.m.a << ',' << d.m.b << ',' << d.m.sigma_a
        << ',' << d.m.sigma_b << ',' << d.m.px << ',' << d.m.py << '\n';
}

// Adds extra trouble to a log: "what if this sensor was worse?"
// wrong_m / wrong_rad: size of a wrong reading.
inline Log with_faults(Log log, const Faults& f, double wrong_m, double wrong_rad, std::uint64_t seed) {
  Rng g(seed);
  std::vector<Arrival<PlanarModel>> kept;
  for (auto d : log.data) {
    const bool bad = uniform(g, 0, 1) < f.outlier;
    const double a = uniform(g, -wrong_m, wrong_m), b = uniform(g, -1, 1);
    const bool lost = uniform(g, 0, 1) < f.dropout;
    if (bad) {
      const bool xy = d.m.kind == PlanarModel::Kind::XY;
      d.m.a = xy ? d.m.a + a : std::fmax(0.0, d.m.a + a);
      d.m.b += b * (xy ? wrong_m : wrong_rad);
    }
    d.arrives += f.delay_s;
    if (!lost) kept.push_back(d);
  }
  log.data = kept;
  log.sort();
  return log;
}

struct LogScore {
  double rmse = 0, median = 0, p95 = 0, worst = 0;  // m
  int truth_points = 0;
  double surprising = 0;  // share of used readings over the gate, 0..1
  int used = 0, unused = 0, restarts = 0;
};

struct LogRow {
  double t, x, y, heading, sigma_x, sigma_y, error;
};

// Plays a log like a live system: the filter only sees what has already arrived.
// The score is the error of the LIVE answer at every truth time after `warmup` seconds.
inline LogScore play_log(const Log& log, const Options& opt, double warmup = 0,
                         std::vector<LogRow>* rows = nullptr) {
  LateFilter<PlanarModel> filter(log.model, log.t0, log.x0, log.P0, log.inputs.front().u, opt);
  std::size_t i = 0, d = 0;
  while (i < log.inputs.size() && log.inputs[i].t < log.t0) ++i;
  std::vector<double> errors;
  double sum = 0;
  auto advance = [&](double t) {
    for (;;) {
      const double ti = i < log.inputs.size() ? log.inputs[i].t : INFINITY;
      const double td = d < log.data.size() ? log.data[d].arrives : INFINITY;
      if (std::fmin(ti, td) > t) return;
      if (ti <= td) {
        filter.input(ti, log.inputs[i].u);
        ++i;
      } else {
        if (log.data[d].arrives >= log.t0) filter.measurement(log.data[d].m, td);
        ++d;
      }
    }
  };
  for (const auto& p : log.truth) {
    if (p.t < log.t0) continue;
    advance(p.t);
    const auto e = filter.at(p.t);
    const double error = std::hypot(e.x[0] - p.x, e.x[1] - p.y);
    if (rows)
      rows->push_back({p.t, e.x[0], e.x[1], e.x[2], std::sqrt(e.P(0, 0)), std::sqrt(e.P(1, 1)), error});
    if (p.t - log.t0 < warmup) continue;
    errors.push_back(error);
    sum += error * error;
  }
  if (rows && log.truth.empty()) {
    for (const auto& u : log.inputs) {
      advance(u.t);
      const auto e = filter.at(u.t);
      rows->push_back({u.t, e.x[0], e.x[1], e.x[2], std::sqrt(e.P(0, 0)), std::sqrt(e.P(1, 1)), -1});
    }
  }
  advance(log.inputs.back().t);

  LogScore s;
  s.truth_points = static_cast<int>(errors.size());
  if (!errors.empty()) {
    s.rmse = std::sqrt(sum / errors.size());
    std::sort(errors.begin(), errors.end());
    s.median = errors[errors.size() / 2];
    s.p95 = errors[static_cast<std::size_t>(0.95 * (errors.size() - 1))];
    s.worst = errors.back();
  }
  s.used = filter.used();
  s.unused = filter.unused();
  s.restarts = filter.restarts();
  s.surprising = s.used ? static_cast<double>(filter.surprising()) / s.used : 0;
  return s;
}

}  // namespace latefuse
