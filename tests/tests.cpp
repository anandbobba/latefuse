// Small tests without a test library. Exit code 0 = all good.
#include <algorithm>
#include <cstdio>

#include "latefuse/log.hpp"
#include "latefuse/variants.hpp"

using namespace latefuse;

static int failures = 0;
static void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
  if (!ok) ++failures;
}

template <class Model>
static double difference(const LateFilter<Model>& a, const LateFilter<Model>& b) {
  double d = 0;
  for (int i = 0; i < Model::N; ++i) {
    d = std::max(d, std::abs(a.state()[i] - b.state()[i]));
    for (int j = 0; j < Model::N; ++j)
      d = std::max(d, std::abs(a.covariance()(i, j) - b.covariance()(i, j)));
  }
  return d;
}

// Feeds a run until every reading has arrived.
template <class Model>
static LateFilter<Model> feed(Run<Model> run, Options opt, bool late) {
  if (!late) {
    for (auto& d : run.data) d.arrives = d.m.stamp;
    sort_by_arrival(run);
  }
  LateFilter<Model> f(run.model, 0, run.x0, run.P0, run.inputs[0], opt);
  std::size_t next = 0;
  for (std::size_t k = 1; k < run.truth.size(); ++k) {
    f.input(k * run.dt, run.inputs[k]);
    while (next < run.data.size() && run.data[next].arrives <= k * run.dt + 1e-9)
      f.measurement(run.data[next++].m, k * run.dt);
  }
  for (; next < run.data.size(); ++next) f.measurement(run.data[next].m, run.data[next].arrives);
  return f;
}

int main() {
  {
    Mat<3, 3> m{{4, 1, 0, 1, 3, 1, 0, 1, 2}};
    const auto e = m * inverse(m) - Mat<3, 3>::identity();
    double worst = 0;
    for (double v : e.a) worst = std::max(worst, std::abs(v));
    check(worst < 1e-12, "matrix times its inverse is the identity");
  }
  check(std::abs(wrap(179 * kDeg - -179 * kDeg) - -2 * kDeg) < 1e-12, "179 to -179 degrees is 2 degrees");

  // The main promise: a late reading gives the SAME answer as one that was never late.
  // Also with a wrong start, when the filter must restart.
  for (const Variant& v : kVariants) {
    if (v.late != Late::Rewind) continue;
    std::printf("      %s\n", v.name);
    auto a = make_auv(3, {4.0, 0.1, 0.2});
    check(difference(feed(a, v.options(), true), feed(a, v.options(), false)) < 1e-6, "AUV: late = on time");
    a.x0[0] += 200;
    const auto lost = feed(a, v.options(), true);
    check(difference(lost, feed(a, v.options(), false)) < 1e-4, "AUV, wrong start: late = on time");
    check((lost.restarts() > 0) == v.restart, "AUV, wrong start: restarts only if it is switched on");
    const auto d = make_drone(3, {0.4, 0.1, 0.2});
    check(difference(feed(d, v.options(), true), feed(d, v.options(), false)) < 1e-6, "drone: late = on time");
  }
  {
    const auto a = make_auv(3, {4.0, 0.1, 0.2});
    const Options o = kVariants[0].options();
    check(difference(feed(a, o, true), feed(a, o, false)) > 1e-3, "without rewind, late data does change the answer");
  }
  {
    // One crazy reading: 500 m wrong.
    const auto run = make_auv(5, {0, 0, 0});
    double moved[3];
    for (Bad bad : {Bad::Trust, Bad::Reject, Bad::Soften}) {
      Options opt;
      opt.bad = bad;
      auto f = feed(run, opt, true);
      const auto before = f.state();
      auto m = run.data.back().m;
      m.stamp = f.time();
      m.a = std::hypot(before[0], before[1]) + 500;
      m.b = std::atan2(before[1], before[0]);
      f.measurement(m, f.time());
      moved[static_cast<int>(bad)] = std::hypot(f.state()[0] - before[0], f.state()[1] - before[1]);
    }
    std::printf("      one 500 m error moves: trust %.1f m, reject %.2f m, soften %.2f m\n", moved[0], moved[1], moved[2]);
    check(moved[0] > 5 && moved[1] == 0 && moved[2] < 0.1 * moved[0], "a crazy reading hardly moves the estimate");
  }
  {
    // All three kinds of reading, perfect data: the filter must find the true place.
    using M = PlanarModel::Measurement;
    using K = PlanarModel::Kind;
    const double x = 12, y = -7, h = 0.6, px = 20, py = 5;
    const double r = std::hypot(px - x, py - y), to = std::atan2(py - y, px - x);
    const M xy{0, K::XY, x, y, 0.1, 0.1, 0, 0};
    const M polar{0, K::Polar, r, wrap(to + 180 * kDeg), 0.1, 0.01, px, py};
    const M mark1{0, K::Landmark, r, wrap(to - h), 0.1, 0.01, px, py};
    const M mark2{0, K::Landmark, std::hypot(x, y), wrap(std::atan2(-y, -x) - h), 0.1, 0.01, 0, 0};
    const std::vector<std::vector<M>> sets{{xy}, {polar}, {mark1, mark2}};
    const char* names[] = {"xy reading", "polar reading", "two landmarks"};
    for (int i = 0; i < 3; ++i) {
      Mat<4, 4> P;
      P(0, 0) = P(1, 1) = 4;
      P(2, 2) = 0.04;
      LateFilter<PlanarModel> f(PlanarModel{}, 0, {{x + 1, y - 1, h + 0.1, 0}}, P, {}, Options{});
      for (int k = 1; k <= 50; ++k)
        for (auto m : sets[i]) {
          m.stamp = 0.1 * k;
          f.measurement(m, m.stamp);
        }
      const bool place = std::hypot(f.state()[0] - x, f.state()[1] - y) < 0.05;
      check(place && (i < 2 || std::abs(f.state()[2] - h) < 0.01), names[i]);
    }
  }
  {
    // A log that is written and read back gives the same answer.
    std::stringstream text;
    auto run = make_auv(4, {2, 0.1, 0.1});
    write_log(text, run);
    const Log log = read_log(text);
    const LogScore s = play_log(log, Options{}, 120);
    check(log.inputs.size() == run.inputs.size() && log.data.size() == run.data.size(), "log: nothing gets lost");
    check(s.rmse > 0 && s.rmse < 2, "log: replay gives a good position");
    int errors = 0;
    for (const char* bad : {"input,0,1,0,0\n", "init,0,0,0,0,1,1,1\n", "init,0,0,0\n", "hello,1\n", "input,0,1,0,x\n",
                            "xy,5,4,0,0,1,1\n", "xy,0,0,1,1,0,0\n", "input,0,nan,0,0\n"}) {
      std::stringstream in(bad);
      try {
        read_log(in);
      } catch (const std::runtime_error&) {
        ++errors;
      }
    }
    check(errors == 8, "log: every broken log gives an error");
  }
  {
    const auto run = make_auv(5, {0, 0, 0});
    Options opt;
    opt.history_s = 10;
    auto f = feed(run, opt, true);
    auto old = run.data.back().m;
    old.stamp = f.time() - 60;
    check(!f.measurement(old, f.time()) && f.unused() == 1,
          "a reading older than the history is refused and counted");
  }
  {
    // On clean data the filter must be honest: real error about as big as it says.
    double sum = 0;
    int n = 0;
    for (int seed = 0; seed < 100; ++seed) {
      const auto run = make_auv(seed, {0, 0, 0});
      const auto f = feed(run, {}, true);
      Vec<2> e;
      Mat<2, 2> P;
      for (int i = 0; i < 2; ++i) {
        e[i] = f.state()[i] - run.truth.back()[i];
        for (int j = 0; j < 2; ++j) P(i, j) = f.covariance()(i, j);
      }
      sum += (e.t() * inverse(P) * e)[0] / 2;
      ++n;
    }
    std::printf("      AUV honesty score on clean data: %.2f (1 is perfect)\n", sum / n);
    check(sum / n > 0.7 && sum / n < 1.4, "AUV filter is honest on clean data");
  }
  std::printf("%s\n", failures ? "SOME TESTS FAILED" : "all tests passed");
  return failures != 0;
}
