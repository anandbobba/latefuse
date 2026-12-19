// Runs all filters on the same data, many times, and writes CSV files.
//   bench <output folder> [runs] [first seed]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "latefuse/scenarios.hpp"
#include "latefuse/variants.hpp"

using namespace latefuse;

namespace {

std::uint64_t kFirstSeed = 1000;  // seeds below 1000 were used for tuning

struct Score {
  double rmse = 0;       // m, typical error of the live position
  double nees = 0;       // honesty: about 1 is good, much more than 1 = too confident
  double worst = 0;      // m
  double us = 0;         // microseconds per second of mission
};

// Plays one run like a live system: the filter only sees what has already arrived.
template <class Model, int D>
Score play(const Run<Model>& run, const Variant& v, double warmup, std::FILE* trace = nullptr) {
  const auto begin = std::chrono::steady_clock::now();
  LateFilter<Model> filter(run.model, 0, run.x0, run.P0, run.inputs[0], v.options());
  std::size_t next = 0;
  double sum = 0, nees = 0, worst = 0;
  int n = 0;
  for (std::size_t k = 1; k < run.truth.size(); ++k) {
    const double t = k * run.dt;
    filter.input(t, run.inputs[k]);
    while (next < run.data.size() && run.data[next].arrives <= t + 1e-9)
      filter.measurement(run.data[next++].m, t);

    Vec<D> e;
    Mat<D, D> P;
    double sq = 0;
    for (int i = 0; i < D; ++i) {
      e[i] = filter.state()[i] - run.truth[k][i];
      sq += e[i] * e[i];
      for (int j = 0; j < D; ++j) P(i, j) = filter.covariance()(i, j);
    }
    if (t >= warmup) {
      sum += sq;
      worst = std::max(worst, std::sqrt(sq));
      nees += (e.t() * inverse(P) * e)[0] / D;
      ++n;
    }
    if (trace)
      std::fprintf(trace, "%s,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f\n", v.name, t, run.truth[k][0],
                   run.truth[k][1], filter.state()[0], filter.state()[1], std::sqrt(sq));
  }
  const double us =
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count();
  return {std::sqrt(sum / n), nees / n, worst, us / (run.truth.size() * run.dt)};
}

double percentile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(q * (v.size() - 1) + 0.5)];
}

// All filters see exactly the same data in every run.
template <class Model, int D, class Maker>
void sweep(std::FILE* out, const char* robot, const char* what, double value, const Faults& f,
           int runs, double warmup, Maker make) {
  std::vector<Score> scores[kVariantCount];
  for (auto& s : scores) s.resize(runs);
  const unsigned workers = std::max(1u, std::thread::hardware_concurrency() / 2);
  std::vector<std::thread> pool;
  for (unsigned w = 0; w < workers; ++w)
    pool.emplace_back([&, w] {
      for (int i = static_cast<int>(w); i < runs; i += static_cast<int>(workers)) {
        const auto run = make(kFirstSeed + i, f);
        for (int v = 0; v < kVariantCount; ++v) scores[v][i] = play<Model, D>(run, kVariants[v], warmup);
      }
    });
  for (auto& t : pool) t.join();

  for (int v = 0; v < kVariantCount; ++v) {
    std::vector<double> rmse, nees, worst, us;
    for (const Score& s : scores[v]) {
      rmse.push_back(s.rmse);
      nees.push_back(s.nees);
      worst.push_back(s.worst);
      us.push_back(s.us);
    }
    std::fprintf(out, "%s,%s,%g,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n", robot, what, value,
                 kVariants[v].name, percentile(rmse, 0.5), percentile(rmse, 0.1),
                 percentile(rmse, 0.9), percentile(worst, 0.5), percentile(nees, 0.5),
                 percentile(us, 0.5));
  }
  std::fflush(out);
}

// Start the AUV filter in the wrong place, without telling it.
// Counts in how many runs the error ends (and stays) under 5 m within the 15 minutes.
void recovery(const std::string& file, const Faults& f, int runs) {
  std::FILE* out = std::fopen(file.c_str(), "w");
  if (!out) return;
  std::fprintf(out, "start_error_m,filter,runs,recovered,median_time_s\n");
  for (double off : {20.0, 50.0, 100.0, 200.0, 500.0}) {
    for (const Variant& v : kVariants) {
      if (v.late != Late::Rewind || v.bad == Bad::Trust) continue;
      std::vector<double> times;
      for (int i = 0; i < runs; ++i) {
        auto run = make_auv(kFirstSeed + i, f);
        run.x0[0] += off;
        LateFilter<PlanarModel> filter(run.model, 0, run.x0, run.P0, run.inputs[0], v.options());
        std::size_t next = 0;
        double last_bad = 0;
        for (std::size_t k = 1; k < run.truth.size(); ++k) {
          const double t = k * run.dt;
          filter.input(t, run.inputs[k]);
          while (next < run.data.size() && run.data[next].arrives <= t + 1e-9)
            filter.measurement(run.data[next++].m, t);
          if (std::hypot(filter.state()[0] - run.truth[k][0], filter.state()[1] - run.truth[k][1]) > 5)
            last_bad = t;
        }
        if (last_bad < 890) times.push_back(last_bad);
      }
      std::fprintf(out, "%g,%s,%d,%d,%.0f\n", off, v.name, runs, static_cast<int>(times.size()),
                   times.empty() ? -1.0 : percentile(times, 0.5));
    }
  }
  std::fclose(out);
}

}  // namespace

int main(int argc, char** argv) {
  const std::string dir = argc > 1 ? argv[1] : ".";
  const int runs = argc > 2 ? std::atoi(argv[2]) : 200;
  if (argc > 3) kFirstSeed = std::strtoull(argv[3], nullptr, 10);
  std::FILE* out = std::fopen((dir + "/results.csv").c_str(), "w");
  if (!out || runs < 1) {
    std::fprintf(stderr, "usage: bench <existing folder> [runs >= 1]\n");
    return 1;
  }
  std::fprintf(out, "robot,sweep,value,filter,rmse,rmse_p10,rmse_p90,worst,nees,us_per_s\n");

  // A normal bad day for each robot.
  const Faults auv{3.0, 0.10, 0.20}, drone{0.25, 0.05, 0.20};
  auto do_auv = [&](const char* what, double value, Faults f) {
    sweep<PlanarModel, 2>(out, "auv", what, value, f, runs, 120, make_auv);
  };
  auto do_drone = [&](const char* what, double value, Faults f) {
    sweep<DroneModel, 3>(out, "drone", what, value, f, runs, 5, make_drone);
  };

  do_auv("clean", 0, {0, 0, 0});
  do_drone("clean", 0, {0, 0, 0});
  do_auv("bad_day", 0, auv);
  do_drone("bad_day", 0, drone);
  for (double d : {0.0, 1.0, 2.0, 4.0, 8.0, 16.0}) do_auv("delay", d, {d, 0, 0});
  for (double d : {0.0, 0.05, 0.1, 0.2, 0.4, 0.8}) do_drone("delay", d, {d, 0, 0});
  for (double p : {0.0, 0.05, 0.1, 0.2, 0.3, 0.4}) {
    do_auv("outlier", p, {auv.delay_s, p, auv.dropout});
    do_drone("outlier", p, {drone.delay_s, p, drone.dropout});
  }
  for (double p : {0.0, 0.2, 0.4, 0.6, 0.8}) {
    do_auv("dropout", p, {auv.delay_s, auv.outlier, p});
    do_drone("dropout", p, {drone.delay_s, drone.outlier, p});
  }
  std::fclose(out);
  recovery(dir + "/recovery.csv", auv, runs);

  // One example path each, for the pictures.
  for (int robot = 0; robot < 2; ++robot) {
    std::FILE* tr = std::fopen((dir + (robot ? "/trace_drone.csv" : "/trace_auv.csv")).c_str(), "w");
    std::fprintf(tr, "filter,t,true_x,true_y,x,y,error\n");
    for (const Variant& v : kVariants) {
      if (robot)
        play<DroneModel, 3>(make_drone(7, drone), v, 5, tr);
      else
        play<PlanarModel, 2>(make_auv(7, auv), v, 120, tr);
    }
    std::fclose(tr);
  }
  std::printf("done: %d runs per point\n", runs);
}
