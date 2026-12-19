// latefuse: test how your robot's position survives late, wrong and missing readings.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>

#include "latefuse/log.hpp"
#include "latefuse/variants.hpp"

using namespace latefuse;

namespace {

const char* kHelp = R"(latefuse: how well does a robot know its position when readings are late, wrong or missing?

  latefuse compare LOG.csv [faults]          run every filter on your log, print a table
  latefuse run LOG.csv --out EST.csv [--filter NAME] [faults]
                                             write the position estimate of one filter
  latefuse simulate --out LOG.csv [--seed N] [faults]
                                             make an example log (underwater robot, 15 min)

Faults (added on top of what is already in the log):
  --delay S        every reading arrives S seconds later
  --wrong P        share of readings that become wrong, 0 to 1
  --wrong-size M   size of a wrong reading in metres       (default 5)
  --lost P         share of readings that get lost, 0 to 1
  --runs N         repeat with N random seeds, show medians (default 1, compare only)
  --warmup S       do not score the first S seconds        (default 0)

Filters: plain, gate, drop+gate, rewind, rewind+gate, rewind+soften,
         rewind+gate+restart, rewind+soften+restart (default for 'run')
Log format: docs/LOG_FORMAT.md
)";

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

Log load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  return read_log(in);
}

int compare(const Log& log, const Faults& f, double wrong_m, int runs, double warmup) {
  std::printf("%zu inputs, %zu readings, %zu truth points\n", log.inputs.size(), log.data.size(), log.truth.size());
  std::printf("added: %.2f s delay, %.0f%% wrong, %.0f%% lost, %d run(s)\n\n", f.delay_s, 100 * f.outlier,
              100 * f.dropout, runs);
  std::printf("%-22s %9s %9s %9s %11s %9s\n", "filter", "RMSE m", "95% m", "worst m", "surprising", "restarts");
  for (const Variant& v : kVariants) {
    std::vector<double> rmse, p95, worst, surprising, restarts;
    for (int i = 0; i < runs; ++i) {
      const LogScore s = play_log(with_faults(log, f, wrong_m, 20 * kDeg, 1 + i), v.options(), warmup);
      rmse.push_back(s.rmse);
      p95.push_back(s.p95);
      worst.push_back(s.worst);
      surprising.push_back(100 * s.surprising);
      restarts.push_back(s.restarts);
    }
    if (log.truth.empty())
      std::printf("%-22s %9s %9s %9s", v.name, "-", "-", "-");
    else
      std::printf("%-22s %9.3f %9.3f %9.3f", v.name, median(rmse), median(p95), median(worst));
    std::printf(" %10.1f%% %9.0f\n", median(surprising), median(restarts));
  }
  if (log.truth.empty())
    std::printf("\nNo 'truth' rows, so no error can be measured. 'surprising' should be about 1%% for a\n"
                "filter that understands the data. Much more means late data, wrong data or wrong noise sizes.\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2 || !std::strcmp(argv[1], "--help") || !std::strcmp(argv[1], "-h")) {
      std::fputs(kHelp, stdout);
      return argc < 2;
    }
    const std::string command = argv[1];
    std::map<std::string, std::string> opt{{"--delay", "0"},      {"--wrong", "0"},  {"--wrong-size", "5"},
                                           {"--lost", "0"},       {"--runs", "1"},   {"--warmup", "0"},
                                           {"--seed", "1"},       {"--out", ""},     {"--filter", "rewind+soften+restart"}};
    std::string input;
    for (int i = 2; i < argc; ++i) {
      const std::string a = argv[i];
      if (a.rfind("--", 0) == 0) {
        if (!opt.count(a) || i + 1 >= argc) throw std::runtime_error("unknown option or missing value: " + a);
        opt[a] = argv[++i];
      } else if (input.empty()) {
        input = a;
      } else {
        throw std::runtime_error("too many files");
      }
    }
    const Faults f{std::stod(opt["--delay"]), std::stod(opt["--wrong"]), std::stod(opt["--lost"])};
    if (!(f.delay_s >= 0) || !(f.outlier >= 0 && f.outlier <= 1) || !(f.dropout >= 0 && f.dropout <= 1))
      throw std::runtime_error("--delay must be 0 or more; --wrong and --lost must be between 0 and 1");
    const double wrong_m = std::stod(opt["--wrong-size"]), warmup = std::stod(opt["--warmup"]);
    const int runs = std::stoi(opt["--runs"]);
    if (runs < 1) throw std::runtime_error("--runs must be 1 or more");

    if (command == "simulate") {
      std::ofstream file;
      if (!opt["--out"].empty()) file.open(opt["--out"]);
      std::ostream& out = opt["--out"].empty() ? std::cout : file;
      if (!out) throw std::runtime_error("cannot write " + opt["--out"]);
      write_log(out, make_auv(std::stoull(opt["--seed"]), f));
      return 0;
    }
    if (input.empty()) throw std::runtime_error("no log file given");
    const Log log = load(input);
    if (command == "compare") return compare(log, f, wrong_m, runs, warmup);
    if (command == "run") {
      const Variant* chosen = nullptr;
      for (const Variant& v : kVariants)
        if (opt["--filter"] == v.name) chosen = &v;
      if (!chosen) throw std::runtime_error("unknown filter: " + opt["--filter"]);
      std::ofstream out(opt["--out"]);
      if (!out) throw std::runtime_error("give a file to write with --out");
      std::vector<LogRow> rows;
      const LogScore s = play_log(with_faults(log, f, wrong_m, 20 * kDeg, std::stoull(opt["--seed"])),
                                  chosen->options(), warmup, &rows);
      out << std::setprecision(12) << "t,x,y,heading,sigma_x,sigma_y,error\n";
      for (const LogRow& r : rows)
        out << r.t << ',' << r.x << ',' << r.y << ',' << r.heading << ',' << r.sigma_x << ',' << r.sigma_y << ','
            << r.error << '\n';
      std::printf("%.12g\n", s.rmse);
      return 0;
    }
    throw std::runtime_error("unknown command: " + command);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n(latefuse --help shows how to use it)\n", e.what());
    return 1;
  }
}
