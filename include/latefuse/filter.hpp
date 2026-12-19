// An EKF that can use late measurements, survive wrong ones, and restart when it is lost.
//
// Every idea is a switch, so each one can be tested alone:
//   late    : what to do with a reading that arrives late
//   bad     : what to do with a reading that looks wrong
//   restart : what to do when ALL new readings look wrong (then the filter is wrong)
#pragma once
#include <cstddef>
#include <deque>
#include <iterator>

#include "latefuse/mat.hpp"

namespace latefuse {

enum class Late {
  AsNow,  // use it as if it was taken now (the common mistake)
  Drop,   // throw it away if it is too old
  Rewind  // use it at the time it was TAKEN, then replay forward
};
enum class Bad {
  Trust,   // believe every reading
  Reject,  // throw a surprising reading away (a "gate")
  Soften   // let a surprising reading pull only a little
};

struct Options {
  Late late = Late::Rewind;
  Bad bad = Bad::Soften;
  bool restart = true;
  double history_s = 40.0;    // Rewind: how far back we can go
  double drop_after_s = 0.2;  // Drop: older than this is thrown away
  int restart_after = 12;     // restart after this many surprising readings in a row
};

// One EKF correction with an M-dimensional measurement. Returns true if it was surprising.
// y = measurement - prediction (angles already wrapped).
// gate = chi-square limit for M values (99%).
template <int N, int M>
bool kalman_correct(Vec<N>& x, Mat<N, N>& P, const Vec<M>& y, const Mat<M, N>& H, Mat<M, M> R,
                    Bad bad, double gate) {
  const Mat<N, M> PHt = P * H.t();
  const Mat<M, M> HPHt = H * PHt;
  Mat<M, M> S = HPHt + R;
  Mat<M, M> S_inv = inverse(S);

  // NIS = squared surprise. A normal reading stays under the gate 99% of the time.
  const double nis = (y.t() * S_inv * y)[0];
  const bool surprising = nis > gate;
  if (surprising && bad == Bad::Reject) return true;
  if (surprising && bad == Bad::Soften) {
    // Make S bigger until the surprise is exactly at the gate: a smaller pull, not zero.
    S = (nis / gate) * S;
    R = S - HPHt;
    S_inv = inverse(S);
  }

  const Mat<N, M> K = PHt * S_inv;
  x = x + K * y;
  // Joseph form: keeps P symmetric and positive.
  const Mat<N, N> A = Mat<N, N>::identity() - K * H;
  P = A * P * A.t() + K * R * K.t();
  return surprising;
}

// Model must provide:
//   N, Input, Measurement (with .stamp),
//   predict(x, P, input, dt), correct(x, P, measurement, bad) -> surprising?,
//   forget(P): make P big, "I do not know where I am",
//   fixes_position(measurement): is this one reading enough to know the position?
template <class Model>
class LateFilter {
 public:
  static constexpr int N = Model::N;
  using State = Vec<N>;
  using Cov = Mat<N, N>;
  using Input = typename Model::Input;
  using Measurement = typename Model::Measurement;
  struct Estimate {
    State x;
    Cov P;
  };

  LateFilter(Model model, double t0, const State& x0, const Cov& P0, const Input& u0, Options opt)
      : model_(model), opt_(opt) {
    Event e{};
    e.t = t0;
    e.x = x0;
    e.P = P0;
    e.u = u0;
    history_.push_back(e);
  }

  // A new motion input (speed, gyro...). Inputs must come in time order.
  void input(double t, const Input& u) {
    Event e{};
    e.t = t;
    e.u = u;
    // Normally the newest event. With AsNow a reading may sit a little later than t.
    insert(e);
    while (history_.size() > 2 && history_[1].t < t - opt_.history_s) history_.pop_front();
  }

  // A measurement that was TAKEN at m.stamp and ARRIVED at `now`.
  // Returns false if it was not used (too old).
  bool measurement(Measurement m, double now) {
    if (opt_.late == Late::AsNow) m.stamp = now;
    const bool too_late = opt_.late == Late::Drop && now - m.stamp > opt_.drop_after_s;
    if (too_late || m.stamp < history_.front().t) {
      ++unused_;
      return false;
    }
    Event e{};
    e.t = m.stamp;
    e.m = m;
    e.has_measurement = true;
    const std::size_t i = insert(e);
    ++used_;
    if (history_[i].surprising) ++surprising_;
    return true;
  }

  // Best estimate at time t (t must not be before the newest event).
  Estimate at(double t) const {
    Estimate e{history_.back().x, history_.back().P};
    const double dt = t - history_.back().t;
    if (dt > 0) model_.predict(e.x, e.P, history_.back().u, dt);
    return e;
  }

  double time() const { return history_.back().t; }
  const State& state() const { return history_.back().x; }
  const Cov& covariance() const { return history_.back().P; }
  int restarts() const { return history_.back().restarts; }
  int used() const { return used_; }              // readings used
  int unused() const { return unused_; }          // readings too old to use
  int surprising() const { return surprising_; }  // readings over the gate when they arrived

 private:
  struct Event {
    double t;
    State x;  // estimate AFTER this event
    Cov P;
    Input u;  // input that is active after this event
    Measurement m;
    bool has_measurement;
    bool surprising;
    int in_a_row;  // how many surprising readings in a row, until now
    int restarts;
  };

  std::size_t insert(Event e) {
    std::size_t i = history_.size();
    while (i > 1 && history_[i - 1].t > e.t) --i;
    if (e.has_measurement) e.u = history_[i - 1].u;
    history_.insert(std::next(history_.begin(), static_cast<std::ptrdiff_t>(i)), e);
    for (std::size_t k = i; k < history_.size(); ++k) {
      // A late input changes the input of the readings right after it.
      if (k > i && history_[k].has_measurement) history_[k].u = history_[k - 1].u;
      compute(k);
    }
    return i;
  }

  // Everything, also the restart decision, depends only on the events in time order.
  // So a late reading gives exactly the same answer as one that was on time.
  void compute(std::size_t k) {
    const Event& prev = history_[k - 1];
    Event& e = history_[k];
    e.x = prev.x;
    e.P = prev.P;
    e.in_a_row = prev.in_a_row;
    e.restarts = prev.restarts;
    const double dt = e.t - prev.t;
    if (dt > 0) model_.predict(e.x, e.P, prev.u, dt);
    if (!e.has_measurement) return;

    const State x = e.x;
    const Cov P = e.P;
    e.surprising = model_.correct(e.x, e.P, e.m, opt_.bad);
    // Only a reading that fixes the position alone may restart the filter. One landmark cannot
    // tell us where we are, and a mistake in the map would restart us again and again.
    if (!model_.fixes_position(e.m)) return;
    e.in_a_row = e.surprising ? e.in_a_row + 1 : 0;
    if (opt_.restart && e.in_a_row >= opt_.restart_after) {
      // One strange reading: the reading is wrong. Twelve in a row: the FILTER is wrong.
      e.x = x;
      e.P = P;
      model_.forget(e.P);
      model_.correct(e.x, e.P, e.m, Bad::Soften);
      e.in_a_row = 0;
      ++e.restarts;
    }
  }

  Model model_;
  Options opt_;
  std::deque<Event> history_;
  int used_ = 0, unused_ = 0, surprising_ = 0;
};

}  // namespace latefuse
