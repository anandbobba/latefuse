// The filters that are compared everywhere (benchmark, log tool, web demo).
#pragma once
#include "latefuse/filter.hpp"

namespace latefuse {

struct Variant {
  const char* name;
  Late late;
  Bad bad;
  bool restart;

  Options options() const {
    Options o;
    o.late = late;
    o.bad = bad;
    o.restart = restart;
    return o;
  }
};

constexpr Variant kVariants[] = {
    {"plain", Late::AsNow, Bad::Trust, false},
    {"gate", Late::AsNow, Bad::Reject, false},
    {"drop+gate", Late::Drop, Bad::Reject, false},
    {"rewind", Late::Rewind, Bad::Trust, false},
    {"rewind+gate", Late::Rewind, Bad::Reject, false},
    {"rewind+soften", Late::Rewind, Bad::Soften, false},
    {"rewind+gate+restart", Late::Rewind, Bad::Reject, true},
    {"rewind+soften+restart", Late::Rewind, Bad::Soften, true},
};
constexpr int kVariantCount = sizeof(kVariants) / sizeof(kVariants[0]);

}  // namespace latefuse
