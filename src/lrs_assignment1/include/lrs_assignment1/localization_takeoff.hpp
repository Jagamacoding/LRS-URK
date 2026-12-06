// Copyright (c) 2026 STU FEI URK
// SPDX-License-Identifier: MIT
// AI assistance: confirmed-climb handover for the A2 controller.
#pragma once
#include <cmath>

namespace mission {
class TakeoffHandover {
  double accepted_at_=-1, reference_z_=0, climbing_since_=-1;
  bool confirmed_=false;
public:
  void reset() { accepted_at_=-1; climbing_since_=-1; confirmed_=false; }
  void accepted(double stamp,double estimated_ground_z) {
    reset(); accepted_at_=stamp; reference_z_=estimated_ground_z;
  }
  bool update(double stamp,double estimated_z,double estimated_vz) {
    if(confirmed_) return true;
    if(accepted_at_<0 || !std::isfinite(stamp+estimated_z+estimated_vz)) return false;
    // Let CommandTOL start the climb. A noisy initial mission-origin altitude
    // must not cause velocity commands to cancel takeoff while still grounded.
    bool climbing=stamp-accepted_at_>=2.0 && estimated_z-reference_z_>0.25 && estimated_vz>0.08;
    if(!climbing) { climbing_since_=-1; return false; }
    if(climbing_since_<0) climbing_since_=stamp;
    confirmed_=stamp-climbing_since_>=0.2;
    return confirmed_;
  }
};
}
