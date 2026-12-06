// Copyright (c) 2026 STU FEI URK
// SPDX-License-Identifier: MIT
// AI assistance: regression tests for estimated-height takeoff handover.
#include "lrs_assignment1/localization_takeoff.hpp"
#include <iostream>
#include <stdexcept>

void check(bool value,const char *reason) { if(!value) throw std::runtime_error(reason); }
int main() {
  mission::TakeoffHandover handover;
  check(!handover.update(10,1,1),"No handover before accepted takeoff");
  // Regression: the first GPS-derived origin was -0.25 m, while the latest
  // ground estimate was +0.074 m. Neither difference is an actual climb.
  handover.accepted(24.5,0.074);
  for(int i=1;i<=80;++i)
    check(!handover.update(24.5+i*0.1,0.074,0.01),"Grounded vehicle must keep CommandTOL control");
  handover.accepted(0,0.074);
  check(!handover.update(1.0,0.6,0.4),"Minimum takeoff startup interval");
  check(!handover.update(2.0,0.6,0),"Height correction without upward velocity is not climb");
  check(!handover.update(2.1,0.4,0.4),"Require sustained climb");
  check(!handover.update(2.2,0.44,0),"Tracking interruption clears climb confirmation");
  check(!handover.update(2.4,0.5,0.4),"Restart confirmation interval");
  check(handover.update(2.61,0.58,0.4),"Confirmed climb hands over control");
  check(handover.update(3.0,0.6,0),"Handover stays latched while braking");
  handover.reset();
  check(!handover.update(10,1,1),"Reset requires a new takeoff command");
  for(double reference:{-10.0,10.0}) {
    handover.accepted(0,reference);
    check(!handover.update(2.1,reference+0.3,0.4),"Confirmation starts independently of absolute height");
    check(handover.update(2.31,reference+0.4,0.4),"Translation-independent handover");
  }
  std::cout<<"Localization takeoff handover tests passed\n";
}
