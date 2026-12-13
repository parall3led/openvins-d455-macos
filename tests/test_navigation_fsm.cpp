#include "navigation_fsm.hpp"
#include <cstdlib>
#include <iostream>
using namespace vio;
#define CHECK(x) do { if(!(x)){std::cerr<<"failed line "<<__LINE__<<": "<<#x<<"\n";return EXIT_FAILURE;} }while(false)
int main(){
  Supervisor s; Health h;
  CHECK(s.step(0,h,true).to==State::Discovery);
  h={true,true,false,true,true,200,30,0,false};
  CHECK(s.step(1,h).to==State::Warmup);
  s.step(2,h);
  CHECK(s.step(3,h).to==State::Initializing);
  h.initialized=true;h.estimator_quality=true;
  CHECK(s.step(4,h).to==State::Tracking && s.pose_valid());
  h.imu_hz=100;s.step(5,h);
  CHECK(!s.pose_valid() && s.state()==State::Tracking);
  CHECK(s.step(5.5,h).to==State::Degraded);
  h.imu_hz=200;s.step(6,h);
  CHECK(s.step(8,h).to==State::Tracking);
  h.transport=false;
  CHECK(s.step(9,h).to==State::Recovery && !s.pose_valid());
  CHECK(s.step(10,h).to==State::Discovery);
  CHECK(s.step(20,h).to==State::Recovery);
  CHECK(s.step(21,h).to==State::Discovery);
  CHECK(s.step(31,h).to==State::Recovery);
  CHECK(s.step(32,h).to==State::Discovery);
  CHECK(s.step(42,h).to==State::Fault);
  CHECK(s.step(43,h,true).to==State::Fault);
  CHECK(s.step(44,h,false,true).to==State::Shutdown);
  try{s.step(43,h);return EXIT_FAILURE;}catch(const std::invalid_argument&){}
  Supervisor q; h={true,true,false,true,true,200,30,0,false};
  q.step(0,h,true);q.step(1,h);q.step(2,h);q.step(3,h);
  CHECK(q.step(33,h).to==State::Recovery);
  Supervisor n; h.timestamps_ok=false;
  n.step(0,h,true);n.step(1,h);n.step(2,h);
  CHECK(n.step(11,h).to==State::Recovery);
  return EXIT_SUCCESS;
}
