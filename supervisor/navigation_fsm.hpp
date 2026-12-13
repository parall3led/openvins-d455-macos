#pragma once
#include <cmath>
#include <initializer_list>
#include <cstdint>
#include <stdexcept>

namespace vio {
enum class State { Idle, Discovery, Warmup, Initializing, Tracking, Degraded, Recovery, Fault, Shutdown };
enum class Reason { None, Start, Connected, Warm, Initialized, QualityLow, QualityRestored, Disconnected, Timeout, Retry, Exhausted, Stop };
struct Config {
  double imu_min=180, camera_min=25, pose_age_max=.2;
  double warmup=1, degrade=.5, restore=2, degraded_timeout=5;
  double discovery_timeout=10, initialization_timeout=30, retry_delay=1;
  unsigned max_retries=3;
};
struct Health {
  bool sensors=false, transport=false, initialized=false, timestamps_ok=false, calibration_ok=false;
  double imu_hz=0, camera_hz=0, pose_age=0;
  bool estimator_quality=false;
};
struct Transition { State from, to; Reason reason; double time; };
class Supervisor {
 public:
  explicit Supervisor(Config c={}): c_(c) {
    for(double v: {c.imu_min,c.camera_min,c.pose_age_max,c.warmup,c.degrade,c.restore,c.degraded_timeout,c.discovery_timeout,c.initialization_timeout,c.retry_delay})
      if(!std::isfinite(v)||v<=0) throw std::invalid_argument("invalid threshold");
    if(!c.max_retries || c.degraded_timeout<c.restore) throw std::invalid_argument("invalid recovery policy");
  }
  State state() const { return state_; }
  unsigned retries() const { return retries_; }
  bool pose_valid() const { return state_==State::Tracking && healthy_; }
  Transition step(double now, const Health& h, bool start=false, bool stop=false) {
    if(!std::isfinite(now)||now<0||now<last_) throw std::invalid_argument("nonmonotonic clock");
    last_=now;
    const bool connected=h.sensors&&h.transport;
    const bool streams=connected&&h.timestamps_ok&&h.calibration_ok&&
      std::isfinite(h.imu_hz)&&h.imu_hz>=c_.imu_min&&
      std::isfinite(h.camera_hz)&&h.camera_hz>=c_.camera_min;
    healthy_=streams&&h.initialized&&h.estimator_quality&&
      std::isfinite(h.pose_age)&&h.pose_age>=0&&h.pose_age<=c_.pose_age_max;
    if(stop && state_!=State::Shutdown) return move(State::Shutdown,Reason::Stop,now);
    switch(state_) {
      case State::Idle: if(start) return move(State::Discovery,Reason::Start,now); break;
      case State::Discovery:
        if(connected) return move(State::Warmup,Reason::Connected,now);
        if(now-entered_>=c_.discovery_timeout) return recover(Reason::Timeout,now);
        break;
      case State::Warmup:
        if(!connected) return recover(Reason::Disconnected,now);
        if(held(streams,now,c_.warmup)) return move(State::Initializing,Reason::Warm,now);
        if(now-entered_>=c_.discovery_timeout) return recover(Reason::Timeout,now);
        break;
      case State::Initializing:
        if(!connected) return recover(Reason::Disconnected,now);
        if(healthy_) return move(State::Tracking,Reason::Initialized,now);
        if(now-entered_>=c_.initialization_timeout) return recover(Reason::Timeout,now);
        break;
      case State::Tracking:
        if(!connected) return recover(Reason::Disconnected,now);
        if(!h.initialized) return recover(Reason::QualityLow,now);
        if(held(!healthy_,now,c_.degrade)) return move(State::Degraded,Reason::QualityLow,now);
        break;
      case State::Degraded:
        if(!connected) return recover(Reason::Disconnected,now);
        if(!h.initialized) return recover(Reason::QualityLow,now);
        if(held(healthy_,now,c_.restore)) return move(State::Tracking,Reason::QualityRestored,now);
        if(now-entered_>=c_.degraded_timeout) return recover(Reason::Timeout,now);
        break;
      case State::Recovery:
        if(now-entered_>=c_.retry_delay) return move(State::Discovery,Reason::Retry,now);
        break;
      case State::Fault: case State::Shutdown: break;
    }
    return {state_,state_,Reason::None,now};
  }
 private:
  Config c_; State state_=State::Idle; unsigned retries_=0;
  double last_=-1, entered_=0, since_=-1; bool healthy_=false;
  bool held(bool condition,double now,double duration) {
    if(!condition){since_=-1;return false;}
    if(since_<0) since_=now;
    return now-since_>=duration;
  }
  Transition move(State next,Reason why,double now) {
    Transition t{state_,next,why,now}; state_=next; entered_=now; since_=-1; return t;
  }
  Transition recover(Reason why,double now) {
    if(retries_>=c_.max_retries) return move(State::Fault,Reason::Exhausted,now);
    ++retries_; return move(State::Recovery,why,now);
  }
};
}
