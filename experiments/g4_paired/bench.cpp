#include "capstone_control/checkers.hpp"
#include "capstone_control/command_limiter.hpp"
#include "capstone_control/mpc_controller.hpp"
#include "capstone_control/ppo_controller.hpp"
#include "capstone_safety/safety_core.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>

using namespace capstone_control;
namespace safety = capstone_safety;
using Clock = std::chrono::steady_clock;
constexpr double dt = 0.05;
constexpr int max_steps = 800;

struct Scene {
  Path path;
  Pose2D start;
  double gain = 1;
  bool delayed = false;
  bool crossing = false;
  double crossing_x, crossing_time;
};

Scene scene(const std::string &kind, int id) {
  std::mt19937 rng(6000 + id);
  auto uniform = [&](double lo, double hi) { return lo + (hi-lo)*rng()/rng.max(); };
  Scene s{};
  s.start = {0, uniform(-0.15,0.15), uniform(-0.15,0.15)};
  double length = uniform(2.0,3.0), radius = uniform(1.0,1.5);
  double sign = id % 2 ? -1 : 1;
  for (int i=0; i<=40; ++i) {
    double f=i/40.0, a=f*kPi/2;
    if (kind=="curve") s.path.push_back({radius*std::sin(a),sign*radius*(1-std::cos(a)),sign*a});
    else s.path.push_back({length*f,0,0});
  }
  s.crossing_x=length/2;
  s.crossing_time=uniform(2.5,4.5);
  s.crossing=kind=="crossing";
  s.delayed=kind=="delay";
  if (kind=="mismatch") s.gain=id%2 ? 1.2 : 0.8;
  return s;
}

Pose2D advance(Pose2D p, Command u) {
  double half=u.w*dt/2;
  double ds=u.v*dt*(std::abs(half)<1e-9 ? 1 : std::sin(half)/half);
  p.x+=ds*std::cos(p.yaw+half);
  p.y+=ds*std::sin(p.yaw+half);
  p.yaw=normalize_angle(p.yaw+2*half);
  return p;
}

double percentile(std::vector<double> x, double fraction) {
  std::sort(x.begin(),x.end());
  return x.at(static_cast<size_t>(std::ceil(fraction*x.size()))-1);
}

void episode(std::ostream &out,const Scene &s,const std::string &kind,int id,
             const std::string &method,Controller &controller) {
  controller.reset();
  PathTracker tracker(s.path,1.5);
  GoalChecker goal;
  ProgressChecker progress;
  progress.reset(s.start,0);
  CommandLimiter limiter;
  safety::SafetyCore shield;
  Pose2D pose=s.start;
  Command measured{}, previous_raw{}, previous_safe{};
  safety::Cmd queued{};
  double squared=0,yaw_sum=0,variation=0,min_gap=std::numeric_limits<double>::infinity();
  int interventions=0,invalid=0,invalid_streak=0,violations=0,overruns=0;
  std::vector<double> errors,latencies;
  std::string outcome="timeout";
  int step=0;
  for (; step<max_steps; ++step) {
    double t=step*dt;
    auto begin=Clock::now();
    tracker.update(pose);
    if (goal.reached(pose,tracker.goal(),measured)) { outcome="success"; break; }
    if (!progress.check(pose,t)) { outcome="stalled"; break; }
    ControlInput input{pose,measured,&tracker,dt,{}};
    safety::Scan scan;
    scan.t_sim=scan.t_steady=t;
    // Disc of radius 0.15 m crosses the straight path at 0.4 m/s.
    if (s.crossing) {
      for (int j=0;j<24;++j) {
        double a=2*kPi*j/24;
        auto pt=to_robot_frame(pose,s.crossing_x+0.15*std::cos(a),
                               0.4*(t-s.crossing_time)+0.15*std::sin(a));
        if (std::hypot(pt.x,pt.y)<=3) {
          input.obstacles.push_back(pt);
          scan.points.push_back({pt.x,pt.y});
        }
      }
    }
    auto desired=controller.compute(input);
    Command raw{};
    if (desired && is_finite(*desired)) {
      invalid_streak=0;
      raw=limiter.limit(*desired,previous_raw,dt);
    } else { ++invalid; ++invalid_streak; }
    previous_raw=raw;
    safety::Cmd current{{t,t},raw.v,raw.w};
    shield.on_cmd(s.delayed ? queued : current);
    queued=current;
    shield.on_odom({{t,t},measured.v,true,pose.x,pose.y,pose.yaw});
    shield.on_scan(scan);
    auto decision=shield.step(t,t);
    double ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    latencies.push_back(ms);
    overruns+=ms>50;
    interventions+=decision.intervened();
    Command safe{decision.v,decision.w};
    auto limits=limiter.limits();
    double dv=safe.v-previous_safe.v, dw=safe.w-previous_safe.w;
    constexpr double eps=1e-8;
    violations+=safe.v < -eps || safe.v>limits.max_speed+eps ||
                std::abs(safe.w)>limits.max_yaw_rate+eps ||
                dv>limits.max_accel*dt+eps || -dv>limits.max_decel*dt+eps ||
                std::abs(dw)>limits.max_yaw_accel*dt+eps;
    variation+=std::hypot(dv,dw);
    previous_safe=safe;
    measured={safe.v*s.gain,safe.w*s.gain};
    pose=advance(pose,measured);
    tracker.update(pose);
    auto closest=tracker.point_ahead(0);
    double error=distance(pose,closest);
    errors.push_back(error);
    squared+=error*error;
    auto forward=tracker.point_ahead(0.01);
    double target_yaw=distance(closest,forward)>1e-8 ?
        std::atan2(forward.y-closest.y,forward.x-closest.x) : tracker.goal().yaw;
    yaw_sum+=std::abs(normalize_angle(pose.yaw-target_yaw));
    if (s.crossing) {
      min_gap=std::min(min_gap,std::hypot(pose.x-s.crossing_x,
                         pose.y-0.4*(t+dt-s.crossing_time))-0.40);
      if (min_gap<=0) { outcome="collision"; break; }
    }
    if (invalid_streak>=3) { outcome="no_valid_control"; break; }
  }
  const auto n=errors.size();
  out<<kind<<','<<6000+id<<','<<method<<','<<s.gain<<','<<(s.delayed?50:0)<<','
     <<outcome<<','<<n<<','<<n*dt<<','<<std::sqrt(squared/n)<<','<<percentile(errors,.95)
     <<','<<yaw_sum/n<<','<<variation<<',';
  if (s.crossing) out<<min_gap;
  out<<','<<interventions<<','<<double(interventions)/n<<','<<violations<<','<<invalid
     <<','<<percentile(latencies,.95)<<','<<percentile(latencies,.99)<<','<<overruns<<std::endl;
}

int main(int argc,char **argv) {
  try {
    if (argc!=4) throw std::invalid_argument("expected MODEL PAIRS CSV");
    const int pairs=std::stoi(argv[2]);
    if (pairs<1 || pairs>20) throw std::invalid_argument("pairs must be 1..20");
    auto policy=std::make_shared<PpoPolicy>(argv[1]);
    std::ofstream out(argv[3]);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out<<"case,seed,method,gain,delay_ms,outcome,ticks,sim_s,rmse_m,p95_m,mean_abs_yaw_rad,"
          "command_variation,min_clearance_m,interventions,intervention_rate,constraint_ticks,"
          "invalid_commands,cycle_p95_ms,cycle_p99_ms,over_50ms\n";
    for (std::string kind: {"straight","curve","crossing","mismatch","delay"}) {
      for (int i=0;i<pairs;++i) {
        auto s=scene(kind,i);
        MpcController mpc;
        PpoController ppo(policy);
        episode(out,s,kind,i,"MPC",mpc);
        episode(out,s,kind,i,"PPO",ppo);
      }
      std::cout<<kind<<": "<<pairs<<" pairs complete"<<std::endl;
    }
  } catch (const std::exception &e) {
    std::cerr<<e.what()<<'\n';
    return 1;
  }
}
