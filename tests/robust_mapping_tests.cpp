#include <glim/robust_mapping/robust_mapping.hpp>
#include <cassert>
#include <chrono>
#include <iostream>
using namespace glim::robust;
int main(){
  std::array<double,36> h{}; for(int i=0;i<6;i++)h[i*6+i]=i==5?1e-9:1.0; assert(analyze_hessian(h).degenerate);
  std::array<double,36> normal{}; for(int i=0;i<6;i++)normal[i*6+i]=1.0; assert(!analyze_hessian(normal).degenerate);
  std::array<double,36> plane=normal; plane[4*6+4]=1e-8; plane[5*6+5]=1e-8; assert(analyze_hessian(plane).degenerate);
  std::array<double,36> corridor=normal; for(int i=2;i<6;i++)corridor[i*6+i]=1e-8; assert(analyze_hessian(corridor).degenerate);
  BudgetConfig bc;bc.min_points=100;bc.max_points=10000;bc.target_latency_ms=10; PointCloudBudgetController b(bc); auto n=b.update(10000,30,1); assert(n<10000); auto n2=b.update(10000,2,.1); assert(n2>=n);
  KeyframeBudget kb(100);kb.add({1,80,1,.1,1,0});kb.add({2,80,.1,1,2,1});auto e=kb.evictable(3);assert(e.size()==1&&e[0]==1);assert(kb.estimated_bytes()==80);
  assert(guard_constraint(.8,.1,.1).decision==ConstraintDecision::Accept);assert(guard_constraint(.8,.1,.1,1).decision==ConstraintDecision::Reject);
  assert(check_temporal(1,2,{0,1,2,3}).status==TemporalStatus::Covered);assert(check_temporal(1,2,{1,1}).status==TemporalStatus::Duplicate);
  BackpressureScheduler s(2);assert(s.submit(TaskKind::Odometry,1));assert(s.submit(TaskKind::Submap,2));assert(!s.submit(TaskKind::Optimization,3));TaskKind k;std::uint64_t id;assert(s.pop(k,id)&&id==1);assert(s.submit(TaskKind::Optimization,3));
  Diagnostics d(3);for(int i=0;i<5;i++)d.record({static_cast<std::uint64_t>(i),"frame",static_cast<double>(i),"ok"});assert(d.size()==3);assert(d.write_csv("robust_mapping_events.csv"));assert(d.write_json("robust_mapping_events.json"));
  auto replay=replay_faults(7,100,&d);assert(replay.injected==100&&replay.detected>0&&replay.rejected>0);
  std::cout<<"robust_mapping_tests PASS events="<<d.size()<<" max_queue="<<s.max_depth_seen()<<"\n";return 0;
}
