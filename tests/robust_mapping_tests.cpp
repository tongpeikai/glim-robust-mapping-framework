#include <glim/robust_mapping/robust_mapping.hpp>
#include <iostream>
using namespace glim::robust;
static bool check(bool ok,const char* msg){if(!ok)std::cerr<<"FAIL: "<<msg<<"\n";return ok;}
int main(){
 std::array<double,36> h{};for(int i=0;i<6;i++)h[i*6+i]=i==5?1e-9:1.;if(!check(analyze_hessian(h).degenerate,"degenerate"))return 1;
 std::array<double,36> normal{};for(int i=0;i<6;i++)normal[i*6+i]=1.;if(!check(!analyze_hessian(normal).degenerate,"normal"))return 1;
 auto plane=normal;plane[28]=plane[35]=1e-8;if(!check(analyze_hessian(plane).degenerate,"plane"))return 1;
 auto corridor=normal;for(int i=2;i<6;i++)corridor[i*6+i]=1e-8;if(!check(analyze_hessian(corridor).degenerate,"corridor"))return 1;
 BudgetConfig bc;bc.min_points=100;bc.max_points=10000;bc.target_latency_ms=10;PointCloudBudgetController b(bc);auto n=b.update(10000,30,-1);if(!check(n<10000,"budget decrease"))return 1;auto n2=n;for(int i=0;i<20;i++)n2=b.update(10000,2,-1);if(!check(n2>n,"budget recovery"))return 1;if(!check(b.update(1,2,-1)==1,"budget cap"))return 1;
 KeyframeBudget kb(100);kb.add({1,80,1,.1,1,0});kb.add({2,80,.1,1,2,1});auto e=kb.evictable(3);if(!check(e.size()==1&&e[0]==1&&kb.estimated_bytes()==80,"keyframe protection"))return 1;
 if(!check(guard_constraint(.8,.1,.1).decision==ConstraintDecision::Accept&&guard_constraint(.8,.1,.1,1).decision==ConstraintDecision::Reject,"constraint"))return 1;
 if(!check(check_temporal(1,2,{0,1,2,3}).status==TemporalStatus::Covered&&check_temporal(1,2,{1,1}).status==TemporalStatus::Duplicate,"temporal"))return 1;
 BackpressureScheduler s(2);if(!check(s.submit(TaskKind::Odometry,1)&&s.submit(TaskKind::Submap,2)&&!s.submit(TaskKind::Optimization,3),"backpressure"))return 1;TaskKind k;std::uint64_t id;if(!check(s.pop(k,id)&&id==1&&s.submit(TaskKind::Optimization,3),"fifo"))return 1;
 Diagnostics d(3);for(int i=0;i<5;i++)d.record({(std::uint64_t)i,"frame",(double)i,"ok"});if(!check(d.size()==3&&d.write_csv("robust_mapping_events.csv")&&d.write_json("robust_mapping_events.json"),"diagnostics"))return 1;
 auto replay=replay_faults(7,100,&d);if(!check(replay.injected==100&&replay.detected>0&&replay.rejected>0,"replay"))return 1;
 std::cout<<"robust_mapping_tests PASS events="<<d.size()<<" max_queue="<<s.max_depth_seen()<<"\n";return 0;
}
