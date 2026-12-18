#include <glim/robust_mapping/robust_mapping.hpp>
#include <chrono>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <vector>
using namespace glim::robust;
int main(){
  std::array<double,36> normal{}, plane{}, corridor{}, sparse{}; for(int i=0;i<6;i++){normal[i*6+i]=1.;plane[i*6+i]=1.;corridor[i*6+i]=1.;sparse[i*6+i]=1e-10;} plane[4*6+4]=plane[5*6+5]=1e-8; for(int i=2;i<6;i++)corridor[i*6+i]=1e-8;
  auto normal_r=analyze_hessian(normal), plane_r=analyze_hessian(plane), corridor_r=analyze_hessian(corridor), sparse_r=analyze_hessian(sparse);
  BudgetConfig c; c.min_points=200; c.max_points=12000; c.target_latency_ms=10; c.ewma_alpha=.2;
  PointCloudBudgetController adaptive(c); std::size_t fixed_points=0, adaptive_points=0; double fixed_latency=0, adaptive_latency=0;
  std::vector<double> load={6,8,12,18,14,9,7,16,20,8,6,11,15,21,7,6,10,13,17,8};
  std::vector<double> fixed_samples, adaptive_samples; auto begin=std::chrono::steady_clock::now();
  for(double l:load){fixed_points+=10000;fixed_latency+=l;}
  double fixed_overhead=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
  begin=std::chrono::steady_clock::now();
  for(double l:load){auto n=adaptive.update(10000,l,.2);adaptive_points+=n;auto scaled=l*(static_cast<double>(n)/10000.0);adaptive_latency+=scaled;fixed_samples.push_back(l);adaptive_samples.push_back(scaled);}
  auto percentile=[](std::vector<double> v,double q){std::sort(v.begin(),v.end());return v[static_cast<std::size_t>(q*(v.size()-1))];};
  double adaptive_overhead=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
  std::ofstream out("robust_mapping_benchmark.csv");out<<"metric,baseline_fixed,adaptive\n";out<<"mean_points,"<<fixed_points/load.size()<<","<<adaptive_points/load.size()<<"\n";out<<"mean_model_latency_ms,"<<fixed_latency/load.size()<<","<<adaptive_latency/load.size()<<"\n";out<<"p50_model_latency_ms,"<<percentile(fixed_samples,.50)<<","<<percentile(adaptive_samples,.50)<<"\n";out<<"p95_model_latency_ms,"<<percentile(fixed_samples,.95)<<","<<percentile(adaptive_samples,.95)<<"\n";out<<"controller_overhead_us,0,"<<adaptive_overhead<<"\n";out<<"fault_injected,0,"<<replay_faults(7,100).injected<<"\n";out<<"fault_detected,0,"<<replay_faults(7,100).detected<<"\n";out<<"geometry_normal_degenerate,0,"<<normal_r.degenerate<<"\n";out<<"geometry_plane_degenerate,1,"<<plane_r.degenerate<<"\n";out<<"geometry_corridor_degenerate,1,"<<corridor_r.degenerate<<"\n";out<<"geometry_sparse_degenerate,1,"<<sparse_r.degenerate<<"\n";
  std::cout<<"benchmark.csv mean_points="<<adaptive_points/load.size()<<" mean_latency_ms="<<adaptive_latency/load.size()<<" p50=["<<percentile(fixed_samples,.50)<<","<<percentile(adaptive_samples,.50)<<"] p95=["<<percentile(fixed_samples,.95)<<","<<percentile(adaptive_samples,.95)<<"] overhead_us="<<adaptive_overhead<<" fixed_loop_us="<<fixed_overhead<<" geometry=["<<normal_r.degenerate<<","<<plane_r.degenerate<<","<<corridor_r.degenerate<<","<<sparse_r.degenerate<<"]\n";
}
