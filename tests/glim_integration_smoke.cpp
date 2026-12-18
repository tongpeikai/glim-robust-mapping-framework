#include <glim/glim.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
static bool check(bool ok,const char* msg){if(!ok)std::cerr<<"FAIL: "<<msg<<"\n";return ok;}
int main(int argc,char**argv){if(!check(argc>1,"config argument"))return 1;glim::GlobalConfig::instance(argv[1],true);glim::CloudPreprocessorParams p;p.use_random_grid_downsampling=false;p.downsample_resolution=.01;p.distance_near_thresh=0.;p.distance_far_thresh=100.;p.enable_outlier_removal=false;p.enable_cropbox_filter=false;p.k_correspondences=2;p.num_threads=1;
 auto make_raw=[](){auto r=std::make_shared<glim::RawPoints>();r->stamp=1.;for(int i=0;i<1600;i++){r->points.emplace_back(Eigen::Vector4d((i%40)*.2,(i/40)*.2,1.,1.));r->times.push_back(.0001*i);}return r;};
 auto raw=make_raw();p.enable_adaptive_budget=false;glim::CloudPreprocessor baseline(p);auto t0=std::chrono::steady_clock::now();auto a=baseline.preprocess(raw);double off=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();p.enable_adaptive_budget=true;glim::CloudPreprocessor adaptive(p);t0=std::chrono::steady_clock::now();auto b=adaptive.preprocess(raw);double on=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();if(!check(a&&b&&a->size()>0&&b->size()>0,"preprocess output"))return 1;std::ofstream csv("real_preprocess_timing.csv");csv<<"mode,elapsed_ms,points\nfixed,"<<off<<","<<a->size()<<"\nadaptive,"<<on<<","<<b->size()<<"\n";if(!check(csv.good(),"timing csv"))return 1;std::cout<<"glim_integration_smoke PASS fixed_ms="<<off<<" adaptive_ms="<<on<<" fixed_points="<<a->size()<<" adaptive_points="<<b->size()<<" diagnostics="<<glim::robust::runtime_diagnostics().size()<<"\n";return 0;}
