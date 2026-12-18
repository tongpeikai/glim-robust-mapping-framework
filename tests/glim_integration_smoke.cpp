#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/robust_mapping/robust_mapping.hpp>
#include <glim/util/config.hpp>
#include <cassert>
#include <iostream>
int main(int argc,char**argv){
  assert(argc>1); glim::GlobalConfig::instance(argv[1],true);
  glim::CloudPreprocessorParams p; p.use_random_grid_downsampling=false; p.downsample_resolution=.01; p.distance_near_thresh=.0; p.distance_far_thresh=100.; p.enable_outlier_removal=false; p.enable_cropbox_filter=false; p.k_correspondences=2; p.num_threads=1; p.enable_adaptive_budget=false;
  glim::CloudPreprocessor pre(p); auto raw=std::make_shared<glim::RawPoints>(); raw->stamp=1.; for(int i=0;i<160;i++){double x=(i%16)*.2,y=(i/16)*.2;raw->points.emplace_back(Eigen::Vector4d(x,y,1.,1.));raw->times.push_back(.001*i);} auto frame=pre.preprocess(raw); assert(frame&&frame->size()>0); assert(glim::robust::runtime_diagnostics().size()>0); std::cout<<"glim_integration_smoke PASS points="<<frame->size()<<" diagnostics="<<glim::robust::runtime_diagnostics().size()<<"\n";
}
