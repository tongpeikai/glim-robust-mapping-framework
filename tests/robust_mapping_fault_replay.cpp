#include <glim/robust_mapping/robust_mapping.hpp>
#include <cstdlib>
#include <iostream>
using namespace glim::robust;
int main(int argc,char**argv){std::uint32_t seed=argc>1?static_cast<std::uint32_t>(std::strtoul(argv[1],nullptr,10)):7;std::size_t frames=argc>2?static_cast<std::size_t>(std::strtoull(argv[2],nullptr,10)):100;Diagnostics d(4096);auto r=replay_faults(seed,frames,&d);d.write_csv("fault_replay.csv");d.write_json("fault_replay.json");std::cout<<"seed="<<seed<<" frames="<<frames<<" injected="<<r.injected<<" detected="<<r.detected<<" rejected="<<r.rejected<<"\n";return r.detected==0;}
