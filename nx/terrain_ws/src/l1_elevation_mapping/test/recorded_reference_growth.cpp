#include "l1_elevation_mapping/surface_analysis.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cstdint>
using namespace l1_terrain;
int main(int argc,char** argv){
 if(argc!=5)return 2;std::ifstream input(argv[1],std::ios::binary),seedfile(argv[2]);std::ofstream stats(argv[3]),map(argv[4]);
 ReferenceSeed seed;int64_t click_ns;for(double& x:seed.center)seedfile>>x;for(double& x:seed.normal)seedfile>>x;for(double& x:seed.base)seedfile>>x;seedfile>>seed.d>>seed.radius>>click_ns;
 if(!seedfile||!input||!stats||!map)return 3;
 SurfaceAnalysis s;s.requireReference(true);int64_t origin=0,ns=0;unsigned best=0,best_supported=0,frames=0;bool seeded=false;
 stats<<"observation_ns,cells,supported_cells,eligible_seeds,seed_cells,seed_ready,ground_cells,ground_outside_seed_radius,overhead_cells\n";
 std::map<Key,SurfaceCell> best_map;
 while(input.read(reinterpret_cast<char*>(&ns),8)){
  std::array<double,3> pose;uint32_t count;input.read(reinterpret_cast<char*>(pose.data()),24);input.read(reinterpret_cast<char*>(&count),4);if(count>120000)return 4;
  std::vector<Point> points;points.reserve(count);for(uint32_t i=0;i<count;++i){float xyz[3];input.read(reinterpret_cast<char*>(xyz),12);points.push_back({xyz[0],xyz[1],xyz[2]});}if(!input)return 5;
  if(!origin)origin=ns;
  if(!seeded&&ns>=click_ns){if(!s.setReference(seed))return 6;seeded=true;}
  if(!s.integrate(points,(ns-origin)*1e-9+1,pose))return 7;s.analyze();++frames;unsigned outside=0,overhead=0;
  for(const auto& e:s.cells())if(e.second.ground){const auto xy=s.position(e.first);if(std::hypot(xy[0]-seed.center[0],xy[1]-seed.center[1])>seed.radius)++outside;if(e.second.overhead)++overhead;}
  stats<<ns<<','<<s.cells().size()<<','<<s.supportedCells()<<','<<s.seedEligibleCells()<<','<<s.seedCells()<<','<<s.seedOk()<<','<<s.groundCells()<<','<<outside<<','<<overhead<<'\n';
  if(s.groundCells()>best || (s.groundCells()==best&&s.supportedCells()>best_supported)){best=s.groundCells();best_supported=s.supportedCells();best_map=s.cells();}
 }
 map<<"x_m,y_m,lower_m,scans,conflict,slope_rad,roughness_m,ground_candidate,overhead,above_min_m,traversability\n"<<std::setprecision(10);
 for(const auto& e:best_map){const auto xy=s.position(e.first);const auto& c=e.second;map<<xy[0]<<','<<xy[1]<<','<<c.lower<<','<<c.scans<<','<<c.conflict<<','<<c.slope<<','<<c.roughness<<','<<c.ground<<','<<c.overhead<<','<<c.above_min<<",nan\n";}
 std::cout<<"frames="<<frames<<" best_ground_cells="<<best<<'\n';return frames?0:8;
}
