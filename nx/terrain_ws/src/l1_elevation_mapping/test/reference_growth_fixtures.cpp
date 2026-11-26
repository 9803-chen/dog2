#include "l1_elevation_mapping/surface_analysis.hpp"
#include <iostream>
#include <cstdlib>
using namespace l1_terrain;
void check(bool ok,const char* why){if(!ok){std::cerr<<"FAIL "<<why<<'\n';std::exit(1);}}
std::vector<Point> floorPoints(double slope=0,double height=-.4){std::vector<Point> p;for(int x=-35;x<=35;++x)for(int y=-35;y<=35;++y)p.push_back({(x+.5)*.05,(y+.5)*.05,height+slope*(x+.5)*.05});return p;}
void seed(SurfaceAnalysis& s,double slope=0,double height=-.4){double norm=std::hypot(slope,1.);s.requireReference(true);check(s.setReference({{.025,.025,height+slope*.025},{-slope/norm,0,1/norm},{0,0,0},-height/norm,.3}),"valid reference");}
void observe(SurfaceAnalysis& s,const std::vector<Point>& p){for(int i=0;i<3;++i)check(s.integrate(p,1.+i*.1,{0,0,0}),"scan accepted");s.analyze();}
int main(){
 {SurfaceAnalysis s;s.requireReference(true);observe(s,floorPoints());check(!s.seedOk()&&s.groundCells()==0,"reference required, no heuristic fallback");std::cout<<"PASS missing reference\n";}
 {SurfaceAnalysis s;seed(s);observe(s,floorPoints());check(s.seedOk()&&s.groundCells()>4000&&s.cells().at(s.key(1.4,.1)).ground,"supported expansion beyond seed patch");std::cout<<"PASS connected expansion\n";}
 {SurfaceAnalysis s;seed(s,.2);observe(s,floorPoints(.2));const auto k=s.key(1.4,.1);check(s.seedOk()&&s.cells().at(k).ground,"ramp grows");check(std::abs(s.cells().at(k).lower+.4-.2*s.position(k)[0])<1e-9,"ramp height not flattened");std::cout<<"PASS unflattened ramp\n";}
 {SurfaceAnalysis s;seed(s,0,.3);observe(s,floorPoints(0,.3));check(s.seedOk(),"confirmed floor can be above base origin");std::cout<<"PASS no base-height assumption\n";}
 {SurfaceAnalysis s;seed(s);auto p=floorPoints();p.erase(std::remove_if(p.begin(),p.end(),[](Point v){return v.x>.4&&v.x<.6;}),p.end());observe(s,p);check(s.seedOk()&&!s.cells().at(s.key(1.,0)).ground,"cannot cross unknown strip");check(!s.cells().count(s.key(.5,0)),"no interpolated unknown cells");std::cout<<"PASS unknown gap\n";}
 {SurfaceAnalysis s;seed(s);auto p=floorPoints();for(auto& v:p)if(v.x>.4)v.z+=.1;observe(s,p);check(s.seedOk()&&!s.cells().at(s.key(1.,0)).ground,"cannot climb observed step");std::cout<<"PASS step boundary\n";}
 {SurfaceAnalysis s;seed(s);auto p=floorPoints();for(int x=-4;x<5;++x)for(int y=-4;y<5;++y)p.push_back({(x+.5)*.05,(y+.5)*.05,.4});observe(s,p);auto c=s.cells().at(s.key(.025,.025));check(c.ground&&c.overhead&&std::abs(c.above_min-.8)<1e-9,"floor and overhang coexist");std::cout<<"PASS retained overhang\n";}
 {SurfaceAnalysis s;seed(s);auto p=floorPoints();for(auto& v:p)if(std::abs(v.x)<.15&&std::abs(v.y)<.15)v.z+=.03;observe(s,p);check(!s.cells().at(s.key(.025,.025)).ground,"raised anchor neighborhood is not ground on reference plane");std::cout<<"PASS mismatched seed surface\n";}
 {SurfaceAnalysis s;seed(s);observe(s,floorPoints());s.clearReference();s.analyze();check(!s.seedOk()&&s.groundCells()==0,"revocation immediately removes ground");check(s.referenceRequired(),"no fallback after revocation");std::cout<<"PASS reference revocation\n";}
 {SurfaceAnalysis s;seed(s);observe(s,floorPoints());s.integrate(floorPoints(),1.3,{.021,0,0});s.analyze();check(!s.referenceActive()&&!s.seedOk(),"motion invalidates static seed");std::cout<<"PASS stationary contract\n";}
 {SurfaceAnalysis s;seed(s);observe(s,floorPoints());s.expire(3.3);s.analyze();check(s.cells().empty()&&s.groundCells()==0,"expired surface becomes unknown");std::cout<<"PASS aging\n";}
 {SurfaceAnalysis s;seed(s);check(!s.setReference({{0,0,0},{0,0,2},{0,0,0},0,.3}),"invalid normal rejected");s.analyze();check(!s.seedOk(),"invalid reference clears old one");std::cout<<"PASS invalid seed\n";}
 {SurfaceAnalysis s;seed(s);auto floor=floorPoints(),ceiling=floorPoints(0,2.6);for(int i=0;i<10;++i){check(s.integrate(i%2?ceiling:floor,1.+i*.1,{0,0,0}),"alternating layer scan");s.analyze();}const auto& c=s.cells().at(s.key(.025,.025));check(s.seedOk()&&c.ground&&!c.conflict&&std::abs(c.lower+.4)<1e-9&&c.overhead,"alternating ceiling must not poison floor");std::cout<<"PASS independent temporal height layers\n";}
 {SurfaceAnalysis s;seed(s);auto floor=floorPoints(),ceiling=floorPoints(0,2.6);observe(s,floor);for(int i=0;i<22;++i)s.integrate(ceiling,1.3+i*.1,{0,0,0});s.analyze();check(!s.seedOk()&&s.groundCells()==0,"ceiling cannot refresh expired floor");std::cout<<"PASS independent floor expiry\n";}
 std::cout<<"ALL 14 reference-growth groups passed; no traversability authority\n";
}
