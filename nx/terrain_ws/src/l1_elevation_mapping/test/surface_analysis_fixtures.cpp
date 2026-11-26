#include "l1_elevation_mapping/surface_analysis.hpp"
#include <iostream>
#include <cstdlib>
using namespace l1_terrain;
void require(bool ok,const char* why){if(!ok){std::cerr<<"FAIL "<<why<<'\n';std::exit(1);}}
std::vector<Point> floor_points(double slope=0){
 std::vector<Point> p;for(int x=-35;x<=35;++x)for(int y=-35;y<=35;++y){
  double px=(x+.5)*.05,py=(y+.5)*.05;p.push_back({px,py,-.4+slope*px});
 }return p;
}
void observe(SurfaceAnalysis& s,const std::vector<Point>& p){for(int i=0;i<3;++i)require(s.integrate(p,1.+i*.1,{0,0,0}),"monotonic scan accepted");s.analyze();}
int main(){
 {SurfaceAnalysis s;observe(s,floor_points());require(s.seedOk()&&s.groundCells()>4000,"connected floor candidate");require(s.cells().at(s.key(.2,.2)).ground,"flat interior");std::cout<<"PASS local supported floor\n";}
 {SurfaceAnalysis s;observe(s,floor_points(.2));require(s.seedOk(),"ramp seeded");auto& c=s.cells().at(s.key(.2,.2));require(c.ground&&std::abs(c.slope-std::atan(.2))<1e-9,"known ramp preserved");std::cout<<"PASS known ramp\n";}
 {auto p=floor_points();for(auto& v:p)if(v.x>.4&&v.x<.9&&std::abs(v.y)<.3)v.z+=.5;SurfaceAnalysis s;observe(s,p);require(s.seedOk(),"floor outside box");require(!s.cells().at(s.key(.65,.05)).ground,"box top excluded");require(s.cells().at(s.key(.425,.025)).edge,"observed height boundary retained");std::cout<<"PASS raised box excluded and edge marked\n";}
 {auto p=floor_points();for(int x=-6;x<=6;++x)for(int y=-6;y<=6;++y)p.push_back({(x+.5)*.05,(y+.5)*.05,.4});SurfaceAnalysis s;observe(s,p);const auto& c=s.cells().at(s.key(.025,.025));require(c.ground&&c.overhead&&c.reason==2,"floor and tabletop separated");require(std::abs(c.lower+.4)<1e-9&&std::abs(c.above_min-.8)<1e-9,"lower plane not raised by top");std::cout<<"PASS floor plus tabletop\n";}
 {auto p=floor_points();for(int x=-20;x<=20;++x)p.push_back({(x+.5)*.05,.025,-.2});SurfaceAnalysis s;observe(s,p);const auto& c=s.cells().at(s.key(.2,.025));require(c.ground&&c.overhead&&c.above_min>.19,"suspended bar spatial evidence");s.integrate(floor_points(),1.4,{0,0,0});s.analyze();require(s.cells().at(s.key(.2,.025)).overhead,"no blind clearing from floor-only scan");s.integrate(floor_points(),2.1,{0,0,0});s.integrate(floor_points(),3.3,{0,0,0});s.analyze();require(std::isnan(s.cells().at(s.key(.2,.025)).above_min),"expired overhead becomes unknown, not infinite free clearance");std::cout<<"PASS suspended bar, conservative persistence and unknown expiry\n";}
 {auto p=floor_points();p.erase(std::remove_if(p.begin(),p.end(),[](Point v){return std::abs(v.x)<.2&&std::abs(v.y)<.2;}),p.end());SurfaceAnalysis s;observe(s,p);require(s.cells().count(s.key(.025,.025))==0,"hole never interpolated");std::cout<<"PASS missing return stays unknown\n";}
 {auto p=floor_points();for(auto& v:p)v.z=.8;SurfaceAnalysis s;observe(s,p);require(!s.seedOk()&&s.groundCells()==0,"top-only overhead cannot seed floor");std::cout<<"PASS overhead-only no ground\n";}
 {auto p=floor_points();p.erase(std::remove_if(p.begin(),p.end(),[](Point v){return v.x<0||v.y<0;}),p.end());SurfaceAnalysis s;observe(s,p);require(!s.seedOk(),"one quadrant insufficient");std::cout<<"PASS seed coverage gate\n";}
 {SurfaceAnalysis s;auto p=floor_points();s.integrate(p,1.,{0,0,0});s.analyze();require(!s.seedOk(),"one scan insufficient");require(!s.integrate(p,.9,{0,0,0}),"time reversal rejected");std::cout<<"PASS time and independent scan support\n";}
 {SurfaceAnalysis s;auto p=floor_points();observe(s,p);for(auto& v:p)v.z+=.2;s.integrate(p,1.3,{0,0,0});s.analyze();require(!s.seedOk()&&s.cells().at(s.key(.2,.2)).conflict,"temporal jump not new ground");s.expire(3.4);s.analyze();require(s.cells().empty()&&!s.seedOk(),"stale to unknown");std::cout<<"PASS temporal conflict and expiry\n";}
 {SurfaceAnalysis s;observe(s,floor_points());s.integrate({{20.025,.025,-.4}},1.3,{20,0,0});s.analyze();require(s.cells().size()==1&&!s.seedOk(),"rolling clears old ground metadata");std::cout<<"PASS rolling boundary\n";}
 {auto p=floor_points();p.erase(std::remove_if(p.begin(),p.end(),[](Point v){double r=std::hypot(v.x,v.y);return !((r>.6&&r<.85)||(r>1.05&&r<1.3));}),p.end());for(auto& v:p)if(std::hypot(v.x,v.y)>1.)v.z=-.7;SurfaceAnalysis s;observe(s,p);require(!s.seedOk(),"comparable disconnected rings ambiguous");std::cout<<"PASS competing seed regions rejected\n";}
 std::cout<<"ALL 12 surface-analysis fixture groups passed; diagnostic geometry only\n";
 return 0;
}
