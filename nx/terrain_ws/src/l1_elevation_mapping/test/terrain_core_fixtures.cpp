#include "l1_elevation_mapping/terrain_core.hpp"
#include <cstdlib>
#include <iostream>
#include <string>

namespace {
void require(bool ok, const std::string& message) {
  if (!ok) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
std::vector<l1_terrain::Point> plane(double slope=0.0, bool hole=false) {
  std::vector<l1_terrain::Point> ps;
  for (int x=-10;x<=10;++x) for (int y=-10;y<=10;++y) {
    if (hole && std::abs(x)<=1 && std::abs(y)<=1) continue;
    const double px=(x+0.5)*0.05, py=(y+0.5)*0.05;
    ps.push_back({px,py,slope*px});
  }
  return ps;
}
}
int main() {
  using l1_terrain::Core;
  {
    Core c;
    require(c.integrate(plane(),1.0,0,0),"plane accepted"); c.analyze();
    const auto& p=c.cells().at(c.key(.025,.025));
    require(!p.ambiguous && std::abs(p.surface)<1e-12,"plane height");
    require(std::abs(p.slope)<1e-10 && p.roughness<1e-10,"plane slope/roughness");
    require(p.variance>=c.config().variance_floor,"uncalibrated variance floor");
    std::cout<<"PASS plane height/slope/roughness\n";
  }
  {
    Core c; c.integrate(plane(.2),1.0,0,0); c.analyze();
    const auto& p=c.cells().at(c.key(.025,.025));
    require(std::abs(p.slope-std::atan(.2))<1e-10,"known slope");
    require(p.roughness<1e-10,"known slope residual");
    std::cout<<"PASS 11.3099 degree slope\n";
  }
  {
    Core c;auto ps=plane(); for(auto& p:ps)if(p.x>.1)p.z=.2;
    c.integrate(ps,1.0,0,0);c.analyze();
    const auto& edge=c.cells().at(c.key(.075,.025));
    require(edge.step>.19,"20cm discontinuity visible");
    require(edge.roughness>.01,"edge cannot be an ideal plane");
    std::cout<<"PASS step edge remains a discontinuity\n";
  }
  {
    Core c; auto ps=plane(); ps.push_back({.025,.025,.8});
    c.integrate(ps,1.0,0,0);
    const auto& conflict=c.cells().at(c.key(.025,.025));
    require(conflict.ambiguous && conflict.height_span>.79,"table/bar and floor ambiguous");
    c.integrate(plane(),1.1,0,0);
    require(c.cells().at(c.key(.025,.025)).ambiguous,"one new scan cannot clear conflict");
    std::cout<<"PASS two surfaces rejected and conflict sticky\n";
  }
  {
    Core c;c.integrate(plane(),1.0,0,0);
    auto ps=plane();for(auto& p:ps)p.z=.3;
    c.integrate(ps,1.1,0,0);
    const auto& conflict=c.cells().at(c.key(.025,.025));
    require(conflict.ambiguous && std::abs(conflict.surface)<1e-10,"new box top cannot raise old surface");
    std::cout<<"PASS temporal surface jump rejected\n";
  }
  {
    Core c;c.integrate(plane(0,true),1.0,0,0);
    require(c.cells().count(c.key(.025,.025))==0,"unobserved hole remains absent");
    Core sparse;sparse.integrate({{.025,.025,0}},1.0,0,0);sparse.analyze();
    require(std::isnan(sparse.cells().begin()->second.step),"isolated cell has no known neighborhood discontinuity");
    c.expire(3.1);require(c.cells().empty(),"expired surface becomes unknown");
    c.integrate(plane(),3.2,0,0);require(!c.cells().empty(),"fresh observation can rebuild");
    require(!c.integrate(plane(),3.0,0,0),"time reversal rejected");
    std::cout<<"PASS hole unknown, expiry, new evidence and time reversal\n";
  }
  {
    Core c;c.integrate(plane(),1.0,0,0);
    c.recenter(20,0);require(c.cells().empty(),"rolling removes all old metadata");
    const auto center=c.center();require(std::abs(center[0]-20)<1e-9,"rolling center snapped");
    std::vector<l1_terrain::Point> ps;
    for(int x=-110;x<=110;++x)for(int y=-110;y<=110;++y)
      ps.push_back({20+(x+.5)*.05,(y+.5)*.05,0});
    c.integrate(ps,1.1,20,0);
    require(c.cells().size()<=40000,"bounded 200x200 map");
    std::cout<<"PASS rolling metadata and 40000-cell bound\n";
  }
  std::cout<<"ALL 7 synthetic fixture groups passed; no real-sensor accuracy claim\n";
}
