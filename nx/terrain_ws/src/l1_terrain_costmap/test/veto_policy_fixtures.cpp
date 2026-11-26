#include "l1_terrain_costmap/veto_policy.hpp"
#include <iostream>
#include <limits>
#include <cstdlib>
using namespace l1_terrain_costmap;
void need(bool value,const char* what){if(!value){std::cerr<<"FAIL "<<what<<'\n';std::exit(1);}}
int main(){
 for(int m=0;m<256;++m)for(int t=0;t<256;++t){auto r=mergeCost(m,t);if(m==254||t==254)need(r==254,"lethal preserved");if(m==255&&t!=254)need(r==255,"unknown cannot become free");if(m<253&&t==255)need(r==255,"unknown vetoes free");}
 need(mergeCost(253,255)==253&&mergeCost(252,100)==252&&mergeCost(0,0)==0,"inflation and greater costs preserved");
 std::cout<<"PASS exhaustive 65536 cost merge cases\n";
 for(float f:{-1.F,256.F,.5F,std::numeric_limits<float>::infinity(),std::numeric_limits<float>::quiet_NaN()})need(decodeCost(f)==255,"invalid cost unknown");
 for(int i=0;i<256;++i)need(decodeCost(float(i))==i,"all native Nav2 cost values explicit");
 std::cout<<"PASS native cost decoding; no OccupancyGrid conversion\n";
 ContractGate g(.5);need(!g.valid(1000000000,0),"no data");
 need(!g.accept(0,1000000000,true,false,true,0),"unverified blocked");
 need(g.accept(0,1000000000,true,true,true,0)&&g.valid(1100000000,.1),"fresh verified contract");
 need(!g.valid(1600000000,.6),"ROS time expiry");
 g.accept(0,1100000000,true,true,true,1);g.accept(0,1100000000,true,true,true,1.4);need(!g.valid(1100000000,1.6),"duplicate stamp cannot refresh paused clock");
 need(g.accept(0,1200000000,true,true,true,2)&&!g.valid(1000000000,2),"future timestamp blocked");
 std::cout<<"PASS freshness, wall watchdog, and future time\n";
 need(!g.accept(1,1300000000,true,true,true,3),"epoch change stops consumption");
 need(!g.accept(1,1400000000,true,true,true,3.1),"epoch change latched");
 g.reset();need(!g.valid(1400000000,3.1),"reset requires new packet");
 need(g.accept(1,1400000000,true,true,true,3.1)&&g.valid(1400000000,3.1),"explicit reset and new version accepted");
 need(!g.accept(0,1500000000,true,true,true,3.2)&&g.epoch()==1,"epoch rollback rejected");
 std::cout<<"PASS epoch correction handshake and rollback\n";
 need(!g.accept(1,1600000000,false,true,true,4),"wrong frame blocked");
 need(!g.accept(1,1600000000,true,true,false,4),"invalid grid blocked");
 need(!g.accept(1,1300000000,true,true,true,4),"input clock reverse blocked");
 std::cout<<"PASS invalid geometry, frame and reversed input\nALL 5 veto-policy fixture groups passed\n";
}
