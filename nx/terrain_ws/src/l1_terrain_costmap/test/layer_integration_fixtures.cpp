#include "l1_terrain_costmap/terrain_veto_layer.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pluginlib/class_loader.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <iostream>
#include <thread>
#include <chrono>
#include <cstdlib>
using Msg=l1_terrain_interfaces::msg::TerrainContract;
void need(bool value,const char* what){if(!value){std::cerr<<"FAIL "<<what<<'\n';std::exit(1);}}
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 auto node=std::make_shared<nav2_util::LifecycleNode>("terrain_layer_integration");
 node->declare_parameter("terrain.topic",rclcpp::ParameterValue("/terrain/test_contract"));
 pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader("nav2_costmap_2d","nav2_costmap_2d::Layer");
 auto plugin=loader.createSharedInstance("l1_terrain_costmap::TerrainVetoLayer");
 nav2_costmap_2d::LayeredCostmap layers("terrain_odom",true,true);layers.resizeMap(8,8,.5,-2.,-2.);
 auto group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
 plugin->initialize(&layers,"terrain",nullptr,node,group);layers.addPlugin(plugin);
 need(!plugin->isClearable(),"clearing cannot erase terrain veto");
 auto pub=node->create_publisher<Msg>("/terrain/test_contract",rclcpp::QoS(1));pub->on_activate();
 auto spin=[&](double seconds){auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);while(std::chrono::steady_clock::now()<end){rclcpp::spin_some(node->get_node_base_interface());std::this_thread::sleep_for(std::chrono::milliseconds(5));}};
 auto* master=layers.getCostmap();
 auto apply=[&](){plugin->updateCosts(*master,0,0,master->getSizeInCellsX(),master->getSizeInCellsY());};
 auto fill=[&](uint8_t c){for(unsigned y=0;y<master->getSizeInCellsY();++y)for(unsigned x=0;x<master->getSizeInCellsX();++x)master->setCost(x,y,c);};
 auto message=[&](uint64_t epoch,bool verified,float cost){grid_map::GridMap g({"nav_cost"});g.setFrameId("terrain_odom");g.setGeometry(grid_map::Length(4,4),.5,grid_map::Position(0,0));g["nav_cost"].setConstant(cost);g.setTimestamp(node->now().nanoseconds());Msg m;m.grid=*grid_map::GridMapRosConverter::toMessage(g);m.header=m.grid.header;m.epoch=epoch;m.geometry_verified=verified;m.capabilities_verified=verified;m.source_healthy=verified;return m;};
 auto send=[&](const Msg& m){pub->publish(m);spin(.12);};
 spin(.4);fill(0);master->setCost(0,0,254);apply();need(master->getCost(1,1)==255&&master->getCost(0,0)==254&&!plugin->isCurrent(),"no data blocks and lethal preserved");
 send(message(0,false,0));fill(0);apply();need(master->getCost(1,1)==255&&!plugin->isCurrent(),"unverified free is rejected");
 send(message(0,true,100));fill(0);master->setCost(0,0,254);master->setCost(1,0,255);apply();need(master->getCost(2,2)==100&&master->getCost(0,0)==254&&master->getCost(1,0)==255&&plugin->isCurrent(),"validated cost raises but never clears");
 std::cout<<"PASS pluginlib loading and atomic verification contract\n";
 auto spatial=message(0,true,0);grid_map::GridMap asymmetric;grid_map::GridMapRosConverter::fromMessage(spatial.grid,asymmetric);
 asymmetric.atPosition("nav_cost",grid_map::Position(.75,-.75))=254;spatial.grid=*grid_map::GridMapRosConverter::toMessage(asymmetric);
 send(spatial);fill(0);apply();need(master->getCost(5,2)==254&&master->getCost(2,5)==0,"GridMap x/y orientation and matrix indexing preserved");
 spin(.55);fill(0);apply();need(master->getCost(2,2)==255&&!plugin->isCurrent(),"stale contract becomes unknown");
 auto wrong=message(0,true,0);wrong.header.frame_id=wrong.grid.header.frame_id="wrong_frame";send(wrong);fill(0);apply();need(master->getCost(2,2)==255&&!plugin->isCurrent(),"frame mismatch blocks");
 std::cout<<"PASS stale and wrong-frame veto\n";
 send(message(1,true,80));fill(0);apply();need(!plugin->isCurrent(),"epoch change requires explicit reset");plugin->reset();send(message(1,true,80));fill(0);apply();need(plugin->isCurrent()&&master->getCost(2,2)==80,"new packet after reset accepts epoch");
 send(message(0,true,0));fill(0);apply();need(!plugin->isCurrent()&&master->getCost(2,2)==255,"old epoch cannot clear constraints");
 std::cout<<"PASS epoch change and replay rejection\n";
 plugin->reset();send(message(1,true,200));layers.resizeMap(10,10,.25,-1.25,-1.25);master=layers.getCostmap();fill(0);apply();need(master->getCost(5,5)==200,"different resolution samples world position");
 master->updateOrigin(4,4);fill(0);apply();need(master->getCost(5,5)==255,"rolling outside map remains unknown");
 double minx=1e9,miny=1e9,maxx=-1e9,maxy=-1e9;plugin->updateBounds(0,0,0,&minx,&miny,&maxx,&maxy);need(minx<=4&&miny<=4&&maxx>=6.5&&maxy>=6.5,"full rolling bounds requested");
 std::cout<<"PASS resize, resolution, rolling origin and bounds\n";
 plugin.reset();pub.reset();node.reset();rclcpp::shutdown();std::cout<<"ALL 4 Nav2 integration groups passed; synthetic data only; no actuator\n";
}
