#include "l1_terrain_costmap/terrain_veto_layer.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <sstream>
namespace l1_terrain_costmap {
double TerrainVetoLayer::wallNow(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
void TerrainVetoLayer::onInitialize(){
 auto matches=[](const char* key,const char* value){auto p=std::getenv(key);return p&&std::string(p)==value;};
 if(!matches("ROS_DOMAIN_ID","102")||!matches("ROS_LOCALHOST_ONLY","1")||!matches("RMW_IMPLEMENTATION","rmw_fastrtps_cpp"))throw std::runtime_error("Terrain layer requires isolated domain102/localhost/FastDDS");
 auto node=node_.lock();if(!node)throw std::runtime_error("Missing parent lifecycle node");
 clock_=node->get_clock();logger_=node->get_logger();
 declareParameter("enabled",rclcpp::ParameterValue(true));declareParameter("max_age_seconds",rclcpp::ParameterValue(.5));
 declareParameter("topic",rclcpp::ParameterValue(std::string("/terrain/nav_contract")));
 double max_age;std::string topic;node->get_parameter(name_+".enabled",enabled_);node->get_parameter(name_+".max_age_seconds",max_age);node->get_parameter(name_+".topic",topic);
 gate_=ContractGate(max_age);current_=false;
 rclcpp::SubscriptionOptions opts;opts.callback_group=callback_group_;
 sub_=node->create_subscription<l1_terrain_interfaces::msg::TerrainContract>(topic,rclcpp::QoS(1).reliable(),std::bind(&TerrainVetoLayer::receive,this,std::placeholders::_1),opts);
 status_=node->create_publisher<std_msgs::msg::String>("/terrain/nav_layer_status",1);status_->on_activate();
 RCLCPP_WARN(logger_,"Staged terrain veto: unverified data remains unknown; configure allow_unknown=false and place layer last");
}
void TerrainVetoLayer::receive(l1_terrain_interfaces::msg::TerrainContract::ConstSharedPtr msg){
 std::lock_guard<std::mutex> lock(mutex_);
 const auto ns=[](const builtin_interfaces::msg::Time& t){return int64_t(t.sec)*1000000000LL+t.nanosec;};
 const bool frame=msg->header.frame_id==layered_costmap_->getGlobalFrameID()&&msg->grid.header.frame_id==msg->header.frame_id&&ns(msg->header.stamp)==ns(msg->grid.header.stamp);
 const bool verified=msg->geometry_verified&&msg->capabilities_verified&&msg->source_healthy;
 bool parsed=false;grid_map::GridMap candidate;
 try{
  // Do not allocate an unbounded incoming multi-layer map.
  const auto& info=msg->grid.info;const auto& q=info.pose.orientation;
  const bool geometry=std::isfinite(info.resolution)&&info.resolution>0&&std::isfinite(info.length_x)&&info.length_x>0&&std::isfinite(info.length_y)&&info.length_y>0&&std::isfinite(info.pose.position.x)&&std::isfinite(info.pose.position.y)&&std::abs(q.x)<1e-6&&std::abs(q.y)<1e-6&&std::abs(q.z)<1e-6&&std::abs(q.w-1.)<1e-6;
  if(geometry&&msg->header.stamp.sec>=0&&msg->header.stamp.nanosec<1000000000U&&msg->grid.layers.size()==1&&msg->grid.layers[0]=="nav_cost"&&msg->grid.data.size()==1&&msg->grid.data[0].data.size()<=1000000)
   parsed=grid_map::GridMapRosConverter::fromMessage(msg->grid,candidate)&&candidate.exists("nav_cost")&&candidate.getResolution()>0&&std::isfinite(candidate.getResolution());
 }catch(const std::exception&){parsed=false;}
 if(gate_.accept(msg->epoch,ns(msg->header.stamp),frame,verified,parsed,wallNow()))map_=std::move(candidate);
 current_=false;
}
void TerrainVetoLayer::updateBounds(double,double,double,double* minx,double* miny,double* maxx,double* maxy){
 if(!enabled_)return;
 auto master=layered_costmap_->getCostmap();
 *minx=std::min(*minx,master->getOriginX());*miny=std::min(*miny,master->getOriginY());
 *maxx=std::max(*maxx,master->getOriginX()+master->getSizeInCellsX()*master->getResolution());
 *maxy=std::max(*maxy,master->getOriginY()+master->getSizeInCellsY()*master->getResolution());
}
void TerrainVetoLayer::updateCosts(nav2_costmap_2d::Costmap2D& master,int min_i,int min_j,int max_i,int max_j){
 if(!enabled_)return;
 std::lock_guard<std::mutex> lock(mutex_);current_=gate_.valid(clock_->now().nanoseconds(),wallNow());
 min_i=std::max(0,min_i);min_j=std::max(0,min_j);max_i=std::min(max_i,int(master.getSizeInCellsX()));max_j=std::min(max_j,int(master.getSizeInCellsY()));
 for(int y=min_j;y<max_j;++y)for(int x=min_i;x<max_i;++x){
  uint8_t incoming=unknown;
  if(current_){double wx,wy;master.mapToWorld(x,y,wx,wy);grid_map::Index index;if(map_.getIndex(grid_map::Position(wx,wy),index))incoming=decodeCost(map_.at("nav_cost",index));}
  master.setCost(x,y,mergeCost(master.getCost(x,y),incoming));
 }
 std::ostringstream s;s<<"{\"current\":"<<(current_?"true":"false")<<",\"epoch\":"<<gate_.epoch()<<",\"reason\":\""<<gate_.reason()<<"\",\"actuator_connected\":false,\"veto_only\":true}";
 std_msgs::msg::String msg;msg.data=s.str();status_->publish(msg);
}
void TerrainVetoLayer::reset(){std::lock_guard<std::mutex> lock(mutex_);gate_.reset();map_=grid_map::GridMap();current_=false;}
}
PLUGINLIB_EXPORT_CLASS(l1_terrain_costmap::TerrainVetoLayer,nav2_costmap_2d::Layer)
