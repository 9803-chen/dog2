#pragma once
#include "veto_policy.hpp"
#include <nav2_costmap_2d/layer.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <l1_terrain_interfaces/msg/terrain_contract.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>
namespace l1_terrain_costmap {
class TerrainVetoLayer:public nav2_costmap_2d::Layer {
 public:
 void onInitialize()override;
 void updateBounds(double,double,double,double*,double*,double*,double*)override;
 void updateCosts(nav2_costmap_2d::Costmap2D&,int,int,int,int)override;
 void reset()override;
 bool isClearable()override{return false;}
 void matchSize()override{current_=false;}
 private:
 void receive(l1_terrain_interfaces::msg::TerrainContract::ConstSharedPtr);
 static double wallNow();
 std::mutex mutex_;ContractGate gate_;grid_map::GridMap map_;
 rclcpp::Subscription<l1_terrain_interfaces::msg::TerrainContract>::SharedPtr sub_;
 rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_;
};
}
