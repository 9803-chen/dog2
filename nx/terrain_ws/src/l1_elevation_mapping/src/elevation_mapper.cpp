#include "l1_elevation_mapping/terrain_core.hpp"
#include "l1_elevation_mapping/surface_analysis.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <l1_terrain_interfaces/msg/surface_seed.hpp>
#include <chrono>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
namespace fs = std::filesystem;
using Steady = std::chrono::steady_clock;

class ElevationMapper final : public rclcpp::Node {
 public:
  ElevationMapper() : Node("elevation_mapper"), core_(readConfig()), surfaces_(surfaceConfig()) {
    frame_ = declare_parameter<std::string>("frame_id", "terrain_odom");
    reference_session_=declare_parameter<std::string>("reference_session_id", "");
    require_reference_=declare_parameter<bool>("require_reference_seed",false);
    if(require_reference_&&reference_session_.empty())throw std::invalid_argument("Reference mode needs current session ID");
    surfaces_.requireReference(require_reference_);
    seed_sub_=create_subscription<l1_terrain_interfaces::msg::SurfaceSeed>("/terrain/reference/seed",5,
      [this](l1_terrain_interfaces::msg::SurfaceSeed::ConstSharedPtr m){
        if(!require_reference_ || m->session_id!=reference_session_ || m->map_epoch!=epoch_ || m->capture_ns<reference_capture_ns_)return;
        reference_capture_ns_=m->capture_ns;
        if(!m->active){surfaces_.clearReference();revoked_capture_ns_=std::max(revoked_capture_ns_,m->capture_ns);return;}
        const auto ns=stamp(m->header.stamp);const double age=(now().nanoseconds()-ns)*1e-9;
        if(m->capture_ns<=revoked_capture_ns_ || m->header.frame_id!=frame_ || ns<=0 || age<0 || age>1.){surfaces_.clearReference();revoked_capture_ns_=std::max(revoked_capture_ns_,m->capture_ns);return;}
        l1_terrain::ReferenceSeed seed{m->center,m->normal,m->base_xyz,m->offset_d_m,m->radius_m};
        if(!surfaces_.setReference(seed)){revoked_capture_ns_=m->capture_ns;return;}
        last_seed_arrival_=Steady::now();last_seed_stamp_ns_=ns;
      });
    save_path_ = declare_parameter<std::string>("save_path", "/home/robot/project_code/official_repos/terrain_ws/maps");
    max_input_age_ = declare_parameter<double>("max_input_age", 1.0);
    const double publish_hz = declare_parameter<double>("publish_hz", 5.0);
    if (!std::isfinite(max_input_age_) || max_input_age_<=0.0 || !std::isfinite(publish_hz) || publish_hz<0.5 || publish_hz>20)
      throw std::invalid_argument("Invalid maximum age or publish frequency");
    grid_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("/terrain/local_map", 1);
    surface_pub_ = create_publisher<Cloud>("/terrain/elevation_points", 1);
    obstacle_pub_ = create_publisher<Cloud>("/terrain/obstacle_points", rclcpp::SensorDataQoS());
    ground_pub_ = create_publisher<Cloud>("/terrain/ground_candidate_points",1);
    lower_pub_ = create_publisher<Cloud>("/terrain/lower_surface_points",1);
    spatial_pub_ = create_publisher<Cloud>("/terrain/spatial_obstacle_points",rclcpp::SensorDataQoS());
    unclassified_pub_ = create_publisher<Cloud>("/terrain/unclassified_points",rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<std_msgs::msg::String>("/terrain/mapping_status", 5);
    odom_sub_ = create_subscription<Odom>("/terrain/odom", rclcpp::SensorDataQoS().keep_last(64),
      [this](Odom::ConstSharedPtr m) {
        if (m->header.frame_id!=frame_ || m->child_frame_id!="terrain_base") { ++bad_frame_; return; }
        const auto& p=m->pose.pose.position;
        if (!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)) {++bad_cloud_;return;}
        odoms_[stamp(m->header.stamp)] = {p.x,p.y,p.z};
        while (odoms_.size()>64) odoms_.erase(odoms_.begin());
        drain();
      });
    // Online mapping consumes the latest available cloud, rather than a DDS
    // FIFO of old clouds after expensive analysis. The raw recorder remains
    // separate. Only clouds with an exact recorded pose are integrated;
    // skipped DDS samples create no evidence or additional scan support.
    cloud_sub_ = create_subscription<Cloud>("/terrain/points_odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](Cloud::ConstSharedPtr m) {
        if (m->header.frame_id!=frame_) { ++bad_frame_; return; }
        if (pending_.size()>=4) { pending_.pop_front(); ++unmatched_; }
        pending_.push_back({m,Steady::now()});
        drain();
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0/publish_hz), [this] { tick(); });
    save_srv_ = create_service<std_srvs::srv::Trigger>("/terrain/save_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        try { response->message=save(); response->success=true; }
        catch (const std::exception& e) { response->message=e.what();response->success=false; }
      });
    RCLCPP_WARN(get_logger(), "PREVIEW_ONLY: candidate surfaces, uncalibrated variance; no traversability or chassis connection");
  }
 private:
  l1_terrain::SurfaceConfig surfaceConfig() {
    l1_terrain::SurfaceConfig c;
    c.length=core_.config().length;c.resolution=core_.config().resolution;c.stale_seconds=core_.config().stale_seconds;
    c.cluster_gap=declare_parameter<double>("surface.cluster_gap",.08);
    c.cluster_span=declare_parameter<double>("surface.cluster_span",.06);
    c.temporal_jump=declare_parameter<double>("surface.temporal_jump",.06);
    c.max_slope=declare_parameter<double>("surface.max_slope_radians",.5235987756);
    c.max_roughness=declare_parameter<double>("surface.max_roughness",.025);
    c.max_edge_step=declare_parameter<double>("surface.max_edge_step",.06);
    c.seed_inner=declare_parameter<double>("surface.seed_inner",.6);
    c.seed_outer=declare_parameter<double>("surface.seed_outer",1.2);
    c.seed_below_base=declare_parameter<double>("surface.seed_below_base",.03);
    c.obstacle_height=declare_parameter<double>("surface.obstacle_height",.08);
    return c;
  }
  l1_terrain::Config readConfig() {
    l1_terrain::Config c;
    c.length = declare_parameter<double>("map_length",10.0);
    c.resolution = declare_parameter<double>("resolution",0.05);
    c.stale_seconds = declare_parameter<double>("stale_seconds",2.0);
    c.max_span = declare_parameter<double>("max_vertical_span",0.12);
    c.max_temporal_jump = declare_parameter<double>("max_temporal_jump",0.08);
    c.variance_floor = declare_parameter<double>("model_variance_floor",0.0004);
    return c;
  }
  static int64_t stamp(const builtin_interfaces::msg::Time& t) {
    return static_cast<int64_t>(t.sec)*1000000000LL+t.nanosec;
  }
  void drain() {
    while (!pending_.empty()) {
      auto& queued=pending_.front();
      const int64_t ns=stamp(queued.cloud->header.stamp);
      const double age=now().seconds()-ns*1e-9;
      if (ns<=0 || age>max_input_age_ || age<-.1) { ++stale_;pending_.pop_front();continue; }
      if (ns<=last_input_ns_) { ++backwards_;pending_.pop_front();continue; }
      const auto found=odoms_.find(ns);
      if (found==odoms_.end()) {
        if (std::chrono::duration<double>(Steady::now()-queued.arrived).count()>.3) {
          ++unmatched_;pending_.pop_front();continue;
        }
        return;
      }
      auto m=queued.cloud;const auto pose=found->second;
      pending_.pop_front();
      integrate(*m,pose,ns,age);
    }
  }
  void integrate(const Cloud& cloud,const std::array<double,3>& pose,int64_t ns,double age) {
    const auto began=Steady::now();
    if (cloud.is_bigendian || cloud.width==0 || cloud.height==0 || cloud.point_step==0 ||
        static_cast<uint64_t>(cloud.width)*cloud.height>120000 ||
        static_cast<uint64_t>(cloud.row_step)<static_cast<uint64_t>(cloud.point_step)*cloud.width ||
        static_cast<uint64_t>(cloud.row_step)*cloud.height>cloud.data.size()) { ++bad_cloud_;return; }
    std::array<int,3> offsets{-1,-1,-1};
    for (const auto& f:cloud.fields) {
      const int axis=f.name=="x"?0:f.name=="y"?1:f.name=="z"?2:-1;
      if (axis<0) continue;
      if (f.datatype!=sensor_msgs::msg::PointField::FLOAT32 || f.count!=1 ||
          f.offset>cloud.point_step || cloud.point_step-f.offset<4) {
        ++bad_cloud_;return;
      }
      offsets[axis]=static_cast<int>(f.offset);
    }
    if (std::any_of(offsets.begin(),offsets.end(),[](int x){return x<0;})) {++bad_cloud_;return;}
    std::vector<l1_terrain::Point> points;points.reserve(cloud.width*cloud.height);
    for (uint32_t row=0;row<cloud.height;++row) for (uint32_t col=0;col<cloud.width;++col) {
      const auto base=static_cast<size_t>(row)*cloud.row_step+static_cast<size_t>(col)*cloud.point_step;
      std::array<float,3> p;
      for (int i=0;i<3;++i) std::memcpy(&p[i],cloud.data.data()+base+offsets[i],4);
      if (std::isfinite(p[0])&&std::isfinite(p[1])&&std::isfinite(p[2])) points.push_back({p[0],p[1],p[2]});
    }
    if (!core_.integrate(points,ns*1e-9,pose[0],pose[1])) {++backwards_;return;}
    if(!surfaces_.integrate(points,ns*1e-9,pose))throw std::runtime_error("Surface/core input contract diverged");
    last_points_=points;
    if (origin_ns_==0) origin_ns_=ns;
    last_input_ns_=ns; last_input_stamp_=cloud.header.stamp;
    input_points_=points.size();++accepted_;
    // All non-ground-classified spatial evidence is retained. This is a
    // geometry preview branch, not a ray-cleared voxel occupancy map.
    obstacle_pub_->publish(cloud);
    durations_.push_back(std::chrono::duration<double,std::milli>(Steady::now()-began).count());
    input_ages_.push_back(age*1000.0);
    if (durations_.size()>200) durations_.pop_front();
    if (input_ages_.size()>200) input_ages_.pop_front();
  }
  static const std::vector<std::string>& layers() {
    static const std::vector<std::string> values={"elevation","candidate_surface","variance","observation_count",
      "last_observed","validity","height_span","slope","roughness","step","traversability",
      "lower_surface","lower_variance","ground_candidate","ground_slope","ground_roughness","surface_reason","above_surface_min_height",
      "ground_variance","ground_last_observed","ground_step","above_surface_last_observed",
      "clearance_free_height","clearance_last_observed"};
    return values;
  }
  grid_map::GridMap makeMap() {
    grid_map::GridMap map(layers());
    map.setFrameId(frame_);
    const auto center=core_.center();
    const auto& cfg=core_.config();
    // Recreate all layers as NaN: rolling into new cells cannot retain count,
    // time, or ambiguity from a prior physical location.
    map.setGeometry(grid_map::Length(cfg.length,cfg.length),cfg.resolution,
                    grid_map::Position(center[0],center[1]));
    map.setBasicLayers({"elevation"});
    map.setTimestamp(static_cast<uint64_t>(std::max<int64_t>(0,last_input_ns_)));
    for (const auto& entry:core_.cells()) {
      const auto xy=core_.position(entry.first);grid_map::Index index;
      if (!map.getIndex(grid_map::Position(xy[0],xy[1]),index)) continue;
      const auto& cell=entry.second;
      map.at("candidate_surface",index)=static_cast<float>(cell.surface);
      if (!cell.ambiguous) map.at("elevation",index)=static_cast<float>(cell.surface);
      map.at("variance",index)=static_cast<float>(cell.variance);
      map.at("observation_count",index)=static_cast<float>(cell.observations);
      map.at("last_observed",index)=static_cast<float>(cell.last_observed-origin_ns_*1e-9);
      map.at("validity",index)=cell.ambiguous?0.0F:1.0F;
      map.at("height_span",index)=static_cast<float>(cell.height_span);
      map.at("slope",index)=static_cast<float>(cell.slope);
      map.at("roughness",index)=static_cast<float>(cell.roughness);
      map.at("step",index)=static_cast<float>(cell.step);
      // Traversability stays NaN for every cell until capabilities, support,
      // clearance and ground classification have independent evidence.
    }
    for(const auto& entry:surfaces_.cells()){
      const auto xy=surfaces_.position(entry.first);grid_map::Index index;
      if(!map.getIndex(grid_map::Position(xy[0],xy[1]),index))continue;
      const auto& c=entry.second;
      map.at("surface_reason",index)=static_cast<float>(c.reason);
      if(!c.conflict&&c.scans>=surfaces_.config().min_scans){map.at("lower_surface",index)=static_cast<float>(c.lower);map.at("lower_variance",index)=static_cast<float>(c.variance);}
      if(c.ground){
        map.at("ground_candidate",index)=static_cast<float>(c.lower);
        map.at("ground_slope",index)=static_cast<float>(c.slope);map.at("ground_roughness",index)=static_cast<float>(c.roughness);
        map.at("ground_variance",index)=static_cast<float>(c.variance);
        map.at("ground_last_observed",index)=static_cast<float>(c.seen-origin_ns_*1e-9);
        double step=0.;bool complete=true;
        for(const auto& d:std::array<l1_terrain::Key,4>{{{-1,0},{1,0},{0,-1},{0,1}}}){
          const auto it=surfaces_.cells().find({entry.first[0]+d[0],entry.first[1]+d[1]});
          if(it==surfaces_.cells().end()||!it->second.ground||it->second.conflict){complete=false;break;}
          step=std::max(step,std::abs(c.lower-it->second.lower));
        }
        if(complete)map.at("ground_step",index)=static_cast<float>(step);
        if(c.overhead){
          map.at("above_surface_min_height",index)=static_cast<float>(c.above_min);
          map.at("above_surface_last_observed",index)=static_cast<float>(c.above_seen-origin_ns_*1e-9);
        }
        // No verified free-volume sensor is connected yet. Both clearance
        // layers deliberately stay NaN; no overhead return is not free space.
      }
    }
    return map;
  }
  Cloud xyzCloud(const std::vector<l1_terrain::Point>& points) {
    Cloud out;out.header.frame_id=frame_;out.header.stamp=last_input_stamp_;
    sensor_msgs::PointCloud2Modifier mod(out);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z");
    for(const auto& p:points){*x=static_cast<float>(p.x);*y=static_cast<float>(p.y);*z=static_cast<float>(p.z);++x;++y;++z;}
    return out;
  }
  void publishClasses(bool fresh) {
    std::vector<l1_terrain::Point> ground,lower,spatial,unknown;
    if(fresh){
      for(const auto& entry:surfaces_.cells())if(entry.second.ground){const auto xy=surfaces_.position(entry.first);ground.push_back({xy[0],xy[1],entry.second.lower});}
      for(const auto& entry:surfaces_.cells())if(!entry.second.conflict&&entry.second.scans>=surfaces_.config().min_scans){const auto xy=surfaces_.position(entry.first);lower.push_back({xy[0],xy[1],entry.second.lower});}
      for(const auto& p:last_points_){
        auto it=surfaces_.cells().find(surfaces_.key(p.x,p.y));
        if(it==surfaces_.cells().end()||!it->second.ground){unknown.push_back(p);continue;}
        const double dz=p.z-it->second.lower;
        if(dz>surfaces_.config().obstacle_height)spatial.push_back(p);
        else if(std::abs(dz)>(require_reference_?.02:surfaces_.config().cluster_span))unknown.push_back(p);
      }
    }
    ground_pub_->publish(xyzCloud(ground));spatial_pub_->publish(xyzCloud(spatial));unclassified_pub_->publish(xyzCloud(unknown));
    lower_pub_->publish(xyzCloud(lower));
  }
  void publishSurface(const grid_map::GridMap& map) {
    Cloud out;out.header.frame_id=frame_;out.header.stamp=last_input_stamp_;
    sensor_msgs::PointCloud2Modifier modifier(out);modifier.setPointCloud2FieldsByString(1,"xyz");
    size_t count=0;for(const auto& cell:core_.cells())if(!cell.second.ambiguous)++count;
    modifier.resize(count);
    sensor_msgs::PointCloud2Iterator<float> x(out,"x"), y(out,"y"), z(out,"z");
    for (const auto& entry:core_.cells()) {
      if (entry.second.ambiguous) continue;
      const auto xy=core_.position(entry.first);
      *x=static_cast<float>(xy[0]);*y=static_cast<float>(xy[1]);*z=static_cast<float>(entry.second.surface);
      ++x;++y;++z;
    }
    (void)map;surface_pub_->publish(out);
  }
  static double percentile(const std::deque<double>& values,double q) {
    if(values.empty())return 0.0;
    std::vector<double> sorted(values.begin(),values.end());std::sort(sorted.begin(),sorted.end());
    return sorted[static_cast<size_t>(std::floor(q*(sorted.size()-1)))];
  }
  void tick() {
    const int64_t clock=now().nanoseconds();
    if (last_clock_ns_>0 && clock<last_clock_ns_) {
      core_.clear();surfaces_.clear();last_points_.clear();pending_.clear();odoms_.clear();last_input_ns_=origin_ns_=0;++epoch_;++backwards_;
      reference_capture_ns_=revoked_capture_ns_=0;last_seed_stamp_ns_=0;
    }
    last_clock_ns_=clock;
    if(surfaces_.referenceActive()&&(std::chrono::duration<double>(Steady::now()-last_seed_arrival_).count()>.6 || clock-last_seed_stamp_ns_>1000000000LL)){
      surfaces_.clearReference();revoked_capture_ns_=std::max(revoked_capture_ns_,reference_capture_ns_);
    }
    drain();core_.expire(clock*1e-9);core_.analyze();surfaces_.expire(clock*1e-9);surfaces_.analyze();
    const auto map=makeMap();
    auto message=grid_map::GridMapRosConverter::toMessage(map);grid_pub_->publish(std::move(message));
    publishSurface(map);
    size_t ambiguous=0;for(const auto& e:core_.cells())if(e.second.ambiguous)++ambiguous;
    const double age=last_input_ns_>0?(clock-last_input_ns_)*1e-9:-1.0;
    publishClasses(last_input_ns_>0&&age<=max_input_age_);
    size_t spatial_cells=0,edge_cells=0;for(const auto& e:surfaces_.cells()){if(e.second.ground&&e.second.overhead)++spatial_cells;if(e.second.edge)++edge_cells;}
    std::ostringstream text;text<<std::setprecision(10)
      <<"{\"state\":\""<<(last_input_ns_==0?"INITIALIZING":age>max_input_age_?"STALE":"PREVIEW_ONLY")
      <<"\",\"actuator_connected\":false,\"ground_classification_verified\":false,\"variance_calibrated\":false,"
      <<"\"traversability_authorized\":false,\"frame\":\""<<frame_<<"\",\"epoch\":"<<epoch_
      <<",\"timestamp_reference_unix_ns\":"<<origin_ns_<<",\"last_input_ns\":"<<last_input_ns_
      <<",\"last_input_age_s\":"<<age<<",\"accepted_clouds\":"<<accepted_<<",\"input_points\":"<<input_points_
      <<",\"candidate_cells\":"<<core_.cells().size()-ambiguous<<",\"ambiguous_cells\":"<<ambiguous
      <<",\"unmatched_drops\":"<<unmatched_<<",\"stale_drops\":"<<stale_<<",\"backwards_drops\":"<<backwards_
      <<",\"bad_frame_drops\":"<<bad_frame_<<",\"bad_cloud_drops\":"<<bad_cloud_
      <<",\"ground_seed_ready\":"<<(surfaces_.seedOk()?"true":"false")<<",\"ground_seed_cells\":"<<surfaces_.seedCells()
      <<",\"ground_candidate_cells\":"<<surfaces_.groundCells()<<",\"spatial_positive_cells\":"<<spatial_cells<<",\"discontinuity_cells\":"<<edge_cells
      <<",\"supported_lower_cells\":"<<surfaces_.supportedCells()<<",\"seed_eligible_cells\":"<<surfaces_.seedEligibleCells()
      <<",\"ground_seed_status\":\""<<(require_reference_?(surfaces_.seedOk()?"REFERENCE_CONNECTED_HYPOTHESIS_ONLY":!surfaces_.referenceActive()?"WAITING_CURRENT_SESSION_REFERENCE":surfaces_.seedEligibleCells()<3?"INSUFFICIENT_OBSERVED_REFERENCE_SUPPORT":"DISCONNECTED_OR_AMBIGUOUS_REFERENCE_SUPPORT"):(surfaces_.seedOk()?"GEOMETRIC_HYPOTHESIS_ONLY":surfaces_.seedEligibleCells()<20?"INSUFFICIENT_NEAR_BODY_SUPPORT":"DISCONNECTED_OR_AMBIGUOUS_SUPPORT"))<<"\""
      <<",\"geometry_thresholds_validated\":false,\"clearance_verified\":false,\"self_filter_verified\":false"
      <<",\"reference_required\":"<<(require_reference_?"true":"false")<<",\"reference_session_id\":\""<<reference_session_<<"\""
      <<",\"reference_active\":"<<(surfaces_.referenceActive()?"true":"false")<<",\"reference_capture_ns\":"<<reference_capture_ns_
      <<",\"integration_ms_p50\":"<<percentile(durations_,.5)<<",\"integration_ms_p95\":"<<percentile(durations_,.95)
      <<",\"input_age_ms_p95\":"<<percentile(input_ages_,.95)<<",\"latency_sample_window\":"<<durations_.size()<<"}";
    std_msgs::msg::String status;status.data=text.str();status_pub_->publish(status);
  }
  std::string save() {
    if(surfaces_.referenceActive()&&(std::chrono::duration<double>(Steady::now()-last_seed_arrival_).count()>.6 || now().nanoseconds()-last_seed_stamp_ns_>1000000000LL)){
      surfaces_.clearReference();revoked_capture_ns_=std::max(revoked_capture_ns_,reference_capture_ns_);
    }
    core_.expire(now().seconds());core_.analyze();surfaces_.expire(now().seconds());surfaces_.analyze();
    if(core_.cells().empty())throw std::runtime_error("No fresh cells to save");
    const auto map=makeMap();
    const auto unique=std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
    const fs::path dir=fs::path(save_path_)/(std::to_string(last_input_ns_)+"_"+std::to_string(unique));
    fs::create_directories(dir);
    std::ofstream csv(dir/"layers.csv.tmp");csv.exceptions(std::ios::failbit|std::ios::badbit);
    csv<<"x_m,y_m";for(const auto& layer:layers())csv<<','<<layer;csv<<'\n';csv<<std::setprecision(10);
    for(grid_map::GridMapIterator it(map);!it.isPastEnd();++it) {
      grid_map::Position p;map.getPosition(*it,p);csv<<p.x()<<','<<p.y();
      for(const auto& layer:layers()) { csv<<','<<map.at(layer,*it); }
      csv<<'\n';
    }
    csv.close();fs::rename(dir/"layers.csv.tmp",dir/"layers.csv");
    const auto center=core_.center();
    std::ofstream meta(dir/"metadata.json.tmp");meta.exceptions(std::ios::failbit|std::ios::badbit);
    meta<<std::setprecision(16)<<"{\n  \"format\":\"l1-candidate-surface-csv-v2\",\n"
      <<"  \"frame_id\":\""<<frame_<<"\",\n  \"epoch\":"<<epoch_<<",\n"
      <<"  \"timestamp_reference_unix_ns\":"<<origin_ns_<<",\n  \"last_input_unix_ns\":"<<last_input_ns_<<",\n"
      <<"  \"center_m\":["<<center[0]<<','<<center[1]<<"],\n  \"length_m\":"<<core_.config().length<<",\n"
      <<"  \"resolution_m\":"<<core_.config().resolution<<",\n  \"cells_per_side\":"<<core_.cellsPerSide()<<",\n"
      <<"  \"stale_seconds\":"<<core_.config().stale_seconds<<",\n"
      <<"  \"last_observed_units\":\"seconds since timestamp_reference_unix_ns\",\n"
      <<"  \"unknown\":\"nan; no observation, expired, or unsupported attribute\",\n"
      <<"  \"validity\":\"1=narrow candidate surface, 0=ambiguous; neither authorizes passage\",\n"
      <<"  \"variance\":\"uncalibrated model proxy in square metres\",\n"
      <<"  \"slope_units\":\"radians; 3x3 display fit, not validated foot support model\",\n"
      <<"  \"actuator_connected\":false,\n  \"ground_classification_verified\":false,\n"
      <<"  \"traversability_authorized\":false,\n  \"raw_spatial_evidence_included\":false,\n"
      <<"  \"reload_implemented\":false,\n"
      <<"  \"surface_reason_codes\":{\"1\":\"ground candidate, no passage permission\",\"2\":\"return above candidate\",\"3\":\"observed discontinuity\",\"4\":\"insufficient support or seed\",\"5\":\"temporal or cluster conflict\"},\n"
      <<"  \"above_surface_min_height\":\"observed positive return distance; nan means unknown, never verified clearance\",\n"
      <<"  \"surface_thresholds_are_robot_capabilities\":false,\n"
      <<"  \"reference_required\":"<<(require_reference_?"true":"false")<<",\n"
      <<"  \"reference_session_id\":\""<<reference_session_<<"\",\n"
      <<"  \"reference_capture_ns\":"<<reference_capture_ns_<<",\n"
      <<"  \"reference_active\":"<<(surfaces_.referenceActive()?"true":"false")<<",\n"
      <<"  \"height_tracking\":\""<<(require_reference_?"independent observed layers; max 8 per cell; each with own 2s history":"legacy single lower hypothesis")<<"\",\n"
      <<"  \"growth\":\"reference mode: supported 4-connected tangent continuity; no unknown bridging\",\n"
      <<"  \"surface_cluster_gap_m\":"<<surfaces_.config().cluster_gap<<",\n"
      <<"  \"surface_cluster_span_m\":"<<surfaces_.config().cluster_span<<",\n"
      <<"  \"surface_max_slope_rad\":"<<surfaces_.config().max_slope<<",\n"
      <<"  \"surface_max_edge_step_m\":"<<surfaces_.config().max_edge_step<<",\n"
      <<"  \"layers\":[";
    for(size_t i=0;i<layers().size();++i)meta<<(i?",":"")<<'"'<<layers()[i]<<'"';
    meta<<"]\n}\n";meta.close();fs::rename(dir/"metadata.json.tmp",dir/"metadata.json");
    std::ofstream done(dir/"COMPLETE");done<<"Candidate surface snapshot only. No navigation approval.\n";done.close();
    return dir.string();
  }
  struct Pending { Cloud::ConstSharedPtr cloud;Steady::time_point arrived; };
  l1_terrain::Core core_;
  l1_terrain::SurfaceAnalysis surfaces_;
  std::vector<l1_terrain::Point> last_points_;
  std::string frame_,save_path_;
  std::string reference_session_;bool require_reference_=false;
  uint64_t reference_capture_ns_=0,revoked_capture_ns_=0;int64_t last_seed_stamp_ns_=0;
  Steady::time_point last_seed_arrival_{};
  double max_input_age_;
  std::map<int64_t,std::array<double,3>> odoms_;
  std::deque<Pending> pending_;
  std::deque<double> durations_,input_ages_;
  int64_t last_input_ns_=0,origin_ns_=0,last_clock_ns_=0;
  uint64_t epoch_=0,accepted_=0,input_points_=0,unmatched_=0,stale_=0,backwards_=0,bad_frame_=0,bad_cloud_=0;
  builtin_interfaces::msg::Time last_input_stamp_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<l1_terrain_interfaces::msg::SurfaceSeed>::SharedPtr seed_sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr surface_pub_,obstacle_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr ground_pub_,lower_pub_,spatial_pub_,unclassified_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char** argv) {
  const auto matches=[](const char* name,const char* expected) {
    const char* value=std::getenv(name);return value && std::string(value)==expected;
  };
  if(!matches("ROS_DOMAIN_ID","102") || !matches("RMW_IMPLEMENTATION","rmw_fastrtps_cpp") ||
      !matches("ROS_LOCALHOST_ONLY","1")) {
    std::cerr<<"Refusing terrain preview outside domain 102, FastDDS, localhost-only environment\n";
    return 2;
  }
  rclcpp::init(argc,argv);
  try { rclcpp::spin(std::make_shared<ElevationMapper>()); }
  catch(const std::exception& e) { std::cerr<<"elevation_mapper: "<<e.what()<<'\n';rclcpp::shutdown();return 1; }
  rclcpp::shutdown();return 0;
}
