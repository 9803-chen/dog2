#pragma once
#include "terrain_core.hpp"
#include <queue>
#include <set>

namespace l1_terrain {
struct SurfaceConfig {
  double length=10., resolution=.05, stale_seconds=2.;
  double cluster_gap=.08, cluster_span=.06, temporal_jump=.06;
  double max_slope=.5235987756, max_roughness=.025, max_edge_step=.06;
  double seed_inner=.6, seed_outer=1.2, seed_below_base=.03, obstacle_height=.08;
  unsigned min_scans=3, min_seed_cells=20, min_seed_quadrants=3;
};
struct SurfaceCell {
  double lower=nan, variance=nan, seen=nan, span=nan;
  double slope=nan, roughness=nan, above_min=nan, above_seen=nan;
  double gradient_x=nan,gradient_y=nan;
  unsigned scans=0;
  bool conflict=false, ground=false, overhead=false, edge=false;
  // Diagnostic only: 1=ground candidate; 2=above-surface return;
  // 3=discontinuity; 4=insufficient support/seed; 5=temporal conflict.
  int reason=4;
};
struct ReferenceSeed {
  std::array<double,3> center,normal,base;
  double d=nan,radius=.3;
};

// A local geometric hypothesis, never a free-space or robot-capability model.
// No global-minimum plane, interpolation, ray clearing, or self-echo deletion.
class SurfaceAnalysis {
 public:
  explicit SurfaceAnalysis(SurfaceConfig c={}) : c_(c) {
    for(double v:{c.length,c.resolution,c.stale_seconds,c.cluster_gap,c.cluster_span,c.temporal_jump,c.max_slope,c.max_roughness,c.max_edge_step,c.seed_inner,c.seed_outer,c.seed_below_base,c.obstacle_height})
      if(!std::isfinite(v))throw std::invalid_argument("Nonfinite surface configuration");
    if (!std::isfinite(c.length)||!std::isfinite(c.resolution)||!std::isfinite(c.stale_seconds)||
        c.length<=0||c.resolution<=0||c.stale_seconds<=0||
        c.cluster_gap<=0||c.cluster_span<=0||c.temporal_jump<=0||c.obstacle_height<=0||
        c.seed_inner<0||c.seed_outer<=c.seed_inner||c.min_scans<1||c.min_seed_cells<1||
        c.min_seed_quadrants<1||c.min_seed_quadrants>4||
        c.max_slope<=0||c.max_slope>=1.57079632679||c.max_edge_step<=0||c.max_roughness<=0)
      throw std::invalid_argument("Invalid surface analysis geometry configuration");
    half_=static_cast<int>(std::lround(c.length/c.resolution))/2;
    if(half_<2||half_>500)throw std::invalid_argument("Surface map size out of bounds");
  }
  Key key(double x,double y)const{return {static_cast<int>(std::floor(x/c_.resolution)),static_cast<int>(std::floor(y/c_.resolution))};}
  std::array<double,2> position(const Key& k)const{return {(k[0]+.5)*c_.resolution,(k[1]+.5)*c_.resolution};}
  void requireReference(bool required){if(required!=reference_required_){cells_.clear();tracks_.clear();stamp_=-1;}reference_required_=required;clearReference();}
  void clearReference(){reference_active_=false;seed_ok_=false;seed_cells_=ground_cells_=0;for(auto& e:cells_)e.second.ground=false;}
  bool setReference(const ReferenceSeed& seed){
    clearReference();reference_required_=true;
    double norm=0,distance=seed.d;
    for(int i=0;i<3;++i){
      if(!std::isfinite(seed.center[i])||!std::isfinite(seed.normal[i])||!std::isfinite(seed.base[i])||std::abs(seed.center[i])>1e5||std::abs(seed.base[i])>1e5)return false;
      norm+=seed.normal[i]*seed.normal[i];distance+=seed.normal[i]*seed.center[i];
    }
    if(!std::isfinite(seed.d)||!std::isfinite(seed.radius)||seed.radius<.05||seed.radius>.5||std::abs(norm-1)>1e-5||seed.normal[2]<std::cos(c_.max_slope)||std::abs(distance)>.03)return false;
    if(stamp_>=0){double sq=0;for(int i=0;i<3;++i)sq+=std::pow(base_[i]-seed.base[i],2);if(sq>.02*.02)return false;}
    reference_=seed;reference_active_=true;return true;
  }
  bool referenceActive()const{return reference_active_;}
  bool referenceRequired()const{return reference_required_;}
  void clear(){cells_.clear();tracks_.clear();stamp_=-1.;clearReference();}
  void expire(double now){
    for(auto i=tracks_.begin();i!=tracks_.end();){
      auto& tracks=i->second;
      for(auto& track:tracks)track.times.erase(std::remove_if(track.times.begin(),track.times.end(),[&](double t){return now-t>c_.stale_seconds;}),track.times.end());
      tracks.erase(std::remove_if(tracks.begin(),tracks.end(),[](const LayerTrack& t){return t.times.empty();}),tracks.end());
      auto cell=cells_.find(i->first);if(cell!=cells_.end()){
        cell->second.scans=0;
        for(const auto& track:tracks)if(std::abs(track.z-cell->second.lower)<1e-6){cell->second.scans=track.times.size();break;}
      }
      if(tracks.empty())i=tracks_.erase(i);else ++i;
    }
    for(auto i=cells_.begin();i!=cells_.end();)
      if(now-i->second.seen>c_.stale_seconds)i=cells_.erase(i);else{
        if(std::isfinite(i->second.above_seen)&&now-i->second.above_seen>c_.stale_seconds){i->second.overhead=false;i->second.above_min=nan;}
        ++i;
      }
  }
  bool integrate(const std::vector<Point>& points,double stamp,const std::array<double,3>& base){
    if(!std::isfinite(stamp)||stamp<=stamp_||!std::all_of(base.begin(),base.end(),[](double v){return std::isfinite(v)&&std::abs(v)<1e5;}))return false;
    expire(stamp);base_=base;const auto center=key(base[0],base[1]);
    if(reference_active_){double sq=0;for(int i=0;i<3;++i)sq+=std::pow(base[i]-reference_.base[i],2);if(sq>.02*.02)clearReference();}
    for(auto i=cells_.begin();i!=cells_.end();)
      if(!inside(i->first,center))i=cells_.erase(i);else++i;
    for(auto i=tracks_.begin();i!=tracks_.end();)if(!inside(i->first,center))i=tracks_.erase(i);else++i;
    std::map<Key,std::vector<double>> bins;
    for(const auto& p:points){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||std::abs(p.x)>1e5||std::abs(p.y)>1e5||std::abs(p.z)>1e4)continue;
      const auto k=key(p.x,p.y);if(inside(k,center))bins[k].push_back(p.z);
    }
    for(auto& bin:bins){
      auto& zs=bin.second;std::sort(zs.begin(),zs.end());
      if(reference_required_){integrateLayers(bin.first,zs,stamp);continue;}
      // Split actual returns into vertical clusters. Never invent a bottom
      // surface if only a table/box top or overhead return was observed.
      size_t end=1;
      while(end<zs.size()&&zs[end]-zs[end-1]<=c_.cluster_gap)++end;
      const double lower=zs[(end-1)/2],span=zs[end-1]-zs.front();
      auto& cell=cells_[bin.first];
      const bool history=cell.scans>0;
      cell.conflict=cell.conflict||span>c_.cluster_span||(history&&std::abs(lower-cell.lower)>c_.temporal_jump);
      double sq=0;for(size_t j=0;j<end;++j)sq+=(zs[j]-lower)*(zs[j]-lower);
      const double v=.0004+sq/end;
      if(!history){cell.lower=lower;cell.variance=v;}
      else if(!cell.conflict){const double k=cell.variance/(cell.variance+v);cell.lower+=k*(lower-cell.lower);cell.variance=std::max(.0004,(1-k)*cell.variance);}
      cell.scans=std::min(1000000U,cell.scans+1);cell.seen=stamp;cell.span=span;
      // Retain positive spatial evidence until the whole cell expires. A new
      // floor-only return is not proof that an occluded overhead object left.
      for(double z:zs)if(z-cell.lower>c_.obstacle_height){
        cell.overhead=true;cell.above_seen=stamp;const double h=z-cell.lower;
        cell.above_min=std::isfinite(cell.above_min)?std::min(cell.above_min,h):h;
      }
    }
    stamp_=stamp;return true;
  }
  void analyze(){
    seed_ok_=false;seed_cells_=ground_cells_=supported_cells_=seed_eligible_cells_=0;
    // The cell set is fixed throughout this analysis pass. Cache neighbor
    // pointers so each tangent fit does not repeat tree searches for every
    // stencil position. Out-of-window queries retain the original tree lookup.
    const int width=2*half_;const auto center=key(base_[0],base_[1]);
    const Key minimum{center[0]-half_,center[1]-half_};
    std::vector<const SurfaceCell*> nearby(static_cast<size_t>(width)*width,nullptr);
    for(const auto& e:cells_){const int x=e.first[0]-minimum[0],y=e.first[1]-minimum[1];
      if(x>=0&&y>=0&&x<width&&y<width)nearby[static_cast<size_t>(x)*width+y]=&e.second;}
    for(auto& e:cells_){e.second.ground=false;e.second.edge=false;e.second.reason=e.second.conflict?5:4;fit(e.first,e.second,nearby,minimum,width);}
    for(const auto& e:cells_)if(supported(e.second)){
      ++supported_cells_;const auto xy=position(e.first);const double r=std::hypot(xy[0]-base_[0],xy[1]-base_[1]);
      if(r>=c_.seed_inner&&r<=c_.seed_outer&&e.second.lower<base_[2]-c_.seed_below_base)++seed_eligible_cells_;
    }
    for(auto& e:cells_)if(!e.second.conflict&&e.second.scans>=c_.min_scans){
      for(const auto& nb:neighbors(e.first)){
        auto it=cells_.find(nb);if(it==cells_.end()||it->second.conflict||it->second.scans<c_.min_scans)continue;
        if(std::abs(it->second.lower-e.second.lower)>c_.max_edge_step+std::tan(c_.max_slope)*c_.resolution){
          e.second.edge=it->second.edge=true;e.second.reason=it->second.reason=3;
        }
      }
    }
    if(reference_required_){analyzeReference();return;}
    // Four-connected components cannot cross unknown cells or unsupported
    // height jumps. Ramps can accumulate height through valid local edges.
    std::set<Key> visited;std::vector<Key> best;unsigned best_seeds=0,second_seeds=0;
    for(const auto& e:cells_){
      if(visited.count(e.first)||!supported(e.second))continue;
      std::queue<Key> q;q.push(e.first);visited.insert(e.first);
      std::vector<Key> component;unsigned seeds=0,quadrants=0;
      while(!q.empty()){
        const auto k=q.front();q.pop();component.push_back(k);const auto& cell=cells_.at(k);const auto xy=position(k);
        const double dx=xy[0]-base_[0],dy=xy[1]-base_[1],r=std::hypot(dx,dy);
        if(r>=c_.seed_inner&&r<=c_.seed_outer&&cell.lower<base_[2]-c_.seed_below_base){
          ++seeds;quadrants|=1U<<((dx>=0?1:0)+(dy>=0?2:0));
        }
        for(const auto& nb:neighbors(k)){
          const auto it=cells_.find(nb);if(it==cells_.end()||!supported(it->second)||visited.count(nb))continue;
          if(std::abs(it->second.lower-cell.lower)>c_.max_edge_step+std::tan(c_.max_slope)*c_.resolution)continue;
          visited.insert(nb);q.push(nb);
        }
      }
      unsigned count=0;for(unsigned b=quadrants;b;b>>=1)count+=b&1U;
      if(count<c_.min_seed_quadrants)continue;
      if(seeds>best_seeds){second_seeds=best_seeds;best_seeds=seeds;best=std::move(component);}
      else second_seeds=std::max(second_seeds,seeds);
    }
    seed_cells_=best_seeds;
    // Comparable disconnected near-body surfaces are ambiguous, not a reason
    // to choose whichever happens to be lowest or largest.
    if(best_seeds<c_.min_seed_cells||second_seeds*2>=best_seeds)return;
    seed_ok_=true;
    for(const auto& k:best){auto& c=cells_.at(k);c.ground=true;c.reason=c.edge?3:c.overhead?2:1;++ground_cells_;}
    for(auto& e:cells_)if(e.second.ground){
      for(const auto& nb:neighbors(e.first)){
        auto it=cells_.find(nb);if(it==cells_.end()||it->second.conflict||it->second.scans<c_.min_scans)continue;
        if(std::abs(it->second.lower-e.second.lower)>c_.max_edge_step+std::tan(c_.max_slope)*c_.resolution){
          e.second.edge=it->second.edge=true;e.second.reason=it->second.reason=3;
        }
      }
    }
  }
  const std::map<Key,SurfaceCell>& cells()const{return cells_;}
  const SurfaceConfig& config()const{return c_;}
  bool seedOk()const{return seed_ok_;}
  unsigned seedCells()const{return seed_cells_;}
  unsigned groundCells()const{return ground_cells_;}
  unsigned supportedCells()const{return supported_cells_;}
  unsigned seedEligibleCells()const{return seed_eligible_cells_;}
 private:
  struct LayerTrack {double z=nan,variance=.0004,last=nan,span=0;std::vector<double> times;};
  void integrateLayers(const Key& key,const std::vector<double>& zs,double stamp){
    auto& tracks=tracks_[key];std::set<size_t> used;
    for(size_t begin=0;begin<zs.size();){
      size_t end=begin+1;while(end<zs.size()&&zs[end]-zs[end-1]<=c_.cluster_gap)++end;
      const double span=zs[end-1]-zs[begin],height=zs[begin+(end-begin-1)/2];
      if(span<=c_.cluster_span){
        size_t selected=tracks.size();double distance=c_.temporal_jump;
        for(size_t i=0;i<tracks.size();++i)if(!used.count(i)&&std::abs(tracks[i].z-height)<=distance){distance=std::abs(tracks[i].z-height);selected=i;}
        if(selected==tracks.size()&&tracks.size()<8){tracks.emplace_back();tracks.back().z=height;}
        if(selected<tracks.size()){
          auto& track=tracks[selected];double sq=0;for(size_t j=begin;j<end;++j)sq+=std::pow(zs[j]-height,2);
          const double variance=.0004+sq/(end-begin),gain=track.variance/(track.variance+variance);
          track.z+=gain*(height-track.z);track.variance=std::max(.0004,(1-gain)*track.variance);track.span=span;track.last=stamp;track.times.push_back(stamp);
          if(track.times.size()>64)track.times.erase(track.times.begin());
          used.insert(selected);
        }
      }
      begin=end;
    }
    if(tracks.empty()){tracks_.erase(key);return;}
    // Distinct per-height observation histories prevent a ceiling-only scan
    // from counting as floor support, refreshing floor age, or poisoning it.
    const LayerTrack* selected=nullptr;
    for(const auto& track:tracks)if(track.times.size()>=c_.min_scans&&(!selected||track.z<selected->z))selected=&track;
    if(!selected)for(const auto& track:tracks)if(!selected||track.z<selected->z)selected=&track;
    auto& cell=cells_[key];const bool changed=std::isfinite(cell.lower)&&std::abs(cell.lower-selected->z)>c_.temporal_jump;
    if(changed){cell.above_min=cell.above_seen=nan;cell.overhead=false;}
    cell.lower=selected->z;cell.variance=selected->variance;cell.seen=selected->last;cell.span=selected->span;cell.scans=selected->times.size();cell.conflict=false;
    for(double z:zs)if(z-cell.lower>c_.obstacle_height){
      cell.overhead=true;cell.above_seen=stamp;const double h=z-cell.lower;cell.above_min=std::isfinite(cell.above_min)?std::min(cell.above_min,h):h;
    }
  }
  bool referenceEdge(const Key& a,const SurfaceCell& ca,const Key& b,const SurfaceCell& cb)const{
    const auto pa=position(a),pb=position(b);const double dx=pb[0]-pa[0],dy=pb[1]-pa[1],dz=cb.lower-ca.lower;
    // Local tangent continuity, not distance to an indefinitely extended seed
    // plane. A step, unknown cell, or unsupported normal cannot be crossed.
    const double tolerance=.01;
    return std::abs(dz)<=std::tan(c_.max_slope)*c_.resolution+tolerance &&
      std::abs(dz-ca.gradient_x*dx-ca.gradient_y*dy)<=tolerance &&
      std::abs(dz-cb.gradient_x*dx-cb.gradient_y*dy)<=tolerance;
  }
  void analyzeReference(){
    seed_eligible_cells_=0;if(!reference_active_)return;
    std::set<Key> seeds;
    for(const auto& e:cells_)if(supported(e.second)){
      const auto p=position(e.first);const auto& r=reference_;
      if(std::hypot(p[0]-r.center[0],p[1]-r.center[1])<=r.radius &&
         std::abs(r.normal[0]*p[0]+r.normal[1]*p[1]+r.normal[2]*e.second.lower+r.d)<=.02)seeds.insert(e.first);
    }
    seed_eligible_cells_=seeds.size();std::set<Key> visited;std::vector<Key> best;double nearest=1e9,second=1e9;unsigned best_seeds=0;
    for(const auto& entry:cells_){
      if(!supported(entry.second)||visited.count(entry.first))continue;
      std::queue<Key> queue;queue.push(entry.first);visited.insert(entry.first);std::vector<Key> component;unsigned count=0;double distance=1e9;
      while(!queue.empty()){
        const auto k=queue.front();queue.pop();component.push_back(k);const auto& cell=cells_.at(k);
        if(seeds.count(k)){++count;const auto p=position(k);distance=std::min(distance,std::hypot(p[0]-reference_.center[0],p[1]-reference_.center[1]));}
        for(const auto& nb:neighbors(k)){
          auto it=cells_.find(nb);if(it==cells_.end()||!supported(it->second))continue;
          if(!referenceEdge(k,cell,nb,it->second)){cells_.at(k).edge=true;it->second.edge=true;continue;}
          if(visited.insert(nb).second)queue.push(nb);
        }
      }
      if(count<3)continue;
      if(distance<nearest){second=nearest;nearest=distance;best=std::move(component);best_seeds=count;}else second=std::min(second,distance);
    }
    seed_cells_=best_seeds;
    if(nearest>.15 || second<=nearest+c_.resolution)return;
    seed_ok_=true;
    for(const auto& k:best){auto& c=cells_.at(k);c.ground=true;c.reason=c.edge?3:c.overhead?2:1;++ground_cells_;}
  }
  bool inside(const Key& k,const Key& center)const{return k[0]>=center[0]-half_&&k[0]<center[0]+half_&&k[1]>=center[1]-half_&&k[1]<center[1]+half_;}
  static std::array<Key,4> neighbors(const Key& k){return {{{k[0]-1,k[1]},{k[0]+1,k[1]},{k[0],k[1]-1},{k[0],k[1]+1}}};}
  bool supported(const SurfaceCell& s)const{return !s.conflict&&s.scans>=c_.min_scans&&std::isfinite(s.slope)&&s.slope<=c_.max_slope&&std::isfinite(s.roughness)&&s.roughness<=c_.max_roughness;}
  void fit(const Key& k,SurfaceCell& c,const std::vector<const SurfaceCell*>& nearby,const Key& minimum,int width){
    c.slope=c.roughness=c.gradient_x=c.gradient_y=nan;if(c.conflict||c.scans<c_.min_scans)return;
    // Sparse returns may need a wider metric neighborhood. Keep six real
    // supported cells and two-dimensional spread; never count another height
    // layer (for example the ceiling) as part of this tangent plane.
    for(int radius=1;radius<=(reference_required_?3:1);++radius){
    std::vector<std::array<double,3>> ps;double sx=0,sy=0,sz=0,xx=0,yy=0,xy=0,xz=0,yz=0;
    for(int dx=-radius;dx<=radius;++dx)for(int dy=-radius;dy<=radius;++dy){
      const Key query{k[0]+dx,k[1]+dy};const int ix=query[0]-minimum[0],iy=query[1]-minimum[1];
      const SurfaceCell* neighbor=nullptr;
      if(ix>=0&&iy>=0&&ix<width&&iy<width)neighbor=nearby[static_cast<size_t>(ix)*width+iy];
      else{const auto it=cells_.find(query);if(it!=cells_.end())neighbor=&it->second;}
      if(!neighbor||neighbor->conflict||neighbor->scans<c_.min_scans)continue;
      const double x=dx*c_.resolution,y=dy*c_.resolution,z=neighbor->lower;
      if(reference_required_&&std::abs(z-c.lower)>std::tan(c_.max_slope)*std::hypot(x,y)+c_.max_roughness)continue;
      ps.push_back({x,y,z});sx+=x;sy+=y;sz+=z;xx+=x*x;yy+=y*y;xy+=x*y;xz+=x*z;yz+=y*z;
    }
    if(ps.size()<6)continue;
    const double n=ps.size(),a=xx-sx*sx/n,b=yy-sy*sy/n,d=xy-sx*sy/n,u=xz-sx*sz/n,v=yz-sy*sz/n,det=a*b-d*d;
    if(det<1e-12)continue;
    if(reference_required_&&(a+b-std::hypot(a-b,2*d))/(2*n)<.02*.02)continue;
    const double gx=(u*b-v*d)/det,gy=(v*a-u*d)/det,z0=(sz-gx*sx-gy*sy)/n;
    double residual=0;for(const auto& p:ps)residual+=std::pow(p[2]-gx*p[0]-gy*p[1]-z0,2);
    c.slope=std::atan(std::hypot(gx,gy));c.roughness=std::sqrt(residual/n);
    c.gradient_x=gx;c.gradient_y=gy;
    return;
    }
  }
  SurfaceConfig c_;int half_;double stamp_=-1.;std::array<double,3> base_{};
  std::map<Key,SurfaceCell> cells_;bool seed_ok_=false;unsigned seed_cells_=0,ground_cells_=0,supported_cells_=0,seed_eligible_cells_=0;
  ReferenceSeed reference_;bool reference_required_=false,reference_active_=false;
  std::map<Key,std::vector<LayerTrack>> tracks_;
};
} // namespace l1_terrain
