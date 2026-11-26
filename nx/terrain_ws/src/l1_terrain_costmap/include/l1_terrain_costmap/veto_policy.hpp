#pragma once
#include <cmath>
#include <cstdint>
#include <string>
#include <stdexcept>
namespace l1_terrain_costmap {
constexpr uint8_t unknown=255,lethal=254,inscribed=253;
inline uint8_t decodeCost(float value){
 if(!std::isfinite(value)||value<0||value>255||std::abs(value-std::round(value))>1e-5F)return unknown;
 return static_cast<uint8_t>(value);
}
// Veto-only: never clear existing unknown, lethal, inflation, or a higher cost.
// Unknown is kept distinct from lethal; planners must use allow_unknown=false.
inline uint8_t mergeCost(uint8_t master,uint8_t incoming){
 if(master==lethal)return lethal;
 if(incoming==lethal)return lethal;
 if(incoming==unknown)return master>=inscribed?master:unknown;
 if(master==unknown)return unknown;
 return master>incoming?master:incoming;
}
class ContractGate {
 public:
 explicit ContractGate(double max_age=.5):max_age_(max_age){if(!std::isfinite(max_age)||max_age<=0)throw std::invalid_argument("Invalid max age");}
 bool accept(uint64_t epoch,int64_t stamp,bool frame_ok,bool verified,bool parsed,double wall){
  ready_=false;
  if(seen_&&epoch<epoch_){reason_="EPOCH_ROLLBACK";return false;}
  if(seen_&&epoch>epoch_){epoch_=epoch;pending_epoch_=true;reason_="EPOCH_CHANGE_REQUIRES_RESET";return false;}
  if(!seen_){seen_=true;epoch_=epoch;}
  if(pending_epoch_){reason_="EPOCH_CHANGE_REQUIRES_RESET";return false;}
  if(!frame_ok){reason_="FRAME_MISMATCH";return false;}
  if(!verified){reason_="UNVERIFIED_CONTRACT";return false;}
  if(!parsed||stamp<=0){reason_="INVALID_GRID";return false;}
  if(last_stamp_>0&&stamp<last_stamp_){reason_="INPUT_TIME_REVERSED";return false;}
  if(stamp!=last_stamp_)last_progress_wall_=wall;
  last_stamp_=stamp;ready_=true;reason_="VERIFIED_DATA";return true;
 }
 bool valid(int64_t now,double wall){
  if(!ready_)return false;
  if(now<=0||last_stamp_-now>100000000LL){reason_="CLOCK_UNSET_OR_FUTURE";return false;}
  if((now-last_stamp_)*1e-9>max_age_||wall-last_progress_wall_>max_age_){reason_="STALE_CONTRACT";return false;}
  reason_="VERIFIED_DATA";return true;
 }
 void invalidate(const std::string& why){ready_=false;reason_=why;}
 void reset(){ready_=false;pending_epoch_=false;last_stamp_=0;reason_="RESET_WAITING_NEW_DATA";}
 uint64_t epoch()const{return epoch_;}
 const std::string& reason()const{return reason_;}
 private:
 double max_age_,last_progress_wall_=0;int64_t last_stamp_=0;uint64_t epoch_=0;
 bool seen_=false,ready_=false,pending_epoch_=false;std::string reason_="NO_CONTRACT";
};
}
