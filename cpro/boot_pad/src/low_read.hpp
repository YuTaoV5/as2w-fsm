#pragma once
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <mutex>
#include <atomic>
#include <cstring>
using Low=unitree_hg::msg::dds_::LowState_;
bool good(const Low& s){
 uint32_t crc=~0u;
 for(size_t i=0;i<sizeof(s)-4;i+=4){
   uint32_t word;std::memcpy(&word,(const char*)&s+i,4);crc^=word;
   for(int j=0;j<32;++j)crc=(crc<<1)^((crc>>31)?0x04c11db7u:0u);
 }
 if(crc!=s.crc() || !s.mode_machine())return false;
 for(int i=0;i<16;i++){
    auto &m=s.motor_state()[i];
    if(!std::isfinite(m.q())||!std::isfinite(m.dq()))return false;
 }
 float norm=0;
 for(auto x:s.imu_state().quaternion())norm+=x*x;
 for(auto x:s.imu_state().gyroscope())if(!std::isfinite(x))return false;
 return norm>.96f && norm<1.04f;
}
struct Snapshot{Low s{};int64_t ts=0;};
// One callback writer, one reader per mailbox. A reader never holds the
// writer slot. Index and unread flag are exchanged as one atomic value.
class Latest {
  Snapshot slots[3]{};
  std::atomic<unsigned> middle{1};
  unsigned back=2, front=0;
public:
  void publish(const Low& s,int64_t t){
    slots[back]={s,t};
    back=middle.exchange(back|4u,std::memory_order_acq_rel)&3u;
  }
  Snapshot read(){
    if(middle.load(std::memory_order_acquire)&4u)
      front=middle.exchange(front,std::memory_order_acq_rel)&3u;
    return slots[front];
  }
};
