#include <unitree/robot/channel/channel_factory.hpp>
#include <dds/dds.h>
#include <chrono>
#include <thread>
#include <cstdio>
#include <cstring>
#include <set>
#include <map>
#include <string>
int main(){
 unitree::robot::ChannelFactory::Instance()->Init(0,"eth1");
 auto p=dds_create_participant(0,nullptr,nullptr);
 auto r=dds_create_reader(p,DDS_BUILTIN_TOPIC_DCPSPUBLICATION,nullptr,nullptr);
 if(p<0||r<0){printf("participant error %d %d\n",p,r);return 2;}
 std::map<std::string,int> participants;
 std::set<std::string> cmds;
 for(int j=0;j<60;++j){
  void* samples[128]={};dds_sample_info_t info[128]{};
  auto n=dds_take(r,samples,info,128,128);
  if(n<0){printf("take err %d\n",n);return 2;}
  for(int k=0;k<n;++k){
   auto e=static_cast<dds_builtintopic_endpoint_t*>(samples[k]);
   std::string key((char*)&e->key,16);
   if(!info[k].valid_data||info[k].instance_state!=DDS_ALIVE_INSTANCE_STATE){cmds.erase(key);continue;}
   std::string topic=e->topic_name?e->topic_name:"";
   if(topic!="rt/lowcmd"&&topic!="rt/lowstate"&&topic!="rt/lf/mainboardstate"&&topic.find("sport/request")==std::string::npos)continue;
   std::string group((char*)&e->participant_key,16);
   if(!participants.count(group))participants.emplace(group,participants.size()+1);
   if(topic=="rt/lowcmd")cmds.insert(key);
   char* name=nullptr;
   bool named=dds_qget_entity_name(e->qos,&name);
   printf("topic=%s participant=%d named=%d\n",topic.c_str(),participants.at(group),named);
   if(named)dds_free(name);
  }
  if(n)dds_return_loan(r,samples,n);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
 }
 printf("observed live lowcmd endpoints=%zu\n",cmds.size());
 dds_delete(p);
}
