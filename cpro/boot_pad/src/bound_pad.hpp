#pragma once
#include "boot_control.hpp"
#include <linux/input.h>
#include <linux/hidraw.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <poll.h>
#include <cstring>
#include <cerrno>
#include <string>
#include <cstdio>
namespace cpro {
struct BoundPad {
    int fd=-1,hid=-1;
    uint64_t reports=0;
    int64_t last=-1;
    ~BoundPad(){if(fd>=0)close(fd);if(hid>=0)close(hid);}
    bool open_pair(const std::string& id){
        if(id.size()!=17)return false;
        int devices=0,raw=0;
        for(int i=0;i<64;i++){
            char p[64],uniq[100]={};
            snprintf(p,sizeof p,"/dev/input/event%d",i);
            int d=open(p,O_RDONLY|O_CLOEXEC|O_NONBLOCK);
            if(d<0)continue;
            input_id info{};
            if(!ioctl(d,EVIOCGID,&info)&&info.bustype==BUS_BLUETOOTH&&info.vendor==0x054c&&info.product==0x0ce6){
                ++devices;
                if(fd<0&&ioctl(d,EVIOCGUNIQ(sizeof uniq),uniq)>0&&!strcasecmp(uniq,id.c_str())){fd=d;continue;}
            }
            close(d);
        }
        if(devices!=1||fd<0)return false;
        for(int i=0;i<32;i++){
            char p[64],uniq[100]={};
            snprintf(p,sizeof p,"/dev/hidraw%d",i);
            int d=open(p,O_RDONLY|O_NONBLOCK|O_CLOEXEC);
            if(d<0)continue;
            hidraw_devinfo h{};
            if(!ioctl(d,HIDIOCGRAWINFO,&h)&&h.bustype==BUS_BLUETOOTH&&h.vendor==0x054c&&h.product==0x0ce6){
                ++raw;
                if(hid<0&&ioctl(d,HIDIOCGRAWUNIQ(sizeof uniq),uniq)>0&&!strcasecmp(uniq,id.c_str())){hid=d;continue;}
            }
            close(d);
        }
        return raw==1&&hid>=0;
    }
    bool sample(BootFacts& f,int64_t now){
        pollfd pf[]={{fd,POLLIN,0},{hid,POLLIN,0}};
        if(poll(pf,2,0)<0||((pf[0].revents|pf[1].revents)&(POLLERR|POLLHUP|POLLNVAL)))return false;
        unsigned char packet[128];
        for(int i=0;i<128;++i){
            auto n=read(hid,packet,sizeof packet);
            if(n<0&&errno==EAGAIN)break;
            if(n<=0||i==127)return false;
            if((packet[0]==1&&n>=10)||(packet[0]==0x31&&n>=64)){last=now;++reports;}
        }
        input_event ev[64];
        for(int j=0;j<8;++j){
            auto n=read(fd,ev,sizeof ev);
            if(n<0&&errno==EAGAIN)break;
            if(n<=0||j==7)return false;
        }
        unsigned char bits[(KEY_MAX+8)/8]={};
        if(ioctl(fd,EVIOCGKEY(sizeof bits),bits)<0)return false;
        for(int i=0;i<=KEY_MAX;i++)if(bits[i/8]&(1u<<(i%8)))
            f.pad.keys|=i>=304&&i<318?1u<<(i-304):1u<<31;
        bool centered=true;
        for(int i=0;i<6;i++){
            input_absinfo a{};
            if(ioctl(fd,EVIOCGABS(i),&a)||a.minimum!=0||a.maximum!=255)return false;
            f.pad.axes[i]=a.value;
            centered &= (i==3||i==4)?a.value>=0&&a.value<10:a.value>=118&&a.value<=137;
        }
        for(int i:{ABS_HAT0X,ABS_HAT0Y}){
            input_absinfo a{};
            if(ioctl(fd,EVIOCGABS(i),&a))return false;
            if(a.value)f.pad.keys|=1u<<31;
        }
        f.robot.centered=centered;
        f.robot.connected=f.pad.connected=f.trusted=true;
        f.device_session=1; // process exits on disconnect; never reuses a descriptor
        f.hid_live=last>=0&&now>=last&&now-last<=50;
        return true;
    }
};
}
