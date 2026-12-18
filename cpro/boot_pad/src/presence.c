/* Presence-only diagnostic. No robot SDK, input-event reads, subprocesses or RPC.
   A matching sysfs node is never a motion authorization. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <unistd.h>
#include <ctype.h>
static int read_attr(const char *event,const char *attr,char *v,size_t cap) {
    char path[512];
    snprintf(path,sizeof(path),"/sys/class/input/%s/device/%s",event,attr);
    FILE *f=fopen(path,"r");
    if(!f)return 0;
    int ok=fgets(v,cap,f)!=NULL;
    fclose(f);
    if(ok)v[strcspn(v,"\r\n")]=0;
    return ok;
}
static int eq(const char *event,const char *field,const char *expected){
    char v[80];
    return read_attr(event,field,v,sizeof(v)) && !strcasecmp(v,expected);
}
static int scan(const char *bound){
    DIR *d=opendir("/sys/class/input");
    if(!d)return -1;
    int n=0,matched=0;
    struct dirent *e;
    while((e=readdir(d))){
        const char *p=e->d_name;
        if(strncmp(p,"event",5)||!isdigit((unsigned char)p[5]))continue;
        if(!eq(p,"id/bustype","0005")||!eq(p,"id/vendor","054c")||!eq(p,"id/product","0ce6"))continue;
        ++n;
        if(bound && *bound && eq(p,"uniq",bound))++matched;
    }
    closedir(d);
    if(!n)return 0;
    return n==1&&matched==1?1:2;
}
int main(int argc,char **argv){
    const char *bound=NULL;
    int limit=0;
    for(int i=1;i<argc;i++){
        if(!strcmp(argv[i],"--samples")&&i+1<argc){limit=atoi(argv[++i]);if(limit<=0)return 2;}
        else if(!strcmp(argv[i],"--bound")&&i+1<argc)bound=argv[++i];
        else return 2;
    }
    int previous=-2,seen=0;
    for(;;){
        int state=scan(bound);
        if(state!=previous){
            puts(state<0?"MONITOR_UNAVAILABLE":state==0?"NO_PAD preserve_factory":
                 state==1?"BOUND_PAD observe_only":"UNVERIFIED_PAD preserve_factory");
            fflush(stdout);previous=state;
        }
        if(limit && ++seen>=limit)break;
        sleep(1);
    }
    return previous<0?1:0;
}
