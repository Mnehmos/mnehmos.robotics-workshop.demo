// CPU preview renderer. Minimal Embree 4 C ABI declarations for headless builds.
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <omp.h>
using namespace std;
struct Vec {
 float x,y,z;
 Vec operator+(Vec b)const{return {x+b.x,y+b.y,z+b.z};}
 Vec operator-(Vec b)const{return {x-b.x,y-b.y,z-b.z};}
 Vec operator*(float k)const{return {x*k,y*k,z*k};}
 float dot(Vec b)const{return x*b.x+y*b.y+z*b.z;}
 Vec cross(Vec b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
 Vec unit()const{return *this*(1.f/sqrtf(max(1e-14f,dot(*this))));}
};
struct alignas(16) Ray {Vec org;float near;Vec dir;float time;float far;unsigned mask,id,flags;};
struct alignas(16) Hit {Ray r;Vec n;float u,v;unsigned prim,geom,inst[32];};
using Ptr=void*;
extern "C" {
Ptr rtcNewDevice(const char*);Ptr rtcNewScene(Ptr); Ptr rtcNewGeometry(Ptr,int);
void rtcSetSceneBuildQuality(Ptr,int);
void rtcSetGeometryBuildQuality(Ptr,int);
void *rtcSetNewGeometryBuffer(Ptr,int,unsigned,int,size_t,size_t);
void rtcCommitGeometry(Ptr);unsigned rtcAttachGeometry(Ptr,Ptr);void rtcReleaseGeometry(Ptr);
void rtcCommitScene(Ptr);void rtcReleaseScene(Ptr);
void rtcIntersect1(Ptr,Hit*,void*);void rtcOccluded1(Ptr,Ray*,void*);
}
static inline float rng(unsigned& v) {
 v^=v<<13; v^=v>>17; v^=v<<5;
 return v*2.3283064e-10f;
}
float grain(Vec p){
 int i=int(p.x*18),j=int(p.y*18),k=int(p.z*18);
 unsigned n=(unsigned)i*73856093u^(unsigned)j*19349663u^(unsigned)k*83492791u;
 return rng(n)-.5f;
}
static Ptr device=nullptr;
extern "C" void paint(Vec* xyz,int nv,int* triangles,int nt,unsigned* colors,Vec* cam,float width,int w,int h,int spp,int ao,unsigned char* rgb){
 if(!device)device=rtcNewDevice("threads=7");
 Ptr scene=rtcNewScene(device),geom=rtcNewGeometry(device,0);
 rtcSetSceneBuildQuality(scene,0);rtcSetGeometryBuildQuality(geom,0);
 memcpy(rtcSetNewGeometryBuffer(geom,1,0,0x9003,12,nv),xyz,nv*12);
 memcpy(rtcSetNewGeometryBuffer(geom,0,0,0x5003,12,nt),triangles,nt*12);
 rtcCommitGeometry(geom);rtcAttachGeometry(scene,geom);rtcReleaseGeometry(geom);rtcCommitScene(scene);
 Vec eye=cam[0],aim=cam[1],axis=cam[2],forward=(aim-eye).unit(),right=forward.cross(axis).unit(),up=right.cross(forward);
 Vec light=Vec{.49f,-.57f,1}.unit();
 float scale=width/w;
 #pragma omp parallel for schedule(dynamic,4) num_threads(8)
 for(int y=0;y<h;y++)for(int x=0;x<w;x++){
    unsigned randstate=1+((x+y*w)*13843673u);
    Vec sum{};
    for(int s=0;s<spp;s++){
        float u=rng(randstate),v=rng(randstate);
        if(spp==2){u=.25f+.5f*s;v=u;}
        Vec target=aim+right*((x+u-w*.5f)*scale)+up*((h*.5f-y-v)*scale);
        Vec dir=(target-eye).unit();
        Hit hit;
        hit.geom=~0u;hit.inst[0]=~0u;hit.r={eye,.001f,dir,0,100000,~0u,0,0};
        rtcIntersect1(scene,&hit,nullptr);
        if(hit.geom==~0u){sum=sum+Vec{185,207,222}-Vec{105,74,44}*dir.z;continue;}
        unsigned col=colors[hit.prim];
        Vec albedo{float(col>>16&255),float(col>>8&255),float(col&255)};
        Vec pos=eye+dir*hit.r.far,n=hit.n.unit();if(n.dot(dir)>0)n=n*-1;
        Vec org=pos+n*.0025f;
        auto lit=[&](Vec d,float dist){Ray shadow{org,.001f,d,0,dist,~0u,0,0};rtcOccluded1(scene,&shadow,nullptr);return shadow.far>0.f;};
        float occ=0;
        for(int l=0;l<ao;l++){
            float phi=(l+rng(randstate))*6.2831853f/ao,z=rng(randstate)*2-1,rr=sqrtf(1-z*z);
            Vec d=(n+Vec{rr*cosf(phi),rr*sinf(phi),z}).unit();
            if(!lit(d,2+18*rng(randstate)))occ++;
        }
        float soft=1-.58f*occ/max(1,ao);
        float sun=max(0.f,n.dot(light));
        if(sun>0&&!lit(light,5000))sun=0;
        float diffuse=.67f+.17f*n.z+.5f*sun+.12f*max(0.f,n.dot(Vec{-.8f,-.6f,0}));
        float shine=powf(max(0.f,n.dot((light-dir).unit())),22);
        float edge=powf(1-abs(n.dot(dir)),4);
        float noise=grain(pos);
        if(col==0x999b98){
            float seams=min(abs(remainderf(pos.x,120)),abs(remainderf(pos.y,120)));
            if(seams<.17f)diffuse*=.60f;
            noise+=.95f*sinf(pos.x*.11f+sinf(pos.y*.4f))*sinf(pos.y*.22f);
        }
        Vec c=albedo*(diffuse*soft+.035f*noise);
        bool metal=(col>>24);
        c=c+Vec{.82f,.91f,1}*((metal?35:16)*edge+shine*(metal?88:25)*sun+9*(1-sun))*soft;
        if(metal)c=c+Vec{24,28,38}*(max(0.f,n.z)*soft);
        sum=sum+c;
    }
    int ix=(y*w+x)*3;
    for(int k=0;k<3;k++)rgb[ix+k]=(unsigned char)clamp((&sum.x)[k]/spp,0.f,255.f);
 }
 rtcReleaseScene(scene);
}
