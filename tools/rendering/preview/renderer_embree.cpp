#include "renderer.hpp"
#include "embree4/rtcore.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>

namespace cybr::render {
namespace {
constexpr float pi=3.14159265358979323846f, eps=0.0001f;
using Clock=std::chrono::steady_clock;
double ms(Clock::time_point a,Clock::time_point b){return std::chrono::duration<double,std::milli>(b-a).count();}
template<class T>void reserve_growth(std::vector<T>&v,size_t required){if(required>v.capacity())v.reserve(std::max(required,v.capacity()*2+8));}
Vec3 operator+(Vec3 a,Vec3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
Vec3 operator-(Vec3 a,Vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
Vec3 operator-(Vec3 a){return {-a.x,-a.y,-a.z};}
Vec3 operator*(Vec3 a,float b){return {a.x*b,a.y*b,a.z*b};}
Vec3 operator*(Vec3 a,Vec3 b){return {a.x*b.x,a.y*b.y,a.z*b.z};}
Vec3 operator/(Vec3 a,float b){return a*(1.f/b);}
Vec3& operator+=(Vec3& a,Vec3 b){a=a+b;return a;}
float dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
float length(Vec3 a){return std::sqrt(dot(a,a));}
Vec3 unit(Vec3 a){float l=length(a);return l>1e-20f?a/l:Vec3{0,0,1};}
float component(Vec3 a,int n){return n==0?a.x:n==1?a.y:a.z;}
float maximum(Vec3 a){return std::max(a.x,std::max(a.y,a.z));}
bool finite(Vec3 a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
Vec3 vmin(Vec3 a,Vec3 b){return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
Vec3 vmax(Vec3 a,Vec3 b){return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};}
Vec3 rotate(const Transform&t,Vec3 v){return t.x*v.x+t.y*v.y+t.z*v.z;}
Vec3 inverse_rotate(const Transform&t,Vec3 v){return {dot(t.x,v),dot(t.y,v),dot(t.z,v)};}
void validate_transform(const Transform&t){
 if(!finite(t.x)||!finite(t.y)||!finite(t.z)||!finite(t.translation)||
 std::abs(dot(t.x,t.x)-1)>0.0001f||std::abs(dot(t.y,t.y)-1)>0.0001f||std::abs(dot(t.z,t.z)-1)>0.0001f||
 std::abs(dot(t.x,t.y))>0.0001f||std::abs(dot(t.x,t.z))>0.0001f||std::abs(dot(t.y,t.z))>0.0001f||
 dot(cross(t.x,t.y),t.z)<0.9998f)throw std::invalid_argument("Renderer requires a finite proper rigid transform");
}
void validate_material(const Material&m){if(!finite(m.base_color)||!finite(m.emission)||!std::isfinite(m.roughness)||!std::isfinite(m.metallic)||m.roughness<.025f||m.roughness>1||m.metallic<0||m.metallic>1||m.base_color.x<0||m.base_color.y<0||m.base_color.z<0||maximum(m.base_color)>1||m.emission.x<0||m.emission.y<0||m.emission.z<0)throw std::invalid_argument("Invalid material domain");}
struct Ray {Vec3 o,d,inv; Ray(Vec3 a,Vec3 b):o(a),d(b),inv{1.f/b.x,1.f/b.y,1.f/b.z}{}};
struct Box {
 Vec3 lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
 void add(Vec3 p){lo=vmin(lo,p);hi=vmax(hi,p);} void add(const Box&b){lo=vmin(lo,b.lo);hi=vmax(hi,b.hi);}
 Vec3 center()const{return (lo+hi)*.5f;}
 bool hit(const Ray&r,float far,float&near)const{
  float a=eps,b=far;
  for(int k=0;k<3;k++){
   float d=component(r.d,k),o=component(r.o,k),l=component(lo,k),h=component(hi,k);
   if(std::abs(d)<1e-30f){if(o<l||o>h)return false;continue;}
   float x=(l-o)*component(r.inv,k),y=(h-o)*component(r.inv,k);if(x>y)std::swap(x,y);a=std::max(a,x);b=std::min(b,y);if(a>b)return false;
  }near=a;return true;
 }
};
Box transformed(const Box&b,const Transform&t){Box out;for(int k=0;k<8;k++)out.add(rotate(t,{k&1?b.hi.x:b.lo.x,k&2?b.hi.y:b.lo.y,k&4?b.hi.z:b.lo.z})+t.translation);return out;}
struct Node {Box bounds;uint32_t left=0,right=0,start=0,count=0;int32_t parent=-1;};
struct BVH {
 std::vector<Node> nodes;std::vector<uint32_t> order;std::vector<uint32_t> leaves;
 void build(const std::vector<Box>&boxes,uint32_t leaf_size=4){
  nodes.clear();order.resize(boxes.size());leaves.resize(boxes.size());std::iota(order.begin(),order.end(),0u);
  if(boxes.empty())return;
  nodes.reserve(boxes.size()*2);
  std::function<uint32_t(uint32_t,uint32_t,int32_t)> rec=[&](uint32_t a,uint32_t b,int32_t parent){
   uint32_t id=uint32_t(nodes.size());nodes.emplace_back();nodes[id].parent=parent;Box bb,cb;
   for(uint32_t i=a;i<b;i++){bb.add(boxes[order[i]]);cb.add(boxes[order[i]].center());}nodes[id].bounds=bb;
   if(b-a<=leaf_size){nodes[id].start=a;nodes[id].count=b-a;for(uint32_t i=a;i<b;i++)leaves[order[i]]=id;return id;}
   Vec3 span=cb.hi-cb.lo;int axis=span.y>span.x?1:0;if(span.z>component(span,axis))axis=2;uint32_t mid=(a+b)/2;
   std::nth_element(order.begin()+a,order.begin()+mid,order.begin()+b,[&](uint32_t x,uint32_t y){return component(boxes[x].center(),axis)<component(boxes[y].center(),axis);});
   uint32_t left=rec(a,mid,int32_t(id)),right=rec(mid,b,int32_t(id));nodes[id].left=left;nodes[id].right=right;return id;
  };rec(0,uint32_t(boxes.size()),-1);
 }
 uint32_t refit(uint32_t primitive,const std::vector<Box>&boxes){
  if(nodes.empty()||primitive>=leaves.size())return 0;
  uint32_t node=leaves[primitive],n=0;Box b;
  for(uint32_t i=nodes[node].start;i<nodes[node].start+nodes[node].count;i++)b.add(boxes[order[i]]);
  nodes[node].bounds=b;++n;
  while(nodes[node].parent>=0){node=uint32_t(nodes[node].parent);Box joined=nodes[nodes[node].left].bounds;joined.add(nodes[nodes[node].right].bounds);nodes[node].bounds=joined;++n;}return n;
 }
 void refit_all(const std::vector<Box>&boxes){
  // Construction emitted children after parents. Reverse order therefore
  // refreshes every changed leaf before its ancestors without any reordering.
  for(size_t index=nodes.size();index-->0;){auto&node=nodes[index];Box b;if(node.count){for(uint32_t j=node.start;j<node.start+node.count;j++)b.add(boxes[order[j]]);}else{b=nodes[node.left].bounds;b.add(nodes[node.right].bounds);}node.bounds=b;}
 }
};
struct Triangle {
 Vec3 v,e1,e2,n0,n1,n2,gn;uint32_t material=0;
 bool hit(const Ray&r,float&t,float&u,float&v)const{
  Vec3 p=cross(r.d,e2);float det=dot(e1,p);if(std::abs(det)<1e-12f)return false;float inv=1.f/det;Vec3 s=r.o-this->v;u=dot(s,p)*inv;if(u<0||u>1)return false;Vec3 q=cross(s,e1);v=dot(r.d,q)*inv;if(v<0||u+v>1)return false;float d=dot(e2,q)*inv;if(d<=eps||d>=t)return false;t=d;return true;
 }
};
struct RTCSceneOwner { RTCScene scene=nullptr; explicit RTCSceneOwner(RTCDevice device):scene(rtcNewScene(device)){if(!scene)throw std::runtime_error("Embree scene allocation failed");} ~RTCSceneOwner(){rtcReleaseScene(scene);} };
struct RTCDeviceOwner { static RTCDevice shared_device(){static std::shared_ptr<RTCDeviceTy> shared(rtcNewDevice("threads=8"),[](RTCDevice p){if(p)rtcReleaseDevice(p);});if(shared)rtcRetainDevice(shared.get());return shared.get();} RTCDevice device=nullptr; RTCDeviceOwner():device(shared_device()){if(!device)throw std::runtime_error("Embree device creation failed");if(rtcGetDeviceProperty(device,RTC_DEVICE_PROPERTY_VERSION)!=40303)throw std::runtime_error("This delivered backend is qualified with Embree4.3.3");} ~RTCDeviceOwner(){rtcReleaseDevice(device);} };
struct Geometry {std::shared_ptr<RTCSceneOwner> accelerated;uint64_t id=0,revision=0;MeshData mesh;std::vector<Triangle>tri;BVH bvh;Box bounds;std::vector<uint32_t>instances;};
struct Instance {uint64_t id=0;uint32_t geometry=0;Transform transform;uint32_t geometry_slot=0;};
struct Hit {float t=INFINITY;Vec3 p,n,gn;uint32_t material=0;int32_t light=-1;bool found=false;};
uint32_t hash32(uint32_t x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;x^=x>>16;return x;}
struct RNG {uint32_t s;explicit RNG(uint32_t x):s(hash32(x)|1u){}float next(){s^=s<<13;s^=s>>17;s^=s<<5;return float(s>>8)*(1.f/16777216.f);}};
void frame(Vec3 n,Vec3&t,Vec3&b){t=unit(cross(std::abs(n.z)<.999f?Vec3{0,0,1}:Vec3{0,1,0},n));b=cross(n,t);}
Vec3 cosine_dir(Vec3 n,RNG&r){float a=2*pi*r.next(),q=std::sqrt(r.next());Vec3 t,b;frame(n,t,b);return unit(t*(q*std::cos(a))+b*(q*std::sin(a))+n*std::sqrt(std::max(0.f,1-q*q)));}
Vec3 fresnel(Vec3 f,float c){float t=std::pow(std::clamp(1-c,0.f,1.f),5.f);return f+(Vec3{1,1,1}-f)*t;}
float smith(float nv,float a2){return 2*nv/(nv+std::sqrt(a2+(1-a2)*nv*nv));}
Vec3 brdf(const Material&m,Vec3 n,Vec3 wo,Vec3 wi,float*pdf=nullptr){
 float nv=dot(n,wo),nl=dot(n,wi);if(nv<=0||nl<=0){if(pdf)*pdf=0;return {};}
 Vec3 h=unit(wo+wi);float nh=std::max(0.f,dot(n,h)),vh=std::max(1e-6f,dot(wo,h));float a=m.roughness*m.roughness,a2=a*a;
 float q=(1-nh*nh)+a2*nh*nh,D=a2/(pi*q*q),G=smith(nv,a2)*smith(nl,a2);Vec3 f0=Vec3{.04f,.04f,.04f}*(1-m.metallic)+m.base_color*m.metallic;
 float ps=.25f+.6f*m.metallic;if(pdf)*pdf=ps*D*nh/(4*vh)+(1-ps)*nl/pi;
 Vec3 F=fresnel(f0,vh);Vec3 diffuse=m.base_color*(Vec3{1,1,1}-F)*((1-m.metallic)/pi);return diffuse+F*(D*G/(4*nl*nv));
}
Vec3 sample_brdf(const Material&m,Vec3 n,Vec3 wo,RNG&r,float&pdf,Vec3&f){
 Vec3 wi;float ps=.25f+.6f*m.metallic;
 if(r.next()<ps){float a=m.roughness*m.roughness,u=r.next(),phi=2*pi*r.next();float c=std::sqrt((1-u)/((1-u)+a*a*u)),s=std::sqrt(std::max(0.f,1-c*c));Vec3 t,b;frame(n,t,b);Vec3 h=unit(t*(s*std::cos(phi))+b*(s*std::sin(phi))+n*c);wi=h*(2*dot(wo,h))-wo;}
 else{wi=cosine_dir(n,r);}
 f=brdf(m,n,wo,wi,&pdf);return wi;
}
float balance_power(float a,float b){float aa=a*a,bb=b*b;return aa/(aa+bb+1e-30f);}
std::string json_quote(const std::string&s){std::string r="\"";for(unsigned char c:s){if(c=='\\'||c=='\"'){r+='\\';r+=char(c);}else if(c=='\n')r+="\\n";else if(c<32)r+=' ';else r+=char(c);}return r+'\"';}

class WorkerPool {
 std::vector<std::thread>threads;std::mutex mutex;std::condition_variable start,done;std::function<void(uint32_t)>fn;std::atomic<uint32_t>next{0};uint32_t count=0,pending=0;uint64_t generation=0;bool quit=false;
 public:
 explicit WorkerPool(uint32_t n){for(uint32_t k=0;k<n;k++)threads.emplace_back([this]{uint64_t seen=0;for(;;){std::unique_lock<std::mutex>lock(mutex);start.wait(lock,[&]{return quit||generation!=seen;});if(quit)return;seen=generation;auto job=fn;uint32_t end=count;lock.unlock();for(;;){uint32_t i=next.fetch_add(1,std::memory_order_relaxed);if(i>=end)break;job(i);}lock.lock();if(--pending==0)done.notify_one();}});}
 ~WorkerPool(){{std::lock_guard<std::mutex>lock(mutex);quit=true;}start.notify_all();for(auto&t:threads)t.join();}
 void run(uint32_t n,std::function<void(uint32_t)>job){std::unique_lock<std::mutex>lock(mutex);fn=std::move(job);count=n;next.store(0);pending=uint32_t(threads.size());++generation;start.notify_all();done.wait(lock,[&]{return pending==0;});}
 uint32_t size()const{return uint32_t(threads.size());}
};
uint32_t crc32(const uint8_t*data,size_t n){
 static std::array<std::array<uint32_t,256>,8>tables=[](){std::array<std::array<uint32_t,256>,8>t{};for(uint32_t k=0;k<256;k++){uint32_t c=k;for(int b=0;b<8;b++)c=(c&1)?0xedb88320u^(c>>1):c>>1;t[0][k]=c;}for(uint32_t s=1;s<8;s++)for(uint32_t k=0;k<256;k++)t[s][k]=(t[s-1][k]>>8)^t[0][t[s-1][k]&255];return t;}();
 uint32_t c=~0u;size_t k=0;for(;k+8<=n;k+=8){c^=uint32_t(data[k])|(uint32_t(data[k+1])<<8)|(uint32_t(data[k+2])<<16)|(uint32_t(data[k+3])<<24);c=tables[7][c&255]^tables[6][(c>>8)&255]^tables[5][(c>>16)&255]^tables[4][c>>24]^tables[3][data[k+4]]^tables[2][data[k+5]]^tables[1][data[k+6]]^tables[0][data[k+7]];}for(;k<n;k++)c=tables[0][(c^data[k])&255]^(c>>8);return ~c;
}
void append_be(std::vector<uint8_t>&b,uint32_t n){b.push_back(uint8_t(n>>24));b.push_back(uint8_t(n>>16));b.push_back(uint8_t(n>>8));b.push_back(uint8_t(n));}
void png_chunk(std::vector<uint8_t>&png,const char name[5],const std::vector<uint8_t>&b){append_be(png,uint32_t(b.size()));size_t start=png.size();for(int k=0;k<4;k++)png.push_back(uint8_t(name[k]));png.insert(png.end(),b.begin(),b.end());append_be(png,crc32(png.data()+start,b.size()+4));}
float aces(float x){return std::clamp((x*(2.51f*x+.03f))/(x*(2.43f*x+.59f)+.14f),0.f,1.f);}
uint8_t display(float x,float exposure){
 // Dense interpolated transfer LUT replaces per-channel pow, after ACES.
 // Radiance remains float32; the final file is still ordinary lossless RGB8 PNG.
 static std::array<float,16385>srgb=[](){std::array<float,16385>a{};for(size_t i=0;i<a.size();i++){float t=float(i)/16384.f;a[i]=t<=.0031308f?12.92f*t:1.055f*std::pow(t,1.f/2.4f)-.055f;}return a;}();
 x=aces(std::max(0.f,x*exposure));float q=x*16384.f;uint32_t i=std::min(uint32_t(q),16383u);float f=q-float(i);float s=srgb[i]+(srgb[i+1]-srgb[i])*f;return uint8_t(std::clamp(int(s*255+.5f),0,255));
}
void write_png(const std::string&path,uint32_t w,uint32_t h,const std::vector<Vec3>&pixels,float exposure,WorkerPool&pool){
 std::vector<uint8_t>raw;raw.resize(size_t(h)*(size_t(w)*3+1));
 pool.run(h,[&](uint32_t y){size_t at=size_t(y)*(size_t(w)*3+1);raw[at++]=0;for(uint32_t x=0;x<w;x++){Vec3 p=pixels[size_t(y)*w+x];raw[at++]=display(p.x,exposure);raw[at++]=display(p.y,exposure);raw[at++]=display(p.z,exposure);}});
 std::vector<uint8_t>z{0x78,0x01};z.reserve(raw.size()+((raw.size()+65534)/65535)*5+6);uint32_t a=1,b=0;
 for(size_t start=0;start<raw.size();){uint16_t n=uint16_t(std::min(size_t(65535),raw.size()-start));z.push_back(start+n==raw.size()?1:0);z.push_back(uint8_t(n));z.push_back(uint8_t(n>>8));uint16_t inv=uint16_t(~n);z.push_back(uint8_t(inv));z.push_back(uint8_t(inv>>8));z.insert(z.end(),raw.begin()+start,raw.begin()+start+n);for(size_t k=start;k<start+n;k++){a+=raw[k];b+=a;if((k&4095)==4095){a%=65521;b%=65521;}}a%=65521;b%=65521;start+=n;}append_be(z,(b<<16)|a);
 std::vector<uint8_t>png{137,80,78,71,13,10,26,10},ih;append_be(ih,w);append_be(ih,h);ih.insert(ih.end(),{8,2,0,0,0});png_chunk(png,"IHDR",ih);png_chunk(png,"IDAT",z);png_chunk(png,"IEND",{});
 auto parent=std::filesystem::path(path).parent_path();if(!parent.empty())std::filesystem::create_directories(parent);std::ofstream out(path,std::ios::binary);out.write(reinterpret_cast<const char*>(png.data()),std::streamsize(png.size()));out.close();if(!out)throw std::runtime_error("Could not write PNG: "+path);
}
void write_pfm(const std::string&path,uint32_t w,uint32_t h,const std::vector<Vec3>&pixels){std::ofstream out(path,std::ios::binary);out<<"PF\n"<<w<<" "<<h<<"\n-1.0\n";for(uint32_t y=h;y-->0;)out.write(reinterpret_cast<const char*>(pixels.data()+size_t(y)*w),std::streamsize(w*sizeof(Vec3)));out.close();if(!out)throw std::runtime_error("Could not write PFM");}
void write_u32(std::ostream&o,uint32_t x){char b[4]={char(x),char(x>>8),char(x>>16),char(x>>24)};o.write(b,4);}
void write_u64(std::ostream&o,uint64_t x){write_u32(o,uint32_t(x));write_u32(o,uint32_t(x>>32));}
void write_f32(std::ostream&o,float f){uint32_t u;std::memcpy(&u,&f,4);write_u32(o,u);}
void write_vec(std::ostream&o,Vec3 v){write_f32(o,v.x);write_f32(o,v.y);write_f32(o,v.z);}
uint32_t read_u32(std::istream&i){unsigned char b[4];i.read(reinterpret_cast<char*>(b),4);if(!i)throw std::runtime_error("Truncated scene");return uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);}
uint64_t read_u64(std::istream&i){uint64_t a=read_u32(i),b=read_u32(i);return a|(b<<32);}
float read_f32(std::istream&i){uint32_t u=read_u32(i);float f;std::memcpy(&f,&u,4);return f;}
Vec3 read_vec(std::istream&i){float a=read_f32(i),b=read_f32(i),c=read_f32(i);return {a,b,c};}
} // anonymous

struct Scene::Impl {
 RTCDeviceOwner rtc_device;
 std::shared_ptr<RTCSceneOwner> accelerated_tlas=std::make_shared<RTCSceneOwner>(rtc_device.device);
 std::vector<uint32_t> dirty_instances;uint32_t attached_instance_count=0;
 Impl(){rtcSetSceneFlags(accelerated_tlas->scene,RTC_SCENE_FLAG_DYNAMIC);rtcSetSceneBuildQuality(accelerated_tlas->scene,RTC_BUILD_QUALITY_LOW);}
 void build_acceleration(Geometry&g){
  g.accelerated=std::make_shared<RTCSceneOwner>(rtc_device.device);
  RTCGeometry geo=rtcNewGeometry(rtc_device.device,RTC_GEOMETRY_TYPE_TRIANGLE);
  auto*vertices=static_cast<Vec3*>(rtcSetNewGeometryBuffer(geo,RTC_BUFFER_TYPE_VERTEX,0,RTC_FORMAT_FLOAT3,sizeof(Vec3),g.mesh.positions.size()));
  auto*indices=static_cast<TriangleIndex*>(rtcSetNewGeometryBuffer(geo,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT3,sizeof(TriangleIndex),g.mesh.triangles.size()));
  if(!vertices||!indices){rtcReleaseGeometry(geo);throw std::runtime_error("Embree buffer allocation failed");}
  std::memcpy(vertices,g.mesh.positions.data(),sizeof(Vec3)*g.mesh.positions.size());std::memcpy(indices,g.mesh.triangles.data(),sizeof(TriangleIndex)*g.mesh.triangles.size());
  rtcCommitGeometry(geo);rtcAttachGeometryByID(g.accelerated->scene,geo,0);rtcReleaseGeometry(geo);rtcCommitScene(g.accelerated->scene);
  if(rtcGetDeviceError(rtc_device.device)!=RTC_ERROR_NONE)throw std::runtime_error("Embree child build failed");
 }
 void commit_acceleration(){
  if(dirty_instances.empty())return;
  std::sort(dirty_instances.begin(),dirty_instances.end());dirty_instances.erase(std::unique(dirty_instances.begin(),dirty_instances.end()),dirty_instances.end());
  for(uint32_t i:dirty_instances){const auto&inst=instances[i];bool fresh=i>=attached_instance_count;RTCGeometry geo=fresh?nullptr:rtcGetGeometry(accelerated_tlas->scene,i);
   if(fresh)geo=rtcNewGeometry(rtc_device.device,RTC_GEOMETRY_TYPE_INSTANCE);
   rtcSetGeometryInstancedScene(geo,geometries[inst.geometry].accelerated->scene);
   const auto&t=inst.transform;float m[12]={t.x.x,t.x.y,t.x.z,t.y.x,t.y.y,t.y.z,t.z.x,t.z.y,t.z.z,t.translation.x,t.translation.y,t.translation.z};
   rtcSetGeometryTransform(geo,0,RTC_FORMAT_FLOAT3X4_COLUMN_MAJOR,m);rtcCommitGeometry(geo);
   if(fresh){rtcAttachGeometryByID(accelerated_tlas->scene,geo,i);rtcReleaseGeometry(geo);++attached_instance_count;}
  }
  rtcCommitScene(accelerated_tlas->scene);dirty_instances.clear();
  if(rtcGetDeviceError(rtc_device.device)!=RTC_ERROR_NONE)throw std::runtime_error("Embree instance commit failed");
 }

 std::vector<Material>materials;std::vector<AreaLight>lights;Vec3 environment{.025f,.03f,.04f};float light_scale=1;
 std::vector<Geometry>geometries;std::vector<Instance>instances;std::unordered_map<uint64_t,uint32_t>geometry_map,instance_map;
 std::vector<Box>instance_bounds;BVH tlas;bool tlas_dirty=false;uint64_t revision=1,triangle_total=0;
 bool hit_geometry(uint32_t index,const Ray&r,Hit&hit,bool any=false)const{
  const auto&g=geometries[index];if(g.bvh.nodes.empty())return false;uint32_t stack[96],sp=0;stack[sp++]=0;bool found=false;
  while(sp){uint32_t ni=stack[--sp];const Node&n=g.bvh.nodes[ni];float near;if(!n.bounds.hit(r,hit.t,near))continue;
   if(n.count){for(uint32_t j=n.start;j<n.start+n.count;j++){const Triangle&t=g.tri[g.bvh.order[j]];float dist=hit.t,u,v;if(t.hit(r,dist,u,v)){if(any)return true;hit.t=dist;hit.p=t.v+(t.e1*u+t.e2*v);hit.n=unit(t.n0*(1-u-v)+t.n1*u+t.n2*v);hit.gn=t.gn;hit.material=t.material;hit.light=-1;hit.found=found=true;}}}
   else{float a,b;bool ha=g.bvh.nodes[n.left].bounds.hit(r,hit.t,a),hb=g.bvh.nodes[n.right].bounds.hit(r,hit.t,b);if(ha&&hb){if(a<b){stack[sp++]=n.right;stack[sp++]=n.left;}else{stack[sp++]=n.left;stack[sp++]=n.right;}}else if(ha)stack[sp++]=n.left;else if(hb)stack[sp++]=n.right;}
  }return found;
 }
 bool hit_mesh(const Ray&r,Hit&hit,bool any=false)const{
  // The Embree package does not ship generated config headers. Only the
  // stable scalar-ray prefix and first instance ID are read; generous aligned
  // trailing storage protects against unused instance-array build options.
  struct alignas(16) ScalarHitStorage { RTCRayHit h{}; unsigned char spare[512]; } storage;
  RTCRayHit&rh=storage.h;
  rh.ray.org_x=r.o.x;rh.ray.org_y=r.o.y;rh.ray.org_z=r.o.z;rh.ray.tnear=eps;
  rh.ray.dir_x=r.d.x;rh.ray.dir_y=r.d.y;rh.ray.dir_z=r.d.z;rh.ray.time=0;rh.ray.tfar=hit.t;rh.ray.mask=~0u;rh.ray.id=0;rh.ray.flags=0;
  if(any){rtcOccluded1(accelerated_tlas->scene,&rh.ray,nullptr);return rh.ray.tfar<0;}
  rh.hit.geomID=RTC_INVALID_GEOMETRY_ID;rh.hit.instID[0]=RTC_INVALID_GEOMETRY_ID;
  rtcIntersect1(accelerated_tlas->scene,&rh,nullptr);if(rh.hit.geomID==RTC_INVALID_GEOMETRY_ID)return false;
  const auto&inst=instances[rh.hit.instID[0]];const auto&t=geometries[inst.geometry].tri[rh.hit.primID];float u=rh.hit.u,v=rh.hit.v;
  hit.t=rh.ray.tfar;hit.p=rotate(inst.transform,t.v+(t.e1*u+t.e2*v))+inst.transform.translation;
  hit.n=unit(rotate(inst.transform,unit(t.n0*(1-u-v)+t.n1*u+t.n2*v)));hit.gn=unit(rotate(inst.transform,t.gn));hit.material=t.material;hit.light=-1;hit.found=true;return true;
 }
 bool hit_light(const Ray&r,Hit&h,int32_t ignored_light=-1)const{
  bool found=false;for(uint32_t k=0;k<lights.size();k++){if(int32_t(k)==ignored_light)continue;const auto&l=lights[k];Vec3 n=unit(cross(l.half_u,l.half_v));float den=dot(n,r.d);if(std::abs(den)<1e-7f)continue;float t=dot(l.center-r.o,n)/den;if(t<=eps||t>=h.t)continue;Vec3 rel=r.o+r.d*t-l.center;float u=dot(rel,l.half_u)/dot(l.half_u,l.half_u),v=dot(rel,l.half_v)/dot(l.half_v,l.half_v);if(std::abs(u)<=1&&std::abs(v)<=1){h.t=t;h.p=r.o+r.d*t;h.n=h.gn=n;h.light=int32_t(k);h.found=found=true;}}
  return found;
 }
 bool hit(const Ray&r,Hit&h)const{bool a=hit_mesh(r,h);return hit_light(r,h)||a;}
 Vec3 trace(Ray ray,RNG&r,uint32_t bounces,uint64_t&ray_count,Vec3*guide_normal,float*guide_depth,Vec3*guide_albedo)const{
  Vec3 result{},throughput{1,1,1};float prev_pdf=0;Vec3 previous_origin=ray.o;
  for(uint32_t bounce=0;bounce<bounces;bounce++){
   // Analytic studio area lamps illuminate and reflect, but are not product
   // geometry and do not occlude the primary camera (matching Cycles lamps).
   ++ray_count;Hit h;bool found=bounce?hit(ray,h):hit_mesh(ray,h);
   if(!found){result+=throughput*environment*light_scale;break;}
   if(h.light>=0){const auto&l=lights[size_t(h.light)];float weight=1;
    if(bounce&&prev_pdf>0){float dist2=dot(h.p-previous_origin,h.p-previous_origin),c=std::abs(dot(h.gn,-ray.d)),area=4*length(cross(l.half_u,l.half_v));float pdf=c>1e-8f?dist2/(area*c*float(lights.size())):0;weight=balance_power(prev_pdf,pdf);}
    result+=throughput*l.radiance*(light_scale*weight);break;
   }
   const Material&m=materials.at(h.material);Vec3 n=h.n,gn=h.gn;if(dot(gn,ray.d)>0)gn=-gn;if(dot(n,gn)<0)n=-n;if(dot(n,ray.d)>-.0001f)n=gn;Vec3 wo=-ray.d;
   if(bounce==0){if(guide_normal)*guide_normal=n;if(guide_depth)*guide_depth=h.t;if(guide_albedo)*guide_albedo=m.base_color;}
   result+=throughput*m.emission*light_scale;
   if(!lights.empty()&&light_scale>0){uint32_t li=std::min(uint32_t(r.next()*lights.size()),uint32_t(lights.size()-1));const auto&l=lights[li];Vec3 lp=l.center+l.half_u*(2*r.next()-1)+l.half_v*(2*r.next()-1);Vec3 delta=lp-h.p;float distance=length(delta),distance2=distance*distance;Vec3 wi=delta/distance;float nl=dot(n,wi),lc=std::abs(dot(unit(cross(l.half_u,l.half_v)),-wi));
    if(nl>0&&lc>1e-7f&&dot(gn,wi)>0){Hit shadow;shadow.t=distance-eps*4;++ray_count;Ray shadow_ray(h.p+gn*eps*2,wi);if(!hit_mesh(shadow_ray,shadow,true)&&!hit_light(shadow_ray,shadow,int32_t(li))){float area=4*length(cross(l.half_u,l.half_v)),lp_pdf=distance2/(area*lc*float(lights.size())),bp;Vec3 f=brdf(m,n,wo,wi,&bp);float weight=bounce+1==bounces?1.f:balance_power(lp_pdf,bp);result+=throughput*f*l.radiance*(light_scale*nl*weight/lp_pdf);}}
   }
   float pdf;Vec3 f;Vec3 wi=sample_brdf(m,n,wo,r,pdf,f);float nl=dot(n,wi);if(pdf<=1e-12f||nl<=0||dot(gn,wi)<=0)break;throughput=throughput*f*(nl/pdf);if(!finite(throughput))break;
   if(bounce>=2){float survive=std::clamp(maximum(throughput),.05f,.95f);if(r.next()>survive)break;throughput=throughput/survive;}
   previous_origin=h.p;prev_pdf=pdf;ray=Ray(h.p+gn*eps*2,wi);
  }return result;
 }
};

Scene::Scene():p(new Impl){}Scene::~Scene()=default;Scene::Scene(Scene&&)noexcept=default;Scene&Scene::operator=(Scene&&)noexcept=default;
uint32_t Scene::add_material(const Material&m){validate_material(m);p->materials.push_back(m);++p->revision;return uint32_t(p->materials.size()-1);}
void Scene::set_material(uint32_t i,const Material&m){validate_material(m);p->materials.at(i)=m;++p->revision;}
void Scene::add_light(const AreaLight&l){if(!finite(l.center)||!finite(l.half_u)||!finite(l.half_v)||!finite(l.radiance)||length(l.half_u)<eps||length(l.half_v)<eps||std::abs(dot(unit(l.half_u),unit(l.half_v)))>.0001f||l.radiance.x<0||l.radiance.y<0||l.radiance.z<0)throw std::invalid_argument("Invalid orthogonal area light");p->lights.push_back(l);++p->revision;}
void Scene::set_environment(Vec3 c){if(!finite(c)||c.x<0||c.y<0||c.z<0)throw std::invalid_argument("Invalid environment");p->environment=c;++p->revision;}
void Scene::set_light_scale(float s){if(!std::isfinite(s)||s<0)throw std::invalid_argument("Invalid light scale");p->light_scale=s;++p->revision;}
UpdateReceipt Scene::upsert_geometry(uint64_t id,uint64_t rev,MeshData mesh){
 auto start=Clock::now();std::vector<GeometryUpdate>updates;updates.push_back({id,rev,std::move(mesh)});auto receipt=upsert_geometries(std::move(updates));receipt.elapsed_ms=ms(start,Clock::now());return receipt;
}
UpdateReceipt Scene::upsert_geometries(std::vector<GeometryUpdate>updates){
 auto start=Clock::now();if(updates.empty()||updates.size()>32)throw std::invalid_argument("Geometry transaction must contain 1 through 32 features");
 static_assert(std::is_nothrow_move_constructible<Geometry>::value&&std::is_nothrow_move_assignable<Geometry>::value,"Geometry publication requires noexcept moves");
 std::vector<Geometry>staged;staged.reserve(updates.size());std::vector<uint32_t>targets;targets.reserve(updates.size());std::vector<std::pair<uint32_t,Box>>bounds;std::vector<uint64_t>new_ids;new_ids.reserve(updates.size());std::unordered_set<uint64_t>seen;seen.reserve(updates.size());UpdateReceipt receipt;receipt.geometry_id=updates.size()==1?updates[0].id:0;size_t new_count=0;uint64_t old_triangles=0;
 for(auto&update:updates){auto&mesh=update.mesh;if(!seen.insert(update.id).second)throw std::invalid_argument("Duplicate geometry ID in transaction");if(mesh.positions.empty()||mesh.triangles.empty()||mesh.positions.size()!=mesh.normals.size()||(!mesh.material_ids.empty()&&mesh.material_ids.size()!=mesh.triangles.size()))throw std::invalid_argument("Incomplete display mesh");
  receipt.vertices+=mesh.positions.size();receipt.triangles+=mesh.triangles.size();if(receipt.vertices>10000000||receipt.triangles>10000000)throw std::invalid_argument("Display geometry transaction budget exceeded");
  Geometry g;g.id=update.id;g.revision=update.revision;g.mesh=std::move(mesh);g.tri.resize(g.mesh.triangles.size());std::vector<Box>boxes(g.tri.size());auto found=p->geometry_map.find(g.id);const Geometry*previous=found==p->geometry_map.end()?nullptr:&p->geometries[found->second];bool compatible=previous&&previous->mesh.positions.size()==g.mesh.positions.size()&&previous->mesh.triangles.size()==g.mesh.triangles.size();
  for(size_t j=0;j<g.mesh.positions.size();j++)if(!finite(g.mesh.positions[j])||!finite(g.mesh.normals[j]))throw std::invalid_argument("Nonfinite display vertex");
  for(size_t j=0;j<g.tri.size();j++){auto idx=g.mesh.triangles[j];if(idx.a>=g.mesh.positions.size()||idx.b>=g.mesh.positions.size()||idx.c>=g.mesh.positions.size())throw std::invalid_argument("Display index out of bounds");if(compatible){auto old=previous->mesh.triangles[j];if(old.a!=idx.a||old.b!=idx.b||old.c!=idx.c)compatible=false;}uint32_t mid=g.mesh.material_ids.empty()?0:g.mesh.material_ids[j];if(mid>=p->materials.size())throw std::invalid_argument("Display material missing");Vec3 a=g.mesh.positions[idx.a],b=g.mesh.positions[idx.b],c=g.mesh.positions[idx.c];g.tri[j]={a,b-a,c-a,g.mesh.normals[idx.a],g.mesh.normals[idx.b],g.mesh.normals[idx.c],unit(cross(b-a,c-a)),mid};boxes[j].add(a);boxes[j].add(b);boxes[j].add(c);g.bounds.add(boxes[j]);}
  if(compatible){g.bvh=previous->bvh;g.bvh.refit_all(boxes);++receipt.blas_geometries_refit;receipt.blas_refit=true;}else{g.bvh.build(boxes);++receipt.blas_geometries_rebuilt;receipt.blas_rebuilt=true;}receipt.blas_nodes+=uint32_t(g.bvh.nodes.size());
  if(found==p->geometry_map.end()){targets.push_back(uint32_t(p->geometries.size()+new_count));++new_count;new_ids.push_back(g.id);}
  else{uint32_t target=found->second;if(g.revision<=p->geometries[target].revision)throw std::invalid_argument("Geometry revision must increase");targets.push_back(target);old_triangles+=p->geometries[target].tri.size();if(bounds.size()+p->geometries[target].instances.size()>65536)throw std::invalid_argument("Dependent display instance budget exceeded");for(uint32_t ii:p->geometries[target].instances)bounds.push_back({ii,transformed(g.bounds,p->instances[ii].transform)});}
  p->build_acceleration(g);staged.push_back(std::move(g));
 }
 // Allocation and admission finish before publication. Only affected geometry
 // is staged; accepted unrelated geometry and acceleration data are not copied.
 reserve_growth(p->geometries,p->geometries.size()+new_count);size_t map_required=p->geometry_map.size()+new_count;if(map_required>p->geometry_map.bucket_count()*p->geometry_map.max_load_factor())p->geometry_map.reserve(std::max(map_required,p->geometry_map.size()*2+8));
 size_t inserted=0;try{for(size_t k=0;k<staged.size();k++)if(targets[k]>=p->geometries.size()){p->geometry_map.emplace(staged[k].id,targets[k]);++inserted;}}
 catch(...){for(size_t k=0;k<inserted;k++)p->geometry_map.erase(new_ids[k]);throw;}
 for(size_t k=0;k<staged.size();k++){uint32_t target=targets[k];if(target==p->geometries.size())p->geometries.push_back(std::move(staged[k]));else{staged[k].instances=std::move(p->geometries[target].instances);p->geometries[target]=std::move(staged[k]);}}
 for(const auto&entry:bounds){p->instance_bounds[entry.first]=entry.second;p->dirty_instances.push_back(entry.first);}
 for(const auto&entry:bounds)if(!p->tlas_dirty)receipt.tlas_nodes_refit+=p->tlas.refit(entry.first,p->instance_bounds);
 receipt.blas_geometries_rebuilt=uint32_t(staged.size());receipt.blas_geometries_refit=0;receipt.blas_rebuilt=true;receipt.blas_refit=false;p->triangle_total=p->triangle_total-old_triangles+receipt.triangles;receipt.affected_instances=uint32_t(bounds.size());receipt.scene_revision=++p->revision;receipt.elapsed_ms=ms(start,Clock::now());return receipt;
}
UpdateReceipt Scene::update_instances(std::vector<GeometryUpdate>definitions,std::vector<InstanceUpdate>updates){
 auto start=Clock::now();
 if(definitions.size()>32||updates.empty()||updates.size()>65536)
  throw std::invalid_argument("Instance transaction exceeds32 definitions or65536 explicit members");
 // All IDs, matrices and budgets are admitted before uploading any definition.
 // Existing definitions are immutable through this API: edits use copy-on-write.
 std::unordered_map<uint64_t,uint32_t> new_targets;new_targets.reserve(definitions.size());
 for(size_t k=0;k<definitions.size();k++){
  auto id=definitions[k].id;
  if(p->geometry_map.count(id)||!new_targets.emplace(id,uint32_t(p->geometries.size()+k)).second)
   throw std::invalid_argument("Rebind transaction requires distinct new immutable geometry IDs");
 }
 struct Resolved {uint32_t instance,target;Transform transform;bool rebind;};
 std::vector<Resolved> resolved;resolved.reserve(updates.size());
 std::unordered_set<uint64_t> seen;seen.reserve(updates.size());
 std::unordered_map<uint32_t,size_t> incoming;incoming.reserve(definitions.size()+32);
 std::unordered_set<uint32_t> used_new;used_new.reserve(definitions.size());
 uint32_t rebound=0,poses=0;
 auto same=[](Vec3 a,Vec3 b){return a.x==b.x&&a.y==b.y&&a.z==b.z;};
 for(const auto&u:updates){
  validate_transform(u.transform);
  if(!seen.insert(u.id).second)throw std::invalid_argument("Duplicate instance ID in transaction");
  auto i=p->instance_map.find(u.id);if(i==p->instance_map.end())throw std::invalid_argument("Unknown instance ID in transaction");
  uint32_t target;auto old=p->geometry_map.find(u.geometry_id);
  if(old!=p->geometry_map.end())target=old->second;
  else{auto fresh=new_targets.find(u.geometry_id);if(fresh==new_targets.end())throw std::invalid_argument("Unknown geometry ID in transaction");target=fresh->second;used_new.insert(target);}
  const auto&previous=p->instances[i->second].transform;
  if(!same(previous.x,u.transform.x)||!same(previous.y,u.transform.y)||!same(previous.z,u.transform.z)||!same(previous.translation,u.transform.translation))++poses;
  bool rebind=target!=p->instances[i->second].geometry;
  if(rebind){if(++rebound>32)throw std::invalid_argument("Instance transaction exceeds32 geometry rebindings");++incoming[target];}
  resolved.push_back({i->second,target,u.transform,rebind});
 }
 if(used_new.size()!=definitions.size())throw std::invalid_argument("Every new definition requires a declared bound instance");
 // Reserve all membership and dirty-list storage before any publication. A
 // failed allocation may change capacity, but cannot alter accepted scene data.
 std::vector<std::vector<uint32_t>> new_members(definitions.size());
 for(const auto&entry:incoming){
  if(entry.first<p->geometries.size()){
   auto&members=p->geometries[entry.first].instances;
   reserve_growth(members,members.size()+entry.second);
  }else new_members[entry.first-p->geometries.size()].reserve(entry.second);
 }
 reserve_growth(p->dirty_instances,p->dirty_instances.size()+resolved.size());
 const auto previous_revision=p->revision;const auto first_new=p->geometries.size();
 UpdateReceipt receipt;
 // Native geometry validation and BLAS construction are already transactional.
 // Only fresh IDs are passed here, so no accepted instance can be affected.
 if(!definitions.empty())receipt=upsert_geometries(std::move(definitions));
 // From here onward publication performs only noexcept moves, fixed-index
 // writes and preallocated pushes. No unrelated member list is scanned/copied.
 for(size_t k=0;k<new_members.size();k++)p->geometries[first_new+k].instances=std::move(new_members[k]);
 for(const auto&u:resolved){
  auto&instance=p->instances[u.instance];
  if(u.rebind){
   auto&old=p->geometries[instance.geometry].instances;
   auto last=old.back();old[instance.geometry_slot]=last;p->instances[last].geometry_slot=instance.geometry_slot;old.pop_back();
   auto&next=p->geometries[u.target].instances;
   instance.geometry=u.target;instance.geometry_slot=uint32_t(next.size());next.push_back(u.instance);
  }
  instance.transform=u.transform;p->instance_bounds[u.instance]=transformed(p->geometries[u.target].bounds,u.transform);
  p->dirty_instances.push_back(u.instance);
 }
 for(const auto&u:resolved)if(!p->tlas_dirty)receipt.tlas_nodes_refit+=p->tlas.refit(u.instance,p->instance_bounds);
 receipt.geometry_bindings_changed=rebound;receipt.transforms_changed=poses;
 receipt.affected_instances=uint32_t(resolved.size());receipt.scene_revision=p->revision=previous_revision+1;
 receipt.elapsed_ms=ms(start,Clock::now());return receipt;
}
UpdateReceipt Scene::add_instance(uint64_t id,uint64_t geometry_id,const Transform&t){
 auto start=Clock::now();validate_transform(t);if(p->instance_map.count(id))throw std::invalid_argument("Duplicate instance ID");auto g=p->geometry_map.find(geometry_id);if(g==p->geometry_map.end())throw std::invalid_argument("Unknown geometry ID");uint32_t i=uint32_t(p->instances.size());Box bounds=transformed(p->geometries[g->second].bounds,t);reserve_growth(p->instances,size_t(i)+1);reserve_growth(p->instance_bounds,size_t(i)+1);auto&dependents=p->geometries[g->second].instances;reserve_growth(dependents,dependents.size()+1);if(p->instance_map.size()+1>p->instance_map.bucket_count()*p->instance_map.max_load_factor())p->instance_map.reserve(p->instance_map.size()*2+8);p->instance_map.emplace(id,i);p->instances.push_back({id,g->second,t,uint32_t(dependents.size())});p->instance_bounds.push_back(bounds);dependents.push_back(i);p->dirty_instances.push_back(i);p->tlas_dirty=true;UpdateReceipt r;r.scene_revision=++p->revision;r.affected_instances=1;r.elapsed_ms=ms(start,Clock::now());return r;
}
UpdateReceipt Scene::set_transform(uint64_t id,const Transform&t){auto start=Clock::now();validate_transform(t);auto found=p->instance_map.find(id);if(found==p->instance_map.end())throw std::invalid_argument("Unknown instance ID");uint32_t i=found->second;auto&instance=p->instances[i];instance.transform=t;p->dirty_instances.push_back(i);p->instance_bounds[i]=transformed(p->geometries[instance.geometry].bounds,t);UpdateReceipt r;if(!p->tlas_dirty)r.tlas_nodes_refit=p->tlas.refit(i,p->instance_bounds);r.affected_instances=1;r.scene_revision=++p->revision;r.elapsed_ms=ms(start,Clock::now());return r;}
UpdateReceipt Scene::commit(){auto start=Clock::now();UpdateReceipt r;p->commit_acceleration();if(p->tlas_dirty){p->tlas.build(p->instance_bounds,2);p->tlas_dirty=false;r.tlas_rebuilt=true;}r.scene_revision=p->revision;r.elapsed_ms=ms(start,Clock::now());return r;}
uint64_t Scene::revision()const{return p->revision;}uint64_t Scene::triangle_count()const{return p->triangle_total;}uint64_t Scene::instance_count()const{return p->instances.size();}uint64_t Scene::geometry_count()const{return p->geometries.size();}

bool Scene::write_binary(const std::string&path,std::string*error)const{try{
 auto parent=std::filesystem::path(path).parent_path();if(!parent.empty())std::filesystem::create_directories(parent);std::ofstream o(path,std::ios::binary);o.write("CYBRSCN1",8);write_u32(o,uint32_t(p->materials.size()));write_u32(o,uint32_t(p->geometries.size()));write_u32(o,uint32_t(p->instances.size()));write_u32(o,uint32_t(p->lights.size()));write_vec(o,p->environment);write_f32(o,p->light_scale);
 for(const auto&m:p->materials){write_vec(o,m.base_color);write_f32(o,m.roughness);write_f32(o,m.metallic);write_vec(o,m.emission);}
 for(const auto&g:p->geometries){write_u64(o,g.id);write_u64(o,g.revision);write_u32(o,uint32_t(g.mesh.positions.size()));write_u32(o,uint32_t(g.mesh.triangles.size()));for(size_t j=0;j<g.mesh.positions.size();j++){write_vec(o,g.mesh.positions[j]);write_vec(o,g.mesh.normals[j]);}for(size_t j=0;j<g.mesh.triangles.size();j++){auto t=g.mesh.triangles[j];write_u32(o,t.a);write_u32(o,t.b);write_u32(o,t.c);write_u32(o,g.mesh.material_ids.empty()?0:g.mesh.material_ids[j]);}}
 for(const auto&i:p->instances){write_u64(o,i.id);write_u64(o,p->geometries[i.geometry].id);write_vec(o,i.transform.x);write_vec(o,i.transform.y);write_vec(o,i.transform.z);write_vec(o,i.transform.translation);}
 for(const auto&l:p->lights){write_vec(o,l.center);write_vec(o,l.half_u);write_vec(o,l.half_v);write_vec(o,l.radiance);}o.close();if(!o)throw std::runtime_error("Scene write failed");return true;
 }catch(const std::exception&e){if(error)*error=e.what();return false;}}
bool Scene::read_binary(const std::string&path,std::string*error){try{
 std::ifstream in(path,std::ios::binary);char magic[8];in.read(magic,8);if(!in||std::memcmp(magic,"CYBRSCN1",8))throw std::runtime_error("Unsupported CYBR scene");uint32_t nm=read_u32(in),ng=read_u32(in),ni=read_u32(in),nl=read_u32(in);if(nm>65536||ng>1000000||ni>1000000||nl>64)throw std::runtime_error("Scene admission count limit");Scene staged;staged.set_environment(read_vec(in));staged.set_light_scale(read_f32(in));
 for(uint32_t i=0;i<nm;i++){Material m;m.base_color=read_vec(in);m.roughness=read_f32(in);m.metallic=read_f32(in);m.emission=read_vec(in);staged.add_material(m);}
 for(uint32_t i=0;i<ng;i++){uint64_t id=read_u64(in),rev=read_u64(in);uint32_t nv=read_u32(in),nt=read_u32(in);if(nv>10000000||nt>10000000)throw std::runtime_error("Geometry count limit");MeshData m;m.positions.resize(nv);m.normals.resize(nv);m.triangles.resize(nt);m.material_ids.resize(nt);for(uint32_t j=0;j<nv;j++){m.positions[j]=read_vec(in);m.normals[j]=read_vec(in);}for(uint32_t j=0;j<nt;j++){uint32_t a=read_u32(in),b=read_u32(in),c=read_u32(in);m.triangles[j]={a,b,c};m.material_ids[j]=read_u32(in);}staged.upsert_geometry(id,rev,std::move(m));}
 for(uint32_t i=0;i<ni;i++){uint64_t id=read_u64(in),gid=read_u64(in);Transform t;t.x=read_vec(in);t.y=read_vec(in);t.z=read_vec(in);t.translation=read_vec(in);staged.add_instance(id,gid,t);}
 for(uint32_t i=0;i<nl;i++){AreaLight l;l.center=read_vec(in);l.half_u=read_vec(in);l.half_v=read_vec(in);l.radiance=read_vec(in);staged.add_light(l);}staged.commit();staged.p->revision=std::max(p->revision,staged.p->revision)+1;*this=std::move(staged);return true;
 }catch(const std::exception&e){if(error)*error=e.what();return false;}}

struct Renderer::Impl {
 WorkerPool pool;std::vector<Vec3>sum,pixels,normal,albedo,scratch;std::vector<float>depth;uint32_t width=0,height=0,spp=0;uint64_t scene_revision=0;Camera camera;uint32_t seed=0,max_bounces=0;
 explicit Impl(uint32_t threads):pool(std::clamp(threads,1u,64u)){}
 bool same_camera(const Camera&c)const{return c.eye.x==camera.eye.x&&c.eye.y==camera.eye.y&&c.eye.z==camera.eye.z&&c.target.x==camera.target.x&&c.target.y==camera.target.y&&c.target.z==camera.target.z&&c.up.x==camera.up.x&&c.up.y==camera.up.y&&c.up.z==camera.up.z&&c.vertical_fov_degrees==camera.vertical_fov_degrees;}
};
Renderer::Renderer(uint32_t threads):p(new Impl(threads)){}Renderer::~Renderer()=default;void Renderer::clear_history(){p->spp=0;p->scene_revision=0;}
RenderReceipt Renderer::render(Scene&scene,const RenderRequest&r){
 auto begin=Clock::now();if(!r.width||!r.height||r.width>8192||r.height>8192||!r.samples_per_pixel||r.samples_per_pixel>16384||!r.max_bounces||r.max_bounces>32||r.denoise_iterations>5||!finite(r.camera.eye)||!finite(r.camera.target)||!finite(r.camera.up)||!std::isfinite(r.camera.vertical_fov_degrees)||r.camera.vertical_fov_degrees<=1||r.camera.vertical_fov_degrees>=160||!std::isfinite(r.camera.exposure)||r.camera.exposure<=0)throw std::invalid_argument("Render request outside admitted domain");
 if(length(r.camera.eye-r.camera.target)<eps||length(cross(r.camera.target-r.camera.eye,r.camera.up))<eps)throw std::invalid_argument("Degenerate camera");
 RenderReceipt out;out.backend="cpu_embree_4_3_3_matched_transport";auto acceleration=scene.commit();out.acceleration_ms=acceleration.elapsed_ms;size_t count=size_t(r.width)*r.height;
 bool reset=!r.accumulate||p->width!=r.width||p->height!=r.height||p->scene_revision!=scene.revision()||!p->same_camera(r.camera)||p->seed!=r.seed||p->max_bounces!=r.max_bounces;
 if(p->width!=r.width||p->height!=r.height){p->sum.resize(count);p->pixels.resize(count);p->normal.resize(count);p->albedo.resize(count);p->depth.resize(count);p->scratch.resize(count);p->width=r.width;p->height=r.height;}
 if(reset){std::fill(p->sum.begin(),p->sum.end(),Vec3{});p->spp=0;}p->scene_revision=scene.revision();p->camera=r.camera;p->seed=r.seed;p->max_bounces=r.max_bounces;
 Vec3 forward=unit(r.camera.target-r.camera.eye),right=unit(cross(forward,r.camera.up)),up=cross(right,forward);float scale=std::tan(r.camera.vertical_fov_degrees*pi/360),aspect=float(r.width)/r.height;uint32_t previous_spp=p->spp;std::atomic<uint64_t>rays{0};auto trace_start=Clock::now();
 p->pool.run(r.height,[&](uint32_t y){uint64_t local_rays=0;for(uint32_t x=0;x<r.width;x++){size_t i=size_t(y)*r.width+x;Vec3 sum=p->sum[i];
  for(uint32_t s=0;s<r.samples_per_pixel;s++){uint32_t sample=previous_spp+s;RNG rng(hash32(uint32_t(i))^hash32(sample+0x9e3779b9u)^r.seed);float px=(2*(x+rng.next())/float(r.width)-1)*aspect*scale,py=(1-2*(y+rng.next())/float(r.height))*scale;Ray ray(r.camera.eye,unit(forward+right*px+up*py));Vec3 gn{},ga{};float gd=INFINITY;sum+=scene.p->trace(ray,rng,r.max_bounces,local_rays,s==0?&gn:nullptr,s==0?&gd:nullptr,s==0?&ga:nullptr);if(s==0){p->normal[i]=gn;p->depth[i]=gd;p->albedo[i]=ga;}}
  p->sum[i]=sum;p->pixels[i]=sum/float(previous_spp+r.samples_per_pixel);
 }rays.fetch_add(local_rays,std::memory_order_relaxed);});out.trace_ms=ms(trace_start,Clock::now());p->spp+=r.samples_per_pixel;
 auto denoise_start=Clock::now();for(uint32_t pass=0;pass<r.denoise_iterations;pass++){int step=1<<pass;p->pool.run(r.height,[&](uint32_t y){for(uint32_t x=0;x<r.width;x++){size_t i=size_t(y)*r.width+x;Vec3 value=p->pixels[i];float total=1;Vec3 ni=p->normal[i];float zi=p->depth[i];if(!std::isfinite(zi)){p->scratch[i]=value;continue;}constexpr int dx[8]={-1,1,0,0,-1,1,-1,1},dy[8]={0,0,-1,1,-1,-1,1,1};for(int k=0;k<8;k++){int xx=int(x)+dx[k]*step,yy=int(y)+dy[k]*step;if(xx<0||xx>=int(r.width)||yy<0||yy>=int(r.height))continue;size_t j=size_t(yy)*r.width+uint32_t(xx);if(!std::isfinite(p->depth[j]))continue;float nw=std::pow(std::max(0.f,dot(ni,p->normal[j])),48.f);float zw=std::exp(-std::abs(zi-p->depth[j])/(.001f*zi*step+.02f));Vec3 da=p->albedo[i]-p->albedo[j];float aw=std::exp(-dot(da,da)*16);float weight=nw*zw*aw*(k<4?.5f:.25f);value+=p->pixels[j]*weight;total+=weight;}p->scratch[i]=value/total;}});p->pixels.swap(p->scratch);}out.denoise_ms=ms(denoise_start,Clock::now());
 auto encode_start=Clock::now();if(!r.output_path.empty()){write_png(r.output_path,r.width,r.height,p->pixels,r.camera.exposure,p->pool);if(r.write_linear_pfm)write_pfm(r.output_path+".pfm",r.width,r.height,p->pixels);}out.encode_write_ms=ms(encode_start,Clock::now());out.total_ms=ms(begin,Clock::now());out.scene_revision=scene.revision();out.unique_triangles=scene.triangle_count();out.instances=scene.instance_count();out.rays=rays.load();out.width=r.width;out.height=r.height;out.requested_spp=r.samples_per_pixel;out.accumulated_spp=p->spp;out.threads=p->pool.size();out.max_bounces=r.max_bounces;out.denoise_iterations=r.denoise_iterations;out.history_reset=reset;out.under_one_second=out.total_ms<1000;out.output_path=r.output_path;return out;
}
std::string RenderReceipt::json()const{std::ostringstream o;o<<std::setprecision(10)<<"{\"backend\":"<<json_quote(backend)<<",\"width\":"<<width<<",\"height\":"<<height<<",\"requested_spp\":"<<requested_spp<<",\"accumulated_spp\":"<<accumulated_spp<<",\"max_bounces\":"<<max_bounces<<",\"denoise_iterations\":"<<denoise_iterations<<",\"threads\":"<<threads<<",\"history_reset\":"<<(history_reset?"true":"false")<<",\"scene_revision\":"<<scene_revision<<",\"unique_triangles\":"<<unique_triangles<<",\"instances\":"<<instances<<",\"rays\":"<<rays<<",\"acceleration_ms\":"<<acceleration_ms<<",\"trace_ms\":"<<trace_ms<<",\"denoise_ms\":"<<denoise_ms<<",\"encode_write_ms\":"<<encode_write_ms<<",\"total_ms\":"<<total_ms<<",\"under_one_second\":"<<(under_one_second?"true":"false")<<",\"output_path\":"<<json_quote(output_path)<<",\"latency_scope\":\"resident scene commit, buffer preparation, real transport, optional spatial denoise, tone map, lossless PNG encoding and completed local file write; caller construction separately timed\",\"geometry_authority\":\"resident source mesh; authoritative CAD provenance supplied by caller; no renderer geometry synthesis\",\"gpu_executed\":false}";return o.str();}

bool Scene::export_webgpu(const std::string&directory,std::string*error)const{try{
 if(p->tlas_dirty)throw std::runtime_error("Commit scene before GPU export");
 std::filesystem::create_directories(directory);
 // GPU ABI: float/u32 bit-identical 16-byte vectors, explicit counts and offsets.
 std::ofstream out(std::filesystem::path(directory)/"scene_gpu.bin",std::ios::binary);uint32_t tri_offset=0,node_offset=0;
 std::vector<uint32_t>goff;for(const auto&g:p->geometries){goff.push_back(node_offset);node_offset+=uint32_t(g.bvh.nodes.size());tri_offset+=uint32_t(g.tri.size());}
 out.write("CYBRGPU1",8);write_u32(out,tri_offset);write_u32(out,node_offset);write_u32(out,uint32_t(p->instances.size()));write_u32(out,uint32_t(p->tlas.nodes.size()));write_u32(out,uint32_t(p->materials.size()));write_u32(out,uint32_t(p->lights.size()));write_vec(out,p->environment);write_f32(out,p->light_scale);
 tri_offset=0;node_offset=0;
 for(const auto&g:p->geometries){for(uint32_t j:g.bvh.order){const auto&t=g.tri[j];write_vec(out,t.v);write_u32(out,t.material);write_vec(out,t.e1);write_f32(out,0);write_vec(out,t.e2);write_f32(out,0);write_vec(out,t.n0);write_f32(out,0);write_vec(out,t.n1);write_f32(out,0);write_vec(out,t.n2);write_f32(out,0);}}
 for(const auto&g:p->geometries){for(const auto&n:g.bvh.nodes){write_vec(out,n.bounds.lo);write_u32(out,n.count?tri_offset+n.start:node_offset+n.left);write_vec(out,n.bounds.hi);write_u32(out,n.count?0x80000000u|n.count:node_offset+n.right);}tri_offset+=uint32_t(g.tri.size());node_offset+=uint32_t(g.bvh.nodes.size());}
 for(uint32_t ii:p->tlas.order){const auto&i=p->instances[ii];write_vec(out,i.transform.x);write_u32(out,goff[i.geometry]);write_vec(out,i.transform.y);write_u32(out,uint32_t(i.id));write_vec(out,i.transform.z);write_f32(out,0);write_vec(out,i.transform.translation);write_f32(out,0);}
 for(const auto&n:p->tlas.nodes){write_vec(out,n.bounds.lo);write_u32(out,n.count?n.start:n.left);write_vec(out,n.bounds.hi);write_u32(out,n.count?0x80000000u|n.count:n.right);}
 for(const auto&m:p->materials){write_vec(out,m.base_color);write_f32(out,m.roughness);write_vec(out,m.emission);write_f32(out,m.metallic);}
 for(const auto&l:p->lights){write_vec(out,l.center);write_f32(out,0);write_vec(out,l.half_u);write_f32(out,0);write_vec(out,l.half_v);write_f32(out,0);write_vec(out,l.radiance);write_f32(out,0);}
 out.close();if(!out)throw std::runtime_error("GPU scene export failed");
 std::ofstream layout(std::filesystem::path(directory)/"scene_gpu.layout.json");layout<<"{\"schema\":\"cybr-gpu-layout-v1\",\"scene_revision\":"<<p->revision<<",\"geometries\":[";uint32_t start_tri=0,start_node=0;
 for(size_t k=0;k<p->geometries.size();k++){const auto&g=p->geometries[k];if(k)layout<<',';layout<<"{\"id\":"<<g.id<<",\"revision\":"<<g.revision<<",\"triangle_offset\":"<<start_tri<<",\"triangle_count\":"<<g.tri.size()<<",\"node_offset\":"<<start_node<<",\"node_count\":"<<g.bvh.nodes.size()<<"}";start_tri+=uint32_t(g.tri.size());start_node+=uint32_t(g.bvh.nodes.size());}layout<<"],\"instances\":[";
 for(size_t k=0;k<p->tlas.order.size();k++){const auto&i=p->instances[p->tlas.order[k]];if(k)layout<<',';layout<<"{\"id\":"<<i.id<<",\"geometry_id\":"<<p->geometries[i.geometry].id<<",\"index\":"<<k<<"}";}layout<<"]}";layout.close();if(!layout)throw std::runtime_error("GPU layout export failed");return true;
 }catch(const std::exception&e){if(error)*error=e.what();return false;}}
bool Scene::export_geometry_packet(uint64_t id,const std::string&path,std::string*error)const{try{
 auto it=p->geometry_map.find(id);if(it==p->geometry_map.end())throw std::runtime_error("Unknown geometry packet ID");const auto&g=p->geometries[it->second];auto parent=std::filesystem::path(path).parent_path();if(!parent.empty())std::filesystem::create_directories(parent);std::ofstream out(path,std::ios::binary);out.write("CYBRDEL1",8);write_u64(out,g.id);write_u64(out,g.revision);write_u32(out,uint32_t(g.tri.size()));write_u32(out,uint32_t(g.bvh.nodes.size()));
 for(uint32_t j:g.bvh.order){const auto&t=g.tri[j];write_vec(out,t.v);write_u32(out,t.material);write_vec(out,t.e1);write_f32(out,0);write_vec(out,t.e2);write_f32(out,0);write_vec(out,t.n0);write_f32(out,0);write_vec(out,t.n1);write_f32(out,0);write_vec(out,t.n2);write_f32(out,0);}
 for(const auto&n:g.bvh.nodes){write_vec(out,n.bounds.lo);write_u32(out,n.count?n.start:n.left);write_vec(out,n.bounds.hi);write_u32(out,n.count?0x80000000u|n.count:n.right);}out.close();if(!out)throw std::runtime_error("Geometry packet write failed");return true;
 }catch(const std::exception&e){if(error)*error=e.what();return false;}}
} // namespace cybr::render
