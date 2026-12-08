#include "renderer.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <cstring>
#include <vector>

using namespace cybr::render;
static std::string quote(const std::string&s){std::string o="\"";for(char c:s){if(c=='\\'||c=='\"')o+='\\';if(c=='\n')o+="\\n";else o+=c;}return o+'\"';}
static void require(bool ok,const std::string&message){if(!ok)throw std::runtime_error(message);}
template<class T>static T read_value(std::istream&i){T v{};i.read(reinterpret_cast<char*>(&v),sizeof(T));require(bool(i),"Truncated geometry packet");return v;}
static Vec3 read_vector(std::istream&i){return {read_value<float>(i),read_value<float>(i),read_value<float>(i)};}
static GeometryUpdate read_geometry(std::istream&in,uint64_t&total_vertices,uint64_t&total_triangles){
 GeometryUpdate u;u.id=read_value<uint64_t>(in);u.revision=read_value<uint64_t>(in);
 uint32_t nv=read_value<uint32_t>(in),nt=read_value<uint32_t>(in);total_vertices+=nv;total_triangles+=nt;
 require(nv>=3&&nt>0&&total_vertices<=10000000&&total_triangles<=10000000,"Geometry packet exceeds bounded payload");
 u.mesh.positions.reserve(nv);u.mesh.normals.reserve(nv);u.mesh.triangles.reserve(nt);u.mesh.material_ids.reserve(nt);
 for(uint32_t v=0;v<nv;v++){u.mesh.positions.push_back(read_vector(in));u.mesh.normals.push_back(read_vector(in));}
 for(uint32_t t=0;t<nt;t++){u.mesh.triangles.push_back({read_value<uint32_t>(in),read_value<uint32_t>(in),read_value<uint32_t>(in)});u.mesh.material_ids.push_back(read_value<uint32_t>(in));}
 return u;
}
static std::vector<GeometryUpdate> read_updates(const std::string&path){
 std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open geometry packet");char magic[8];in.read(magic,8);require(bool(in)&&std::memcmp(magic,"CYBRUPD1",8)==0,"Wrong geometry packet magic");
 uint32_t count=read_value<uint32_t>(in);require(count>0&&count<=32,"Geometry update group exceeds32 variants");std::vector<GeometryUpdate> updates;updates.reserve(count);uint64_t nv=0,nt=0;
 for(uint32_t j=0;j<count;j++)updates.push_back(read_geometry(in,nv,nt));
 require(in.peek()==std::char_traits<char>::eof(),"Unexpected trailing geometry payload");return updates;
}
struct InstancePacket {std::vector<GeometryUpdate>definitions;std::vector<InstanceUpdate>updates;};
static InstancePacket read_instances(const std::string&path){
 std::ifstream in(path,std::ios::binary);require(bool(in),"Cannot open instance packet");char magic[8];in.read(magic,8);
 require(bool(in)&&std::memcmp(magic,"CYBRREB1",8)==0,"Wrong instance packet magic");
 uint32_t ng=read_value<uint32_t>(in),ni=read_value<uint32_t>(in);
 require(ng<=32&&ni>0&&ni<=65536,"Instance packet exceeds bounded definition/member counts");
 InstancePacket out;out.definitions.reserve(ng);out.updates.reserve(ni);uint64_t nv=0,nt=0;
 for(uint32_t k=0;k<ng;k++)out.definitions.push_back(read_geometry(in,nv,nt));
 for(uint32_t k=0;k<ni;k++){InstanceUpdate u;u.id=read_value<uint64_t>(in);u.geometry_id=read_value<uint64_t>(in);
  u.transform.x=read_vector(in);u.transform.y=read_vector(in);u.transform.z=read_vector(in);u.transform.translation=read_vector(in);out.updates.push_back(u);}
 require(in.peek()==std::char_traits<char>::eof(),"Unexpected trailing instance payload");return out;
}

int main(int argc,char**argv){
 try{
  auto started=std::chrono::steady_clock::now();std::string scene_file,commands_file;uint32_t threads=8;
  for(int k=1;k<argc;k++){std::string a=argv[k];if(a=="--scene"&&k+1<argc)scene_file=argv[++k];else if(a=="--commands"&&k+1<argc)commands_file=argv[++k];else if(a=="--threads"&&k+1<argc)threads=uint32_t(std::stoul(argv[++k]));else if(a=="--help"){std::cout<<"cybr_render --scene accepted.cgs [--commands commands.txt] [--threads 8]\nCommands: camera ex ey ez tx ty tz ux uy uz fov exposure; render quoted.png w h spp bounces denoise seed accumulate pfm; transform instance_id xx xy xz yx yy yz zx zy zz tx ty tz; light_scale s; environment r g b; material id r g b roughness metallic; export_gpu quoted_directory; save_scene quoted.cgs; instance_group quoted.bin; geometry_group quoted.bin; clear; quit\n";return 0;}else throw std::runtime_error("Unknown or incomplete argument: "+a);}
  require(!scene_file.empty(),"An accepted source scene is required (--scene)");Scene scene;std::string error;require(scene.read_binary(scene_file,&error),error);Renderer renderer(threads);Camera camera;double cold_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
  std::cout<<std::setprecision(10)<<"{\"event\":\"resident_scene_ready\",\"backend\":\"cpu_embree_4_3_3_matched_transport\",\"gpu_executed\":false,\"cold_scene_and_workers_ms\":"<<cold_ms<<",\"unique_triangles\":"<<scene.triangle_count()<<",\"geometry_resources\":"<<scene.geometry_count()<<",\"instances\":"<<scene.instance_count()<<",\"source\":"<<quote(scene_file)<<"}"<<std::endl;
  std::ifstream command_stream;if(!commands_file.empty()){command_stream.open(commands_file);require(bool(command_stream),"Could not open commands");}std::istream&input=commands_file.empty()?std::cin:command_stream;std::string line;
  while(std::getline(input,line)){
   if(line.empty()||line[0]=='#')continue;auto request_started=std::chrono::steady_clock::now();std::istringstream s(line);std::string command;s>>command;
   try{
    if(command=="quit")break;
    if(command=="camera"){s>>camera.eye.x>>camera.eye.y>>camera.eye.z>>camera.target.x>>camera.target.y>>camera.target.z>>camera.up.x>>camera.up.y>>camera.up.z>>camera.vertical_fov_degrees>>camera.exposure;require(bool(s),"camera requires eye, target, up, fov and exposure");renderer.clear_history();}
    else if(command=="render"){RenderRequest r;r.camera=camera;int accumulate=0,pfm=0;s>>std::quoted(r.output_path)>>r.width>>r.height>>r.samples_per_pixel>>r.max_bounces>>r.denoise_iterations>>r.seed>>accumulate>>pfm;require(bool(s),"render requires path, width, height, spp, bounces, denoise, seed, accumulate, pfm");r.accumulate=accumulate!=0;r.write_linear_pfm=pfm!=0;auto result=renderer.render(scene,r);std::string j=result.json();j.pop_back();double request_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-request_started).count();std::cout<<j<<",\"command_request_to_image_ms\":"<<request_ms<<"}"<<std::endl;continue;}
    else if(command=="transform"){uint64_t id;Transform t;s>>id>>t.x.x>>t.x.y>>t.x.z>>t.y.x>>t.y.y>>t.y.z>>t.z.x>>t.z.y>>t.z.z>>t.translation.x>>t.translation.y>>t.translation.z;require(bool(s),"transform requires id and 12 rigid transform values");auto r=scene.set_transform(id,t);std::cout<<"{\"event\":\"transform\",\"elapsed_ms\":"<<r.elapsed_ms<<",\"affected_instances\":"<<r.affected_instances<<",\"tlas_nodes_refit\":"<<r.tlas_nodes_refit<<",\"scene_revision\":"<<r.scene_revision<<"}"<<std::endl;continue;}
    else if(command=="geometry_group"){std::string path;s>>std::quoted(path);require(bool(s),"geometry_group requires packet path");auto updates=read_updates(path);auto r=scene.upsert_geometries(std::move(updates));std::cout<<"{\"event\":\"geometry_group\",\"elapsed_ms\":"<<r.elapsed_ms<<",\"affected_instances\":"<<r.affected_instances<<",\"tlas_nodes_refit\":"<<r.tlas_nodes_refit<<",\"blas_geometries_rebuilt\":"<<r.blas_geometries_rebuilt<<",\"blas_geometries_refit\":"<<r.blas_geometries_refit<<",\"scene_revision\":"<<r.scene_revision<<"}"<<std::endl;continue;}
    else if(command=="instance_group"){std::string path;s>>std::quoted(path);require(bool(s),"instance_group requires packet path");auto packet=read_instances(path);auto r=scene.update_instances(std::move(packet.definitions),std::move(packet.updates));std::cout<<"{\"event\":\"instance_group\",\"elapsed_ms\":"<<r.elapsed_ms<<",\"affected_instances\":"<<r.affected_instances<<",\"geometry_bindings_changed\":"<<r.geometry_bindings_changed<<",\"transform_updates\":"<<r.transforms_changed<<",\"tlas_nodes_refit\":"<<r.tlas_nodes_refit<<",\"blas_geometries_rebuilt\":"<<r.blas_geometries_rebuilt<<",\"geometry_resources\":"<<scene.geometry_count()<<",\"unique_triangles\":"<<scene.triangle_count()<<",\"scene_revision\":"<<r.scene_revision<<"}"<<std::endl;continue;}
    else if(command=="light_scale"){float scale;s>>scale;require(bool(s),"light_scale requires scalar");scene.set_light_scale(scale);}
    else if(command=="environment"){Vec3 e;s>>e.x>>e.y>>e.z;require(bool(s),"environment requires rgb");scene.set_environment(e);}
    else if(command=="material"){uint32_t id;Material m;s>>id>>m.base_color.x>>m.base_color.y>>m.base_color.z>>m.roughness>>m.metallic;require(bool(s),"material requires id rgb roughness metallic");scene.set_material(id,m);}
    else if(command=="clear")renderer.clear_history();
    else if(command=="export_gpu"){std::string path;s>>std::quoted(path);require(bool(s),"export_gpu requires directory");scene.commit();require(scene.export_webgpu(path,&error),error);}
    else if(command=="save_scene"){std::string path;s>>std::quoted(path);require(bool(s),"save_scene requires path");require(scene.write_binary(path,&error),error);}
    else throw std::runtime_error("Unknown command: "+command);
    double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-request_started).count();std::cout<<"{\"event\":"<<quote(command)<<",\"elapsed_ms\":"<<elapsed<<",\"scene_revision\":"<<scene.revision()<<"}"<<std::endl;
   }catch(const std::exception&e){std::cout<<"{\"event\":\"request_error\",\"command\":"<<quote(command)<<",\"error\":"<<quote(e.what())<<",\"scene_revision\":"<<scene.revision()<<",\"geometry_resources\":"<<scene.geometry_count()<<"}"<<std::endl;continue;}
  }return 0;
 }catch(const std::exception&e){std::cerr<<"Renderer error: "<<e.what()<<"\n";return 1;}
}
