#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cybr::render {
struct Vec3 { float x=0,y=0,z=0; };
struct TriangleIndex { uint32_t a=0,b=0,c=0; };
struct MeshData {
  std::vector<Vec3> positions, normals;
  std::vector<TriangleIndex> triangles;
  std::vector<uint32_t> material_ids; // one per triangle, or empty => material zero
};
struct GeometryUpdate { uint64_t id=0,revision=0; MeshData mesh; };
struct Transform {
  // Column vectors of a proper orthonormal rigid transform; no scale/shear.
  Vec3 x{1,0,0}, y{0,1,0}, z{0,0,1}, translation{0,0,0};
};
struct InstanceUpdate {
  uint64_t id=0, geometry_id=0;
  Transform transform;
};
struct Material {
  Vec3 base_color{0.65f,0.65f,0.65f};
  float roughness=0.25f, metallic=0;
  Vec3 emission{0,0,0};
};
struct AreaLight { Vec3 center, half_u, half_v, radiance; };
struct Camera {
  Vec3 eye{180,-220,160}, target{0,0,0}, up{0,0,1};
  float vertical_fov_degrees=36, exposure=1;
};
struct UpdateReceipt {
  double elapsed_ms=0;
  uint64_t scene_revision=0;
  uint64_t triangles=0, vertices=0, geometry_id=0;
  uint32_t affected_instances=0, blas_nodes=0, tlas_nodes_refit=0;
  uint32_t geometry_bindings_changed=0, transforms_changed=0;
  uint32_t blas_geometries_rebuilt=0, blas_geometries_refit=0;
  bool blas_rebuilt=false, blas_refit=false, tlas_rebuilt=false;
};
class Scene {
 public:
  Scene(); ~Scene(); Scene(Scene&&) noexcept; Scene& operator=(Scene&&) noexcept;
  Scene(const Scene&)=delete; Scene& operator=(const Scene&)=delete;
  uint32_t add_material(const Material&);
  void set_material(uint32_t,const Material&);
  void add_light(const AreaLight&);
  void set_environment(Vec3);
  void set_light_scale(float);
  UpdateReceipt upsert_geometry(uint64_t id,uint64_t geometry_revision,MeshData mesh);
  UpdateReceipt upsert_geometries(std::vector<GeometryUpdate> updates);
  // New immutable definitions and fixed-membership bindings publish together.
  // Up to32 new definitions/rebindings; up to65536 explicit pose updates.
  UpdateReceipt update_instances(std::vector<GeometryUpdate> definitions,
                                 std::vector<InstanceUpdate> updates);
  UpdateReceipt add_instance(uint64_t instance_id,uint64_t geometry_id,const Transform& = {});
  UpdateReceipt set_transform(uint64_t instance_id,const Transform&);
  UpdateReceipt commit();
  uint64_t revision() const;
  uint64_t triangle_count() const; // unique resident prototype triangles
  uint64_t instance_count() const;
  uint64_t geometry_count() const;
  bool write_binary(const std::string&,std::string* error=nullptr) const;
  bool read_binary(const std::string&,std::string* error=nullptr);
  bool export_webgpu(const std::string& directory,std::string* error=nullptr) const;
  bool export_geometry_packet(uint64_t geometry_id,const std::string& path,std::string* error=nullptr) const;
 private:
  struct Impl; std::unique_ptr<Impl> p;
  friend class Renderer;
};
struct RenderRequest {
  uint32_t width=2200,height=1650,samples_per_pixel=4,max_bounces=4;
  uint32_t seed=17,denoise_iterations=0;
  bool accumulate=false,write_linear_pfm=false;
  Camera camera;
  std::string output_path;
};
struct RenderReceipt {
  double trace_ms=0,denoise_ms=0,encode_write_ms=0,total_ms=0,acceleration_ms=0;
  uint64_t scene_revision=0,unique_triangles=0,instances=0,rays=0;
  uint32_t width=0,height=0,requested_spp=0,accumulated_spp=0,threads=0;
  uint32_t max_bounces=0,denoise_iterations=0;
  bool history_reset=true,under_one_second=false;
  std::string backend="cpu_reference",output_path;
  std::string json() const;
};
class Renderer {
 public:
  explicit Renderer(uint32_t threads=8); ~Renderer();
  Renderer(const Renderer&)=delete; Renderer& operator=(const Renderer&)=delete;
  RenderReceipt render(Scene&,const RenderRequest&);
  void clear_history();
 private:
  struct Impl; std::unique_ptr<Impl> p;
};
} // namespace cybr::render
