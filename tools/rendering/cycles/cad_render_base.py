"""Render supplied product CAD tessellation with Cycles; create no product shapes.

Run with Blender 4.3.2:
  blender --background --factory-startup -t 8 --python render_product.py -- \
    --scene /tmp/product/scene.json --output /tmp/product/renders \
    --oidn-root /absolute/path/to/oidn_local --python /path/to/python

The only generated geometry is a clearly named photographic studio floor.
Section geometry must already exist in the source; view selections and exploded
placements are explicit presentation operations recorded in each receipt.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import resource
import shutil
import subprocess
import sys
import tempfile
from time import perf_counter

import bpy
import numpy as np
from mathutils import Matrix, Vector


HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
UNIT_FACTORS = {"mm": .001, "cm": .01, "m": 1.}

# These are documented appearance assumptions, not measured product properties.
# Base colours are scene-linear. Engineering dimensions remain supplied geometry.
MATERIAL_PRESETS = {
    "black_anodized_aluminum": {"color": [.014, .017, .020], "metallic": .78,
        "roughness": .30, "anisotropy": .24, "coat": .10,
        "microtexture": {"period_um": 38, "height_um": .35, "roughness_variation": .045}},
    "machined_aluminum": {"color": [.63, .67, .72], "metallic": 1.,
        "roughness": .24, "anisotropy": .52,
        "microtexture": {"period_um": 25, "height_um": .12, "roughness_variation": .045}},
    "brushed_steel": {"color": [.55, .59, .63], "metallic": 1.,
        "roughness": .22, "anisotropy": .40},
    "black_oxide_steel": {"color": [.014, .016, .018], "metallic": .85,
        "roughness": .31, "anisotropy": .15},
    "black_polymer": {"color": [.015, .017, .020], "metallic": 0.,
        "roughness": .39, "ior": 1.47,
        "microtexture": {"period_um": 65, "height_um": 1.2, "roughness_variation": .055}},
    "black_resin": {"color": [.013, .015, .017], "metallic": 0.,
        "roughness": .34, "ior": 1.47,
        "microtexture": {"period_um": 40, "height_um": .65, "roughness_variation": .04}},
    "rubber": {"color": [.007, .008, .010], "metallic": 0.,
        "roughness": .65, "ior": 1.48,
        "microtexture": {"period_um": 90, "height_um": 1.8, "roughness_variation": .06}},
    "optical_glass": {"color": [.985, .995, 1.], "metallic": 0.,
        "roughness": .012, "transmission": 1., "ior": 1.52},
    "screen_glass": {"color": [.985, .995, 1.], "metallic": 0.,
        "roughness": .025, "transmission": 1., "ior": 1.50},
    "screen_inactive": {"color": [.004, .008, .012], "metallic": 0.,
        "roughness": .10, "ior": 1.50, "coat": .25},
    "sensor_cover": {"color": [.037, .055, .049], "metallic": .28,
        "roughness": .07, "ior": 1.52, "coat": .60},
    "pcb_green": {"color": [.013, .105, .039], "metallic": 0.,
        "roughness": .34, "coat": .22},
    "pcb_black": {"color": [.008, .014, .014], "metallic": 0.,
        "roughness": .37, "coat": .16},
    "copper": {"color": [.83, .37, .15], "metallic": 1.,
        "roughness": .24, "anisotropy": .20},
    "gold_contact": {"color": [.83, .56, .19], "metallic": 1.,
        "roughness": .23},
    "solder": {"color": [.59, .61, .64], "metallic": 1., "roughness": .25},
    "ceramic": {"color": [.57, .53, .44], "metallic": 0., "roughness": .31},
    "connector_white": {"color": [.68, .68, .63], "metallic": 0., "roughness": .38},
    "fabric": {"color": [.017, .019, .021], "metallic": 0.,
        "roughness": .80, "sheen": .45,
        "microtexture": {"period_um": 180, "height_um": 5., "roughness_variation": .1}},
    "leather": {"color": [.013, .011, .010], "metallic": 0.,
        "roughness": .48, "coat": .06,
        "microtexture": {"period_um": 320, "height_um": 9., "roughness_variation": .10}},
    "neutral_unknown": {"color": [.22, .24, .26], "metallic": 0., "roughness": .40},
}


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write_json(path, value):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(value, indent=2) + "\n")


def relative_path(base, path):
    value = Path(path)
    return value if value.is_absolute() else base / value


def socket(shader, names, value):
    for name in names if isinstance(names, (tuple, list)) else [names]:
        found = shader.inputs.get(name)
        if found is not None:
            found.default_value = value
            return found
    raise RuntimeError(f"Required shader socket unavailable: {names}")


def texture_image(tree, path, *, name, color_space="Non-Color"):
    """Read an attributed bitmap, without generating or modifying its content."""
    path = Path(path).resolve()
    if not path.is_file():
        raise FileNotFoundError(path)
    node = tree.nodes.new("ShaderNodeTexImage")
    node.name = name
    node.image = bpy.data.images.load(str(path), check_existing=True)
    node.image.colorspace_settings.name = color_space
    node.image.pack()
    node.interpolation = "Linear"
    node.extension = "CLIP"
    uv = tree.nodes.get("Source registered UV")
    if uv is None:
        uv = tree.nodes.new("ShaderNodeUVMap")
        uv.name = "Source registered UV"
        uv.uv_map = "source_uv"
    tree.links.new(uv.outputs["UV"], node.inputs["Vector"])
    return node


def pcb_surface(tree, shader, cfg, base):
    """Shade actual KiCad copper, mask openings and ink on native board faces.

    The maps contain source fabrication artwork. This shader does not claim
    that a bitmap is native copper geometry or an electrical validation.
    """
    artwork = cfg["pcb_artwork"]
    channels = {}
    sources = {}
    if artwork.get("packed_rgb"):
        path = relative_path(base, artwork["packed_rgb"])
        image_node = texture_image(tree, path, name="KiCad copper / mask / ink")
        split = tree.nodes.new("ShaderNodeSeparateColor")
        split.mode = "RGB"
        tree.links.new(image_node.outputs["Color"], split.inputs["Color"])
        channels = dict(zip(("copper", "mask_opening", "silkscreen"),
                            (split.outputs["Red"], split.outputs["Green"], split.outputs["Blue"])))
        sources[str(path.resolve())] = digest(path)
    else:
        for name in ("copper", "mask_opening", "silkscreen"):
            path = relative_path(base, artwork[name])
            node = texture_image(tree, path, name="KiCad " + name)
            channels[name] = node.outputs["Color"]
            sources[str(path.resolve())] = digest(path)

    def mix(name, factor, a, b):
        node = tree.nodes.new("ShaderNodeMixRGB")
        node.name = name
        node.blend_type = "MIX"
        tree.links.new(factor, node.inputs[0])
        for index, value in ((1, a), (2, b)):
            if isinstance(value, (tuple, list)):
                node.inputs[index].default_value = (*value[:3], 1.)
            else:
                tree.links.new(value, node.inputs[index])
        return node.outputs["Color"]

    exposed = tree.nodes.new("ShaderNodeMath")
    exposed.name = "Exposed copper requires copper AND mask opening"
    exposed.operation = "MULTIPLY"
    tree.links.new(channels["copper"], exposed.inputs[0])
    tree.links.new(channels["mask_opening"], exposed.inputs[1])
    green = mix("Copper under translucent green mask", channels["copper"],
                cfg.get("mask_over_laminate", [.0065, .0561, .0296]),
                cfg.get("mask_over_copper", [.0097, .0887, .0423]))
    metal = mix("Actual exposed pads", exposed.outputs[0], green,
                cfg.get("pad_color", [.55, .58, .59]))
    ink = mix("Actual source silkscreen", channels["silkscreen"], metal,
              cfg.get("silkscreen_color", [.72, .72, .66]))
    tree.links.new(ink, shader.inputs["Base Color"])
    metal_scale = tree.nodes.new("ShaderNodeMath")
    metal_scale.operation = "MULTIPLY"
    metal_scale.inputs[1].default_value = .88
    tree.links.new(exposed.outputs[0], metal_scale.inputs[0])
    tree.links.new(metal_scale.outputs[0], shader.inputs["Metallic"])
    roughness = mix("Mask / exposed pad roughness", exposed.outputs[0],
                    [.36, .36, .36], [.24, .24, .24])
    roughness = mix("Ink roughness", channels["silkscreen"], roughness,
                    [.52, .52, .52])
    tree.links.new(roughness, shader.inputs["Roughness"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.name = "Copper relief appearance only; native BRep unchanged"
    bump.inputs["Strength"].default_value = .30
    bump.inputs["Distance"].default_value = 10e-6
    tree.links.new(channels["copper"], bump.inputs["Height"])
    tree.links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return sources


def material(name, definition, *, microtexture=True, base=HERE):
    semantic = definition.get("semantic", name if name in MATERIAL_PRESETS else "neutral_unknown")
    cfg = dict(MATERIAL_PRESETS.get(semantic, MATERIAL_PRESETS["neutral_unknown"]))
    cfg.update(definition)
    color = tuple(float(value) for value in cfg.get("color", [.22, .24, .26]))
    if len(color) not in (3, 4):
        raise ValueError(f"Material {name} needs RGB or RGBA colour")
    rgba = (*color[:3], color[3] if len(color) == 4 else 1.)
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat.diffuse_color = rgba
    tree = mat.node_tree
    shader = tree.nodes.get("Principled BSDF")
    socket(shader, "Base Color", rgba)
    socket(shader, "Metallic", float(cfg.get("metallic", 0.)))
    socket(shader, "Roughness", float(cfg.get("roughness", .4)))
    socket(shader, "IOR", float(cfg.get("ior", 1.5)))
    socket(shader, ("Transmission Weight", "Transmission"), float(cfg.get("transmission", 0.)))
    socket(shader, ("Anisotropic IOR Level", "Anisotropic"), float(cfg.get("anisotropy", 0.)))
    socket(shader, ("Coat Weight", "Clearcoat"), float(cfg.get("coat", 0.)))
    socket(shader, ("Coat Roughness", "Clearcoat Roughness"), float(cfg.get("coat_roughness", .18)))
    socket(shader, ("Sheen Weight", "Sheen"), float(cfg.get("sheen", 0.)))
    if cfg.get("emission"):
        socket(shader, ("Emission Color", "Emission"), (*cfg["emission"][:3], 1.))
        socket(shader, "Emission Strength", float(cfg.get("emission_strength", 1.)))
    if cfg.get("anisotropy", 0.) > 0:
        direction = tree.nodes.new("ShaderNodeVectorTransform")
        direction.name = "Declared local manufacturing direction"
        direction.vector_type = "VECTOR"
        direction.convert_from = "OBJECT"
        direction.convert_to = "WORLD"
        direction.inputs["Vector"].default_value = cfg.get("grain_axis", [1., 0., 0.])
        tree.links.new(direction.outputs["Vector"], shader.inputs["Tangent"])
    micro = cfg.get("microtexture") if microtexture else None
    if micro:
        # Submillimetre material microstructure only. No displacements, modifiers,
        # edge bevels, screw details, or apparent product components are invented.
        geometry = tree.nodes.new("ShaderNodeNewGeometry")
        texture = tree.nodes.new("ShaderNodeTexNoise")
        texture.name = "Declared micrometre surface finish"
        texture.noise_dimensions = "3D"
        texture.inputs["Scale"].default_value = 1. / (float(micro["period_um"]) * 1e-6)
        texture.inputs["Detail"].default_value = 2.
        texture.inputs["Roughness"].default_value = .55
        tree.links.new(geometry.outputs["Position"], texture.inputs["Vector"])
        rough = tree.nodes.new("ShaderNodeMapRange")
        rough.name = "Finish variation around specified roughness"
        variation = float(micro.get("roughness_variation", .04))
        rough.inputs["From Min"].default_value = 0.
        rough.inputs["From Max"].default_value = 1.
        rough.inputs["To Min"].default_value = max(.01, cfg.get("roughness", .4) - variation)
        rough.inputs["To Max"].default_value = min(1., cfg.get("roughness", .4) + variation)
        tree.links.new(texture.outputs["Fac"], rough.inputs["Value"])
        tree.links.new(rough.outputs["Result"], shader.inputs["Roughness"])
        if float(micro.get("height_um", 0.)) > 0:
            bump = tree.nodes.new("ShaderNodeBump")
            bump.name = "Appearance-only finish; no geometric displacement"
            bump.inputs["Strength"].default_value = .35
            bump.inputs["Distance"].default_value = float(micro["height_um"]) * 1e-6
            tree.links.new(texture.outputs["Fac"], bump.inputs["Height"])
            tree.links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    if cfg.get("base_color_image"):
        path = relative_path(base, cfg["base_color_image"])
        node = texture_image(tree, path, name="Attributed base color", color_space="sRGB")
        tree.links.new(node.outputs["Color"], shader.inputs["Base Color"])
        cfg["texture_files_sha256"] = {str(path.resolve()): digest(path)}
    if cfg.get("pcb_artwork"):
        cfg["texture_files_sha256"] = pcb_surface(tree, shader, cfg, base)
    if cfg.get("ink_mask_image"):
        path = relative_path(base, cfg["ink_mask_image"])
        node = texture_image(tree, path, name="Authored product marking; appearance only")
        mix = tree.nodes.new("ShaderNodeMixRGB")
        mix.name = "Declared product ink over native material"
        mix.blend_type = "MIX"
        tree.links.new(node.outputs["Color"], mix.inputs[0])
        original_links = list(shader.inputs["Base Color"].links)
        if original_links:
            original = original_links[0].from_socket
            tree.links.remove(original_links[0])
            tree.links.new(original, mix.inputs[1])
        else:
            mix.inputs[1].default_value = rgba
        mix.inputs[2].default_value = (*cfg.get("ink_color_linear", [.73, .73, .70]), 1.)
        tree.links.new(mix.outputs["Color"], shader.inputs["Base Color"])
        metal = tree.nodes.new("ShaderNodeMath")
        metal.operation = "MULTIPLY_ADD"
        tree.links.new(node.outputs["Color"], metal.inputs[0])
        metal.inputs[1].default_value = -float(cfg.get("metallic", 0.))
        metal.inputs[2].default_value = float(cfg.get("metallic", 0.))
        tree.links.new(metal.outputs[0], shader.inputs["Metallic"])
        cfg.setdefault("texture_files_sha256", {})[str(path.resolve())] = digest(path)
    if cfg.get("watch_finish"):
        from watch_finish import apply_finish
        apply_finish(tree, shader, cfg)
    cfg["name"] = name
    cfg["semantic"] = semantic
    cfg["property_provenance"] = definition.get("property_provenance", "Authored appearance; not measured")
    cfg["microtexture_enabled"] = bool(micro)
    return mat, cfg


def setup_scene(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = args.samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = args.threshold
    scene.cycles.adaptive_min_samples = min(16, args.samples)
    scene.cycles.use_denoising = False
    scene.cycles.max_bounces = 20
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 5
    scene.cycles.transmission_bounces = 16
    scene.cycles.transparent_max_bounces = 8
    scene.cycles.sample_clamp_direct = 0.
    scene.cycles.sample_clamp_indirect = 0.
    scene.cycles.seed = args.seed
    scene.render.threads_mode = "FIXED"
    scene.render.threads = args.threads
    scene.render.resolution_x = args.width
    scene.render.resolution_y = args.height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.color_depth = "8"
    scene.render.film_transparent = False
    scene.render.use_file_extension = True
    scene.render.use_persistent_data = True
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = 0.
    scene.view_settings.gamma = 1.
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.
    world = bpy.data.worlds.new("__studio__ neutral environment")
    world.use_nodes = True
    scene.world = world
    camera_data = bpy.data.cameras.new("__studio__ camera")
    camera = bpy.data.objects.new("__studio__ camera", camera_data)
    scene.collection.objects.link(camera)
    scene.camera = camera
    return scene


class GeometryLoader:
    def __init__(self, scene, manifest, base, args):
        self.scene, self.manifest, self.base, self.args = scene, manifest, base, args
        self.unit = UNIT_FACTORS[manifest.get("units", "mm")]
        self.archives = {}
        self.hashes = {}
        self.materials = {}
        self.material_receipts = {}
        self.records = []
        self.objects = {}
        self.base_matrices = {}
        for name, cfg in manifest.get("materials", {}).items():
            self.materials[name], self.material_receipts[name] = material(
                name, cfg, microtexture=not args.no_microtexture, base=self.base)

    def get_material(self, name):
        name = str(name or "neutral_unknown")
        if name not in self.materials:
            self.materials[name], self.material_receipts[name] = material(
                name, {}, microtexture=not self.args.no_microtexture, base=self.base)
        return self.materials[name]

    def read_array(self, record, field):
        value = record.get(field)
        if value is None:
            return None
        if isinstance(value, str):
            archive = relative_path(self.base, record.get("archive", self.manifest.get("archive", "meshes.npz")))
            key = str(archive.resolve())
            if key not in self.archives:
                self.archives[key] = np.load(archive, allow_pickle=False)
                self.hashes[key] = digest(archive)
            return np.asarray(self.archives[key][value])
        return np.asarray(value)

    def _mesh_cache_key(self, record):
        """Identity of archive arrays and every policy that derives mesh data.

        Inline arrays keep their original fresh-mesh path. Material and normal
        placement belong to objects; only world-space UV projection depends on
        an instance transform while constructing the mesh itself.
        """
        selectors = tuple(record.get(field) for field in ("vertices", "triangles", "normals", "uv"))
        if not all(isinstance(value, str) for value in selectors[:2]):
            return None
        if any(value is not None and not isinstance(value, str) for value in selectors[2:]):
            return None
        archive = relative_path(self.base, record.get("archive", self.manifest.get("archive", "meshes.npz")))
        projection = record.get("uv_projection")
        policies = {"normal_policy": record.get("normal_policy"), "uv_projection": projection}
        if projection and projection.get("space", "world") == "world":
            policies["projection_transform"] = record.get("transform")
        return (str(archive.resolve()), selectors,
                json.dumps(policies, sort_keys=True, separators=(",", ":")))

    def make_mesh(self, name, record):
        verts = self.read_array(record, "vertices")
        triangles = self.read_array(record, "triangles")
        normals = self.read_array(record, "normals")
        if verts is None or triangles is None:
            raise ValueError(f"{name}: missing vertices or triangles")
        if verts.ndim != 2 or verts.shape[1] not in (3, 6):
            raise ValueError(f"{name}: vertices must be N×3 or N×6")
        if triangles.ndim != 2 or triangles.shape[1] != 3:
            raise ValueError(f"{name}: triangles must be M×3")
        if not np.issubdtype(triangles.dtype, np.integer):
            raise ValueError(f"{name}: triangle indices must be integers")
        if not np.isfinite(verts).all():
            raise ValueError(f"{name}: nonfinite source vertices")
        if not len(verts) or not len(triangles):
            raise ValueError(f"{name}: empty source mesh")
        if triangles.min() < 0 or triangles.max() >= len(verts):
            raise ValueError(f"{name}: invalid triangle index")
        if normals is None and verts.shape[1] == 6:
            normals = verts[:, 3:6]
        xyz = np.ascontiguousarray(verts[:, :3] * self.unit, dtype=np.float32)
        mesh = bpy.data.meshes.new(name)
        mesh.vertices.add(len(xyz))
        mesh.vertices.foreach_set("co", xyz.ravel())
        mesh.loops.add(triangles.size)
        mesh.loops.foreach_set("vertex_index", np.asarray(triangles, dtype=np.int32).ravel())
        mesh.polygons.add(len(triangles))
        mesh.polygons.foreach_set("loop_start", np.arange(len(triangles), dtype=np.int32) * 3)
        mesh.polygons.foreach_set("loop_total", np.full(len(triangles), 3, dtype=np.int32))
        mesh.update(calc_edges=True)
        uv = self.read_array(record, "uv")
        projection = record.get("uv_projection")
        if projection:
            if uv is not None:
                raise ValueError(f"{name}: use explicit UV or planar projection, not both")
            xyz_mm = np.asarray(verts[:, :3], dtype=np.float64) * self.unit / .001
            if projection.get("space", "world") == "world" and record.get("transform"):
                transform = np.asarray(record["transform"], dtype=np.float64)
                xyz_mm = xyz_mm @ transform[:3, :3].T + transform[:3, 3] * self.unit / .001
            origin = np.asarray(projection["origin_mm"], dtype=np.float64)
            u, v = (np.asarray(projection[k], dtype=np.float64) for k in ("u_axis", "v_axis"))
            width, height = float(projection["width_mm"]), float(projection["height_mm"])
            if width <= 0 or height <= 0 or not np.allclose([np.linalg.norm(u), np.linalg.norm(v), u @ v], [1., 1., 0.], atol=1e-7):
                raise ValueError(f"{name}: invalid registered planar UV frame")
            uv = np.column_stack(((xyz_mm - origin) @ u / width, (xyz_mm - origin) @ v / height))
        if uv is not None:
            uv = np.asarray(uv, dtype=np.float32)
            if uv.shape != (len(verts), 2) or not np.isfinite(uv).all():
                raise ValueError(f"{name}: source UV must be finite N×2")
            layer = mesh.uv_layers.new(name="source_uv")
            layer.data.foreach_set("uv", uv[triangles.ravel()].ravel())
        if normals is not None:
            normals = np.asarray(normals, dtype=np.float32)
            if normals.shape != (len(verts), 3) or not np.isfinite(normals).all():
                raise ValueError(f"{name}: malformed source normals")
            mesh.polygons.foreach_set("use_smooth", np.ones(len(triangles), dtype=bool))
            mesh.normals_split_custom_set_from_vertices(normals)
            normal_policy = "supplied vertex normals; source split vertices retained"
        elif record.get("normal_policy") == "smooth":
            mesh.polygons.foreach_set("use_smooth", np.ones(len(triangles), dtype=bool))
            normal_policy = "smooth explicitly requested by source manifest"
        else:
            normal_policy = "flat face normals; no invented smoothing"
        return mesh, {"vertices": len(verts), "triangles": len(triangles),
                      "normal_policy": normal_policy, "uv_projection": projection,
                      "source_uv": uv is not None}

    def add_component(self, name, mesh, record, mesh_receipt):
        if name in self.objects:
            raise ValueError(f"Duplicate source component identifier: {name}")
        obj = bpy.data.objects.new(name, mesh)
        self.scene.collection.objects.link(obj)
        transform = np.asarray(record.get("transform", np.eye(4)), dtype=np.float64)
        if transform.shape != (4, 4) or not np.isfinite(transform).all():
            raise ValueError(f"{name}: transform must be finite 4×4")
        transform = transform.copy()
        transform[:3, 3] *= self.unit
        obj.matrix_world = Matrix(transform.tolist())
        mat_name = record.get("material", "neutral_unknown")
        if len(mesh.materials) == 0:
            mesh.materials.append(self.get_material(mat_name))
        # Object material override preserves mesh reuse across actual instances.
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = self.get_material(mat_name)
        obj["source_component"] = name
        obj["source_authority"] = json.dumps(record.get("authority", {}), sort_keys=True)
        self.objects[name] = obj
        self.base_matrices[name] = obj.matrix_world.copy()
        self.records.append({"name": name, "geometry": record.get("geometry", name),
            "material": mat_name, "source_transform": record.get("transform"),
            "authority": record.get("authority", {}), **mesh_receipt})

    def load(self):
        started = perf_counter()
        initial_mesh_count = len(bpy.data.meshes)
        if self.manifest.get("source_glb"):
            path = relative_path(self.base, self.manifest["source_glb"])
            self.hashes[str(path.resolve())] = digest(path)
            bpy.ops.import_scene.gltf(filepath=str(path))
            imported = [obj for obj in self.scene.objects if obj.type == "MESH"]
            glb_scale = float(self.manifest.get("glb_scale_to_meters", 1.))
            if not math.isfinite(glb_scale) or glb_scale <= 0:
                raise ValueError("glb_scale_to_meters must be positive")
            original_world = {obj.name: obj.matrix_world.copy() for obj in imported}
            scale = Matrix.Diagonal(Vector([glb_scale, glb_scale, glb_scale, 1.]))
            rules = self.manifest.get("material_rules", [])
            for obj in imported:
                obj.parent = None
                obj.matrix_world = scale @ original_world[obj.name]
                source_materials = [slot.material.name if slot.material else None for slot in obj.material_slots]
                assigned = None
                for rule in rules:
                    if re.search(rule["pattern"], obj.name, re.IGNORECASE):
                        assigned = rule["material"]
                        break
                if assigned:
                    obj.data.materials.clear()
                    obj.data.materials.append(self.get_material(assigned))
                self.objects[obj.name] = obj
                self.base_matrices[obj.name] = obj.matrix_world.copy()
                self.records.append({"name": obj.name, "vertices": len(obj.data.vertices),
                    "triangles": sum(max(0, len(face.vertices) - 2) for face in obj.data.polygons),
                    "source_materials": source_materials, "material_override": assigned,
                    "normal_policy": "GLB importer preserves supplied normals",
                    "authority": {"source_glb": str(path)}})
        geometries = {}
        for name, record in self.manifest.get("geometries", {}).items():
            geometries[name] = self.make_mesh(name, record)
        for index, record in enumerate(self.manifest.get("components", [])):
            geometry = record["geometry"]
            mesh, receipt = geometries[geometry]
            self.add_component(record.get("name", f"component_{index}"), mesh, record, receipt)
        mesh_cache = {}
        for index, record in enumerate(self.manifest.get("meshes", [])):
            name = record.get("name", f"component_{index}")
            key = self._mesh_cache_key(record)
            if key is not None and key in mesh_cache:
                mesh, receipt = mesh_cache[key]
            else:
                mesh, receipt = self.make_mesh(name, record)
                if key is not None:
                    mesh_cache[key] = (mesh, receipt)
            self.add_component(name, mesh, record, receipt)
        for archive in self.archives.values():
            archive.close()
        self.archives.clear()
        if not self.objects:
            raise ValueError("The supplied product contains no mesh components")
        bpy.context.view_layer.update()
        unique_meshes = len({obj.data.as_pointer() for obj in self.objects.values()})
        self.mesh_reuse_receipt = {
            "instances": len(self.objects),
            "created_meshes": len(bpy.data.meshes) - initial_mesh_count,
            "unique_meshes": unique_meshes,
            "reused_occurrences": len(self.objects) - unique_meshes,
            "source_array_changes": 0,
            "reuse_changes_geometry_or_attributes": False,
        }
        self.load_seconds = perf_counter() - started
        return self

    def pose(self, shot):
        include = shot.get("include")
        include_patterns = shot.get("include_patterns")
        exclude = set(shot.get("exclude", []))
        exclude_patterns = shot.get("exclude_patterns", [])
        transforms = shot.get("component_transforms", {})
        unknown = set(transforms) - set(self.objects)
        if unknown:
            raise ValueError(f"View transform references unknown source components: {sorted(unknown)}")
        visible, changes = [], []
        for name, obj in self.objects.items():
            selected = include is None or name in include
            if include_patterns is not None:
                selected = selected and any(re.search(pattern, name) for pattern in include_patterns)
            selected = selected and name not in exclude and not any(re.search(pattern, name) for pattern in exclude_patterns)
            obj.hide_render = not selected
            obj.matrix_world = self.base_matrices[name].copy()
            if name in transforms:
                entry = transforms[name]
                delta = np.eye(4)
                if "matrix" in entry:
                    delta = np.asarray(entry["matrix"], dtype=float)
                    if delta.shape != (4, 4):
                        raise ValueError(f"{name}: display transform must be 4×4")
                if "translation" in entry:
                    delta[:3, 3] = entry["translation"]
                delta[:3, 3] *= self.unit
                obj.matrix_world = Matrix(delta.tolist()) @ self.base_matrices[name]
                changes.append({"name": name, "display_transform_in_source_units": entry,
                                "changes_authoritative_geometry": False})
            if selected:
                visible.append(obj)
        bpy.context.view_layer.update()
        if not visible:
            raise ValueError("Shot selects no source components")
        return visible, changes


def bounds(objects):
    corners = np.asarray([tuple(obj.matrix_world @ Vector(corner))
                          for obj in objects for corner in obj.bound_box])
    return corners, corners.min(axis=0), corners.max(axis=0)


def place_camera(scene, shot, objects, unit):
    corners, low, high = bounds(objects)
    cfg = shot.get("camera", {})
    target = Vector(cfg.get("target", ((low + high) / (2 * unit)).tolist())) * unit
    eye = Vector(cfg.get("eye", cfg.get("location", [250, -350, 170]))) * unit
    direction = (eye - target).normalized()
    if direction.length < .99:
        raise ValueError("Camera eye and target must be distinct")
    preferred_up = Vector(cfg.get("up", [0, 0, 1])).normalized()
    right = preferred_up.cross(direction)
    if right.length < 1e-6:
        raise ValueError("Camera up must not be parallel to viewing direction")
    right.normalize()
    up = direction.cross(right).normalized()
    orientation = Matrix((right, up, direction)).transposed()
    camera = scene.camera
    camera.data.type = cfg.get("projection", "PERSP")
    camera.data.sensor_fit = "HORIZONTAL"
    camera.data.sensor_width = 36.
    camera.data.lens = float(cfg.get("lens_mm", 60.))
    if "fov" in cfg:
        camera.data.lens = 18. / math.tan(math.radians(float(cfg["fov"])) / 2.)
    tangent_h = 18. / camera.data.lens
    aspect = scene.render.resolution_y / scene.render.resolution_x
    tangent_v = tangent_h * aspect
    if shot.get("fit", True):
        if shot.get("center_visible", True):
            target = Vector((low + high) / 2.)
        relative = corners - np.asarray(target)
        margin = float(shot.get("frame_fill", .82))
        depth = relative @ np.asarray(direction)
        distance = max(float(np.max(np.abs(relative @ np.asarray(right)) / (tangent_h * margin) + depth)),
                       float(np.max(np.abs(relative @ np.asarray(up)) / (tangent_v * margin) + depth)))
        eye = target + direction * distance
        if camera.data.type == "ORTHO":
            camera.data.ortho_scale = max(float(np.ptp(relative @ np.asarray(right))),
                                         float(np.ptp(relative @ np.asarray(up))) / aspect) / margin
    camera.location = eye
    camera.rotation_euler = orientation.to_euler()
    distance = (eye - target).length
    camera.data.clip_start = max(1e-6, distance / 5000.)
    camera.data.clip_end = max(10., distance * 30.)
    camera.data.dof.use_dof = bool(cfg.get("fstop"))
    if camera.data.dof.use_dof:
        camera.data.dof.focus_distance = float(cfg.get("focus_distance", distance / unit)) * unit
        camera.data.dof.aperture_fstop = float(cfg["fstop"])
        camera.data.dof.aperture_blades = 9
    scene.view_settings.exposure = float(cfg.get("exposure", shot.get("exposure", 0.)))
    return {"eye_m": list(eye), "target_m": list(target), "up": list(up),
            "lens_mm": camera.data.lens, "projection": camera.data.type,
            "fstop": cfg.get("fstop"), "geometry_bounds_m": [low.tolist(), high.tolist()]}, target, low, high


def light_studio(scene, shot, target, low, high):
    for obj in list(scene.objects):
        if obj.name.startswith("__studio__") and obj is not scene.camera:
            bpy.data.objects.remove(obj, do_unlink=True)
    style = shot.get("studio", {})
    span = max(.005, float(max(high - low)))
    back = (scene.camera.location - target).normalized()
    right = scene.camera.rotation_euler.to_matrix().col[0]
    up = scene.camera.rotation_euler.to_matrix().col[1]
    background = scene.world.node_tree.nodes["Background"]
    background.inputs["Color"].default_value = (*style.get("world_color", [.70, .75, .82]), 1.)
    background.inputs["Strength"].default_value = float(style.get("world_strength", .18))
    definitions = style.get("lights", [
        {"name": "Large warm key", "offset": [-1.30, 1.65, 1.35], "watts_at_1m_span": 390,
         "color": [1., .94, .86], "size": [1.50, 1.80]},
        {"name": "Cool edge strip", "offset": [1.35, .65, -.8], "watts_at_1m_span": 350,
         "color": [.86, .93, 1.], "size": [.48, 1.55]},
        {"name": "Front reflection card", "offset": [.25, .10, 1.90], "watts_at_1m_span": 85,
         "color": [1., 1., 1.], "size": [1.80, 1.25]},
        {"name": "Overhead gradient", "offset": [-.35, 2.20, -.25], "watts_at_1m_span": 160,
         "color": [1., .98, .93], "size": [1.20, .75]},
    ])
    receipts = []
    for cfg in definitions:
        data = bpy.data.lights.new("__studio__ " + cfg["name"], "AREA")
        data.energy = float(cfg["watts_at_1m_span"]) * span ** 2
        data.color = cfg.get("color", [1., 1., 1.])
        data.shape = "RECTANGLE"
        data.size, data.size_y = (float(value) * span for value in cfg["size"])
        obj = bpy.data.objects.new(data.name, data)
        scene.collection.objects.link(obj)
        rx, uy, bz = cfg["offset"]
        obj.location = target + span * (rx * right + uy * up + bz * back)
        obj.rotation_euler = (target - obj.location).to_track_quat("-Z", "Y").to_euler()
        receipts.append({"name": cfg["name"], "watts": data.energy,
                         "location_m": list(obj.location), "size_m": [data.size, data.size_y],
                         "linear_rgb": list(data.color)})
    if style.get("floor", True):
        floor_z = float(style.get("floor_z_m", low[2] - max(.0001, span * .001)))
        bpy.ops.mesh.primitive_plane_add(size=max(3., span * 200.),
            location=(float(target.x), float(target.y), floor_z))
        floor = bpy.context.object
        floor.name = "__studio__ photographic ground; not product geometry"
        floor_mat, _ = material("__studio__ ground material", {
            "color": style.get("floor_color", [.17, .18, .20]),
            "metallic": 0., "roughness": .56}, microtexture=False)
        floor.data.materials.append(floor_mat)
        receipts.append({"name": "Photographic floor", "z_m": floor_z, "product_geometry": False})
    return receipts


def denoise(scene, raw_exr, output_png, work, args):
    started = perf_counter()
    raw = bpy.data.images.load(str(raw_exr), check_existing=False)
    width, height = raw.size
    pixels = np.empty(width * height * 4, dtype=np.float32)
    raw.pixels.foreach_get(pixels)
    rgba = pixels.reshape(height, width, 4)
    input_path, output_path = work / "radiance.npy", work / "filtered.npy"
    np.save(input_path, rgba, allow_pickle=False)
    process_started = perf_counter()
    subprocess.run([str(args.python), str(HERE / "oidn_filter.py"), str(input_path),
        str(output_path), "--package-root", str(args.oidn_root), "--threads", str(args.threads)], check=True)
    process_seconds = perf_counter() - process_started
    rgba = np.load(output_path, allow_pickle=False)
    receipt = json.loads(output_path.with_suffix(".json").read_text())
    filtered = bpy.data.images.new(output_png.stem + "_OIDN", width=width, height=height,
                                    alpha=True, float_buffer=True)
    filtered.colorspace_settings.name = raw.colorspace_settings.name
    filtered.pixels.foreach_set(rgba.ravel())
    filtered.update()
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    filtered.save_render(str(output_png), scene=scene)
    receipt.update(process_seconds=process_seconds, total_seconds=perf_counter() - started,
        input_colorspace=raw.colorspace_settings.name, view_transform=scene.view_settings.view_transform,
        look=scene.view_settings.look, exposure=scene.view_settings.exposure,
        output_sha256=digest(output_png), raw_exr_sha256=digest(raw_exr))
    bpy.data.images.remove(raw)
    bpy.data.images.remove(filtered)
    if not args.keep_buffers:
        input_path.unlink(missing_ok=True)
        output_path.unlink(missing_ok=True)
        output_path.with_suffix(".json").unlink(missing_ok=True)
    return receipt


def render_shot(scene, loader, name, shot, args):
    started = perf_counter()
    scene.cycles.samples = min(args.samples, int(shot.get("samples", args.samples)))
    scene.cycles.adaptive_min_samples = min(16, scene.cycles.samples)
    scene.render.resolution_x, scene.render.resolution_y = shot.get("resolution", [args.width, args.height])
    folder = args.output / name
    folder.mkdir(parents=True, exist_ok=True)
    work = args.work / name
    work.mkdir(parents=True, exist_ok=True)
    visible, transforms = loader.pose(shot)
    camera, target, low, high = place_camera(scene, shot, visible, loader.unit)
    lights = light_studio(scene, shot, target, low, high)
    write_json(folder / "shot.json", shot)
    if args.save_blend and not getattr(args, "blend_saved", False):
        bpy.ops.wm.save_as_mainfile(filepath=str(work / "scene.blend"), compress=True)
        args.blend_saved = True
    prepare_seconds = perf_counter() - started
    raw_png = folder / "raw.png"
    final_png = folder / "render.png"
    raw_exr = work / "raw.exr"
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.render.filepath = str(raw_png)
    trace_start = perf_counter()
    bpy.ops.render.render(write_still=True)
    path_trace_seconds = perf_counter() - trace_start
    export_start = perf_counter()
    scene.render.image_settings.file_format = "OPEN_EXR"
    scene.render.image_settings.color_depth = "32"
    scene.render.image_settings.exr_codec = "ZIP"
    bpy.data.images["Render Result"].save_render(str(raw_exr), scene=scene)
    hdr_export_seconds = perf_counter() - export_start
    if args.transport_only:
        # Cycles must exit before OIDN is loaded. Keeping a full CAD scene alive
        # beside the filter previously exceeded this host's memory budget.
        extract_start = perf_counter()
        raw = bpy.data.images.load(str(raw_exr), check_existing=False)
        width, height = raw.size
        pixels = np.empty(width * height * 4, dtype=np.float32)
        raw.pixels.foreach_get(pixels)
        np.save(work / "radiance.npy", pixels.reshape(height, width, 4), allow_pickle=False)
        bpy.data.images.remove(raw)
        del pixels
        hdr_export_seconds += perf_counter() - extract_start
        denoise_receipt = {"pending": True, "total_seconds": None,
                           "policy": "after transport Blender exits; sequential isolated process"}
    else:
        denoise_receipt = denoise(scene, raw_exr, final_png, work, args)
    receipt = {
        "shot": name,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "renderer": "Blender Cycles",
        "blender_version": bpy.app.version_string,
        "device": "CPU",
        "threads": args.threads,
        "samples_max": scene.cycles.samples,
        "adaptive_threshold": scene.cycles.adaptive_threshold,
        "adaptive_min_samples": scene.cycles.adaptive_min_samples,
        "resolution": [scene.render.resolution_x, scene.render.resolution_y],
        "bounces": {"max": scene.cycles.max_bounces, "diffuse": scene.cycles.diffuse_bounces,
                     "glossy": scene.cycles.glossy_bounces, "transmission": scene.cycles.transmission_bounces},
        "unit_conversion_to_meters": loader.unit,
        "visible_components": [obj.name for obj in visible],
        "visible_component_count": len(visible),
        "visible_triangles": sum(sum(max(0, len(face.vertices) - 2) for face in obj.data.polygons) for obj in visible),
        "view_kind": shot.get("view_kind", "assembled"),
        "presentation_transforms": transforms,
        "camera": camera,
        "lighting": lights,
        "timing_seconds": {"shot_preparation": prepare_seconds, "path_trace_and_raw_png": path_trace_seconds,
                           "raw_hdr_export": hdr_export_seconds, "denoise_and_final_png": denoise_receipt["total_seconds"],
                           "total_after_geometry_load": perf_counter() - started},
        "peak_process_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        "raw_png": str(raw_png), "raw_png_sha256": digest(raw_png),
        "raw_exr": str(raw_exr), "raw_exr_sha256": digest(raw_exr),
        "final_png": str(final_png), "final_png_sha256": None if args.transport_only else digest(final_png),
        "denoising": denoise_receipt,
        "geometry_modifiers": [],
        "limitations": ["Appearance values are authored estimates unless material provenance states otherwise.",
            "The render is evidence of supplied geometry and light transport, not manufacturing certification.",
            "Denoising can remove fine detail; the unfiltered PNG and linear EXR are retained.",
            "Scene loading performs bounded input-shape checks only; it performs no pairwise CAD audit."],
    }
    write_json(folder / "receipt.json", receipt)
    print("PRODUCT_RENDER_RECEIPT " + json.dumps(receipt), flush=True)
    return receipt


def arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--work", type=Path)
    parser.add_argument("--shots", nargs="+")
    parser.add_argument("--width", type=int, default=1800)
    parser.add_argument("--height", type=int, default=1350)
    parser.add_argument("--samples", type=int, default=64)
    parser.add_argument("--threshold", type=float, default=.025)
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--seed", type=int, default=19)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--oidn-root", type=Path, required=True)
    parser.add_argument("--save-blend", action="store_true")
    parser.add_argument("--keep-buffers", action="store_true")
    parser.add_argument("--no-microtexture", action="store_true")
    parser.add_argument("--transport-only", action="store_true",
                        help="Write linear radiance and exit before isolated OIDN / tonemapping")
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    args = parser.parse_args(argv)
    args.scene = args.scene.resolve()
    args.output = args.output.resolve()
    args.work = (args.work or Path(tempfile.mkdtemp(prefix="product_cycles_", dir="/tmp"))).resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    args.work.mkdir(parents=True, exist_ok=True)
    if not 1 <= args.threads <= 9:
        raise ValueError("This environment allocates at most 9 CPU threads")
    if min(args.width, args.height, args.samples) < 1:
        raise ValueError("Positive resolution and sample count required")
    return args


def main():
    started = perf_counter()
    args = arguments()
    if args.scene.suffix.lower() in (".glb", ".gltf"):
        manifest = {"units": "m", "source_glb": str(args.scene), "shots": {"hero": {}}}
    else:
        manifest = json.loads(args.scene.read_text())
    if manifest.get("units", "mm") not in UNIT_FACTORS:
        raise ValueError("Manifest must explicitly use mm, cm, or m")
    scene = setup_scene(args)
    loader = GeometryLoader(scene, manifest, args.scene.parent, args).load()
    shots = manifest.get("shots") or {
        name: {"camera": camera} for name, camera in manifest.get("cameras", {}).items()}
    shots = shots or {"hero": {}}
    requested = args.shots or list(shots)
    if set(requested) - set(shots):
        raise ValueError("Requested shot does not exist in source manifest")
    load_receipt = {
        "source_manifest": str(args.scene), "source_manifest_sha256": digest(args.scene),
        "source_files_sha256": loader.hashes,
        "renderer_source_sha256": digest(__file__),
        "geometry_load_seconds": loader.load_seconds,
        "component_count": len(loader.objects),
        "components": loader.records,
        "materials": loader.material_receipts,
        "unit_conversion_to_meters": loader.unit,
        "source": manifest.get("source", {}),
        "coordinate_convention": "Source xyz mapped directly to Blender xyz; explicit source-unit to metre scale only. GLB follows Blender's standard glTF import axes.",
    }
    write_json(args.output / "geometry_receipt.json", load_receipt)
    receipts = [render_shot(scene, loader, name, shots[name], args) for name in requested]
    batch = {
        "blender_version": bpy.app.version_string, "python_version": platform.python_version(),
        "threads": args.threads, "geometry_load_seconds": loader.load_seconds,
        "total_seconds_in_blender": perf_counter() - started,
        "cold_process_startup_included": False, "persistent_render_data": True,
        "source_manifest_sha256": digest(args.scene),
        "shots": [{"shot": receipt["shot"], "timing_seconds": receipt["timing_seconds"],
                   "resolution": receipt["resolution"], "samples_max": receipt["samples_max"]} for receipt in receipts],
    }
    write_json(args.output / "batch_receipt.json", batch)
    print("PRODUCT_BATCH_RECEIPT " + json.dumps(batch), flush=True)


if __name__ == "__main__":
    main()
