"""Build a self-contained WebGL2 inspector for exported native CYBR geometry.

Usage:
    python make_inspector.py build/pen/scene.json \
        build/pen/inspection_section/scene.json --out review/pen_inspector.html

This is an explicit representation-delivery tool. It reads the arrays already
exported by the native construction pipeline, embeds those arrays unchanged,
and adds selection/navigation UI. It does not construct or repair CAD, fetch
models, audit relationships, or benchmark the photographic renderer.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import html
import json
from pathlib import Path
import time

import numpy as np


def _packed_resource(vertices, triangles):
    vertices = np.asarray(vertices, dtype='<f4', order='C')
    triangles = np.asarray(triangles, dtype='<u4', order='C')
    if vertices.ndim != 2 or vertices.shape[1] != 6 or not len(vertices):
        raise ValueError('Expected native positions and normals in an N×6 array')
    if triangles.ndim != 2 or triangles.shape[1] != 3 or not len(triangles):
        raise ValueError('Expected native triangle indices in an N×3 array')
    if not np.isfinite(vertices).all() or int(triangles.max()) >= len(vertices):
        raise ValueError('The exported display arrays cannot be represented safely')
    vertex_bytes, triangle_bytes = vertices.tobytes(), triangles.tobytes()
    digest = hashlib.sha256(vertex_bytes + triangle_bytes).hexdigest()
    return digest, {
        'vertices': base64.b64encode(vertex_bytes).decode('ascii'),
        'triangles': base64.b64encode(triangle_bytes).decode('ascii'),
        'vertexCount': len(vertices),
        'triangleCount': len(triangles),
        'bytes': len(vertex_bytes) + len(triangle_bytes),
        'bounds': [vertices[:, :3].min(axis=0).tolist(),
                   vertices[:, :3].max(axis=0).tolist()],
    }


def _world_bounds(bounds, transform):
    low, high = bounds
    corners = np.array([[x, y, z, 1.] for x in (low[0], high[0])
                        for y in (low[1], high[1]) for z in (low[2], high[2])])
    world = (transform @ corners.T).T[:, :3]
    return [world.min(axis=0).tolist(), world.max(axis=0).tolist()]


def collect_scenes(paths, *, view_overrides=None):
    """Copy native display resources once and preserve authored ownership paths."""
    resources, resource_lookup, scenes = [], {}, []
    for path in paths:
        path = Path(path).resolve()
        source = json.loads(path.read_text())
        shots = source.get('shots', {})
        view_record = None
        override_path = (view_overrides or {}).get(str(path))
        if override_path is not None:
            from tools.rendering.view_overrides import load_view_overrides, apply_view_override
            patches, identity = load_view_overrides(override_path, shots)
            shots = {name: apply_view_override(shot, patches.get(name, {}))
                     for name, shot in shots.items()}
            view_record = {**identity, 'shot_patches': patches,
                           'scope': 'Presentation only; original native geometry and placements retained'}
        if source.get('units') != 'mm':
            raise ValueError(f'{path}: this inspector requires explicit mm units')
        archives, local_resources, meshes = {}, {}, []
        ownership = {}
        for node in source.get('hierarchy', []):
            for identity in node['instances']:
                ownership[identity] = node['path']
        try:
            for record in source['meshes']:
                archive_path = (path.parent / record['archive']).resolve()
                if archive_path not in archives:
                    archives[archive_path] = np.load(archive_path, allow_pickle=False)
                archive = archives[archive_path]
                key = (archive_path, record['vertices'], record['triangles'])
                if key not in local_resources:
                    digest, packed = _packed_resource(archive[record['vertices']],
                                                      archive[record['triangles']])
                    if digest not in resource_lookup:
                        resource_lookup[digest] = len(resources)
                        resources.append(packed)
                    local_resources[key] = resource_lookup[digest]
                resource_id = local_resources[key]
                transform = np.asarray(record['transform'], dtype=float)
                if transform.shape != (4, 4) or not np.isfinite(transform).all():
                    raise ValueError('Expected a finite exported 4×4 placement')
                authored_path = record.get('feature_path') or ownership.get(record['name'])
                declared = bool(authored_path)
                # Legacy pilot groups remain explicitly labeled as grouping,
                # never inferred to be a functional ownership hierarchy.
                if not authored_path:
                    authored_path = ['Display groups', record.get('group') or 'Ungrouped']
                meshes.append({
                    'name': record['name'], 'resource': resource_id,
                    'matrix': transform.T.ravel().tolist(),
                    'bounds': _world_bounds(resources[resource_id]['bounds'], transform),
                    'material': record['material'], 'group': record.get('group', ''),
                    'role': record.get('role', ''), 'path': authored_path,
                    'declaredOwnership': declared,
                    'authority': record.get('geometry_authority', ''),
                    'chordMm': record.get('display_chord_mm'),
                    'displayEvidence': record.get('display_evidence', {}),
                })
        finally:
            for archive in archives.values():
                archive.close()
        ids = {m['resource'] for m in meshes}
        scenes.append({
            'title': source.get('title', path.parent.name),
            'label': path.parent.name,
            'units': 'mm', 'revision': source.get('revision'),
            'meshes': meshes, 'materials': source['materials'],
            'shots': shots, 'source': source.get('source', {}),
            'viewOverrides': view_record,
            'counts': {
                'parts': len(meshes), 'resources': len(ids),
                'uniqueTriangles': sum(resources[i]['triangleCount'] for i in ids),
                'triangleOccurrences': sum(resources[m['resource']]['triangleCount'] for m in meshes),
                'displayBytes': sum(resources[i]['bytes'] for i in ids),
            },
        })
    return {'scenes': scenes, 'resources': resources,
            'format': 'cybrgeo.offline_native_inspector.v1',
            'representation': 'Exported native display arrays; no imported or added product geometry'}


HTML = r'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__ · native geometry inspector</title>
<style>
:root{color-scheme:dark;--bg:#0c1117;--panel:#131b24;--line:#293746;--ink:#e4ebf1;--dim:#93a5b7;--accent:#89d3bd}
*{box-sizing:border-box}html,body{margin:0;height:100%;overflow:hidden;background:var(--bg);color:var(--ink);font:13px/1.5 system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
button,select,input{font:inherit}button,select{color:var(--ink);background:#1b2835;border:1px solid #3b4a5b;border-radius:6px;padding:7px 10px}button{cursor:pointer}button:hover,button:focus-visible{border-color:var(--accent);background:#253746}button:disabled{opacity:.4;cursor:default}button[aria-pressed=true]{background:#274c46;border-color:#5c9f8c}select{max-width:100%}input[type=checkbox]{accent-color:var(--accent)}
header{height:70px;display:flex;align-items:center;justify-content:space-between;gap:20px;padding:12px 20px;border-bottom:1px solid var(--line);background:#101820}header h1{font-size:15px;font-weight:650;letter-spacing:.03em;margin:0}.eyebrow{color:var(--accent);font-size:10px;font-weight:700;letter-spacing:.15em;text-transform:uppercase}.subtitle{color:var(--dim);font-size:11px}#layout{height:calc(100% - 70px);display:grid;grid-template-columns:minmax(0,1fr) 320px}#viewport{position:relative;min-width:0;overflow:hidden;background:radial-gradient(ellipse at 50% 36%,#26323f,#10171f 80%)}#canvas{display:block;width:100%;height:100%;touch-action:none;outline:none}#toolbar{position:absolute;top:15px;left:15px;right:15px;display:flex;flex-wrap:wrap;gap:6px;pointer-events:none}#toolbar>*{pointer-events:auto}#toolbar select{max-width:210px;background:#15212bea}#legend{position:absolute;bottom:15px;left:17px;color:#adbdca;font-size:11px;pointer-events:none;max-width:calc(100% - 100px);text-shadow:0 1px 3px #000}#legend strong{color:#eff4f7;font-weight:500}#axes{position:absolute;bottom:13px;right:14px;width:75px;height:75px;pointer-events:none}#loading{position:absolute;inset:0;display:grid;place-content:center;text-align:center;padding:30px;background:#111b24f2;z-index:5}#loading.hidden{display:none}#loading strong{font-size:19px}#loading p{max-width:540px;color:var(--dim)}#error{display:none;white-space:pre-wrap;color:#ffc0b8}aside{background:var(--panel);border-left:1px solid var(--line);overflow:auto;min-height:0;padding:17px 16px 25px}section{margin:0 0 19px}section+section{border-top:1px solid var(--line);padding-top:15px}h2{font-size:11px;letter-spacing:.11em;text-transform:uppercase;color:var(--dim);font-weight:650;margin:0 0 9px}label.full{display:block;margin:8px 0 4px;color:var(--dim);font-size:11px}select.full{width:100%}.facts{display:grid;grid-template-columns:1fr 1fr;gap:9px 12px}.fact{border:1px solid #2a3947;border-radius:6px;padding:7px 9px}.fact strong{display:block;font-size:18px;font-weight:550;line-height:1.2}.fact span{font-size:10px;color:var(--dim)}#tree{max-height:37vh;min-height:90px;overflow:auto;padding-right:3px}.tree-node{padding:2px 0 2px 12px;border-left:1px solid #2a3947;margin-left:4px}.tree-head{display:flex;align-items:center;gap:5px;margin:3px 0}.tree-head button{background:none;border:0;padding:2px 3px;text-align:left;min-width:0;font-size:11px;color:#c4d3de}.tree-head .count{margin-left:auto;font-size:10px;color:#758a9d}.part-row{display:flex;align-items:flex-start;gap:5px;padding:3px 3px 3px 0;border-radius:4px}.part-row input,.tree-head input{flex:none;margin:3px 1px 0 0}.part-row button{border:0;background:none;padding:0;text-align:left;font-size:10px;color:#aabcca;overflow-wrap:anywhere;line-height:1.45}.part-row.selected{background:#2b4544}.part-row.selected button{color:#d2f7e9}.part-row button:hover{color:#fff}.actions{display:flex;flex-wrap:wrap;gap:6px}.actions button{font-size:11px;padding:5px 8px}#selection{font-size:11px;overflow-wrap:anywhere;color:#b6c7d4;min-height:70px}#selection strong{color:#e5f1f4}#selection dl{display:grid;grid-template-columns:75px 1fr;gap:4px;margin:10px 0}#selection dt{color:var(--dim)}#selection dd{margin:0}.note{font-size:10px;line-height:1.6;color:#8da1b3}.status{color:#8da1b3;font-size:11px}#search{width:100%;border:1px solid #3b4a5b;border-radius:5px;background:#111b25;color:var(--ink);padding:7px 8px;margin-bottom:8px}details summary{cursor:pointer;color:#b4c6d4;font-size:11px}#sourceText{font-size:10px;line-height:1.6;white-space:pre-wrap;color:#8da1b3;margin-top:8px}.toggle{display:flex;align-items:center;gap:6px;font-size:11px;color:#a8bdcd;margin:8px 0}#mobilePanel{display:none}.scale{display:inline-block;border-bottom:2px solid #d2dee6;line-height:1.3;padding-bottom:4px;margin-top:7px;min-width:25px;text-align:center}
@media(max-width:780px){header{height:62px;padding:10px 14px}header h1{font-size:12px}.subtitle{font-size:10px}#layout{height:calc(100% - 62px);grid-template-columns:1fr}aside{position:absolute;z-index:3;right:0;top:62px;bottom:0;width:min(320px,86vw);box-shadow:-10px 0 35px #0007;display:none}aside.open{display:block}#mobilePanel{display:block;font-size:11px}#toolbar{right:12px;left:12px;top:12px}#toolbar select{max-width:140px}#toolbar button{font-size:11px;padding:6px 8px}#legend{font-size:10px}}
</style>
</head>
<body>
<header><div><div class="eyebrow">CYBR GEO · native inspection</div><h1 id="heading">__TITLE__</h1><div class="subtitle">Same exported geometry · offline WebGL2 · dimensions in mm</div></div><button id="mobilePanel" type="button">Parts &amp; detail</button></header>
<div id="layout">
<main id="viewport">
  <canvas id="canvas" tabindex="0" aria-label="Interactive native CAD inspection; drag to orbit, shift-drag to pan, scroll to zoom"></canvas>
  <div id="toolbar"><button id="reset">Reset / fit all</button><button id="fit">Fit visible</button><select id="shot" aria-label="Authored camera view"></select><button id="isolateTop">Isolate selected</button><button id="showAllTop">Show all</button></div>
  <div id="legend"><div><strong>Shaded geometry inspection</strong> · not the photoreal renderer benchmark</div><div>Drag: orbit · Shift / right drag: pan · Scroll / pinch: zoom · Click: select · F: fit · Esc: clear</div><div id="visibleStats"></div><div id="scale" class="scale"></div></div>
  <canvas id="axes" width="150" height="150" aria-hidden="true"></canvas>
  <div id="loading"><strong id="loadTitle">Loading native geometry</strong><p id="loadMessage">Decoding embedded source arrays. No network connection is used.</p><p id="error"></p></div>
</main>
<aside id="sidebar">
  <section><h2>Model state</h2><select id="scene" class="full" aria-label="Model state"></select><div id="stateNote" class="note" style="margin-top:8px"></div></section>
  <section><h2>Geometry delivered</h2><div id="counts" class="facts"></div><div id="bounds" class="note" style="margin-top:8px"></div></section>
  <section><h2>Actual ownership / parts</h2><input id="search" placeholder="Filter part or hierarchy…" aria-label="Filter native parts"><div id="tree"></div><div class="actions" style="margin-top:10px"><button id="isolate">Isolate selected</button><button id="hide">Hide selected</button><button id="showAll">Show all</button></div><div class="note" style="margin-top:7px">A checkbox controls an actual exported part or subtree. Select a name to highlight its source geometry.</div></section>
  <section><h2>Selected geometry</h2><div id="selection">Select a part or ownership branch.</div><div class="actions"><button id="fitSelection">Fit selection</button><button id="clearSelection">Clear selection</button></div></section>
  <section><h2>Inspection display</h2><label class="toggle"><input id="flat" type="checkbox">Facet normals instead of native normals</label><label class="toggle"><input id="neutral" type="checkbox">Neutral material for surface inspection</label><div class="note">Simple directional shading uses the exported material color and native normals. No photographic lighting, texture, denoising, or extra product geometry is added.</div></section>
  <section><details><summary>Source, scope and limits</summary><div id="sourceText"></div></details></section>
</aside>
</div>
<script id="native-data" type="application/json">__DATA__</script>
<script>
'use strict';
(() => {
const data=JSON.parse(document.getElementById('native-data').textContent);
const $=id=>document.getElementById(id), canvas=$('canvas'), countFmt=n=>n.toLocaleString('en-US');
const gl=canvas.getContext('webgl2',{alpha:true,antialias:true,depth:true,preserveDrawingBuffer:false});
const GPU_BUDGET=256*1024*1024;
let scene, meshes=[], selected=new Set(), visible=[], camera, sceneIndex=0, requested=false;
let gpu=new Map(), picking=null, frameNumber=0, lastFrameMs=0;
const root={children:new Map(),indices:[],name:'Model',path:[]};
const rows=[], branchRows=[];
const state={flat:false,neutral:false};
const V={
 add:(a,b)=>a.map((x,i)=>x+b[i]),sub:(a,b)=>a.map((x,i)=>x-b[i]),
 mul:(a,s)=>a.map(x=>x*s),dot:(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),
 cross:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],
 len:a=>Math.hypot(...a),unit:a=>{const n=Math.hypot(...a)||1;return a.map(x=>x/n);}
};
function fail(error){$('loadTitle').textContent='The inspection view could not open';$('loadMessage').textContent='The source file is unchanged. WebGL2 and sufficient graphics memory are required.';$('error').style.display='block';$('error').textContent=String(error.message||error);$('loading').classList.remove('hidden');console.error(error);}
if(!gl){fail(new Error('WebGL2 is unavailable in this browser. Try a current desktop browser with hardware acceleration.'));return;}
const shader=(kind,source)=>{const s=gl.createShader(kind);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(s));return s;};
function program(vs,fs){const p=gl.createProgram(),v=shader(gl.VERTEX_SHADER,vs),f=shader(gl.FRAGMENT_SHADER,fs);gl.attachShader(p,v);gl.attachShader(p,f);gl.linkProgram(p);gl.deleteShader(v);gl.deleteShader(f);if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(p));return p;}
const VS=`#version 300 es
precision highp float;
layout(location=0) in vec3 aPosition;
layout(location=1) in vec3 aNormal;
uniform mat4 uVP;
uniform mat4 uModel;
out vec3 vNormal;
out vec3 vPosition;
void main(){vec4 p=uModel*vec4(aPosition,1.0);vPosition=p.xyz;vNormal=mat3(uModel)*aNormal;gl_Position=uVP*p;}`;
const FS=`#version 300 es
precision highp float;
in vec3 vNormal;
in vec3 vPosition;
uniform vec3 uColor;
uniform vec3 uEye;
uniform vec3 uRight;
uniform vec3 uUp;
uniform float uMetal;
uniform float uRough;
uniform bool uSelected;
uniform bool uFlat;
out vec4 outColor;
void main(){
 vec3 N=normalize(uFlat?cross(dFdx(vPosition),dFdy(vPosition)):vNormal);
 if(!gl_FrontFacing)N=-N;
 vec3 V=normalize(uEye-vPosition);
 vec3 L=normalize(V*.5+uUp*.95-uRight*.65);
 vec3 L2=normalize(V*.25+uRight*.9+uUp*.15);
 float diff=max(dot(N,L),0.0),fill=max(dot(N,L2),0.0);
 float hemi=.36+.20*max(N.z,0.0);
 vec3 c=uColor*(hemi+.65*diff+.25*fill);
 vec3 H=normalize(V+L),F0=mix(vec3(.05),uColor,uMetal);
 float exponent=mix(160.0,12.0,clamp(uRough,0.0,1.0));
 float spec=pow(max(dot(N,H),0.0),exponent);
 c+=F0*spec*mix(.9,1.65,uMetal);
 float rim=pow(1.0-max(dot(N,V),0.0),3.0);
 c+=uColor*.11*rim;
 if(uSelected)c=mix(c,vec3(.25,.8,.67),.23)+vec3(.07,.17,.12)*rim;
 c=c/(vec3(.65)+c);
 outColor=vec4(pow(clamp(c,0.0,1.0),vec3(1.0/2.2)),1.0);
}`;
const PICK_FS=`#version 300 es
precision highp float;
uniform vec3 uId;
out vec4 outColor;
void main(){outColor=vec4(uId,1.0);}`;
let main,pick,loc,ploc;
try{main=program(VS,FS);pick=program(VS,PICK_FS);loc={};for(const n of ['uVP','uModel','uColor','uEye','uRight','uUp','uMetal','uRough','uSelected','uFlat'])loc[n]=gl.getUniformLocation(main,n);ploc={};for(const n of ['uVP','uModel','uId'])ploc[n]=gl.getUniformLocation(pick,n);}catch(e){fail(e);return;}
gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.disable(gl.CULL_FACE);
function decode64(text){const raw=atob(text),bytes=new Uint8Array(raw.length);for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i);return bytes.buffer;}
function loadResource(id){
 if(gpu.has(id))return gpu.get(id);
 const r=data.resources[id],vertices=new Float32Array(decode64(r.vertices)),triangles=new Uint32Array(decode64(r.triangles));
 const vao=gl.createVertexArray();gl.bindVertexArray(vao);
 const vb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,vb);gl.bufferData(gl.ARRAY_BUFFER,vertices,gl.STATIC_DRAW);
 gl.enableVertexAttribArray(0);gl.vertexAttribPointer(0,3,gl.FLOAT,false,24,0);gl.enableVertexAttribArray(1);gl.vertexAttribPointer(1,3,gl.FLOAT,false,24,12);
 const ib=gl.createBuffer();gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,ib);gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,triangles,gl.STATIC_DRAW);
 gl.bindVertexArray(null);
 const out={vao,vb,ib,count:r.triangleCount*3};gpu.set(id,out);return out;
}
function discardUnused(ids){for(const [id,r] of gpu){if(ids.has(id))continue;gl.deleteVertexArray(r.vao);gl.deleteBuffer(r.vb);gl.deleteBuffer(r.ib);gpu.delete(id);}}
function mergeBounds(indices){const low=[Infinity,Infinity,Infinity],high=[-Infinity,-Infinity,-Infinity];for(const i of indices){const b=meshes[i].activeBounds||meshes[i].bounds;for(let k=0;k<3;k++){low[k]=Math.min(low[k],b[0][k]);high[k]=Math.max(high[k],b[1][k]);}}if(!Number.isFinite(low[0]))return [[-1,-1,-1],[1,1,1]];return [low,high];}
function metrics(bounds){const center=V.mul(V.add(bounds[0],bounds[1]),.5),span=V.sub(bounds[1],bounds[0]);return {center,span,radius:Math.max(V.len(span)*.5,.0001)};}
function visibleIndices(){return visible.flatMap((v,i)=>v?[i]:[]);}
function identity(){return [1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];}
function multiply(a,b){const o=new Float32Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)for(let k=0;k<4;k++)o[c*4+r]+=a[k*4+r]*b[c*4+k];return o;}
function lookAt(eye,target){const z=V.unit(V.sub(eye,target)),x=V.unit(V.cross([0,0,1],z)),y=V.cross(z,x);return {m:new Float32Array([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-V.dot(x,eye),-V.dot(y,eye),-V.dot(z,eye),1]),right:x,up:y};}
function perspective(fovy,aspect,near,far){const f=1/Math.tan(fovy/2),nf=1/(near-far);return new Float32Array([f/aspect,0,0,0,0,f,0,0,0,0,(far+near)*nf,-1,0,0,2*far*near*nf,0]);}
function eyePosition(){const c=camera,cp=Math.cos(c.elevation);return V.add(c.target,[c.distance*cp*Math.cos(c.azimuth),c.distance*cp*Math.sin(c.azimuth),c.distance*Math.sin(c.elevation)]);}
function matrices(){const eye=eyePosition(),view=lookAt(eye,camera.target),forward=V.unit(V.sub(camera.target,eye));let nearest=Infinity,farthest=0;for(let i=0;i<meshes.length;i++){if(!visible[i])continue;const b=meshes[i].activeBounds||meshes[i].bounds;for(const x of [b[0][0],b[1][0]])for(const y of [b[0][1],b[1][1]])for(const z of [b[0][2],b[1][2]]){const depth=V.dot(V.sub([x,y,z],eye),forward);nearest=Math.min(nearest,depth);farthest=Math.max(farthest,depth);}}const near=Math.max(.00002,Number.isFinite(nearest)&&nearest>0?nearest*.8:camera.distance*.001),far=Math.max(farthest*1.15,near*2,camera.distance);return {eye,view,vp:multiply(perspective(camera.fov,canvas.width/canvas.height,near,far),view.m)};}
function cameraFrom(eye,target,fov){const d=V.sub(eye,target),dist=Math.max(V.len(d),.01);return {target:[...target],distance:dist,azimuth:Math.atan2(d[1],d[0]),elevation:Math.asin(Math.max(-.998,Math.min(.998,d[2]/dist))),fov:fov||Math.PI/5};}
function fitIndices(indices,keepDirection=true){if(!indices.length)return;const m=metrics(mergeBounds(indices));if(!camera||!keepDirection)camera=cameraFrom(V.add(m.center,[m.radius*1.7,-m.radius*2.3,m.radius*1.6]),m.center,Math.PI/5);camera.target=m.center;const aspect=canvas.clientWidth/Math.max(1,canvas.clientHeight),half=Math.min(camera.fov/2,Math.atan(Math.tan(camera.fov/2)*aspect));camera.distance=m.radius/Math.sin(half)*1.13;requestDraw();}
function transformedBounds(b,m){const low=[Infinity,Infinity,Infinity],high=[-Infinity,-Infinity,-Infinity];for(const x of [b[0][0],b[1][0]])for(const y of [b[0][1],b[1][1]])for(const z of [b[0][2],b[1][2]]){const p=[m[0]*x+m[4]*y+m[8]*z+m[12],m[1]*x+m[5]*y+m[9]*z+m[13],m[2]*x+m[6]*y+m[10]*z+m[14]];for(let k=0;k<3;k++){low[k]=Math.min(low[k],p[k]);high[k]=Math.max(high[k],p[k]);}}return [low,high];}
function applyShot(name){const s=scene.shots[name];if(!s)return;visible=meshes.map(m=>(!s.include||s.include.includes(m.name))&&(!s.exclude||!s.exclude.includes(m.name)));for(const m of meshes){const override=s.component_transforms&&s.component_transforms[m.name];if(override){const raw=Array.isArray(override)?override:(override.matrix||null);const column=raw?(Array.isArray(raw[0])?raw[0].map((_,i)=>raw.map(r=>r[i])).flat():raw):identity();if(override.translation){column[12]=override.translation[0];column[13]=override.translation[1];column[14]=override.translation[2];}m.activeMatrix=multiply(column,m.model);m.activeBounds=transformedBounds(data.resources[m.resource].bounds,m.activeMatrix);}else{m.activeMatrix=null;m.activeBounds=null;}}
 const c=s.camera||{},bounds=metrics(mergeBounds(visibleIndices())),target=c.target||bounds.center,eye=c.eye||V.add(target,[bounds.radius,-bounds.radius*2,bounds.radius]);const aspect=canvas.clientWidth/Math.max(1,canvas.clientHeight),sensor=36/aspect;const fov=2*Math.atan(sensor/(2*(c.lens_mm||60)));camera=cameraFrom(eye,target,fov);if(s.fit!==false)fitIndices(visibleIndices());refreshTree();refreshStats();requestDraw();}
function clearPoses(){for(const m of meshes){m.activeMatrix=null;m.activeBounds=null;}}
function reset(){clearPoses();visible=meshes.map(()=>true);selected.clear();$('shot').value='';camera=null;fitIndices(meshes.map((_,i)=>i),false);refreshTree();refreshSelection();refreshStats();}
function select(indices){selected=new Set(indices);refreshTree();refreshSelection();requestDraw();}
function checkboxState(node,input){const on=node.indices.filter(i=>visible[i]).length;input.checked=on===node.indices.length;input.indeterminate=on>0&&on<node.indices.length;}
function humanName(name){return name.replaceAll('_',' ');}
function buildTree(){root.children.clear();root.indices=[];rows.length=0;branchRows.length=0;$('tree').replaceChildren();meshes.forEach((m,i)=>{let node=root;node.indices.push(i);for(const name of m.path){if(!node.children.has(name))node.children.set(name,{name,path:[...node.path,name],children:new Map(),indices:[],leaves:[]});node=node.children.get(name);node.indices.push(i);}node.leaves.push(i);});
 function addNode(node,parent){const wrapper=document.createElement('div');wrapper.className='tree-node';const head=document.createElement('div');head.className='tree-head';const box=document.createElement('input');box.type='checkbox';box.setAttribute('aria-label','Show '+node.path.join(' / '));box.onchange=()=>{for(const i of node.indices)visible[i]=box.checked;refreshTree();refreshStats();requestDraw();};const button=document.createElement('button');button.textContent=humanName(node.name);button.title=node.path.join(' / ');button.onclick=()=>select(node.indices);const count=document.createElement('span');count.className='count';count.textContent=node.indices.length;head.append(box,button,count);wrapper.append(head);branchRows.push({node,box,wrapper});for(const child of node.children.values())addNode(child,wrapper);for(const i of node.leaves||[]){const m=meshes[i],row=document.createElement('div');row.className='part-row';const box=document.createElement('input');box.type='checkbox';box.setAttribute('aria-label','Show '+m.name);box.onchange=()=>{visible[i]=box.checked;refreshTree();refreshStats();requestDraw();};const b=document.createElement('button');b.textContent=m.name.includes('/')?m.name.split('/').slice(1).join('/'):m.name;b.onclick=()=>select([i]);b.title=m.name;row.append(box,b);wrapper.append(row);rows.push({i,row,box});}parent.append(wrapper);}
 for(const node of root.children.values())addNode(node,$('tree'));refreshTree();}
function refreshTree(){const query=$('search').value.trim().toLowerCase();for(const r of rows){r.box.checked=visible[r.i];r.row.classList.toggle('selected',selected.has(r.i));const m=meshes[r.i];r.row.style.display=!query||[m.name,...m.path].join(' ').toLowerCase().includes(query)?'':'none';}for(const r of branchRows){checkboxState(r.node,r.box);r.wrapper.style.display=!query||r.node.indices.some(i=>[meshes[i].name,...meshes[i].path].join(' ').toLowerCase().includes(query))?'':'none';}for(const id of ['isolate','isolateTop','hide','fitSelection','clearSelection'])$(id).disabled=!selected.size;}
function fact(value,label){const d=document.createElement('div');d.className='fact';const n=document.createElement('strong');n.textContent=countFmt(value);const l=document.createElement('span');l.textContent=label;d.append(n,l);return d;}
function refreshStats(){const indices=visibleIndices(),tris=indices.reduce((n,i)=>n+data.resources[meshes[i].resource].triangleCount,0);$('visibleStats').textContent=countFmt(indices.length)+' / '+countFmt(meshes.length)+' parts visible · '+countFmt(tris)+' triangle occurrences';requestDraw();}
function refreshSelection(){const area=$('selection');area.replaceChildren();if(!selected.size){area.textContent='Select a part or ownership branch.';return;}const items=[...selected],title=document.createElement('strong');title.textContent=items.length===1?meshes[items[0]].name:items.length+' selected parts';area.append(title);const dl=document.createElement('dl');function row(k,v){const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=k;dd.textContent=v;dl.append(dt,dd);}const b=metrics(mergeBounds(items));row('Bounds',b.span.map(n=>n.toFixed(3)).join(' × ')+' mm');row('Triangles',countFmt(items.reduce((n,i)=>n+data.resources[meshes[i].resource].triangleCount,0)));if(items.length===1){const m=meshes[items[0]];row('Owner',m.path.join(' / '));row('Material',humanName(m.material));if(m.role)row('Role',humanName(m.role));if(m.chordMm!=null)row('Display chord',m.chordMm+' mm');row('Authority',m.authority||'Exported native scene');row('Resource',String(m.resource));}area.append(dl);}
function isolate(){if(!selected.size)return;visible=meshes.map((_,i)=>selected.has(i));refreshTree();refreshStats();fitIndices([...selected]);}
function showAll(){visible=meshes.map(()=>true);refreshTree();refreshStats();}
function resize(){const ratio=Math.min(window.devicePixelRatio||1,2),w=Math.max(1,Math.round(canvas.clientWidth*ratio)),h=Math.max(1,Math.round(canvas.clientHeight*ratio));if(canvas.width===w&&canvas.height===h)return;canvas.width=w;canvas.height=h;if(picking){gl.deleteFramebuffer(picking.fb);gl.deleteTexture(picking.tex);gl.deleteRenderbuffer(picking.depth);picking=null;}requestDraw();}
function draw(pickingPass=false){if(!scene||!camera)return;const begin=performance.now(),m=matrices();gl.viewport(0,0,canvas.width,canvas.height);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(pickingPass?pick:main);if(pickingPass)gl.uniformMatrix4fv(ploc.uVP,false,m.vp);else{gl.uniformMatrix4fv(loc.uVP,false,m.vp);gl.uniform3fv(loc.uEye,m.eye);gl.uniform3fv(loc.uRight,m.view.right);gl.uniform3fv(loc.uUp,m.view.up);gl.uniform1i(loc.uFlat,state.flat?1:0);}
 for(let i=0;i<meshes.length;i++){if(!visible[i])continue;const mesh=meshes[i],g=gpu.get(mesh.resource);gl.bindVertexArray(g.vao);if(pickingPass){const id=i+1;gl.uniformMatrix4fv(ploc.uModel,false,mesh.activeMatrix||mesh.model);gl.uniform3f(ploc.uId,(id&255)/255,((id>>8)&255)/255,((id>>16)&255)/255);}else{const mat=scene.materials[mesh.material]||{},color=state.neutral?[.38,.44,.49]:(mat.color||[.4,.5,.6]);gl.uniformMatrix4fv(loc.uModel,false,mesh.activeMatrix||mesh.model);gl.uniform3fv(loc.uColor,color);gl.uniform1f(loc.uMetal,state.neutral?.05:(mat.metallic||0));gl.uniform1f(loc.uRough,state.neutral?.4:(mat.roughness??.35));gl.uniform1i(loc.uSelected,selected.has(i)?1:0);}gl.drawElements(gl.TRIANGLES,g.count,gl.UNSIGNED_INT,0);}
 gl.bindVertexArray(null);if(!pickingPass){frameNumber++;lastFrameMs=performance.now()-begin;drawAxes(m.view);updateScale();}}
function requestDraw(){if(requested)return;requested=true;requestAnimationFrame(()=>{requested=false;draw();});}
function drawAxes(view){const c=$('axes'),ctx=c.getContext('2d');ctx.clearRect(0,0,150,150);ctx.font='bold 18px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';const axes=[[[1,0,0],'X','#ec8d8d'],[[0,1,0],'Y','#93c997'],[[0,0,1],'Z','#8eadeb']];for(const [axis,label,color]of axes){const x=75+V.dot(axis,view.right)*42,y=75-V.dot(axis,view.up)*42;ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=3;ctx.moveTo(75,75);ctx.lineTo(x,y);ctx.stroke();ctx.fillStyle=color;ctx.fillText(label,x+(x-75)*.23,y+(y-75)*.23);}}
function updateScale(){const mmPerPixel=2*camera.distance*Math.tan(camera.fov/2)/canvas.clientHeight,rough=100*mmPerPixel,power=Math.pow(10,Math.floor(Math.log10(rough))),unit=[1,2,5,10].map(x=>x*power).reduce((a,b)=>Math.abs(a-rough)<Math.abs(b-rough)?a:b),px=unit/mmPerPixel;$('scale').style.width=px+'px';$('scale').textContent=unit.toLocaleString('en-US',{maximumSignificantDigits:3})+' mm at target depth';}
function ensurePick(){if(picking)return;const fb=gl.createFramebuffer(),tex=gl.createTexture(),depth=gl.createRenderbuffer();gl.bindFramebuffer(gl.FRAMEBUFFER,fb);gl.bindTexture(gl.TEXTURE_2D,tex);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA8,canvas.width,canvas.height,0,gl.RGBA,gl.UNSIGNED_BYTE,null);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.NEAREST);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.NEAREST);gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,tex,0);gl.bindRenderbuffer(gl.RENDERBUFFER,depth);gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT24,canvas.width,canvas.height);gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,depth);if(gl.checkFramebufferStatus(gl.FRAMEBUFFER)!==gl.FRAMEBUFFER_COMPLETE)throw new Error('Selection framebuffer is unavailable');gl.bindFramebuffer(gl.FRAMEBUFFER,null);picking={fb,tex,depth};}
function pickAt(x,y){ensurePick();gl.bindFramebuffer(gl.FRAMEBUFFER,picking.fb);gl.disable(gl.DITHER);draw(true);const pixels=new Uint8Array(4),rect=canvas.getBoundingClientRect(),px=Math.min(canvas.width-1,Math.max(0,Math.floor((x-rect.left)*canvas.width/rect.width))),py=Math.min(canvas.height-1,Math.max(0,Math.floor((rect.bottom-y)*canvas.height/rect.height)));gl.readPixels(px,py,1,1,gl.RGBA,gl.UNSIGNED_BYTE,pixels);gl.bindFramebuffer(gl.FRAMEBUFFER,null);gl.enable(gl.DITHER);const index=pixels[0]+pixels[1]*256+pixels[2]*65536-1;select(index>=0&&index<meshes.length?[index]:[]);requestDraw();}
async function loadScene(index){$('loading').classList.remove('hidden');$('loadTitle').textContent='Loading native geometry';$('loadMessage').textContent='Decoding embedded source arrays. No network connection is used.';$('error').style.display='none';await new Promise(resolve=>requestAnimationFrame(resolve));try{sceneIndex=index;scene=data.scenes[index];meshes=scene.meshes.map(m=>({...m,model:new Float32Array(m.matrix)}));if(meshes.length>=0xffffff)throw new Error('The inspector supports fewer than 16,777,215 selectable occurrences');const ids=new Set(meshes.map(m=>m.resource)),bytes=[...ids].reduce((n,id)=>n+data.resources[id].bytes,0);if(bytes>GPU_BUDGET)throw new Error('This scene exceeds the explicit 256 MiB native display-buffer budget');discardUnused(ids);for(const id of ids)loadResource(id);$('heading').textContent=scene.title;$('scene').value=String(index);$('shot').replaceChildren();const free=document.createElement('option');free.value='';free.textContent='Authored views…';$('shot').append(free);for(const name of Object.keys(scene.shots)){const opt=document.createElement('option');opt.value=name;opt.textContent=humanName(name);$('shot').append(opt);}const c=scene.counts;$('counts').replaceChildren(fact(c.parts,'native part occurrences'),fact(c.resources,'display resources'),fact(c.uniqueTriangles,'unique display triangles'),fact(c.triangleOccurrences,'triangle occurrences'));const b=metrics(mergeBounds(meshes.map((_,i)=>i)));$('bounds').textContent=b.span.map(n=>n.toFixed(2)).join(' × ')+' mm overall · '+(c.displayBytes/1048576).toFixed(1)+' MiB native display buffers';const limits=scene.source.limitations||{},inspection=limits.inspection_only;$('stateNote').textContent=inspection?'Actual native inspection geometry, derived by explicit source CAD cuts. This state is separate from the assembled baseline.':'Authored native model state. Internal parts can be selected or isolated without replacing their geometry.';const description={representation:data.representation,native_geometry_completed:scene.source.native_geometry_completed??scene.source.native_construction,imported_product_geometry:scene.source.imported_product_geometry,construction:scene.source.construction||scene.source.scheduler,units:scene.units,revision:scene.revision,functional_scope:limits.functional_scope,not_qualified:limits.not_qualified,inspection_only:!!inspection,display_buffer_budget_bytes:GPU_BUDGET};$('sourceText').textContent=JSON.stringify(description,null,2);$('search').value='';selected.clear();visible=meshes.map(()=>true);buildTree();camera=null;resize();fitIndices(meshes.map((_,i)=>i),false);if(scene.shots.hero){applyShot('hero');$('shot').value='hero';}refreshSelection();refreshStats();$('loading').classList.add('hidden');requestDraw();}catch(e){fail(e);}}
const pointers=new Map();let gesture=null;
canvas.addEventListener('pointerdown',e=>{canvas.focus();canvas.setPointerCapture(e.pointerId);pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});gesture={startX:e.clientX,startY:e.clientY,lastX:e.clientX,lastY:e.clientY,button:e.button,moved:false,pinch:pointers.size===2?V.len(V.sub([...pointers.values()].map(p=>[p.x,p.y])[0],[...pointers.values()].map(p=>[p.x,p.y])[1])):null};});
canvas.addEventListener('pointermove',e=>{if(!pointers.has(e.pointerId)||!camera)return;const old=pointers.get(e.pointerId);pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});if(!gesture)return;const dx=e.clientX-old.x,dy=e.clientY-old.y;if(Math.hypot(e.clientX-gesture.startX,e.clientY-gesture.startY)>4)gesture.moved=true;if(pointers.size===2){const p=[...pointers.values()],dist=Math.hypot(p[0].x-p[1].x,p[0].y-p[1].y);if(gesture.pinch)camera.distance=Math.max(.0001,camera.distance*gesture.pinch/Math.max(1,dist));gesture.pinch=dist;gesture.moved=true;}else if(e.shiftKey||gesture.button===2||gesture.button===1){const view=lookAt(eyePosition(),camera.target),scale=2*camera.distance*Math.tan(camera.fov/2)/canvas.clientHeight;camera.target=V.add(camera.target,V.add(V.mul(view.right,-dx*scale),V.mul(view.up,dy*scale)));}else{camera.azimuth-=dx*.006;camera.elevation=Math.max(-1.55,Math.min(1.55,camera.elevation+dy*.006));}$('shot').value='';requestDraw();});
canvas.addEventListener('pointerup',e=>{const click=gesture&&!gesture.moved&&pointers.size===1&&gesture.button===0;pointers.delete(e.pointerId);if(click)try{pickAt(e.clientX,e.clientY);}catch(error){fail(error);}if(!pointers.size)gesture=null;});canvas.addEventListener('pointercancel',e=>{pointers.delete(e.pointerId);if(!pointers.size)gesture=null;});canvas.addEventListener('contextmenu',e=>e.preventDefault());
canvas.addEventListener('wheel',e=>{e.preventDefault();if(!camera)return;camera.distance=Math.max(.0001,Math.min(1e8,camera.distance*Math.exp(Math.max(-500,Math.min(500,e.deltaY))*.0015)));$('shot').value='';requestDraw();},{passive:false});
canvas.addEventListener('keydown',e=>{if(e.key.toLowerCase()==='f'){e.preventDefault();fitIndices(selected.size?[...selected]:visibleIndices());}if(e.key==='Escape')select([]);});
$('reset').onclick=reset;$('fit').onclick=()=>fitIndices(visibleIndices());$('fitSelection').onclick=()=>fitIndices([...selected]);$('isolate').onclick=isolate;$('isolateTop').onclick=isolate;$('hide').onclick=()=>{for(const i of selected)visible[i]=false;refreshTree();refreshStats();};$('showAll').onclick=showAll;$('showAllTop').onclick=showAll;$('clearSelection').onclick=()=>select([]);$('shot').onchange=e=>applyShot(e.target.value);$('scene').onchange=e=>loadScene(Number(e.target.value));$('search').oninput=refreshTree;$('flat').onchange=e=>{state.flat=e.target.checked;requestDraw();};$('neutral').onchange=e=>{state.neutral=e.target.checked;requestDraw();};$('mobilePanel').onclick=()=>$('sidebar').classList.toggle('open');
canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();fail(new Error('The browser lost the WebGL graphics context. Reload this offline file to restore it.'));});
new ResizeObserver(resize).observe(canvas);
data.scenes.forEach((s,i)=>{const option=document.createElement('option');option.value=i;option.textContent=s.label+' — '+s.title;$('scene').append(option);});
// This read-only diagnostic is useful for automated smoke checks; it does not
// report asynchronous GPU work or photographic rendering time as a benchmark.
window.nativeInspectorStatus=()=>({scene:sceneIndex,parts:meshes.length,visible:visibleIndices().length,selected:[...selected].map(i=>meshes[i].name),gpuResources:gpu.size,drawsSubmitted:frameNumber,lastCpuSubmissionMs:lastFrameMs,units:'mm',photorealBenchmark:false});
loadScene(0);
})();
</script>
</body>
</html>
'''


def build(paths, output, *, view_overrides=None):
    started = time.perf_counter()
    payload = collect_scenes(paths, view_overrides=view_overrides)
    if not payload['scenes']:
        raise ValueError('At least one native scene is required')
    title = payload['scenes'][0]['title']
    encoded = json.dumps(payload, separators=(',', ':'), ensure_ascii=True)
    encoded = encoded.replace('&', r'\u0026').replace('<', r'\u003c').replace('>', r'\u003e')
    document = HTML.replace('__TITLE__', html.escape(title)).replace('__DATA__', encoded)
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(document, encoding='utf-8')
    receipt = {'output': str(output), 'scene_count': len(payload['scenes']),
               'display_resources': len(payload['resources']), 'bytes': output.stat().st_size,
               'completed_delivery_seconds': time.perf_counter()-started,
               'scope': 'Offline inspection delivery from existing native display arrays',
               'new_native_construction': False, 'photoreal_renderer_benchmark': False,
               'external_assets': False}
    receipt['view_override_sources'] = [scene['viewOverrides'] for scene in payload['scenes']
                                        if scene.get('viewOverrides') is not None]
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenes', nargs='+', type=Path, help='Exported scene.json files, in selection order')
    parser.add_argument('--out', '-o', required=True, type=Path, help='Single offline HTML output file')
    args = parser.parse_args()
    print(json.dumps(build(args.scenes, args.out), indent=2))


if __name__ == '__main__':
    main()
