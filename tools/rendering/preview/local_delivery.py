"""Carry a real NativeScene delta into the already-running Embree renderer.

This adapter has an explicit fixed-instance domain. New/deleted instance names
need another constructor and are rejected; edited topology inside a named
instance is supported. Shared immutable (display, material) definitions are
rebound copy-on-write when a local instance changes. Initial conversion is
separate linear output work. No entire scene is revisited for an edit packet.
The retained definition cache has an explicit payload-byte budget; exhausting
it requires a new resident delivery instead of silently accumulating variants.
"""
from pathlib import Path
import json
import queue
import struct
import subprocess
import threading
from time import perf_counter
import numpy as np
from .render_preview import prepare,sha


class ResidentDelivery:
    def __init__(self,scene_path,native_scene,out,*,shot='hero',width=1024,height=768,spp=4,max_cached_bytes=512*1024**2):
        self.out=Path(out);self.out.mkdir(parents=True,exist_ok=True)
        self.width=width;self.height=height;self.spp=spp;self.counter=0
        tick=perf_counter()
        binary,camera,conversion=prepare(scene_path,shot,self.out,width,height,share_geometry=True)
        self.conversion_seconds=perf_counter()-tick
        source={x.identity:x for x in native_scene.requested_instances()}
        self.records={};self.resources={};self.cached_geometry_bytes=0
        self.max_cached_bytes=int(max_cached_bytes)
        if self.max_cached_bytes<=0:raise ValueError('Positive retained display-payload budget required')
        self.material_ids={name:i for i,name in enumerate(sorted(json.loads(Path(scene_path).read_text())['materials']))}
        for r in conversion['native_component_records']:
            native=source[r['name']];display=np.asarray(r['display_delta'].get('matrix',np.eye(4)),dtype=float).copy()
            if 'translation' in r['display_delta']:display[:3,3]=r['display_delta']['translation']
            record=dict(r,resource=native.resource,matrix=native.matrix,display_matrix=display,revision=1)
            self.records[r['name']]=record
            key=(id(native.resource),r['material_id'])
            if key in self.resources:
                if self.resources[key]['geometry_id']!=r['geometry_id']:raise ValueError('Inconsistent initial native resource sharing')
            else:
                payload=len(native.resource.vertices)*24+len(native.resource.triangles)*16
                self.resources[key]={'geometry_id':r['geometry_id'],'resource':native.resource,
                    'material_id':r['material_id'],'payload_bytes':payload}
                self.cached_geometry_bytes+=payload
        if self.cached_geometry_bytes>self.max_cached_bytes:raise ValueError('Initial shared display payload exceeds retained cache budget')
        # Converter IDs are dense, including a possible presentation floor.
        with binary.open('rb') as f:
            f.seek(8);_,geometry_count,_,_=struct.unpack('<4I',f.read(16))
        self.next_geometry_id=geometry_count+1
        self.initial_shared_resources=len(self.resources)
        self.material_scope=conversion['preview_scope'];self.responses=queue.Queue()
        self.log=(self.out/'resident.stderr.log').open('w')
        tick=perf_counter()
        self.process=subprocess.Popen([str(Path(__file__).parent/'cybr_render_embree'),'--scene',str(binary),'--threads','8'],
                    stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1)
        def read():
            for line in self.process.stdout:
                try:self.responses.put(json.loads(line))
                except Exception:self.responses.put({'error':'Invalid renderer response','line':line})
        threading.Thread(target=read,daemon=True).start()
        self.initial=self.receive();self.startup_seconds=perf_counter()-tick
        self.send('camera '+' '.join(str(v) for v in [*camera['eye'],*camera['target'],*camera['up'],camera['vertical_fov_degrees'],camera['exposure_scale']]))

    def receive(self):
        response=self.responses.get(timeout=55.)
        if 'error' in response or response.get('event')=='request_error':raise RuntimeError(response)
        return response

    def send(self,line):
        self.process.stdin.write(line+'\n');self.process.stdin.flush()
        return self.receive()

    def apply(self,delta):
        tick=perf_counter()
        if delta.removed_instances:raise ValueError('Resident adapter supports fixed instance membership')
        if len(delta.upserted_instances)>65536:raise ValueError('Resident update exceeds65536 explicitly named instances')
        if any(p.identity not in self.records for p in delta.upserted_instances):
            raise ValueError('Resident adapter cannot add new named instances')
        if len({p.identity for p in delta.upserted_instances})!=len(delta.upserted_instances):
            raise ValueError('Resident packet contains duplicate instance identities')
        definitions=[];bindings=[];changed=[];pending={};publish=[];poses=0;added_bytes=0
        next_id=self.next_geometry_id
        for item in delta.upserted_instances:
            record=self.records[item.identity]
            if item.material not in self.material_ids:raise ValueError('Resident material is outside its initial palette')
            material=self.material_ids[item.material];key=(id(item.resource),material)
            resource=self.resources.get(key) or pending.get(key)
            if resource is None:
                vertices=np.asarray(item.resource.vertices,dtype='<f4')
                triangles=np.asarray(np.column_stack((item.resource.triangles,
                    np.full(len(item.resource.triangles),material))),dtype='<u4')
                if vertices.ndim!=2 or vertices.shape[1]!=6:raise ValueError('Resident mesh requires original positions and normals')
                payload=vertices.nbytes+triangles.nbytes;added_bytes+=payload
                resource={'geometry_id':next_id,'resource':item.resource,
                    'material_id':material,'payload_bytes':payload}
                pending[key]=resource;definitions.append((next_id,1,vertices,triangles));next_id+=1
            rebound=resource['geometry_id']!=record['geometry_id']
            moved=not np.array_equal(item.matrix,record['matrix'])
            if rebound:changed.append(item.identity)
            if moved:poses+=1
            if rebound or moved:
                # Preserve the shot's presentation transform as well as the
                # actual native placement. Normal vectors remain mesh-local.
                effective=record['display_matrix']@item.matrix
                bindings.append((record['instance_id'],resource['geometry_id'],effective))
            publish.append((record,item,resource,material))
        if len(changed)>32 or len(definitions)>32:
            raise ValueError('Native display packet exceeds32 local geometry rebindings/resources')
        if self.cached_geometry_bytes+added_bytes>self.max_cached_bytes:
            raise ValueError('Retained display cache budget exhausted; request a new initial resident delivery')
        responses=[];packet_bytes=0
        if bindings:
            self.counter+=1;packet=self.out/f'delta_{self.counter:03d}.bin'
            with packet.open('wb') as f:
                f.write(b'CYBRREB1');f.write(struct.pack('<II',len(definitions),len(bindings)))
                for identity,revision,vertices,triangles in definitions:
                    f.write(struct.pack('<QQII',identity,revision,len(vertices),len(triangles)))
                    f.write(vertices.tobytes());f.write(triangles.tobytes())
                for identity,geometry,matrix in bindings:
                    f.write(struct.pack('<QQ',identity,geometry))
                    f.write(np.asarray(np.r_[matrix[:3,:3].T.ravel(),matrix[:3,3]],dtype='<f4').tobytes())
            packet_bytes=packet.stat().st_size
            # The server admits the entire definition/binding/pose transaction
            # before publishing. A rejected command leaves client state intact.
            responses.append(self.send('instance_group '+json.dumps(str(packet))))
        self.resources.update(pending);self.next_geometry_id=next_id
        self.cached_geometry_bytes+=added_bytes
        for record,item,resource,material in publish:
            record.update(resource=item.resource,matrix=item.matrix,
                          geometry_id=resource['geometry_id'],material=item.material,material_id=material,revision=1)
        return {'completed_packet_and_resident_update_seconds':perf_counter()-tick,
                'geometry_resources_sent':len(definitions),'geometry_instances':changed,
                'geometry_rebindings':len(changed),'cached_resources_reused':len(changed)-sum(
                    1 for record,item,resource,material in publish if item.identity in changed and
                    (id(item.resource),material) in pending),
                'transform_updates':poses,'packet_bytes':packet_bytes,'renderer_responses':responses,
                'resident_cached_resources':len(self.resources),'resident_cached_payload_bytes':self.cached_geometry_bytes,
                'retained_payload_budget_bytes':self.max_cached_bytes,
                'scope':'Only declared SceneDelta upserts; shared immutable definitions and atomic local rebinding; no whole-scene serialization',
                'memory_scope':'Display payload budget excludes native BReps, renderer acceleration and staging overhead'}

    def render(self,label):
        output=self.out/(label+'.png');tick=perf_counter()
        response=self.send(f'render {json.dumps(str(output))} {self.width} {self.height} {self.spp} 3 2 83 0 0')
        response.update(request_through_completed_png_seconds=perf_counter()-tick,
                        png_sha256=sha(output),quality='Reduced-material preview',material_scope=self.material_scope)
        return response

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.write('quit\n');self.process.stdin.flush();self.process.wait(timeout=5.)
        self.log.close()
