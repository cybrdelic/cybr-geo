"""Carry a real NativeScene delta into the already-running Embree renderer.

This adapter has an explicit fixed-instance domain. New/deleted instance names
need another constructor and are rejected; edited topology inside a named
instance is supported. Per-instance renderer resources avoid accidental edits
of unrelated instances sharing the same native part. Initial conversion is
separate linear output work. No entire scene is revisited for an edit packet.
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
    def __init__(self,scene_path,native_scene,out,*,shot='hero',width=1024,height=768,spp=4):
        self.out=Path(out);self.out.mkdir(parents=True,exist_ok=True)
        self.width=width;self.height=height;self.spp=spp;self.counter=0
        tick=perf_counter()
        binary,camera,conversion=prepare(scene_path,shot,self.out,width,height,share_geometry=False)
        self.conversion_seconds=perf_counter()-tick
        source={x.identity:x for x in native_scene.requested_instances()}
        self.records={r['name']:dict(r,resource=source[r['name']].resource,matrix=source[r['name']].matrix,revision=1)
                      for r in conversion['native_component_records']}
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
        if any(p.identity not in self.records for p in delta.upserted_instances):
            raise ValueError('Resident adapter cannot add new named instances')
        updates=[];poses=[];changed=[]
        for item in delta.upserted_instances:
            record=self.records[item.identity]
            if item.resource is not record['resource']:
                triangles=np.asarray(np.column_stack((item.resource.triangles,
                                    np.full(len(item.resource.triangles),record['material_id']))),dtype='<u4')
                updates.append((record['geometry_id'],record['revision']+1,item.resource.vertices,triangles))
                changed.append(item.identity)
            if not np.array_equal(item.matrix,record['matrix']):poses.append((record['instance_id'],item.matrix))
        if len(updates)>32:raise ValueError('Native display packet exceeds 32 local renderer resources')
        responses=[];packet_bytes=0
        if updates:
            self.counter+=1;packet=self.out/f'delta_{self.counter:03d}.bin'
            with packet.open('wb') as f:
                f.write(b'CYBRUPD1');f.write(struct.pack('<I',len(updates)))
                for identity,revision,vertices,triangles in updates:
                    f.write(struct.pack('<QQII',identity,revision,len(vertices),len(triangles)))
                    f.write(np.asarray(vertices,dtype='<f4').tobytes());f.write(triangles.tobytes())
            packet_bytes=packet.stat().st_size
            responses.append(self.send('geometry_group '+json.dumps(str(packet))))
        for identity,matrix in poses:
            values=np.r_[matrix[:3,:3].T.ravel(),matrix[:3,3]]
            responses.append(self.send('transform '+str(identity)+' '+' '.join(map(str,values))))
        for item in delta.upserted_instances:
            record=self.records[item.identity]
            if item.resource is not record['resource']:record['revision']+=1
            record.update(resource=item.resource,matrix=item.matrix)
        return {'completed_packet_and_resident_update_seconds':perf_counter()-tick,
                'geometry_resources_sent':len(updates),'geometry_instances':changed,
                'transform_updates':len(poses),'packet_bytes':packet_bytes,'renderer_responses':responses,
                'scope':'Only actual SceneDelta upserts; no whole-scene serialization or geometry inference'}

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
