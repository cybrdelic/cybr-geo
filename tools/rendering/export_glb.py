"""Export constructed native display geometry to a portable inspection GLB.

No product shapes are created here. Geometry arrays and rigid placements come
from the measured native scene. Surface finish extensions are appearance only.
"""
from pathlib import Path
import argparse
import json
import struct
import numpy as np


def export(scene_path,output):
    scene_path=Path(scene_path);output=Path(output)
    source=json.loads(scene_path.read_text());arrays={};blob=bytearray()
    doc={'asset':{'version':'2.0','generator':'CYBR native display export'},
         'scene':0,'scenes':[{'name':source['title'],'nodes':[]}],
         'nodes':[],'meshes':[],'materials':[],'buffers':[],
         'bufferViews':[],'accessors':[],
         'extras':{'native_scene':scene_path.name,'units':'metres',
                   'product_geometry_created_by_exporter':False,'source_schema':source['schema']}}
    def buffer(data,target):
        while len(blob)%4:blob.append(0)
        at=len(blob);blob.extend(data.tobytes())
        doc['bufferViews'].append({'buffer':0,'byteOffset':at,'byteLength':data.nbytes,'target':target})
        return len(doc['bufferViews'])-1
    def accessor(data,kind,component,target):
        a={'bufferView':buffer(data,target),'componentType':component,'count':len(data),'type':kind}
        if kind=='VEC3':a.update(min=data.min(axis=0).tolist(),max=data.max(axis=0).tolist())
        doc['accessors'].append(a);return len(doc['accessors'])-1
    materials={}
    for name,m in source['materials'].items():
        material={'name':name,'pbrMetallicRoughness':{'baseColorFactor':[*m['color'],1.],
                  'metallicFactor':m.get('metallic',0.),'roughnessFactor':m.get('roughness',.4)}}
        if m.get('coat'):
            material['extensions']={'KHR_materials_clearcoat':{'clearcoatFactor':m['coat'],
                                  'clearcoatRoughnessFactor':m.get('coat_roughness',.2)}}
            doc.setdefault('extensionsUsed',[])
            if 'KHR_materials_clearcoat' not in doc['extensionsUsed']:doc['extensionsUsed'].append('KHR_materials_clearcoat')
        materials[name]=len(doc['materials']);doc['materials'].append(material)
    geometry={};meshes={};paths={}
    def group(path):
        path=tuple(path)
        if path in paths:return paths[path]
        index=len(doc['nodes']);paths[path]=index
        doc['nodes'].append({'name':path[-1] if path else source['title'],'children':[]})
        if path:doc['nodes'][group(path[:-1])]['children'].append(index)
        else:doc['scenes'][0]['nodes'].append(index)
        return index
    root=group(())
    # Source CAD is Z-up; glTF uses Y-up. One proper root rotation preserves
    # every part's relative frame and applies equally to its native normals.
    doc['nodes'][root]['matrix']=[1.,0.,0.,0.,0.,0.,-1.,0.,0.,1.,0.,0.,0.,0.,0.,1.]
    doc['extras'].update(source_up_axis='Z',export_up_axis='Y')
    for part in source['meshes']:
        archive=scene_path.parent/part['archive']
        if archive not in arrays:arrays[archive]=np.load(archive,allow_pickle=False)
        a=arrays[archive];key=(str(archive),part['vertices'],part['triangles'])
        if key not in geometry:
            vn=np.asarray(a[part['vertices']],dtype=np.float32)
            vertices=np.asarray(vn[:,:3]*.001,dtype='<f4')
            normals=np.asarray(vn[:,3:6],dtype='<f4')
            indices=np.asarray(a[part['triangles']],dtype='<u4').reshape(-1)
            geometry[key]=(accessor(vertices,'VEC3',5126,34962),accessor(normals,'VEC3',5126,34962),
                           accessor(indices,'SCALAR',5125,34963))
        meshkey=(key,part['material'])
        if meshkey not in meshes:
            v,n,i=geometry[key]
            meshes[meshkey]=len(doc['meshes'])
            doc['meshes'].append({'name':part['name'],'primitives':[{'attributes':{'POSITION':v,'NORMAL':n},
                                 'indices':i,'material':materials[part['material']]}]})
        matrix=np.asarray(part['transform'],dtype=float).copy();matrix[:3,3]*=.001
        parent=group(tuple(part.get('feature_path',(part.get('group','geometry'),))))
        index=len(doc['nodes']);doc['nodes'].append({'name':part['name'],'mesh':meshes[meshkey],
                'matrix':matrix.T.reshape(-1).tolist(),'extras':{'role':part.get('role',''),
                'display_chord_mm':part.get('display_chord_mm'),'native_feature':part.get('feature_path',[])}})
        doc['nodes'][parent]['children'].append(index)
    for a in arrays.values():a.close()
    doc['buffers']=[{'byteLength':len(blob)}]
    js=json.dumps(doc,separators=(',',':')).encode()
    js+=b' '*((-len(js))%4);blob.extend(b'\0'*((-len(blob))%4))
    total=12+8+len(js)+8+len(blob)
    output.parent.mkdir(parents=True,exist_ok=True)
    with output.open('wb') as f:
        f.write(struct.pack('<4sII',b'glTF',2,total));f.write(struct.pack('<I4s',len(js),b'JSON'));f.write(js)
        f.write(struct.pack('<I4s',len(blob),b'BIN\0'));f.write(blob)
    return {'file':str(output),'bytes':total,'native_components':len(source['meshes']),
            'native_geometry_resources':len(geometry),'exported_material_meshes':len(meshes)}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('scene',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();print(json.dumps(export(a.scene,a.output),indent=2))
