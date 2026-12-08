"""Declared micrometre-scale watch finishes; no geometry or displacement.

Object coordinates keep the pattern attached to a part during exploded views.
All parameters are authored appearance estimates, not measured surface data.
"""
import math


def apply_finish(tree, shader, cfg):
    spec=cfg.get('watch_finish')
    if not spec:
        return
    kind=spec['kind']
    prefix='Watch finish: '+kind+' / '
    def op(operation,*values):
        node=tree.nodes.new('ShaderNodeMath');node.operation=operation;node.name=prefix+operation
        for index,value in enumerate(values):
            if isinstance(value,(float,int)):
                node.inputs[index].default_value=float(value)
            else:tree.links.new(value,node.inputs[index])
        return node.outputs[0]
    def combine(x,y,z):
        node=tree.nodes.new('ShaderNodeCombineXYZ');node.name=prefix+'tangent'
        for index,value in enumerate((x,y,z)):
            if isinstance(value,(float,int)):node.inputs[index].default_value=float(value)
            else:tree.links.new(value,node.inputs[index])
        return node.outputs[0]
    coordinates=tree.nodes.new('ShaderNodeTexCoord');coordinates.name=prefix+'attached local coordinates'
    xyz=tree.nodes.new('ShaderNodeSeparateXYZ');tree.links.new(coordinates.outputs['Object'],xyz.inputs[0])
    x,y,z=[op('MULTIPLY',xyz.outputs[c],1000.) for c in ('X','Y','Z')]
    base=float(cfg.get('roughness',.25));variation=float(spec.get('variation',.045))
    if kind=='perlage':
        pitch=float(spec.get('pitch_mm',.85))
        row=op('FLOOR',op('DIVIDE',y,pitch))
        shift=op('MULTIPLY',op('MODULO',row,2.),pitch*.5)
        dx=op('SUBTRACT',op('SUBTRACT',x,shift),op('MULTIPLY',op('ADD',op('FLOOR',op('DIVIDE',op('SUBTRACT',x,shift),pitch)),.5),pitch))
        dy=op('SUBTRACT',y,op('MULTIPLY',op('ADD',row,.5),pitch))
        radius=op('SQRT',op('ADD',op('MULTIPLY',dx,dx),op('MULTIPLY',dy,dy)))
        pattern=op('SINE',op('MULTIPLY',radius,math.tau/float(spec.get('scratch_pitch_mm',.11))))
        # Keep the radial polishing marks in roughness. A discontinuous radial
        # tangent at every tile boundary produced a checker-like reflection,
        # which is not a plausible depiction of softly overlapping perlage.
        tangent=combine(1.,.12,0.)
    elif kind=='geneva':
        pitch=float(spec.get('pitch_mm',2.1))
        envelope=op('SINE',op('MULTIPLY',y,math.tau/pitch))
        scratch=op('SINE',op('ADD',op('MULTIPLY',x,math.tau/.026),op('MULTIPLY',envelope,.7)))
        pattern=op('ADD',op('MULTIPLY',envelope,.75),op('MULTIPLY',scratch,.25))
        tangent=combine(1.,op('MULTIPLY',envelope,.04),0.)
    elif kind=='radial':
        radius=op('SQRT',op('ADD',op('MULTIPLY',x,x),op('MULTIPLY',y,y)))
        pattern=op('SINE',op('MULTIPLY',radius,math.tau/float(spec.get('scratch_pitch_mm',.025))))
        tangent=combine(op('MULTIPLY',y,-1.),x,.0001)
    elif kind=='straight':
        pattern=op('SINE',op('MULTIPLY',y,math.tau/float(spec.get('scratch_pitch_mm',.022))))
        tangent=combine(1.,0.,0.)
    else:
        raise ValueError('Unknown watch finish '+kind)
    # Top faces carry the polishing pattern. The native chamfers remain the
    # only geometric edge treatment; their contrast comes from real normals.
    geom=tree.nodes.new('ShaderNodeNewGeometry')
    transform=tree.nodes.new('ShaderNodeVectorTransform');transform.vector_type='NORMAL'
    transform.convert_from='WORLD';transform.convert_to='OBJECT'
    tree.links.new(geom.outputs['Normal'],transform.inputs['Vector'])
    normal=tree.nodes.new('ShaderNodeSeparateXYZ');tree.links.new(transform.outputs[0],normal.inputs[0])
    top=op('POWER',op('ABSOLUTE',normal.outputs['Z']),10.)
    edge=float(spec.get('edge_roughness',base))
    substrate=op('ADD',edge,op('MULTIPLY',top,base-edge))
    rough=op('ADD',substrate,op('MULTIPLY',op('MULTIPLY',pattern,top),variation))
    tree.links.new(rough,shader.inputs['Roughness'])
    grain=tree.nodes.new('ShaderNodeVectorTransform');grain.name=prefix+'manufacturing direction'
    grain.vector_type='VECTOR';grain.convert_from='OBJECT';grain.convert_to='WORLD'
    tree.links.new(tangent,grain.inputs['Vector']);tree.links.new(grain.outputs[0],shader.inputs['Tangent'])
    bump=tree.nodes.new('ShaderNodeBump');bump.name=prefix+'appearance only, no displacement'
    bump.inputs['Strength'].default_value=.15
    bump.inputs['Distance'].default_value=float(spec.get('height_um',.25))*1e-6
    tree.links.new(op('MULTIPLY',pattern,top),bump.inputs['Height'])
    tree.links.new(bump.outputs[0],shader.inputs['Normal'])
