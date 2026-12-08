"""Native-curve-driven display for bounded circular sweep constructors.

This is a display evaluator, not product mesh authoring. Callers must pass the
same native curve and circular radius used by their CYBR solid constructor.
The chosen reference axis must stay separated from all sampled tangents; the
constructor fails explicitly outside that supported domain. Circular sections
make frame rotation a parameterization choice, not a different surface locus.
"""
import math
import numpy as np


def _curve_frames(curve, parameters, reference_axis):
    from OCP.gp import gp_Pnt,gp_Vec
    positions=np.empty((len(parameters),3),dtype=np.float64)
    tangents=np.empty_like(positions)
    point=gp_Pnt();derivative=gp_Vec()
    for i,u in enumerate(parameters):
        curve.D1(float(u),point,derivative)
        positions[i]=point.Coord();tangents[i]=derivative.Coord()
    tangents/=np.linalg.norm(tangents,axis=1)[:,None]
    reference=np.asarray(reference_axis,dtype=float)
    if reference.shape!=(3,) or not np.isfinite(reference).all() or np.linalg.norm(reference)<1e-12:
        raise ValueError("Display reference axis must be finite and nonzero")
    reference=reference/np.linalg.norm(reference)
    horizontal=np.cross(reference,tangents)
    magnitudes=np.linalg.norm(horizontal,axis=1)
    if np.min(magnitudes)<.2:
        raise ValueError("Round-sweep display needs a reference axis separated from every admitted tangent")
    horizontal/=magnitudes[:,None]
    vertical=np.cross(tangents,horizontal)
    return positions,tangents,horizontal,vertical


def round_sweep_display(edge,radius,*,segment_length=18.,sides=40,reference_axis=(0.,0.,1.),max_segments=1600):
    """Display evaluation of the identical OCCT center curve used for the pipe.

    The native curve and radius remain authoritative. Circular section rotation
    is immaterial to the pipe's surface locus; a smooth horizontal frame gives
    exact radial surface normals and a stable seam on this admitted path domain.
    Error evidence is sampled, explicitly not a global Hausdorff certificate.
    """
    if not math.isfinite(segment_length) or segment_length<=0 or sides<12 or sides>128 or radius<=0 or not math.isfinite(radius):
        raise ValueError("Display discretization outside admitted sampling budget")
    curve=edge._geomAdaptor()
    count=max(32,int(math.ceil(edge.Length()/segment_length)))
    if count>max_segments:
        raise ValueError("Rail display exceeds its bounded station budget")
    us=np.linspace(curve.FirstParameter(),curve.LastParameter(),count+1)
    centers,tangents,e0,e1=_curve_frames(curve,us,reference_axis)
    angles=np.arange(sides,dtype=float)*2*math.pi/sides
    radial=e0[:,None,:]*np.cos(angles)[None,:,None]+e1[:,None,:]*np.sin(angles)[None,:,None]
    vertices=(centers[:,None,:]+radius*radial).reshape(-1,3)
    normals=radial.reshape(-1,3)
    i=np.arange(count)[:,None]*sides+np.arange(sides)[None,:]
    j=np.arange(count)[:,None]*sides+(np.arange(sides)[None,:]+1)%sides
    triangles=np.stack([np.stack([i,j,i+sides],axis=-1),
                        np.stack([i+sides,j,j+sides],axis=-1)],axis=2).reshape(-1,3)
    # Duplicate cap rim vertices retain exact discontinuous face normals.
    cap0=len(vertices);cap1=cap0+sides+1
    vertices=np.vstack([vertices,centers[0],vertices[:sides],centers[-1],vertices[-sides:]])
    normals=np.vstack([normals,np.tile(-tangents[0],(sides+1,1)),np.tile(tangents[-1],(sides+1,1))])
    caps=[]
    for k in range(sides):
        nxt=(k+1)%sides
        caps.append((cap0,cap0+1+nxt,cap0+1+k))
        caps.append((cap1,cap1+1+k,cap1+1+nxt))
    triangles=np.vstack([triangles,np.asarray(caps,dtype=np.int32)]).astype(np.int32)
    # Bounded interpolation probes during display compilation, not an assembly
    # audit. Measure corresponding exact pipe points against their triangles.
    max_surface_error=0.;max_center_chord=0.
    ring=vertices[:(count+1)*sides].reshape(count+1,sides,3)
    for f in (.25,.5,.75):
        u=us[:-1]+f*(us[1:]-us[:-1])
        cp,_,a,b=_curve_frames(curve,u,reference_axis)
        chord=(1-f)*centers[:-1]+f*centers[1:]
        max_center_chord=max(max_center_chord,float(np.linalg.norm(cp-chord,axis=1).max()))
        for g in (.25,.5,.75):
            aa=angles+g*(2*math.pi/sides)
            exact=cp[:,None,:]+radius*(a[:,None,:]*np.cos(aa)[None,:,None]+
                                      b[:,None,:]*np.sin(aa)[None,:,None])
            p00=ring[:-1];p01=np.roll(p00,-1,axis=1)
            p10=ring[1:];p11=np.roll(p10,-1,axis=1)
            if f+g<=1:
                approx=(1-f-g)*p00+g*p01+f*p10
            else:
                approx=(1-f)*p01+(1-g)*p10+(f+g-1)*p11
            max_surface_error=max(max_surface_error,float(np.linalg.norm(exact-approx,axis=2).max()))
    return {
        "vertices":vertices,"triangles":triangles,"normals":normals,
        "evidence":{
            "authority":"same OCCT spline edge and circular radius used for native pipe sweep",
            "native_brep_replaced":False,"reference_axis":list(reference_axis),
            "construction_coordinates":"float64; export packing precision is reported separately",
            "probe_reference":"exact spline/circular-section law; not independent native BRep distance","display_method":"exact curve/tangent evaluation, circular section rings and caps",
            "stations":count+1,"ring_sides":sides,"triangles":len(triangles),
            "radius_mm":radius,"sampled_corresponding_surface_error_max_mm":max_surface_error,
            "centerline_quarter_station_chord_error_max_mm":max_center_chord,
            "circular_cross_section_sagitta_mm":radius*(1-math.cos(math.pi/sides)),
            "surface_probe_count":count*sides*9,
            "continuous_surface_error_bound_claim":False,
        },
    }

