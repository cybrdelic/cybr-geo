"""Focused constructor-development fixtures, never an assembly publication gate."""
from __future__ import annotations
import json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
from ..features.kettle_features import (VesselEnvelope,OutletSpec,HandleSpec,LidPose,
    vessel_geometry,outlet_geometry,handle_geometry,lid_geometry,vessel_forms,_cylinder)


def main():
    results=[]
    def record(name,fn):
        t=time.perf_counter();data=fn();results.append({'fixture':name,'passed':True,'seconds':time.perf_counter()-t,**(data or {})})
    def rejected(fn):
        try:fn()
        except (ValueError,TypeError):return {'rejected_before_publication':True}
        raise AssertionError('Out-of-domain input was accepted')
    record('reject oversized vessel',lambda:rejected(lambda:VesselEnvelope(95.,121.)))
    record('reject colliding screen holes',lambda:rejected(lambda:OutletSpec(screen_hole=.75,screen_pitch=1.85)))
    record('reject insufficient vessel wall',lambda:rejected(lambda:vessel_forms(VesselEnvelope(),.3)))
    record('reject unsupported lid lift',lambda:rejected(lambda:LidPose(80.)))
    record('reject oversized handle stack',lambda:rejected(lambda:HandleSpec(width=25.)))
    t=time.perf_counter();e=VesselEnvelope();o=OutletSpec();h=HandleSpec()
    vessel=vessel_geometry(e,.9,o,h);outlet=outlet_geometry(e,o);handle=handle_geometry(e,h);lid=lid_geometry(e)
    construction=time.perf_counter()-t
    def open_inlet():
        probe=_cylinder(.35,31.,(64.,0.,42.),(1,0,0))
        # These four explicitly named source members own this one route. This
        # is a development fixture, not arbitrary assembly-pair enumeration.
        collisions={name:shape.shape.intersect(probe).Volume() for name,shape in
            [('vessel',vessel['vessel']),('spout',outlet['spout']),('collar',outlet['collar']),('screen_center_hole',outlet['screen'])]}
        assert max(abs(v) for v in collisions.values())<1e-6,collisions
        return {'probe_radius_mm':.35,'probe_x_interval_mm':[64.,95.],'solid_intersections_mm3':collisions}
    record('inlet has no body or collar blocking web',open_inlet)
    def screen_capture():
        nominal=outlet['screen'].shape.intersect(outlet['spout'].shape).Volume()
        rear=outlet['screen'].shape.translate((-.3,0,0)).intersect(outlet['spout'].shape).Volume()
        forward=outlet['screen'].shape.translate((.3,0,0)).intersect(outlet['spout'].shape).Volume()
        assert abs(nominal)<1e-6 and rear>.1 and forward>.1,(nominal,rear,forward)
        return {'nominal_intersection_mm3':nominal,'attempted_rear_pull_mm':.3,'rear_obstruction_mm3':rear,
                'attempted_forward_push_mm':.3,'forward_obstruction_mm3':forward}
    record('screen is blocked in both axial directions by actual tube return',screen_capture)
    def screw_and_ear():
        bolt=handle['upper_bolt'].shape
        ear=bolt.intersect(vessel['vessel'].shape).Volume()
        nut=bolt.intersect(handle['upper_nut'].shape).Volume()
        bushing=handle['upper_bushing'].shape.intersect(handle['grip'].shape).Volume()
        assert max(abs(ear),abs(nut),abs(bushing))<1e-6,(ear,nut,bushing)
        return {'bolt_to_receiving_clevis_mm3':ear,'engaged_bolt_to_nut_mm3':nut,'bushing_to_wood_mm3':bushing,
                'scope':'One upper attachment; common immutable construction defines the lower counterpart'}
    record('upper handle joint uses actual clear receivers and shared thread phase',screw_and_ear)
    def knob_retention():
        insert=lid['knob_insert'].shape;wood=lid['knob'].shape;screw=lid['knob_screw'].shape
        nominal=insert.intersect(wood).Volume();inner=screw.intersect(insert).Volume()
        pull=insert.translate((0,0,-.2)).intersect(wood).Volume()
        assert abs(nominal)<1e-6 and abs(inner)<1e-6 and pull>.1,(nominal,inner,pull)
        return {'insert_to_actual_wood_receiver_mm3':nominal,'screw_to_insert_mm3':inner,
                'unrotated_downward_pull_mm':.2,'retaining_thread_obstruction_mm3':pull,
                'scope':'Geometry blocks axial pull-out; torque, wood strength and load capacity are unqualified'}
    record('dual-thread knob insert retains the underside screw load path',knob_retention)
    def seat_and_vent():
        clash=lid['lid'].shape.intersect(vessel['vessel'].shape).Volume()
        vent_probe=_cylinder(.6,14.,(25.,0.,118.))
        vent=lid['lid'].shape.intersect(vent_probe).Volume()
        assert abs(clash)<1e-6 and abs(vent)<1e-6,(clash,vent)
        return {'lid_to_vessel_intersection_mm3':clash,'vent_probe_intersection_mm3':vent,
                'skirt_radial_clearance_mm':.35,'gravity_seated':True}
    record('seated lid has actual skirt clearance and unobstructed offset vent',seat_and_vent)
    out={'schema':'cybrgeo.kettle_constructor_qualification.v1','fixture_scope':'Only the named constructive interfaces, once during library development',
        'runtime_pair_scan':False,'qualification_is_build_gate':False,'constructor_setup_seconds':construction,
        'test_count':len(results),'all_passed':True,'results':results}
    path=ROOT/'build/constructive/evidence/kettle_qualification.json';path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))

if __name__=='__main__':main()
