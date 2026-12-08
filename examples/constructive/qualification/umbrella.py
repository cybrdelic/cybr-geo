"""Focused PLUVIA constructor-development fixtures, never an export gate.

These named families test the actual counterpart solids. There is no arbitrary
part-pair enumeration and the application builders never invoke this module.
"""
from __future__ import annotations
import hashlib
import json
from pathlib import Path
from math import dist
from time import perf_counter
from ..api import ROOT
from ..features.umbrella_features import (
    UmbrellaSpec,GoreSpec,GripSpec,SeamSpec,layout,gore_geometry,seam_geometry,
    tip_geometry,crown_geometry,shaft_geometry,runner_geometry,section_native)


def _contact(name,left,right,*,received=True,clearance=False):
    common=left.intersect(right)
    record={'name':name,'overlap_volume_mm3':sum(float(v.Volume()) for v in common.Solids()),
            'common_native_solids':len(common.Solids()),'contact_area_mm2':float(common.Area()) if not common.Solids() else None,
            'minimum_distance_mm':float(left.distance(right))}
    print(json.dumps(record),flush=True)
    record['passed']=(record['overlap_volume_mm3'] <= 1e-5 and
        (not received or record['minimum_distance_mm'] <= 5e-4) and
        (not clearance or record['minimum_distance_mm'] > 1e-4))
    return record


def run():
    start=perf_counter();s=UmbrellaSpec();g=GoreSpec();d=layout(s)
    negatives=[lambda:UmbrellaSpec(ribs=7),lambda:UmbrellaSpec(stretcher_length=260.),
        lambda:GoreSpec(fullness=7.1),lambda:GoreSpec(thickness=.3),
        lambda:GoreSpec(scallop=.1),lambda:GripSpec(radius=17.),
        lambda:SeamSpec(thickness=.1),lambda:SeamSpec(thickness=float('nan'))]
    for case in negatives:
        try:case()
        except ValueError:pass
        else:raise AssertionError('Unsupported family reached construction')
    assert abs(dist(d['rib_link'],d['runner_link'])-s.stretcher_length)<1e-10
    canopy=gore_geometry(s,g)['gore'].shape
    right=canopy.rotate((0,0,0),(0,0,1),22.5)
    left=canopy.rotate((0,0,0),(0,0,1),-22.5)
    tip=tip_geometry(s,g);crown=crown_geometry(s,g)
    assert all(tip[k].solid_count==1 for k in ('ferrule','button','bond'))
    assert all(crown[k].solid_count==1 for k in ('crown','finial'))
    checks=[]
    # Two adjacent gore counterparts, one genuinely repeated tip definition.
    for name in ('ferrule','button','bond'):
        for side,panel in (('left',left),('right',right)):
            checks.append(_contact('tip '+name+' / '+side+' actual gore',tip[name].shape,panel,
                received=name!='bond'))
    checks.append(_contact('inner gore / actual lower crown seat',right,crown['crown'].shape))
    checks.append(_contact('inner gore / actual upper finial seat',right,crown['finial'].shape))
    checks.append(_contact('upper finial / actual crown receiving stop',crown['finial'].shape,crown['crown'].shape))
    seal=seam_geometry(s,g)['seam'].shape.rotate((0,0,0),(0,0,1),-22.5)
    checks.append(_contact('raised seam seal / right native gore surface',seal,right))
    checks.append(_contact('raised seam seal / left native gore surface',seal,left))
    checks.append(_contact('raised seam seal / tip button reserved region',seal,tip['button'].shape,received=False,clearance=True))
    checks.append(_contact('raised seam seal / upper finial reserved region',seal,crown['finial'].shape,received=False,clearance=True))
    shaft=shaft_geometry(s)['shaft'];runner=runner_geometry(s)['runner']
    sections={}
    for name,solid in [('shaft',shaft),('runner',runner)]:
        section=section_native(solid)
        assert section.solid_count==1 and 0<section.volume<solid.volume
        sections[name]={'source_volume_mm3':solid.volume,'section_volume_mm3':section.volume,
                        'native_single_solid':section.solid_count==1}
    source=Path(gore_geometry.__wrapped__.__code__.co_filename)
    return {'scope':'Development fixtures for named actual clamp, seam and native section families; no whole-model audit',
        'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
        'negative_domain_cases':len(negatives),'stretcher_closed_length_mm':dist(d['rib_link'],d['runner_link']),
        'passed':all(v['passed'] for v in checks),'native_contacts':checks,'native_sections':sections,'elapsed_seconds':perf_counter()-start,
        'not_established':['Cloth physics or folding trajectory','Strength, fatigue or adhesion','Waterproofing','Arbitrary parameter combinations']}


if __name__=='__main__':
    result=run();out=ROOT/'build/constructive/evidence/umbrella_interfaces.json';out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    assert result['passed'],'Named native contact fixture failed; see evidence above'
