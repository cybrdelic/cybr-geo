"""Focused regression for the AURIS cap/pole reservation; no product finalizer."""
from __future__ import annotations
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time
from ..features.headphone_features import (
    DRIVER_STACK, DriverStackInterface, driver_dust_cap, driver_pole, _cq,
)


def run():
    started=time.perf_counter()
    source=Path(driver_dust_cap.__wrapped__.__code__.co_filename)
    cap=driver_dust_cap();pole=driver_pole();cq=_cq()
    # Exact old profile at ec9e66e, retained here to demonstrate the omission.
    old=(cq.Workplane('XZ').moveTo(0,7.6)
         .threePointArc((5.2,7.1),(7.35,5.5)).lineTo(7.35,5.35)
         .threePointArc((5.2,6.95),(0,7.45)).close().revolve().val())
    def observed(a,b):
        common=a.intersect(b)
        return {'common_solid_count':len(common.Solids()),
                'common_volume_mm3':sum(float(s.Volume()) for s in common.Solids()),
                'minimum_distance_mm':float(a.distance(b))}
    previous=observed(old,pole.shape)
    corrected=observed(cap.shape,pole.shape)
    rejected=[]
    for name,kwargs in [('reversed cap rise',{'cap_rise':-2.5}),
                        ('pole reaches cap rim',{'pole_front':DRIVER_STACK.former_front})]:
        try:DriverStackInterface(**kwargs)
        except ValueError:rejected.append(name)
        else:raise AssertionError(name)
    assert previous['common_volume_mm3']>1
    assert corrected['common_solid_count']==0
    assert corrected['minimum_distance_mm']>=DRIVER_STACK.cap_pole_axial_reservation-1e-7
    assert cap.solid_count==pole.solid_count==1
    return {'schema':'cybrgeo.auris_cap_reservation.v1',
            'scope':'Only the previously omitted dust-cap / central-pole relationship; no assembly pair scan',
            'previous_source_revision':'ec9e66e70210e3665e778cbc6fdb1056344d2be7',
            'previous_profile':previous,'corrected_profile':corrected,
            'shared_driver_stack':asdict(DRIVER_STACK),
            'declared_axial_reservation_mm':DRIVER_STACK.cap_pole_axial_reservation,
            'single_native_solids':{'cap':cap.solid_count,'pole':pole.solid_count},
            'negative_domain_cases':rejected,'all_passed':True,
            'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'elapsed_seconds':time.perf_counter()-started,
            'not_established':['Acoustics or magnetic behavior','Full driver motion','Other interfaces']}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,
        default=Path('build/constructive/quality_repairs/headphones_cap.json'))
    a=p.parse_args();result=run();a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
