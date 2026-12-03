#!/usr/bin/env python3
"""Read-only camera/tag diagnostic; never opens MAVLink or commands a rover."""
import argparse
import json
import signal
import time
from .config import load
from .camera import MjpegCamera
from .detector import Detector


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',required=True)
    p.add_argument('--seconds',type=float,default=20)
    p.add_argument('--require-tag',action='store_true')
    a=p.parse_args()
    if not 1<=a.seconds<=300:p.error('--seconds deve ser 1..300')
    config=load(a.config)
    detector=Detector(config)
    camera=MjpegCamera(config['camera'])
    terminated=False
    def stop(signum, frame):
        nonlocal terminated
        terminated=True
    previous=signal.signal(signal.SIGTERM,stop)
    frames=0;ids=set();registered=set();last=None;error='';poses=[]
    known={t['id'] for s in config['registry'] for t in s['apriltags']}
    start=time.monotonic()
    try:
        while not terminated and time.monotonic()-start<a.seconds:
            try:
                frame,received,seq=camera.snapshot()
                if seq==last:
                    time.sleep(.03);continue
                last=seq;frames+=1
                detected=detector.detect(frame)
                ids.update(detected);registered.update(set(detected)&known)
                error=''
                if config['validated']:
                    for station in config['registry']:
                        try:
                            pose=detector.observe(frame,station)
                            poses=[dict(station=station['nome'],**pose)]
                        except ValueError:pass
            except Exception as exc:error=str(exc)
            time.sleep(.03)
    finally:
        camera.close()
        signal.signal(signal.SIGTERM,previous)
    result=dict(frames=frames,ids_seen=sorted(ids),registered_ids=sorted(registered),
        calibration_validated=config['validated'],poses=poses,error=error,
        duration_s=round(time.monotonic()-start,2),vehicle_commands=False)
    result['passed']=frames>0 and (bool(registered) if a.require_tag else True)
    print(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
