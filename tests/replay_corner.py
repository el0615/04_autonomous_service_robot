"""Offline DN015 event replay. Only CSV/JSON data is read from ZIPs."""
from pathlib import Path
import sys
import io
import json
import zipfile
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from p4_corner_speed import Gate, Route, project, PLAN_AGE


def replay(name, mirror=False):
    with zipfile.ZipFile(name) as z:
        folder = next(k.rsplit('/',1)[0] for k in z.namelist() if k.endswith('/result.json'))
        def table(n):
            return np.loadtxt(io.BytesIO(z.read(folder+'/'+n+'.csv')), delimiter=',', skiprows=1, ndmin=2)
        j = json.loads(z.read(folder+'/result.json'))
        od, tf, points = [table(k) for k in ('odom','map_odom','points')]
    paths = np.split(points, 1+np.flatnonzero(np.diff(points[:,0])))
    times = np.array([p[0,1] for p in paths])
    factor = -1 if mirror else 1
    gate, events, prior, last = Gate(), [], -1, -1e9
    for row in od:
        t = row[0]
        if t < j['begin'] or t > j['finish'] or t-last < .049:
            continue
        last = t
        ix = np.searchsorted(times, t, side='right')-1
        if ix < 0:
            continue
        if ix != prior:
            prior = ix
            try:
                route = Route(paths[ix][:,3:5]*[1,factor])
            except ValueError:
                route = None
        k = np.searchsorted(tf[:,0],t)
        pose = project(row, tf[max(0,k-2):k+2])
        if pose is None:
            continue
        x,y,h = pose
        valid = route and t-times[ix] <= PLAN_AGE
        shape = route.at(x,factor*y) if valid else None
        event = gate.update(t,shape,factor*h,row[4],factor*row[5])
        if event:
            events.append((event, round(float(t-j['begin']),3), round(shape.bend,1)))
    return events, [e['sim_s']-j['begin'] for e in j.get('speed_events',[])]


if __name__ == '__main__':
    if len(sys.argv)<2:
        sys.exit('Supply DN015 trial ZIP paths')
    for name in sys.argv[1:]:
        a, old = replay(name)
        b, _ = replay(name,True)
        print(Path(name).name,a,b,'logged',np.round(old,3))
        assert [e[0] for e in a] == ['limit','release']
        assert a[0][2]>0 and b[0][2]<0
        assert [e[:2] for e in a] == [e[:2] for e in b]
