import argparse
import time
from test_common import run, RPM_FACTOR
p=argparse.ArgumentParser(description='Measured wheel RPM under floor load, within motor bridge limit')
p.add_argument('--rpm',type=float,default=100,help='command RPM (30 to 200); start low')
p.add_argument('--seconds',type=float,default=4,help='duration (1 to 4 seconds)')
a=p.parse_args()
if not 30<=a.rpm<=200 or not 1<=a.seconds<=4: p.error('RPM or duration outside allowed range')
def test(r):
    r.peak=[0.0,0.0]
    end=time.monotonic()+a.seconds
    while time.monotonic()<end:
        r.tick(a.rpm/RPM_FACTOR,0)
    r.settle()
    print(f'Commanded: {a.rpm:.1f} RPM')
    print(f'Measured peak left: {r.peak[0]:.1f} RPM; right: {r.peak[1]:.1f} RPM')
run(f'Floor RPM test: {a.rpm} RPM for {a.seconds}s. Allow at least 5 m of clear straight space.',test)
