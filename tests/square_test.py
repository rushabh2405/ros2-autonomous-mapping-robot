import argparse
import math
from test_common import run, wrap
p=argparse.ArgumentParser(description='Four sides and four left turns')
p.add_argument('--side',type=float,default=0.5,help='side length in metres (0.2 to 2)')
a=p.parse_args()
if not 0.2<=a.side<=2: p.error('side must be 0.2 to 2 metres')
def test(r):
    start=r.pose
    for i in range(4):
        print(f'Side {i+1}/4'); r.straight(a.side,0.15); r.rotate(90,0.9)
    print(f'Odom closure error: {math.hypot(r.pose[0]-start[0],r.pose[1]-start[1]):.3f} m')
    print(f'Odom heading error: {math.degrees(wrap(r.pose[2]-start[2])):.2f} deg')
    print('Measure physical closure and heading error independently.')
run(f'Square test: four {a.side} m sides, counterclockwise',test)
