import argparse
from test_common import run
p=argparse.ArgumentParser(description='Straight line distance test')
p.add_argument('--distance',type=float,default=1.0,help='metres (0.2 to 5)')
p.add_argument('--speed',type=float,default=0.15,help='m/s (0.10 to 0.25)')
a=p.parse_args()
if not 0.2<=a.distance<=5 or not 0.10<=a.speed<=0.25: p.error('distance or speed outside allowed range')
run(f'Distance test: {a.distance} m at {a.speed} m/s. Measure actual travel with a tape.',lambda r:r.straight(a.distance,a.speed))
