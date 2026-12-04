import argparse
from test_common import run
p=argparse.ArgumentParser(description='360-degree rotation test')
p.add_argument('--clockwise',action='store_true')
a=p.parse_args()
angle=-360 if a.clockwise else 360
run(f'Rotation test: {angle} degrees. Mark initial heading on floor.',lambda r:r.rotate(angle,0.9))
