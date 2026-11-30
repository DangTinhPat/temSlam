"""Check the simulated pedestrian paths against the two door approaches."""
from pathlib import Path
import subprocess
import sys


def check(runner):
    scene = Path(__file__).resolve().parents[1]/'scenarios/bmap1_tof_three_rooms.xml'
    run = subprocess.run([runner, '--model', str(scene), '--door-npcs',
                          '--start-key', 'home', '--run-for', '19'],
                         check=True, capture_output=True, text=True, timeout=10)
    views = [dict(field.split('=', 1) for field in line.split('|')[1:])
             for line in run.stdout.splitlines() if line.startswith('VIEW|')]
    assert len(views) > 100
    for name, x, center in [('npc_west', -3.2, -.75), ('npc_east', 3.2, .75)]:
        assert all(abs(float(row[name+'_x'])-x) < .001 for row in views)
        lateral = [float(row[name+'_y']) for row in views]
        assert min(lateral) < center-.85 and max(lateral) > center+.85
        crossings = [(a-center)*(b-center) < 0 for a,b in zip(lateral, lateral[1:])]
        assert sum(crossings) >= 2


if __name__ == '__main__':
    check(sys.argv[1])
