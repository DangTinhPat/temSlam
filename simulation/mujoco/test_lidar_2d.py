"""Check the 360-degree capture stream with the real simulator runner."""
from math import sqrt
from pathlib import Path
import subprocess
import sys


def capture_scans(runner, *options):
    scene = Path(__file__).resolve().parents[1] / 'scenarios/bmap1_demo_fixed_camera.xml'
    capture = subprocess.run([runner, '--model', str(scene), '--lidar-2d', '--start-key', 'home',
                              '--at', '9:STANDUP', '--run-for', '28', *options],
                             input='', capture_output=True, text=True, check=True, timeout=12)
    lines = capture.stdout.splitlines()
    assert not any(line.startswith('TOFMAP ') for line in lines)
    return [list(map(float, line.split()[1:])) for line in lines if line.startswith('LIDAR2D ')]


def check(runner):
    scans = capture_scans(runner)
    assert len(scans) > 10, len(scans)
    for scan in scans:
        assert len(scan) == 365 and scan[4] == 8., scan[:5]
    assert all(abs(b[0] - a[0] - .1) < .002 for a, b in zip(scans[-10:], scans[-9:]))
    assert all(.3 < scans[-1][5 + direction] < 8. for direction in (0, 90, 180, 270))
    # At the settled start pose, the left-rear sector should see the main sofa body.
    assert sum(.3 < distance < 2. for distance in scans[-1][105:165]) >= 30

    clean = capture_scans(runner, '--lidar-noise-std-m', '0')
    assert [scan[:5] for scan in scans] == [scan[:5] for scan in clean]
    errors = []
    for baseline, noisy in zip(clean, scans):
        for ideal, measured in zip(baseline[5:], noisy[5:]):
            if ideal <= 0.:
                assert measured == ideal
            elif .15 < ideal < 7.9:
                assert .05 <= measured < 8.
                errors.append(measured - ideal)
    assert len(errors) > 1000
    assert abs(sum(errors) / len(errors)) < .001
    rms = sqrt(sum(error**2 for error in errors) / len(errors))
    assert .009 < rms < .011, rms


if __name__ == '__main__':
    check(sys.argv[1])
