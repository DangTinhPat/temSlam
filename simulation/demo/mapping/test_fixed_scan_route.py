import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from fixed_scan_route import FixedScanRoute


class BodyLookTests(unittest.TestCase):
    def test_intermediate_look_turns_then_waits_before_driving(self):
        with TemporaryDirectory() as folder:
            spec = Path(folder) / 'route.json'
            spec.write_text(json.dumps({'waypoints': [
                {'x': 0., 'y': 0., 'look_yaw_deg': 90.}, {'x': 2., 'y': 0.}]}))
            backend = Mock(running=True, live_scan=None, map_session=None)
            backend.telemetry = {'mode': 'Balancing', 'drive_ready': '1'}
            backend.view = dict(t=5., x=0., y=0., qw=1., qx=0., qy=0., qz=0.)
            route = FixedScanRoute(backend, spec)
            route.phase = 'drive'
            route.update(True, False)
            self.assertEqual(route.index, 0)
            self.assertEqual(backend.command_drive.call_args.args[0], 0.)
            self.assertGreater(backend.command_drive.call_args.args[1], 0.)
            backend.view.update(t=45., qw=math.sqrt(.5), qz=math.sqrt(.5))
            route.update(True, False)
            self.assertEqual(route.index, 0)
            backend.send.assert_called_with('STOP')
            backend.view['t'] += 2.1
            route.update(True, False)
            self.assertEqual(route.index, 1)
            self.assertIsNone(route._final_heading_since)
