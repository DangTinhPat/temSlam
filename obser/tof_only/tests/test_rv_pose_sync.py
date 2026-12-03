import pytest

from obser.tof_only.rv_pose_sync import Motion, PoseSync, esp_sample


def test_parse_hardware_snapshot():
    line = (b'E1,1000123,SENS imu_age=0ms seed=1 legs=1 wheels=1 homed=0 '
            b'joint_q=[0 0 1 0 0 2] pitch=-0.02 pitch_rate=0 '
            b'yaw_rate=0.013 ybias=0.010 acc=[0 0 9.81] irq=0')
    sample = esp_sample(line, .035)
    assert sample.valid
    assert sample.stamp == pytest.approx(1.000123)
    assert (sample.left, sample.right, sample.pitch, sample.rate) == pytest.approx((.035,.070,-.02,.003))
    assert not esp_sample(line.replace(b'wheels=1', b'wheels=0'), .035).valid


def test_pair_tof_to_interpolated_encoder_and_imu():
    sync = PoseSync()
    assert not list(sync.motion(Motion(1., 0, 0, 0, 0, 0, .2, True)))
    sync.tof(1.1, [1.2])
    [(stamp, ranges, pose)] = sync.motion(Motion(1.2,.1,.12,0.,.2,.02,.2,True))
    assert stamp == 1.1 and ranges == [1.2]
    assert pose == pytest.approx((.05,.06,.02,.1,.01))
    sync.tof(1.3, [1.5])
    assert not list(sync.motion(Motion(1.8,.1,.12,0.,.2,.02,.2,True)))
