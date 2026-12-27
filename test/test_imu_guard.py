import math

from robit_navigation.imu_guard import ImuGuard


def run(g, seconds, t0, f, hz=100):
    """seconds 동안 hz 로 f(t) = (pitch, roll) 을 넣고 흔들림이 한 번이라도 있었는지"""
    any_shaky = False
    for k in range(int(seconds * hz)):
        t = t0 + k / hz
        any_shaky |= g.update(*f(t), t)
    return any_shaky, t0 + seconds


def sway(t):
    """평소 걸을 때: pitch·roll 이 ±3도로 흔들림 (rosbag: 2초 동안 5~6도)"""
    return 2.0 + 3.0 * math.sin(2 * math.pi * 1.5 * t), -1.0 + 3.0 * math.cos(2 * math.pi * 1.5 * t)


def test_normal_sway_no_stop():
    g = ImuGuard()
    shaky, _ = run(g, 10.0, 0.0, sway)
    assert not shaky


def test_glitch_ignored():
    """IMU 오류: 0.05초 동안 roll 이 딱 90, pitch 180 -> 무시"""
    g = ImuGuard()
    _, t = run(g, 3.0, 0.0, sway)
    shaky, t = run(g, 0.05, t, lambda t: (180.0, 90.0))
    assert not shaky
    shaky, _ = run(g, 2.0, t, sway)
    assert not shaky


def test_big_tilt_then_resume():
    """평균에서 30도 기울면 제자리걸음, 1초 동안 다시 안 넘으면 다시 걷기"""
    g = ImuGuard()
    _, t = run(g, 3.0, 0.0, sway)
    for k in range(30):                      # 0.3초 동안 30도까지 기욺 (한 번에 30도 넘게는 안 바뀜)
        g.update(2.0 + 30.0 * (k + 1) / 30, -1.0, t)
        t += 0.01
    assert g.shaky
    _, t = run(g, 0.5, t, sway)               # 평소로 돌아왔지만 아직 1초 안 됨
    assert g.shaky
    _, t = run(g, 0.6, t, sway)
    assert not g.shaky


def test_never_stuck():
    """계속 크게 흔들려도 3초 넘게 제자리걸음 하지 않음"""
    g = ImuGuard()
    _, t = run(g, 3.0, 0.0, sway)
    for k in range(30):
        g.update(2.0 + 30.0 * (k + 1) / 30, -1.0, t)
        t += 0.01
    assert g.shaky
    shaky_time = 0.0
    for k in range(500):                      # 5초 동안 30도 근처에서 계속 흔들림
        if g.update(32.0 + 3.0 * math.sin(k / 10), -1.0, t):
            shaky_time += 0.01
        t += 0.01
    assert not g.shaky and shaky_time < 3.1
