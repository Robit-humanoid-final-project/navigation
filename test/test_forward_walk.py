"""앞걸음 위주로 걷는지 확인 (휴머노이드는 옆걸음·뒷걸음이 느리고 잘 넘어짐)"""
import math

from robit_navigation.astar import GridPlanner
from robit_navigation.nav_core import ControllerParams, GoalController, PathFollower, normalize_angle

R = math.radians


def drive(start, goal, max_time=60.0):
    """반환: 도착 여부, 마지막 위치, 명령 기록 [(남은 거리, 앞, 옆, 회전), ...]"""
    p = GridPlanner(-4.5, 4.5, -3.0, 3.0, robot_radius=0.15, margin=0.15)
    params = ControllerParams()
    f = PathFollower(params, 5)
    x, y, yaw = start
    log, path = [], None
    for k in range(int(max_time / 0.1)):
        if k % 10 == 0:
            path = p.plan((x, y), goal[:2])
        c = f.step((x, y, yaw), path, goal, 0.1)
        if c.arrived:
            return True, (x, y, yaw), log, params
        log.append((math.hypot(goal[0] - x, goal[1] - y), c.front, c.left, c.turn))
        cs, sn = math.cos(yaw), math.sin(yaw)
        x += (cs * c.front - sn * c.left) * 0.1
        y += (sn * c.front + cs * c.left) * 0.1
        yaw = normalize_angle(yaw + c.turn * 0.1)
    return False, (x, y, yaw), log, params


def test_goal_behind_turns_first():
    # 목표가 등 뒤: 뒤로 걷지 않고 먼저 제자리에서 돌기
    ok, pose, log, p = drive((0.0, 0.0, 0.0), (-2.0, 0.0, R(180)))
    assert ok
    _, front, left, turn = log[0]
    assert front == 0.0 and left == 0.0 and abs(turn) > 0.5        # 첫 명령 = 제자리 회전
    assert all(fr >= -p.max_back - 1e-9 for _, fr, _, _ in log)    # 뒷걸음은 제한 안
    assert abs(normalize_angle(pose[2] - R(180))) < p.tol_yaw


def test_far_is_mostly_forward():
    # 멀리 갈 때: 옆걸음은 max_side 까지만, 대부분 앞걸음
    ok, _, log, p = drive((-3.0, -2.0, R(90)), (2.0, 2.0, 0.0))
    assert ok
    far = [(fr, le) for d, fr, le, _ in log if d > p.near_dist + 0.05]
    assert all(abs(le) <= p.max_side + 1e-9 for _, le in far)
    forward = sum(fr for fr, _ in far)
    side = sum(abs(le) for _, le in far)
    assert side < 0.25 * forward                                     # 옆으로 간 거리 < 앞으로 간 거리의 25% (걸을 때 회전 0이라 방향 어긋남은 옆걸음으로 맞춤)


def test_near_uses_side_step():
    # 바로 옆 25cm 목표: 돌지 않고 옆걸음으로 맞춤 (마지막 방향 = 지금 방향)
    ok, pose, log, p = drive((0.0, 0.0, 0.0), (0.0, 0.25, 0.0))
    assert ok
    assert max(abs(le) for _, _, le, _ in log) > p.max_side          # 가까우면 옆걸음 씀
    assert all(abs(le) <= p.max_side_near + 1e-9 for _, _, le, _ in log)
    assert abs(pose[2]) < p.tol_yaw


def test_arrive_latch():
    # 도착 래치: 한 번 도착하면 위치가 조금 흔들려도(허용 범위 2배 안) 다시 안 움직임
    from robit_navigation.nav_core import GoalController
    p = ControllerParams(tol_dist=0.15, tol_yaw=math.radians(15), latch=2.0)
    g = GoalController(p)
    goal = (1.0, 0.0, 0.0)
    assert g.step((0.95, 0.0, 0.0), goal, 0.1).arrived                 # 5cm: 도착
    c = g.step((0.78, 0.05, math.radians(20)), goal, 0.1)              # 22cm, 20도 흔들림 (허용 범위 밖, 2배 안)
    assert c.arrived and c.front == c.left == c.turn == 0.0            # 그래도 계속 도착, 안 움직임
    c = g.step((0.6, 0.0, 0.0), goal, 0.1)                              # 40cm: 2배(30cm) 넘게 밀림
    assert not c.arrived and c.front > 0.0                              # 다시 걸어감
    # 래치를 끄면(0) 허용 범위만 벗어나도 다시 움직임
    g2 = GoalController(ControllerParams(tol_dist=0.15, tol_yaw=math.radians(15), latch=0.0))
    assert g2.step((0.95, 0.0, 0.0), goal, 0.1).arrived
    assert not g2.step((0.78, 0.0, 0.0), goal, 0.1).arrived
    # 새 목표(reset)면 래치 풀림
    g.step((0.95, 0.0, 0.0), goal, 0.1)
    g.reset()
    assert not g.step((0.78, 0.0, 0.0), goal, 0.1).arrived


def test_no_corner_cut_behind_cone():
    # 목표가 꼬깔 바로 뒤: 경로 끝에서 목표로 직선으로 가면 꼬깔을 가로지름 -> 안 박고 돌아가야 함
    pl = GridPlanner(-4.5, 4.5, -3.0, 3.0, resolution=0.1, robot_radius=0.15, margin=0.08, boundary_margin=0.2)
    pl.set_obstacles([(0.0, 0.0, 0.1)])
    assert not pl.segment_free((-0.5, 0.0), (0.6, 0.0))      # 꼬깔을 지나는 직선
    assert pl.segment_free((-0.5, 0.5), (0.6, 0.5))          # 꼬깔 옆으로 지나는 직선
    f = PathFollower(ControllerParams(), 5, line_free=pl.segment_free)
    goal = (0.6, 0.0, 0.0)
    x, y, th, dt, closest, path, arrived = -1.5, 0.0, 0.0, 0.05, 9.0, None, False
    for k in range(800):
        if k % 20 == 0:
            path = pl.plan((x, y), goal[:2])
        c = f.step((x, y, th), path, goal, dt)
        if c.arrived:
            arrived = True
            break
        x += (math.cos(th) * c.front - math.sin(th) * c.left) * dt
        y += (math.sin(th) * c.front + math.cos(th) * c.left) * dt
        th += c.turn * dt
        closest = min(closest, math.hypot(x, y))
    assert arrived
    assert closest > 0.25        # 로봇 반지름 0.15 + 꼬깔 0.1 = 0.25 보다 가까우면 부딪힘


def test_small_heading_error_keeps_speed():
    # 10도 안으로 틀어진 건 앞걸음을 안 줄이고, 걸을 때는 회전 0 (yaw 와 앞을 같이 안 보냄)
    from robit_navigation.nav_core import ForwardWalk
    p = ControllerParams()
    w = ForwardWalk(p)
    fp, lp, tp = p.move_pid(), p.move_pid(), p.turn_pid()
    for deg in (0, 5, 9):
        a = math.radians(deg)
        f, _, t = w.step(math.cos(a), math.sin(a), fp, lp, tp, 0.1, False)
        assert abs(f - p.max_move) < 1e-9 and t == 0.0


def test_turn_and_walk_never_together():
    # 30도 넘게 틀어지면 회전만, 5도 안으로 맞으면 앞·옆만 (yaw 와 다른 명령이 동시에 안 나감)
    from robit_navigation.nav_core import ForwardWalk
    p = ControllerParams()
    w = ForwardWalk(p)
    fp, lp, tp = p.move_pid(), p.move_pid(), p.turn_pid()
    seq = [40, 25, 10, 6, 4, 12, 28, 35, 0]
    out = []
    for deg in seq:
        a = math.radians(deg)
        out.append(w.step(math.cos(a), math.sin(a), fp, lp, tp, 0.1, False))
    for f, l, t in out:
        assert t == 0.0 or (f == 0.0 and l == 0.0)          # 회전이 있으면 앞·옆은 0
    assert [t != 0.0 for _, _, t in out] == [True, True, True, True, False, False, False, True, False]


def test_goal_near_no_turn_while_moving():
    # 목표 근처(NEAR)에서도 위치 맞추는 동안은 회전 0, 위치 맞춘 뒤(ALIGN) 회전만
    from robit_navigation.nav_core import GoalController
    g = GoalController(ControllerParams())
    c = g.step((0.0, 0.0, 0.0), (0.2, 0.1, math.radians(60)), 0.1)
    assert c.turn == 0.0 and (c.front != 0.0 or c.left != 0.0)
    c = g.step((0.0, 0.0, 0.0), (0.01, 0.0, math.radians(60)), 0.1)
    assert c.turn != 0.0 and c.front == 0.0 and c.left == 0.0


def test_cmd_smoother():
    from robit_navigation.nav_core import CmdSmoother
    s = CmdSmoother(0.2)
    assert s.step(0.3, 0.0, 0.0, 0.1) == (0.3, 0.0, 0.0)           # 처음은 그대로
    f, _, _ = s.step(0.1, 0.0, 0.0, 0.1)
    assert 0.1 < f < 0.3                                            # 30 -> 10 이 확 안 떨어짐
    assert s.step(0.0, 0.0, 0.5, 0.1)[0] == 0.0                     # 멈춤(앞 0)은 바로
    assert CmdSmoother(0.0).step(0.1, 0.0, 0.0, 0.1) == (0.1, 0.0, 0.0)   # tau 0 = 안 씀


def test_angle_for_ui():
    """UI 표시용 각도: 당근 따라갈 때·FAR 는 가려는 쪽 각도, ALIGN 은 최종 방향까지 각도, NEAR 는 None"""
    p = ControllerParams()
    f = PathFollower(p, 5)
    path = [(0.1 * k, 1.0 * 0.1 * k) for k in range(40)]          # 45도 방향 경로
    c = f.step((0.0, 0.0, 0.0), path, (3.9, 3.9, 0.0), 0.1)
    assert c.angle is not None and abs(math.degrees(c.angle) - 45.0) < 3.0
    g = GoalController(p)
    c = g.step((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(90)), 0.1)  # 위치 도착, 방향만 남음
    assert abs(math.degrees(c.angle) - 90.0) < 1e-6
    g = GoalController(p)
    c = g.step((0.0, 0.0, 0.0), (p.near_dist * 0.8, 0.0, 0.0), 0.1)  # NEAR
    assert c.angle is None


def test_arrived_walks_into_inner_circle():
    """ARRIVED 떠도 허용 거리 절반(안쪽 원)까지는 위치만 더 맞추고, 들어오면 멈춤. 멈춘 뒤엔 래치 범위 안이면 계속 멈춤"""
    p = ControllerParams()
    p.tol_dist = 0.15
    g = GoalController(p)
    goal = (0.0, 0.0, 0.0)
    c = g.step((-0.12, 0.0, 0.0), goal, 0.1)           # 15cm 안, 7.5cm 밖
    assert c.arrived and c.front > 0.0 and c.turn == 0.0
    c = g.step((-0.05, 0.0, 0.0), goal, 0.1)           # 7.5cm 안 -> 멈춤
    assert c.arrived and c.front == 0.0 and c.left == 0.0 and c.turn == 0.0
    c = g.step((-0.12, 0.0, 0.0), goal, 0.1)           # 다시 밀려도 래치(30cm) 안이면 계속 멈춤
    assert c.arrived and c.front == 0.0 and c.left == 0.0
    c = g.step((-0.40, 0.0, 0.0), goal, 0.1)           # 래치 밖 -> 다시 움직임
    assert not c.arrived


def test_arrive_inside_big_tolerance_before_path_end():
    """허용 범위가 크면(리시버 0.75m) 경로 끝까지 안 가도 범위 안에 들어오는 순간 도착"""
    p = ControllerParams()
    p.tol_dist, p.tol_yaw = 0.75, 0.45
    p.stop_ratio = 1.0
    f = PathFollower(p, 5)
    path = [(0.1 * k, 0.0) for k in range(31)]                 # 3m 직선, 목표 (3, 0)
    c = f.step((2.4, 0.0, 0.1), path, (3.0, 0.0, 0.0), 0.1)   # 0.6m 남음, 방향 6도
    assert c.arrived and c.front == 0.0 and c.left == 0.0 and c.turn == 0.0
    c = f.step((1.0, 0.0, 0.0), path, (3.0, 0.0, 0.0), 0.1)   # 2m 남음 -> 래치(1.5m) 밖 -> 다시 감
    assert not c.arrived


# ---------------- 30도 근처 무한 반복 방지 ----------------
def _loop_params():
    return ControllerParams(turn_in_place=math.radians(30.0), walk_again=math.radians(10.0),
                            slow_down=math.radians(10.0))


def _path_from(deg, n=30):
    a = math.radians(deg)
    return [(0.1 * k * math.cos(a), 0.1 * k * math.sin(a)) for k in range(n)]


def test_keep_turning_when_goal_shifts_a_little():
    f = PathFollower(_loop_params())
    for k, deg in enumerate([32, 27, 31, 28] * 5):
        path = _path_from(deg)
        if k:
            f.reset(keep_turn=True)      # 매번 목표가 조금 바뀜
        c = f.step((0.0, 0.0, 0.0), path, (*path[-1], 0.0), 0.1)
        assert c.front == 0.0 and c.turn > 0.5


def test_keep_turning_when_carrot_and_final_goal_swap():
    f = PathFollower(_loop_params())
    for k, deg in enumerate([32, 27, 31, 28] * 5):
        path = _path_from(deg, 30 if k % 2 else 5)       # 5점: 최종 목표로, 30점: 당근 따라가기
        c = f.step((0.0, 0.0, 0.0), path, (*path[-1], 0.0), 0.1)
        assert c.front == 0.0 and c.turn > 0.5


def test_cancel_stops_turning():
    f = PathFollower(_loop_params())
    path = _path_from(32)
    f.step((0.0, 0.0, 0.0), path, (*path[-1], 0.0), 0.1)
    f.reset()
    assert f.walk.turning is False


def test_turn_until_walk_again():
    f = PathFollower(_loop_params())
    seen = []
    for deg in (32, 27, 20, 11, 9, 20, 29):
        path = _path_from(deg)
        f.step((0.0, 0.0, 0.0), path, (*path[-1], 0.0), 0.1)
        seen.append(f.walk.turning)
    assert seen == [True, True, True, True, False, False, False]
