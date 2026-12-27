"""
내비게이션 계산 부분 (ROS2와 상관없는 순수 계산)
- 좌표 변환, 각도 정규화, PID 제어, 도착 판단, Carrot(당근) 따라가기
- 단위: 거리 m, 각도 rad, 시간 s
- 좌표 약속 (ROS 표준, 팀 합의 전 임시): 로봇 기준 +x = 앞, +y = 왼쪽, 반시계 회전 = +
"""
import math
from dataclasses import dataclass


def normalize_angle(angle):
    """각도를 -π ~ +π 로 맞추기 (가장 짧게 도는 쪽)"""
    return math.atan2(math.sin(angle), math.cos(angle))


def field_to_robot(robot, goal_x, goal_y):
    """필드 좌표의 목표를 로봇 기준(앞, 왼쪽)으로 바꾸기. robot = (x, y, yaw)"""
    rx, ry, ryaw = robot
    dx = goal_x - rx                           # 1단계: 빼기
    dy = goal_y - ry
    c, s = math.cos(ryaw), math.sin(ryaw)
    front = c * dx + s * dy                    # 2단계: 회전 (앞 + / 뒤 -)
    left = -s * dx + c * dy                    #              (왼쪽 + / 오른쪽 -)
    return front, left


def robot_to_field(robot, front, left):
    """반대 방향: 로봇 기준(앞, 왼쪽)을 필드 좌표로 바꾸기 (Vision이 주는 꼬깔 위치 변환용)"""
    rx, ry, ryaw = robot
    c, s = math.cos(ryaw), math.sin(ryaw)
    return rx + c * front - s * left, ry + s * front + c * left


def clip(value, limit):
    """최대값 제한: -limit ~ +limit"""
    return max(-limit, min(limit, value))


def path_remaining(path, robot):
    """경로로 남은 거리: 로봇 -> 가장 가까운 경로 점 -> 경로 끝까지 길이 (m)"""
    rx, ry = robot[0], robot[1]
    nearest = min(range(len(path)), key=lambda k: math.hypot(path[k][0] - rx, path[k][1] - ry))
    remain = math.hypot(path[nearest][0] - rx, path[nearest][1] - ry)
    for k in range(nearest, len(path) - 1):
        remain += math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1])
    return remain


# ---------------- PID ----------------
class Pid:
    """u = Kp*e + Ki*(오차를 쌓은 값) + Kd*(오차 변화 속도)"""

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, i_limit=0.0, d_alpha=0.5):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit      # I가 낼 수 있는 최대 명령 (적분 제한)
        self.d_alpha = d_alpha      # D 부드럽게: 0~1, 작을수록 더 부드럽지만 반응이 느림
        self.reset()

    def reset(self):
        """새 목표가 오거나 오차의 뜻이 바뀌면 쌓인 값과 이전 오차를 지운다"""
        self.integral = 0.0         # 오차를 쌓은 값 (∫e dt)
        self.prev_error = None      # 이전 오차 (D 계산용)
        self.d_filtered = 0.0       # 부드럽게 만든 오차 변화 속도

    def update(self, error, dt, use_i, limit):
        """
        error: 오차 (목표 - 현재), dt: 지난 계산 후 흐른 시간 (s)
        use_i: I를 쓸지 (False면 쌓인 값을 0으로), limit: 최대 명령
        """
        if dt <= 0.0:
            dt = 1e-3

        # P: 지금 오차
        p = self.kp * error

        # D: 오차가 얼마나 빨리 변하나 (위치값이 흔들리면 튀므로 부드럽게)
        if self.prev_error is not None:
            raw = (error - self.prev_error) / dt
            self.d_filtered = self.d_alpha * raw + (1.0 - self.d_alpha) * self.d_filtered
        self.prev_error = error
        d = self.kd * self.d_filtered

        # I: 오차를 계속 쌓기 (외란 때문에 남는 오차 없애기)
        if not use_i or self.ki <= 0.0:
            self.integral = 0.0
        else:
            nxt = self.integral + error * dt
            # 명령이 이미 최대값이면 더 쌓지 않음 (적분이 너무 커지는 것 방지)
            if abs(p + self.ki * nxt + d) < limit:
                self.integral = nxt
            # I가 낼 수 있는 명령에 상한 (적분 제한)
            self.integral = clip(self.integral, self.i_limit / self.ki)
        i = self.ki * self.integral

        return clip(p + i + d, limit)


@dataclass
class ControllerParams:
    """튜닝 값"""
    # 이동 (앞뒤, 좌우)
    kp_move: float = 0.8
    ki_move: float = 0.0
    kd_move: float = 0.0
    i_limit_move: float = 0.1      # I가 낼 수 있는 최대 이동 속도 (m/s)
    # 회전
    kp_turn: float = 1.5
    ki_turn: float = 0.0
    kd_turn: float = 0.0
    i_limit_turn: float = 0.3      # I가 낼 수 있는 최대 회전 속도 (rad/s)
    # 공통
    d_alpha: float = 0.5           # D 부드럽게 (0~1)
    max_move: float = 0.3          # 최대 앞걸음 속도 (m/s)
    max_turn: float = 1.0          # 최대 회전 속도 (rad/s)
    tol_dist: float = 0.10         # 허용 거리 (m)
    tol_yaw: float = math.radians(10.0)   # 허용 각도 (rad)
    # 앞걸음 위주 (휴머노이드는 옆걸음·뒷걸음이 느리고 잘 넘어짐)
    turn_in_place: float = math.radians(30.0)   # 가려는 쪽이 이 각도보다 벗어나면 제자리 회전
    walk_again: float = math.radians(5.0)      # 이 각도보다 작아지면 다시 걷기 (떨림 방지)
    slow_down: float = math.radians(10.0)       # 이 각도 안으로 틀어진 건 앞걸음을 안 줄임 (로컬 방향이 조금 튀어도 속도 일정)
    near_dist: float = 0.3         # 목표가 이 거리 안이면 마지막 방향 보면서 옆걸음으로 맞춤 (m)
    max_side: float = 0.05         # 멀 때 옆걸음 최대 (m/s)
    max_side_near: float = 0.15    # 가까울 때 옆걸음 최대 (m/s)
    max_back: float = 0.05         # 뒷걸음 최대 (m/s)
    latch: float = 2.0             # 도착 래치: 한 번 도착하면 허용 범위의 이 배수를 벗어나기 전까지 계속 도착 (0 = 안 씀)
    stop_ratio: float = 0.5        # 도착(ARRIVED)해도 허용 거리의 이 배수 안까지 더 걸어 들어간 뒤 멈춤 (1 = 도착하자마자 멈춤)

    def move_pid(self):
        return Pid(self.kp_move, self.ki_move, self.kd_move, self.i_limit_move, self.d_alpha)

    def turn_pid(self):
        return Pid(self.kp_turn, self.ki_turn, self.kd_turn, self.i_limit_turn, self.d_alpha)


@dataclass
class Command:
    """걸음 명령 + 상태"""
    front: float = 0.0     # 앞 속도 (m/s), 앞 + / 뒤 -
    left: float = 0.0      # 왼쪽 속도 (m/s), 왼쪽 + / 오른쪽 -
    turn: float = 0.0      # 회전 속도 (rad/s), 반시계 +
    arrived: bool = False  # 도착했는지 (도착해도 안쪽 원까지는 front/left 가 있을 수 있음)
    remain: float = 0.0    # 남은 거리 (m)
    carrot: tuple = None   # 이번에 향한 임시 목표 (화면 표시용)
    angle: float = None    # 가려는 쪽이 정면에서 벗어난 각도 (rad, 화면 표시용). None = 각도 안 봄 (NEAR)


def to_walk(front, left, turn, max_move, max_side, max_turn, ik_max_x, ik_max_y, ik_max_yaw):
    """
    내 속도 -> 보행(master2ik) 값. 비율로 바꿈 (중간 프로젝트처럼 값을 직접 정해서 보내는 방식)
      x_length = (앞 속도 / 최대 앞 속도) x 보행 x 최대값
      y_length = (옆 속도 / 최대 옆 속도) x 보행 y 최대값
      yaw      = (회전 속도 / 최대 회전 속도) x 보행 yaw 최대값
      flag     = 하나라도 0이 아니면 1 (걷기), 다 0이면 0 (멈춤)
    보행 최대값을 음수로 넣으면 방향이 반대가 됨 (보행 쪽 방향이 우리와 다를 때)
    반환: (x_length, y_length, yaw, flag)
    """
    def ratio(v, vmax):
        return clip(v / vmax, 1.0) if vmax > 0.0 else 0.0
    x = round(ratio(front, max_move) * ik_max_x, 1)
    y = round(ratio(left, max_side) * ik_max_y, 1)
    yaw = round(ratio(turn, max_turn) * ik_max_yaw, 1)
    flag = 1.0 if (x != 0.0 or y != 0.0 or yaw != 0.0) else 0.0
    return x, y, yaw, flag


def limit_walk(last, target, rates, dt):
    """
    보행 값 변화율 제한: 보행은 값이 갑자기 바뀌면 불안정하니까 1초에 rates 만큼만 바뀌게
      last: 지난번 보낸 (x, y, yaw), target: 이번에 보내려는 (x, y, yaw)
      rates: 1초에 바뀔 수 있는 최대 (x, y, yaw), 0 이하면 제한 없음
    0으로 가는 건(멈춤) 바로 적용 (꼬깔 앞에서 서야 할 때 늦으면 안 되니까)
    반환: (x, y, yaw, flag)
    """
    out = []
    for t, l, r in zip(target, last, rates):
        if t == 0.0 or r <= 0.0:
            out.append(t)
        else:
            step = r * max(dt, 0.0)
            out.append(round(l + max(-step, min(step, t - l)), 3))
    x, y, yaw = out
    flag = 1.0 if (x != 0.0 or y != 0.0 or yaw != 0.0) else 0.0
    return x, y, yaw, flag


def read_walking_parm(path):
    """
    보행 담당이 만든 walking_parm.yaml 에서 내비용 보행 최대값 읽기
      Nav_test_X -> ik_max_x, Nav_test_side_L -> ik_max_y, Nav_test_Yaw_L -> ik_max_yaw
    (L = 왼쪽 = +, R = 오른쪽 = - 라서 우리 방향(왼쪽 +, 반시계 +)과 같음. 크기만 씀)
    반환: {'ik_max_x': .., 'ik_max_y': .., 'ik_max_yaw': ..}, 파일이 없거나 값이 없으면 None
    """
    import yaml
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return None

    def find(d):
        # ros__parameters 가 몇 단계 안에 있어도 찾기
        if isinstance(d, dict):
            if 'Nav_test_X' in d:
                return d
            for v in d.values():
                r = find(v)
                if r is not None:
                    return r
        return None
    d = find(data)
    try:
        return {'ik_max_x': abs(float(d['Nav_test_X'])),
                'ik_max_y': abs(float(d.get('Nav_test_side_L', d.get('Nav_test_side_R')))),
                'ik_max_yaw': abs(float(d.get('Nav_test_Yaw_L', d.get('Nav_test_Yaw_R'))))}
    except (TypeError, KeyError, ValueError):
        return None


class CmdSmoother:
    """
    명령 부드럽게 (Bit-Bots smoothing_tau 와 같은 방식, 지수 이동 평균)
    - 새 명령을 바로 쓰지 않고 이전 명령과 섞음: tau 초 지나면 새 값의 63% 만큼 바뀜
      -> 방향이 조금 튀어도 앞 30 -> 10 처럼 확 떨어지지 않고 천천히 바뀜 (보행이 덜 휘청임)
    - 0이 되는 것(멈춤, 제자리 회전, 회전 끝)과 방향이 바뀌는 것은 바로 적용 (안전, 회전과 걷기가 안 겹치게)
    - tau = 0 이면 안 씀
    """

    def __init__(self, tau=0.2):
        self.tau = tau
        self.last = None

    def reset(self):
        self.last = None

    def step(self, front, left, turn, dt):
        new = (front, left, turn)
        if self.tau <= 0.0 or self.last is None or dt <= 0.0:
            self.last = new
            return new
        a = 1.0 - math.exp(-dt / self.tau)
        out = []
        for k, (n, o) in enumerate(zip(new, self.last)):
            if n == 0.0 or n * o < 0.0:
                out.append(n)                     # 멈춤이나 방향 바뀜은 바로 (회전도: 걷기로 바뀔 때 yaw 가 안 남게)
            else:
                out.append(o + a * (n - o))
        self.last = tuple(out)
        return self.last


class ForwardWalk:
    """
    앞걸음 위주로 한 점을 향해 걷기
    - 그 점이 정면에서 turn_in_place 보다 벗어나 있으면: 제자리에서 돌기만 (앞·옆 0)
    - walk_again 보다 정면에 가까워지면 다시 걷기 (두 값을 다르게 해서 경계에서 떨지 않게)
    - 걸을 때: 회전은 0 (yaw 를 앞·옆과 같이 보내면 보행이 크게 흔들려서, 돌기와 걷기를 완전히 나눔)
      앞 속도는 정면에서 slow_down 보다 벗어난 만큼 줄이고, 옆걸음은 max_side, 뒷걸음은 max_back 까지만
      (slow_down 안쪽은 안 줄임: 로컬 방향이 몇 도씩 튀어도 앞 속도가 출렁이지 않게)
    """

    def __init__(self, params):
        self.p = params
        self.turning = False
        self.err = 0.0            # 마지막으로 본 각도 (화면 표시용)

    def reset(self):
        self.turning = False

    def step(self, front, left, front_pid, left_pid, turn_pid, dt, use_i, speed_dist=None):
        """
        front, left: 그 점의 로봇 기준 위치. 반환: (앞, 왼쪽, 회전) 속도
        speed_dist: 앞 속도를 정할 거리 (경로 따라갈 때 = 목표까지 남은 경로 길이, Bit-Bots 방식)
                    None 이면 그 점까지 앞 거리
        """
        p = self.p
        err = math.atan2(left, front)                 # 그 점이 정면에서 몇 도 벗어났나
        self.err = err
        if not self.turning and abs(err) > p.turn_in_place:
            self.turning = True
        elif self.turning and abs(err) < p.walk_again:
            self.turning = False
        if self.turning:
            front_pid.reset()                         # 서 있는 동안 I가 쌓이지 않게
            left_pid.reset()
            return 0.0, 0.0, turn_pid.update(err, dt, False, p.max_turn)   # 돌기: 회전만
        turn_pid.reset()
        # 정면에서 slow_down 보다 벗어난 만큼 천천히 (turn_in_place 에서 0)
        over = max(0.0, abs(err) - p.slow_down)
        scale = max(0.0, 1.0 - over / max(p.turn_in_place - p.slow_down, 1e-6))
        f = max(-p.max_back, front_pid.update(front if speed_dist is None else speed_dist,
                                              dt, use_i, p.max_move) * scale)
        l = left_pid.update(left, dt, use_i, p.max_side)
        return f, l, 0.0                              # 걷기: 앞·옆만 (회전 0)


class GoalController:
    """
    목표 위치까지 PID로 이동하고 도착을 판단
      FAR   (near_dist 보다 멂): 앞걸음 위주로 목표 점을 향해 걷기
      NEAR  (near_dist 안)     : 옆걸음·작은 뒷걸음으로 위치만 맞추기 (회전 0)
      ALIGN (위치 도착)         : 제자리에서 마지막 방향 맞추기 (회전만)
    yaw 를 앞·옆과 같이 보내면 보행이 크게 흔들려서, 위치 먼저 맞추고 방향은 나중에 맞춤
    도착 래치: 한 번 도착하면 위치가 조금 흔들려도 다시 안 움직임 (허용 범위의 latch 배를 벗어날 때만 다시)
      -> 랜드마크가 안 보여 내 위치가 흔들릴 때 목표 근처에서 잔발·제자리 회전을 반복하지 않게
         (RoboCup Bit-Bots reached_goal 의 latching, ROS latch_xy_goal_tolerance 와 같은 생각)
    """

    def __init__(self, params=None):
        self.p = params or ControllerParams()
        self.front_pid = self.p.move_pid()
        self.left_pid = self.p.move_pid()
        self.turn_pid = self.p.turn_pid()
        self.walk = ForwardWalk(self.p)
        self.mode = None
        self.latched = False      # 도착한 뒤 계속 도착 상태인지 (새 목표가 오면 reset 으로 풂)
        self.settled = False      # 안쪽 원(허용 거리 x stop_ratio)까지 들어가서 멈췄는지

    def reset(self):
        """새 목표: PID 초기화 + 도착 래치 풂"""
        self.reset_control()
        self.latched = False
        self.settled = False

    def reset_control(self):
        self.front_pid.reset()
        self.left_pid.reset()
        self.turn_pid.reset()
        self.walk.reset()
        self.mode = None

    def set_mode(self, mode):
        if self.mode != mode:
            self.turn_pid.reset()     # 회전 오차의 뜻이 바뀌므로 초기화
            if mode != 'FAR':         # FAR 로 바뀔 때는 돌던 중이면 계속 돌기
                self.walk.reset()
            self.mode = mode

    def in_tolerance(self, robot, goal):
        """지금 도착 범위 안인지 (거리·방향 둘 다, 이미 도착했으면 래치 배수까지) -> step 이 arrived 를 돌려줄 상태"""
        p = self.p
        k = p.latch if (self.latched and p.latch > 0.0) else 1.0
        dist = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
        return dist < k * p.tol_dist and abs(normalize_angle(goal[2] - robot[2])) < k * p.tol_yaw

    def step(self, robot, goal, dt):
        """robot, goal: (x, y, yaw)  [m, m, rad]"""
        p = self.p
        gx, gy, gyaw = goal
        cmd = Command(carrot=(gx, gy))

        # 목표를 로봇 기준으로
        front, left = field_to_robot(robot, gx, gy)
        dist = math.hypot(front, left)
        cmd.remain = dist

        # 최종 방향까지 돌아야 할 각도 (목표 - 현재)
        final_turn = normalize_angle(gyaw - robot[2])

        # 도착 판단: 거리와 방향 둘 다 허용 범위 안 -> ARRIVED
        #   이미 도착했으면(래치) 허용 범위의 latch 배 안이면 계속 도착 (위치 흔들림으로 다시 움직이지 않게)
        #   도착해도 바로 멈추지 않고, 허용 거리의 stop_ratio 배(안쪽 원) 안까지 위치만 더 맞춘 뒤 멈춤 (방향은 그대로)
        #   한 번 멈추면(settled) 래치 범위를 벗어나기 전까지 계속 멈춤
        k = p.latch if (self.latched and p.latch > 0.0) else 1.0
        if dist < k * p.tol_dist and abs(final_turn) < k * p.tol_yaw:
            cmd.arrived = True
            self.latched = True
            if self.settled or dist < p.stop_ratio * p.tol_dist:
                self.settled = True       # 정지 명령 (front, left, turn 모두 0)
                self.reset_control()
                return cmd
            if self.mode != 'INNER':      # 안쪽 원까지: 옆걸음·작은 뒷걸음으로 위치만 (회전 0)
                self.reset_control()
                self.mode = 'INNER'
            cmd.front = max(-p.max_back, self.front_pid.update(front, dt, True, p.max_move))
            cmd.left = self.left_pid.update(left, dt, True, p.max_side_near)
            return cmd
        self.latched = False          # 많이 밀렸음: 다시 움직여서 맞춤
        self.settled = False

        # NEAR 에 들어오면 near_dist 의 1.5배를 벗어나야 FAR 로 돌아감
        # (경계에서 로컬이 흔들리면 FAR 회전 <-> NEAR 걷기가 0.1초마다 바뀌어서 보행이 흔들림)
        near_out = p.near_dist * (1.5 if self.mode in ('NEAR', 'ALIGN') else 1.0)
        if dist >= near_out:
            # 멀다: 목표 쪽으로 몸을 돌리고 앞으로 (I로 미끄러짐 때문에 남는 거리까지 없앰)
            self.set_mode('FAR')
            cmd.front, cmd.left, cmd.turn = self.walk.step(
                front, left, self.front_pid, self.left_pid, self.turn_pid, dt, True)
            cmd.angle = self.walk.err
        elif dist >= p.tol_dist * (1.5 if self.mode == 'ALIGN' else 1.0):
            # 가깝다: 옆걸음·작은 뒷걸음으로 위치만 맞추기 (회전은 위치 맞춘 뒤 ALIGN 에서)
            # (ALIGN 중이면 허용 거리의 1.5배를 벗어날 때만 다시 NEAR: 경계에서 회전<->걷기가 자꾸 안 바뀌게)
            self.set_mode('NEAR')
            cmd.front = max(-p.max_back, self.front_pid.update(front, dt, True, p.max_move))
            cmd.left = self.left_pid.update(left, dt, True, p.max_side_near)
            cmd.turn = 0.0
        else:
            # 위치는 도착: 제자리에서 최종 방향만 맞춘다 (I로 남는 각도까지 없앰)
            if self.mode != 'ALIGN':
                self.reset()
                self.mode = 'ALIGN'
            cmd.turn = self.turn_pid.update(final_turn, dt, True, p.max_turn)
            cmd.angle = final_turn
        return cmd


class PathFollower:
    """
    경로 위 조금 앞선 점(Carrot, 당근)을 따라가기
    - 가장 가까운 경로 점을 찾고, 거기서 carrot_points개 앞의 점을 임시 목표로 삼는다
    - 당근 쪽으로 앞걸음 위주로 걷는다 (많이 벗어나 있으면 먼저 제자리 회전)
    - 당근이 경로 끝에 닿으면 GoalController로 최종 목표에 정확히 도착하고 방향을 맞춘다
    - line_free(a, b)를 주면: 로봇에서 당근(또는 목표)까지 직선이 꼬깔 범위를 지나는지 검사해서
      지나면 당근을 한 칸씩 가까이 당긴다 (경로가 꺾인 곳에서 모서리를 깎아 꼬깔을 박지 않게)
      목표까지 직선이 안전할 때만 목표로 곧장 간다 (목표가 꼬깔 바로 뒤면 경로를 따라 돌아감)
      그리고 지금 걷는 방향으로 1초 동안 갔을 때 꼬깔 범위에 들어가면 걷지 말고 먼저 돈다
      (휴머노이드는 몸이 향한 쪽으로 걸어서, 당근 쪽으로 다 돌기 전에 걸으면 꼬깔 쪽으로 휘어 들어감)
    """

    def __init__(self, params=None, carrot_points=5, line_free=None):
        self.p = params or ControllerParams()
        self.final = GoalController(self.p)      # 경로 끝: 최종 목표에 정확히 도착
        self.front_pid = self.p.move_pid()       # 경로 중간: 당근 따라가기 (I 안 씀)
        self.left_pid = self.p.move_pid()
        self.turn_pid = self.p.turn_pid()
        self.walk = self.final.walk              # 돌기/걷기 상태는 하나로 같이 씀 (당근 <-> 최종 목표로 바뀌어도 돌던 건 계속)
        self.carrot_points = carrot_points       # 몇 개 앞의 점을 당근으로 쓸지 (m가 아니라 개수)
        self.line_free = line_free               # (a, b) -> 직선으로 가도 안전한지 (None = 검사 안 함)
        self.on_carrot = False

    def reset(self, keep_turn=False):
        """keep_turn: True면 돌던 중일 때 계속 돌기 (목표가 바뀌어도 walk_again 안에 들어올 때까지)"""
        turning = self.walk.turning
        self.final.reset()
        self.walk.turning = turning and keep_turn
        self.front_pid.reset()
        self.left_pid.reset()
        self.turn_pid.reset()
        self.on_carrot = False

    def step(self, robot, path, goal, dt):
        """robot, goal: (x, y, yaw)   path: [(x, y), ...]"""
        rx, ry, _ = robot
        n = len(path)

        # 1. 가장 가까운 경로 점 찾기, 남은 경로 길이
        nearest = min(range(n), key=lambda k: math.hypot(path[k][0] - rx, path[k][1] - ry))
        remain = path_remaining(path, robot)

        # 이미 도착 범위 안이면 경로 끝까지 안 가고 바로 도착 처리
        #   (허용 범위가 큰 목표, 예: 리시버 0.75m. TP는 0.75m 안이면 도착으로 보고 패스를 차므로 그때 같이 멈춤)
        if self.final.in_tolerance(robot, goal):
            self.on_carrot = False
            cmd = self.final.step(robot, goal, dt)
            cmd.remain = remain
            return cmd

        # 2. 몇 개 앞의 점 = 당근
        c = nearest + self.carrot_points
        free = self.line_free or (lambda a, b: True)
        if c >= n - 1 and free((rx, ry), goal[:2]):
            # 당근이 경로 끝에 닿음 -> 최종 목표로 정확히 이동 + 방향 맞추기
            if self.on_carrot:
                turning = self.walk.turning
                self.final.reset()
                self.walk.turning = turning      # 돌던 중이면 계속 돌기
                self.on_carrot = False
            cmd = self.final.step(robot, goal, dt)
            cmd.remain = remain
            return self.check_motion(robot, cmd, goal[:2])

        # 3. 당근을 로봇 기준으로 바꿔서 앞걸음 위주로 따라가기 (P + D)
        #    당근은 항상 조금 앞에 있어서 오차가 0이 되지 않으므로 I는 쓰지 않음
        if not self.on_carrot:
            self.front_pid.reset()
            self.left_pid.reset()
            self.turn_pid.reset()
            self.on_carrot = True
        # 당근까지 직선이 꼬깔 범위를 지나면 당근을 한 칸씩 가까이 당김 (최소 바로 다음 점)
        c = min(c, n - 1)
        while c > nearest + 1 and not free((rx, ry), path[c]):
            c -= 1
        c = min(max(c, nearest + 1), n - 1)
        front, left = field_to_robot(robot, path[c][0], path[c][1])
        # 앞 속도는 목표까지 남은 경로 길이로 정함
        f, l, t = self.walk.step(front, left, self.front_pid, self.left_pid, self.turn_pid, dt, False, remain)
        return self.check_motion(robot, Command(front=f, left=l, turn=t, remain=remain, carrot=tuple(path[c]),
                                                angle=self.walk.err), path[c])

    def check_motion(self, robot, cmd, target, look_time=1.0):
        """
        지금 명령(앞, 옆)대로 look_time 초 걸었을 때 꼬깔 범위에 들어가면 걷지 말고 돌기만
        (걷는 거리는 target 까지 거리보다 길게 안 봄. 회전이 거의 없으면 멈춰 버리지 않게 그대로 둠)
        """
        if self.line_free is None or (cmd.front == 0.0 and cmd.left == 0.0) or abs(cmd.turn) < 0.05:
            return cmd
        rx, ry, yaw = robot
        dist = min(math.hypot(cmd.front, cmd.left) * look_time,
                   math.hypot(target[0] - rx, target[1] - ry))
        speed = math.hypot(cmd.front, cmd.left)
        dx = (math.cos(yaw) * cmd.front - math.sin(yaw) * cmd.left) / speed * dist
        dy = (math.sin(yaw) * cmd.front + math.cos(yaw) * cmd.left) / speed * dist
        if not self.line_free((rx, ry), (rx + dx, ry + dy)):
            cmd.front, cmd.left = 0.0, 0.0
        return cmd
