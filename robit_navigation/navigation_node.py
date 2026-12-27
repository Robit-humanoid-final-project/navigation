"""
내비게이션 노드 (내 담당 부분)

받는 토픽 (팀 메시지 humanoid_interfaces):
  nav_command    humanoid_interfaces/NavCommand   <- Taskplanner
                 nav_enable        : true일 때만 걸음. false = 멈추고 IDLE (Taskplanner가 킥 정렬할 때 등)
                 x, y, theta       : 목표 (필드 기준, m, rad)
                 pos_tolerance     : 이 거리 안이면 도착 (m), 0 이하면 tol_dist 사용
                 theta_tolerance   : 이 각도 안이면 도착 (rad), 0 이하면 tol_yaw_deg 사용
                 forbid_right_half : true = RIGHT 진영 금지 (Ready). 로봇 중심이 가운데선에서 center_margin 왼쪽까지만
                 avoid_ball        : true = 공을 장애물로 피함 (공 주변 0.37m 안으로 안 들어감)
  world_model    humanoid_interfaces/WorldModel   <- Localization (모두 필드 기준)
                 robot_pose        : 내 위치 x, y [m], theta [rad]
                 ball_pose, ball_detected : 공 위치 (안 보이면 마지막으로 본 위치를 씀)
                 obstacles         : 지금 보이는 꼬깔 -> 꼬깔 기억(obstacle_memory)으로 기억해서 씀
                 is_localized      : 아직 Localization에서 구현 안 됨 (항상 false) -> require_localized 가
                                     true일 때만 봄 (위치를 못 믿으면 NO_POSE로 멈춤)
  /Team2Data     humanoid_interfaces/TeamData     우리 팀 다른 로봇 위치 robot_x, robot_y (필드 기준) <- UDP
  nav_clear_cones std_msgs/Empty                  꼬깔 기억 지우기 (UI 버튼, 위치가 크게 틀렸다가 다시 잡혔을 때)
                 꼬깔처럼 피함. 1초 넘게 안 오면 무시. 양보(yield_to_teammate)·안전 정지 때는 멈춤
                 coordination_valid 면 kicker_id 로 역할을 정함: 키커는 멈추고 리시버는 피해서 감
  /TeamData      humanoid_interfaces/TeamData     우리 tp가 UDP로 보내는 값 -> 내 robot_id, kicker_id

보내는 토픽:
  nav_feedback   humanoid_interfaces/NavFeedback  -> Taskplanner
                 status            : 0 대기(IDLE) / 1 이동 중(MOVING, 다른 로봇 기다리는 중 포함)
                                     / 2 도착(ARRIVED) / 3 길 없음(BLOCKED, 위치 모름)
                 eta_seconds       : 도착 예상 시간 (s) = 남은 경로 길이 / max_move. 도착 0, 길 없음 -1
                 obstacles         : 고개 숙인 동안(vision_mode 2, 3)만 기억한 꼬깔 전역 좌표 (x, y) 리스트, 평소엔 빈 리스트 (tp 킥 판단용)
  master2ik      humanoid_interfaces/Master2IkMsg  -> 보행 (ik_walk)
                 x_length, y_length, yaw = 내 속도를 비율로 바꾼 값 (to_walk)
                   예) 앞 속도가 max_move 면 x_length = ik_max_x, 절반이면 ik_max_x 의 절반
                 flag = 1 걷기, 0 멈춤
                 (ik_max_x, ik_max_y, ik_max_yaw = 보행 yaml(walking_parm.yaml)의 Nav_test 값, 시작할 때 읽음)
  master2ik 는 nav_enable = true(목표 있음)일 때만 보냄 (팀 약속 "True일 때만 Walk").
                 false면 하나도 안 보냄 -> 로봇 멈추기는 Taskplanner(또는 UI Stop)가 master2ik flag 0 으로
  nav_path       nav_msgs/Path                    A-star 경로 (화면 표시용)
  nav_debug      visualization_msgs/MarkerArray   목표, 꼬깔·공 위험 범위, 당근, 상태 글자 (화면 표시용)

공 바로 앞에서 킥 위치 맞추기(킥 정렬)는 Taskplanner가 맡음 (그동안 nav_enable = false)

이동, 회전 모두 PID 제어 (ki, kd = 0 이면 P만)
튜닝 값은 실행 중에도 바꿀 수 있음 (빌드 다시 안 해도 됨):
  ros2 param set /navigation_node ki_move 0.5
"""
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Point, PoseStamped, Twist
from std_msgs.msg import Empty
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from humanoid_interfaces.msg import ImuMsg, Master2IkMsg, NavCommand, NavFeedback, TeamData, VSCommand, WorldModel

from robit_navigation.astar import GridPlanner
from robit_navigation.imu_guard import ImuGuard
from robit_navigation.teammate import (SpeedEstimator, look_ahead_point, plan_with_teammate,
                                      should_yield, stop_for_teammate, too_close)
from robit_navigation.nav_core import (CmdSmoother, ControllerParams, PathFollower, limit_walk, path_remaining,
                                     read_walking_parm, to_walk)
from robit_navigation.obstacle_memory import nearest_cones, ObstacleMemory, ObstacleMemoryParams

FRAME = 'map'
MAX_FEEDBACK_CONES = 3     # nav_feedback 으로 보내는 꼬깔 최대 개수 (로봇에서 가까운 순서)
# 상태 글자 -> NavFeedback.status 숫자 (팀 약속: 0 idle, 1 moving, 2 reached, 3 no path)
STATUS_CODE = {'IDLE': 0, 'MOVING': 1, 'WAITING': 1, 'ARRIVED': 2, 'BLOCKED': 3, 'NO_POSE': 3}

# 실행 중에 바꿀 수 있는 값 (이름: 기본값)
TUNABLE = {
    # PID: ki, kd 를 0으로 두면 P만, kd만 올리면 PD, 둘 다 올리면 PID
    'kp_move': 0.8, 'ki_move': 0.0, 'kd_move': 0.0,
    'i_limit_move': 0.1,       # I가 낼 수 있는 최대 이동 속도 (m/s)
    'kp_turn': 1.5, 'ki_turn': 0.0, 'kd_turn': 0.0,
    'i_limit_turn': 0.3,       # I가 낼 수 있는 최대 회전 속도 (rad/s)
    'd_alpha': 0.5,            # D 부드럽게 (0~1, 작을수록 부드러움)
    'max_move': 0.3,           # m/s
    'max_turn': 1.0,           # rad/s
    'tol_dist': 0.15,          # 기본 허용 거리 (m), NavCommand.pos_tolerance 가 0 이하일 때
    'tol_yaw_deg': 15.0,       # 기본 허용 각도 (도), NavCommand.theta_tolerance 가 0 이하일 때
    'arrive_latch': 2.0,       # 도착 래치: 한 번 도착하면 허용 범위의 이 배수를 벗어나기 전까지 안 움직임 (0 = 안 씀)
    'arrive_stop_ratio': 0.5,  # ARRIVED 떠도 허용 거리의 이 배수 안까지 더 걸어 들어가서 멈춤 (15cm면 7.5cm, 방향은 그대로)
                               # 리시버는 안 씀: ARRIVED 뜨면 바로 멈춤 (키커가 패스하니까 서서 기다려야 함)
    # 앞걸음 위주 (휴머노이드는 옆걸음·뒷걸음이 느리고 잘 넘어짐)
    'turn_in_place_deg': 30.0, # 가려는 쪽이 이 각도보다 벗어나면 멈추고 제자리 회전 (회전만 보냄). 작으면 로컬 흔들림에 돌기<->걷기가 자꾸 바뀜
    'walk_again_deg': 10.0,     # 이 각도보다 작아지면 다시 걷기 (걸을 때는 회전 0, 방향 어긋남은 옆걸음으로 맞춤)
    'slow_down_deg': 10.0,     # 속도 유지 각도: 이 각도 안으로 틀어진 건 앞걸음을 안 줄임 (로컬 방향이 조금 튀어도 속도 일정)
    'cmd_smoothing_tau': 0.2,  # 명령 부드럽게: 새 명령이 63% 반영되는 시간 (s), 0 = 안 씀 (Bit-Bots smoothing_tau)
    'near_dist': 0.3,          # 목표가 이 거리 안이면 마지막 방향 보면서 옆걸음으로 맞춤 (m)
    'max_side': 0.05,          # 멀 때 옆걸음 최대 (m/s)
    'max_side_near': 0.15,     # 가까울 때 옆걸음 최대 (m/s)
    'max_back': 0.05,          # 뒷걸음 최대 (m/s)
    'carrot_points': 5,        # 당근: 몇 개 앞 점
    'robot_radius': 0.15,      # 로봇 25 x 17cm를 덮는 원 반지름 (m)
    'margin': 0.0,             # 추가 여유 (m)
    'center_margin': 0.2,      # RIGHT 진영 금지일 때 로봇 중심이 가운데선에서 떨어져야 하는 거리 (m)
    'boundary_margin': 0.0,    # 로봇 중심이 필드 선에서 떨어져야 하는 거리 (m), 0 = 안 막음
    'outside_allow': 0.3,      # 필드 선 밖으로 나가도 되는 거리 (m). 목표가 필드 밖일 때 목표 근처에서만 나감 (골라인 근처 공 튐)
    'cone_radius': 0.1,        # 꼬깔 14 x 14cm를 덮는 원 반지름 (m)
    'ball_radius': 0.07,       # 공 반지름 (지름 14cm) (m)
    'replan_period': 1.0,      # 몇 초마다 다시 계획
    'keep_side_cost': 0.5,     # 지금 길에서 40cm 넘게 벗어난 칸의 추가 비용 (배). 꼬깔이 흔들려도 왼쪽/오른쪽이 안 바뀌게, 0 = 안 씀
    'require_localized': False,  # True: world_model.is_localized 가 false면 멈춤 (Localization 구현 후 켜기)
    # 우리 팀 다른 로봇 피하기
    'teammate_radius': 0.35,   # 다른 로봇 범위 반지름 (m). + robot_radius = 중심끼리 이 거리 안으로 안 감 (0.35 + 0.15 = 50cm)
    'yield_to_teammate': False,   # True: 다른 로봇이 가까이서 움직이면 멈춰서 양보 (한 로봇만 True)
    'yield_dist': 0.9,         # 이 거리 안에서 양보 (m)
    'stop_dist': 0.45,         # 다른 로봇이 바로 앞 이 거리 안이면 안전 정지 (m)
    # 보행(master2ik)으로 보낼 최대값. 시작할 때 walking_parm_file(보행 yaml)이 있으면 그 값으로 바뀜
    # (아래는 yaml이 없을 때 쓰는 값 = 11/26 보행 yaml 값). 음수로 넣으면 방향 반대
    'ik_max_x': 30.0,          # 앞 속도가 max_move 일 때 x_length       (yaml Nav_test_X)
    'ik_max_y': 10.0,          # 옆 속도가 max_side_near 일 때 y_length  (yaml Nav_test_side_L)
    'ik_max_yaw': 5.0,         # 회전 속도가 max_turn 일 때 yaw          (yaml Nav_test_Yaw_L)
    # 보행 값 변화율 제한 (보행이 갑자기 바뀌는 값에 약함): 1초에 이만큼만 바뀜, 멈춤(0)은 바로. 0 = 제한 없음
    'walk_rate_xy': 5.0,      # x_length, y_length 가 1초에 바뀔 수 있는 최대
    'walk_rate_yaw': 2.0,      # yaw 가 1초에 바뀔 수 있는 최대
}
# 시작할 때만 읽는 값
STARTUP_ONLY = {
    'rate': 10.0,              # 1초에 몇 번 계산
    'field_length': 9.0,       # m
    'field_width': 6.0,
    'grid_resolution': 0.1,    # 격자 한 칸 (m)
    # 꼬깔 기억 (카메라 시야와 맞추기)
    'view_angle_deg': 60.0,    # 카메라 시야 전체 각도
    'view_range': 3.0,         # 카메라가 꼬깔을 볼 수 있는 거리 (m)
    'view_min_range': 1.0,     # 이것보다 가까운 꼬깔은 카메라에 거의 안 잡힘 (m) -> 안 보여도 바로 안 지움 (rosbag: 0.5m 안 6%)
    'merge_dist': 0.5,         # 이 거리 안이면 같은 꼬깔 (카메라가 흔들려도 같은 꼬깔로 묶이게)
    # Localization이 꼬깔을 매 프레임 보낼 때 값
    #   (3초에 한 번 보내면: min_hits 1, forget_time 4.0, cone_smoothing 1.0 = 받으면 바로 인정, 다음 값까지 유지)
    'min_hits': 1,             # 몇 번 봐야 진짜 꼬깔로 인정
    'forget_time': 0.5,       # 카메라 앞인데 이만큼 안 보이면 지움 (s). 비전이 프레임 절반은 놓쳐서 0이면 진짜 꼬깔도 지워짐
    'cone_smoothing': 1.0,     # 다시 받으면 위치를 얼마나 새 값 쪽으로 옮길지 (1 = 새 값으로 바로 바꿈, 0.3 = 30%만)
    'max_unseen_time': 0.3,   # 카메라 밖이어도 이만큼 다시 안 보이면 지움 (s), 0 = 안 지움 (유령 꼬깔 방지)
    'near_keep_dist': 2.0,     # 카메라 밖이어도 로봇에서 이 거리 안 꼬깔은 (m)
    'near_keep_time': 30.0,     # 이만큼 기억 (s). 옆·뒤로 빠진 진짜 꼬깔 유지, 0 = 안 씀
    # 보행 담당 yaml. '' = 우리 패키지 config/walking_parm.yaml. 없으면 위 ik_max 값 사용
    'walking_parm_file': '',
    # 몸이 크게 흔들리면 잠깐 회전만 0, x·y 는 유지 (/Imu pitch·roll, 도). 걷는 중(MOVING)일 때만
    'imu_guard': False,         # False = 안 씀
    'imu_window': 2.0,         # 평소 기울기 = 최근 이만큼(s)의 평균
    'imu_jump_deg': 25.0,      # 평균에서 이만큼 넘게 벗어나면 회전 0 (rosbag 걷는 중 99.9%가 17~20도 안)
    'imu_calm_time': 1.0,      # 최소 이만큼(s) 회전 0. 그동안 다시 안 넘으면 끝
    'imu_max_hold': 3.0,       # 회전 0은 길어도 이만큼(s). 넘으면 평소 기울기를 새로 잡고 끝냄
}


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')

        for name, default in {**TUNABLE, **STARTUP_ONLY}.items():
            self.declare_parameter(name, default)
        p = lambda name: self.get_parameter(name).value

        # 보행 yaml 에서 보행 최대값 읽기
        path = os.path.expanduser(p('walking_parm_file')) or os.path.join(
            get_package_share_directory('robit_navigation'), 'config', 'walking_parm.yaml')
        walk = read_walking_parm(path)
        if walk:
            self.set_parameters([Parameter(k, value=v) for k, v in walk.items()])
            self.get_logger().info(f'보행 yaml 읽음: 앞 {walk["ik_max_x"]:g}, 옆 {walk["ik_max_y"]:g}, '
                                   f'회전 {walk["ik_max_yaw"]:g} ({path})')
        else:
            self.get_logger().warn(f'보행 yaml 없음 ({path}) -> 기본값 앞 {p("ik_max_x"):g}, '
                                   f'옆 {p("ik_max_y"):g}, 회전 {p("ik_max_yaw"):g}')

        self.rate = p('rate')
        self.field_l, self.field_w = p('field_length'), p('field_width')
        self.res = p('grid_resolution')
        self.memory = ObstacleMemory(ObstacleMemoryParams(
            merge_dist=p('merge_dist'), min_hits=p('min_hits'), forget_time=p('forget_time'),
            view_half_angle=math.radians(p('view_angle_deg')) / 2.0, view_range=p('view_range'),
            view_min_range=p('view_min_range'),
            max_unseen_time=p('max_unseen_time'), smoothing=p('cone_smoothing'),
            near_keep_dist=p('near_keep_dist'), near_keep_time=p('near_keep_time'),
            field_half_x=p('field_length') / 2.0, field_half_y=p('field_width') / 2.0))  # 필드 밖 꼬깔 버림

        self.robot = None          # 아직 위치를 못 받았으면 None
        self.goal = None           # 아직 목표를 못 받았으면 None
        self.nav_enable = False    # NavCommand.nav_enable (false면 master2ik를 절대 안 보냄)
        self.obstacles = []        # 계획에 쓰는 꼬깔 [(x, y, 반지름), ...] (필드 기준)
        self.left_only = False     # True: RIGHT 진영 금지 (Ready), NavCommand.forbid_right_half
        self.avoid_ball = True     # True: 공을 장애물로 피함, NavCommand.avoid_ball
        self.localized = True      # world_model.is_localized
        self.vision_mode = 1       # tp가 보낸 카메라 모드 (2, 3 = 고개 숙임 -> 꼬깔 안 지움)
        self.tol = (None, None)    # 이번 목표의 허용 거리·각도 (None = 기본값)
        self.ball = None           # 공 위치 (x, y) (필드 기준), 모르면 None
        self.teammate = None       # 다른 로봇 위치 (x, y) (필드 기준), 모르면 None
        self.teammate_time = None  # 다른 로봇 위치를 마지막으로 받은 시간
        self.teammate_planned = None   # 경로 계획할 때 쓴 다른 로봇 위치
        self.teammate_speed = SpeedEstimator()
        self.my_id = None          # 내 로봇 번호 (우리 tp가 보내는 /TeamData robot_id)
        self.kicker_id = 0         # 패스 계획의 키커 번호 (UDP TeamData, 0 = 모름)
        self.kicker_time = None
        self.path = None
        self.planned_goal = None   # 마지막으로 계획한 목표 (같은 목표면 지금 쪽 유지)
        self.goal_moved = False    # 목표가 막혀서 가까운 곳으로 바꿔 가는 중
        self.goal_outside = False  # 목표가 허용 범위보다 더 밖이라 안으로 당겨서 가는 중
        self.last_walk = (0.0, 0.0, 0.0)   # 지난번 보행으로 보낸 (x, y, yaw) (변화율 제한용)
        self.last_walk_time = None
        self.need_replan = False
        self.last_plan_time = None
        self.last_step_time = None
        self.last_status = ''
        self.angle = None             # 가려는 쪽이 정면에서 벗어난 각도 (rad, UI 표시용)
        self.remain = 0.0

        self.apply_parameters()
        # 실행 중에 값이 바뀌면: 먼저 검사하고(on_set), 통과하면 적용(post_set)
        self.add_on_set_parameters_callback(self.check_parameters)
        self.add_post_set_parameters_callback(self.on_parameters_changed)

        # 받기
        self.create_subscription(NavCommand, 'nav_command', self.on_command, 10)
        self.create_subscription(WorldModel, 'world_model', self.on_world, 10)
        self.create_subscription(TeamData, '/Team2Data', self.on_teammate, 10)   # UDP로 받은 다른 로봇 정보
        self.create_subscription(TeamData, '/TeamData', self.on_own_team, 10)    # 우리 tp가 UDP로 보내는 값
        self.create_subscription(Empty, 'nav_clear_cones', self.on_clear_cones, 10)
        self.create_subscription(VSCommand, 'vision_command', self.on_vision_command, 10)  # tp -> 카메라 (고개 숙임 여부)
        if p('imu_guard'):
            self.create_subscription(ImuMsg, 'Imu', self.on_imu, 10)                       # 몸 흔들림 (pitch, roll)
        # 보내기
        self.walk_pub = self.create_publisher(Master2IkMsg, 'master2ik', 10)
        self.feedback_pub = self.create_publisher(NavFeedback, 'nav_feedback', 10)
        self.feedback_has_obstacles = 'obstacles' in NavFeedback.get_fields_and_field_types()
        if not self.feedback_has_obstacles:
            self.get_logger().warn('NavFeedback 에 obstacles 칸이 없음 -> 꼬깔 좌표는 안 보냄 (humanoid_interfaces 다시 빌드 필요)')
        self.path_pub = self.create_publisher(Path, 'nav_path', 10)
        self.debug_pub = self.create_publisher(MarkerArray, 'nav_debug', 10)
        # 반복 (기본 0.1초마다)
        self.create_timer(1.0 / self.rate, self.loop)

        self.get_logger().info('내비게이션 노드 시작: 위치와 목표를 기다리는 중')

    # ---------------- 튜닝 값 ----------------
    def check_parameters(self, params):
        """잘못된 값이 들어오면 거부"""
        for prm in params:
            n, v = prm.name, prm.value
            if n in STARTUP_ONLY:
                return SetParametersResult(
                    successful=False, reason=f'{n} 은(는) 시작할 때만 정할 수 있음 (launch 파일에서 바꾸기)')
            if n == 'carrot_points' and v < 1:
                return SetParametersResult(successful=False, reason='carrot_points 는 1 이상')
            if n == 'd_alpha' and not 0.0 < v <= 1.0:
                return SetParametersResult(successful=False, reason='d_alpha 는 0보다 크고 1 이하')
            if isinstance(v, (int, float)) and v < 0 and not n.startswith('ik_max'):
                return SetParametersResult(successful=False, reason=f'{n} 는 0 이상')
        return SetParametersResult(successful=True)

    def on_parameters_changed(self, params):
        self.apply_parameters()
        self.need_replan = True
        self.get_logger().info('튜닝 값 변경 적용')

    def apply_parameters(self):
        """현재 파라미터 값으로 계산 도구를 다시 만든다"""
        p = lambda name: float(self.get_parameter(name).value)
        cp = ControllerParams(
            kp_move=p('kp_move'), ki_move=p('ki_move'), kd_move=p('kd_move'),
            i_limit_move=p('i_limit_move'),
            kp_turn=p('kp_turn'), ki_turn=p('ki_turn'), kd_turn=p('kd_turn'),
            i_limit_turn=p('i_limit_turn'),
            d_alpha=p('d_alpha'), max_move=p('max_move'), max_turn=p('max_turn'),
            tol_dist=p('tol_dist'), tol_yaw=math.radians(p('tol_yaw_deg')),
            turn_in_place=math.radians(p('turn_in_place_deg')),
            walk_again=math.radians(p('walk_again_deg')), slow_down=math.radians(p('slow_down_deg')),
            near_dist=p('near_dist'), max_side=p('max_side'),
            max_side_near=p('max_side_near'), max_back=p('max_back'), latch=p('arrive_latch'),
            stop_ratio=p('arrive_stop_ratio'))
        self.stop_ratio = p('arrive_stop_ratio')     # 리시버가 아닐 때 쓰는 값 (set_stop_ratio)
        self.imu_guard = ImuGuard(p('imu_window'), p('imu_jump_deg'), p('imu_calm_time'), p('imu_max_hold'))
        self.cone_radius = p('cone_radius')
        self.replan_period = p('replan_period')
        self.keep_side_cost = p('keep_side_cost')
        self.smoother = CmdSmoother(p('cmd_smoothing_tau'))
        self.require_localized = bool(self.get_parameter('require_localized').value)
        self.ball_radius = p('ball_radius')
        self.teammate_radius = p('teammate_radius')
        self.yield_to_teammate = bool(self.get_parameter('yield_to_teammate').value)
        self.yield_dist = p('yield_dist')
        self.stop_dist = p('stop_dist')
        self.ik_max = (p('ik_max_x'), p('ik_max_y'), p('ik_max_yaw'))
        self.walk_rate = (p('walk_rate_xy'), p('walk_rate_xy'), p('walk_rate_yaw'))
        self.obstacles = [(x, y, self.cone_radius) for x, y, _ in self.obstacles]
        self.default_tol = (cp.tol_dist, cp.tol_yaw)
        self.follower = PathFollower(cp, int(self.get_parameter('carrot_points').value),
                                     line_free=lambda a, b: self.planner.segment_free(a, b))
        self.set_tolerance(*self.tol) if hasattr(self, 'tol') else None
        hl, hw = self.field_l / 2.0, self.field_w / 2.0
        self.planner = GridPlanner(-hl, hl, -hw, hw, resolution=self.res,
                                   robot_radius=p('robot_radius'), margin=p('margin'),
                                   boundary_margin=p('boundary_margin'),
                                   outside_allow=p('outside_allow'))
        self.planner.set_max_x(-p('center_margin') if self.left_only else None)

    def set_tolerance(self, dist, yaw):
        """이번 목표의 허용 오차 (None 이면 기본값 tol_dist, tol_yaw_deg)"""
        self.follower.p.tol_dist = dist if dist else self.default_tol[0]
        self.follower.p.tol_yaw = yaw if yaw else self.default_tol[1]

    # ---------------- 받기 ----------------
    def on_command(self, msg):
        """
        Taskplanner의 NavCommand. Taskplanner가 같은 명령을 계속 보내도 되게,
        목표가 바뀌었을 때만 새 목표로 처리 (PID에 쌓인 값을 지우고 다시 계획)
        """
        # RIGHT 진영 금지 (Ready)
        if msg.forbid_right_half != self.left_only:
            self.left_only = msg.forbid_right_half
            margin = float(self.get_parameter('center_margin').value)
            self.planner.set_max_x(-margin if self.left_only else None)
            self.need_replan = True
            self.get_logger().info('RIGHT 진영 금지 (Ready)' if self.left_only else 'RIGHT 진영 금지 해제')
        # 공 피하기
        if msg.avoid_ball != self.avoid_ball:
            self.avoid_ball = msg.avoid_ball
            self.need_replan = True
        # 걷기 끄기 = 목표 취소 (멈추고 IDLE)
        self.nav_enable = msg.nav_enable
        if not msg.nav_enable:
            self.cancel()
            return
        # 허용 오차 (0 이하면 기본값)
        tol = (msg.pos_tolerance if msg.pos_tolerance > 0.0 else None,
               msg.theta_tolerance if msg.theta_tolerance > 0.0 else None)
        if tol != self.tol:
            self.tol = tol
            self.set_tolerance(*tol)
        # 목표: 2cm 또는 2도 넘게 바뀌었을 때만 새 목표
        goal = (msg.x, msg.y, msg.theta)
        if self.goal is not None and math.hypot(goal[0] - self.goal[0], goal[1] - self.goal[1]) < 0.02 \
                and abs(math.remainder(goal[2] - self.goal[2], 2 * math.pi)) < math.radians(2.0):
            return
        self.goal = goal
        self.need_replan = True
        # 새 목표: PID에 쌓인 값(I)과 이전 오차(D)를 지움. 돌던 중이면 계속 돌기 (목표가 흔들릴 때 돌기<->걷기 무한 반복 방지)
        self.follower.reset(keep_turn=True)
        self.get_logger().info(f'새 목표: ({goal[0]:.2f}, {goal[1]:.2f}), {math.degrees(goal[2]):.0f}도')

    def cancel(self):
        """목표 취소: 목표와 경로를 지우고 멈춤 (다음 반복에서 IDLE, 정지 명령 한 번)"""
        if self.goal is None:
            return
        self.goal = None
        self.path = None
        self.follower.reset()
        self.publish_path()             # 화면의 경로도 지움
        self.get_logger().info('목표 취소 (nav_enable = false)')

    def on_world(self, msg):
        """Localization의 WorldModel: 내 위치, 공, 지금 보이는 꼬깔 (모두 필드 기준)"""
        self.robot = (msg.robot_pose.x, msg.robot_pose.y, msg.robot_pose.theta)
        self.localized = msg.is_localized
        # 공: 보일 때만 갱신 (안 보이면 마지막으로 본 위치). 5cm 넘게 움직였으면 다시 계획
        if msg.ball_detected:
            ball = (msg.ball_pose.x, msg.ball_pose.y)
            if self.ball is None or math.hypot(ball[0] - self.ball[0], ball[1] - self.ball[1]) > 0.05:
                self.need_replan = True
            self.ball = ball
        # 꼬깔: 지금 보이는 것만 오니까 기억해서 씀
        now = self.get_clock().now().nanoseconds * 1e-9
        #   카메라가 아래를 보는 동안(vision_mode 2, 3)은 기억을 멈춤: 안 지우고, 새로 보이는 것도 무시 (잘못 본 게 깔림)
        head_down = self.vision_mode in (2, 3)
        if self.memory.update_field(self.robot, [(p.x, p.y) for p in msg.obstacles], now, hold=head_down):
            self.need_replan = True     # 꼬깔이 새로 보이거나 사라지면 바로 다시 계획
        self.obstacles = [(x, y, self.cone_radius) for x, y in self.memory.confirmed()]

    def on_imu(self, msg):
        """/Imu pitch, roll -> 몸이 크게 흔들리는지 (ImuGuard). 흔들리면 publish 에서 회전만 0"""
        was = self.imu_guard.shaky
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.imu_guard.update(float(msg.pitch), float(msg.roll), now) != was:
            self.get_logger().info('흔들림 -> 회전 멈춤 (yaw 0)' if self.imu_guard.shaky else '흔들림 끝 -> 다시 회전 가능')

    def on_vision_command(self, msg):
        """tp가 카메라에 보내는 명령: 1 평소(앞 보기), 2 공 정렬·3 킥 때 가까운 공 찾기 (둘 다 고개 70도 숙임)
        바뀔 때만 오므로 마지막 값을 기억"""
        self.vision_mode = msg.vision_mode

    def on_clear_cones(self, _msg):
        """꼬깔 기억 지우기 (지금 보이는 것부터 다시 기억)"""
        self.memory.clear()
        self.obstacles = []
        self.need_replan = True
        self.get_logger().info('꼬깔 기억 지움')

    def on_teammate(self, msg):
        """
        UDP(/Team2Data)로 받은 우리 팀 다른 로봇 위치 (robot_x, robot_y = 그 로봇 Localization 값, 필드 기준)
        이럴 때는 안 씀 (다른 로봇이 없는 것으로 봄):
          - 경기장에 없을 때: main_state 가 READY(1) / SET(2) / PLAYING(3) 이 아님 (INITIAL, FINISHED)
          - 위치를 아직 못 잡았을 때: (0, 0) 이 오거나 숫자가 아님
        """
        self.read_kicker(msg)
        x, y = float(msg.robot_x), float(msg.robot_y)
        if (msg.main_state not in (1, 2, 3) or not (math.isfinite(x) and math.isfinite(y))
                or (abs(x) < 1e-3 and abs(y) < 1e-3)):
            return
        self.teammate = (x, y)
        self.teammate_time = self.get_clock().now()
        self.teammate_speed.update(x, y, self.teammate_time.nanoseconds * 1e-9)
        # 다른 로봇이 계획할 때보다 15cm 넘게 움직였으면 바로 다시 계획
        if (self.teammate_planned is None
                or math.hypot(x - self.teammate_planned[0], y - self.teammate_planned[1]) > 0.15):
            self.need_replan = True

    def on_own_team(self, msg):
        """우리 tp가 UDP로 보내는 값 (/TeamData): 내 로봇 번호, 패스 계획의 키커 번호"""
        if msg.robot_id in (1, 2):
            self.my_id = int(msg.robot_id)
        self.read_kicker(msg)

    def read_kicker(self, msg):
        """패스 계획(coordination_valid)이 있으면 키커 번호 저장 (로봇 1이 정해서 두 로봇이 공유)"""
        if msg.coordination_valid and msg.kicker_id in (1, 2):
            self.kicker_id = int(msg.kicker_id)
            self.kicker_time = self.get_clock().now()

    def set_stop_ratio(self):
        """리시버면 ARRIVED 뜨는 순간 멈춤(1.0), 아니면 허용 거리의 arrive_stop_ratio 안까지 들어가서 멈춤"""
        self.follower.p.stop_ratio = 1.0 if self.role() == 'receiver' else self.stop_ratio

    def role(self):
        """'kicker' / 'receiver' / None (내 번호나 패스 계획을 모르거나 1초 넘게 안 왔으면)"""
        if self.my_id is None or self.kicker_time is None:
            return None
        if (self.get_clock().now() - self.kicker_time).nanoseconds * 1e-9 > 1.0:
            return None
        return 'kicker' if self.kicker_id == self.my_id else 'receiver'

    def teammate_now(self):
        """믿을 만한 다른 로봇 위치 (1초 넘게 안 왔으면 None)"""
        if self.teammate is None:
            return None
        age = (self.get_clock().now() - self.teammate_time).nanoseconds * 1e-9
        return self.teammate if age < 1.0 else None

    # ---------------- 경로 계획 ----------------
    def replan(self):
        ball = self.ball if self.avoid_ball else None
        mate = self.teammate_now()
        self.teammate_planned = mate
        # 다른 로봇 = 움직이는 꼬깔 (다른 로봇 때문에 길이 없으면 빼고 다시: 곧 비킬 테니까)
        # 한 번 정한 쪽 유지: 목표가 거의 그대로면(30cm 안, 공 흔들림 포함) 지금 길 근처를 더 싸게
        old = self.path
        same_goal = (old is not None and self.planned_goal is not None and
                     math.hypot(self.planned_goal[0] - self.goal[0], self.planned_goal[1] - self.goal[1]) < 0.3)
        self.planner.set_prefer(old if same_goal else None, self.keep_side_cost)
        self.path = plan_with_teammate(self.planner, self.robot[:2], self.goal[:2], self.obstacles,
                                       mate, self.teammate_radius,
                                       ball, self.ball_radius)
        self.planned_goal = self.goal[:2]
        self.goal_moved = self.path is not None and self.planner.goal_moved
        self.goal_outside = self.path is not None and self.planner.goal_outside
        self.last_plan_time = self.get_clock().now()
        self.need_replan = False
        if self.goal_outside:
            self.get_logger().warn('목표가 필드 밖 허용 범위(outside_allow)보다 더 밖 -> 허용 범위 안에서 가장 가까운 곳으로 감',
                                   throttle_duration_sec=5.0)
        elif self.goal_moved:
            self.get_logger().warn('목표가 꼬깔·공·다른 로봇 범위 안 -> 목표에서 가장 가까운 갈 수 있는 곳으로 감',
                                   throttle_duration_sec=5.0)
        if self.path is None:
            # 같은 경고가 계속 쌓이지 않게 5초에 한 번만 출력
            self.get_logger().warn(
                '경로를 찾지 못함 (목표가 꼬깔·공·다른 로봇 범위 안, 필드 선 근처이거나 길이 막힘)', throttle_duration_sec=5.0)
        self.publish_path()

    def time_to_replan(self):
        if self.need_replan or self.last_plan_time is None:
            return True
        elapsed = (self.get_clock().now() - self.last_plan_time).nanoseconds * 1e-9
        return elapsed > self.replan_period

    # ---------------- 반복 ----------------
    def loop(self):
        cmd = Twist()   # 기본값 = 정지

        if self.robot is None or (self.require_localized and not self.localized):
            self.publish(cmd, 'NO_POSE')       # 위치를 모르거나 못 믿으면 걷지 않는다
            return
        if self.goal is None:
            self.publish(cmd, 'IDLE')
            self.publish_debug(None)
            return
        if self.time_to_replan():
            self.replan()
        if self.path is not None and self.goal_moved and math.hypot(
                self.path[-1][0] - self.robot[0], self.path[-1][1] - self.robot[1]) < max(self.default_tol[0], 0.15):
            # 목표 대신 가장 가까운 곳까지 왔는데 원래 목표는 아직 못 가는 곳
            #   허용 범위보다 더 밖 목표: 갈 수 있는 데까지 왔음 -> ARRIVED (ta가 align으로 넘어갈 수 있게)
            #   꼬깔 범위 안 목표: 진짜로 못 감 -> BLOCKED
            # (멀리 있을 때 잠깐 겹치거나 튄 건 해당 없음: 가까운 곳으로 계속 가다가 다시 계획)
            self.publish(cmd, 'ARRIVED' if self.goal_outside else 'BLOCKED')
            self.publish_debug(None)
            return
        if self.path is None:
            if self.planner.edge_distance(self.robot[0], self.robot[1]) < 0.0:
                # 로봇이 경기장 밖으로 판단됨 (로컬 튐 등): BLOCKED는 보내지만 멈추지 않고 목표 쪽으로 직선으로 걸음
                # (꼬깔은 무시, 패널티는 gc에서 줌)
                self.walk_straight(cmd)
                return
            self.publish(cmd, 'BLOCKED')       # 갈 길이 없으면 멈추고 알린다
            self.publish_debug(None)
            return

        # 지난 계산 후 흐른 시간 (PID의 I, D 계산에 필요)
        t = self.get_clock().now()
        dt = (t - self.last_step_time).nanoseconds * 1e-9 if self.last_step_time else 0.0
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / self.rate   # 처음이거나 너무 오래 멈췄으면 기본 주기로
        self.last_step_time = t

        # 다른 로봇: 바로 앞에 붙었거나 양보해야 하면 기다림
        #   패스 계획이 있으면 키커만 멈추고 리시버는 키커를 피해서 감 (둘 다 멈추면 겹쳐서 키커가 공을 못 찾음)
        mate = self.teammate_now()
        if mate is not None and len(self.path) >= 2:
            toward = look_ahead_point(self.path, self.robot, self.follower.carrot_points)
            close = too_close(self.robot, toward, mate, self.stop_dist)
            yield_needed = should_yield(self.robot, toward, mate, self.teammate_speed.speed, self.yield_dist)
            if stop_for_teammate(self.role(), self.yield_to_teammate, close, yield_needed):
                self.remain = path_remaining(self.path, self.robot)
                self.publish(cmd, 'WAITING')
                self.publish_debug(None)
                return

        self.set_stop_ratio()
        c = self.follower.step(self.robot, self.path, self.goal, dt)
        self.angle = None if c.arrived else c.angle
        if c.arrived and c.front == 0.0 and c.left == 0.0 and c.turn == 0.0:
            self.smoother.reset()       # 안쪽 원까지 들어와서 멈춤
        else:
            # 명령 부드럽게 (값이 확 튀지 않게, 멈춤은 바로). ARRIVED 여도 안쪽 원 밖이면 계속 걸음
            cmd.linear.x, cmd.linear.y, cmd.angular.z = self.smoother.step(c.front, c.left, c.turn, dt)
        self.remain = c.remain
        self.publish(cmd, 'ARRIVED' if c.arrived else 'MOVING', walking=c.arrived)
        self.publish_debug(None if c.arrived else c.carrot)

    def walk_straight(self, cmd):
        """경로 없이 목표 쪽으로 직선으로 걷기 (경기장 밖으로 판단됐을 때). 상태는 BLOCKED (도착하면 ARRIVED)"""
        t = self.get_clock().now()
        dt = (t - self.last_step_time).nanoseconds * 1e-9 if self.last_step_time else 0.0
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / self.rate
        self.last_step_time = t
        self.follower.on_carrot = True      # 다시 경로가 생기면 따라가기를 처음부터
        self.set_stop_ratio()
        c = self.follower.final.step(self.robot, self.goal, dt)
        self.angle = None if c.arrived else c.angle
        if c.arrived:
            if c.front == 0.0 and c.left == 0.0 and c.turn == 0.0:
                self.smoother.reset()   # 안쪽 원까지 들어와서 멈춤
            else:
                cmd.linear.x, cmd.linear.y, cmd.angular.z = self.smoother.step(c.front, c.left, c.turn, dt)
            self.publish(cmd, 'ARRIVED', walking=True)
        else:
            cmd.linear.x, cmd.linear.y, cmd.angular.z = self.smoother.step(c.front, c.left, c.turn, dt)
            self.remain = c.remain
            self.publish(cmd, 'BLOCKED', walking=True)
        self.publish_debug(None)

    def publish(self, cmd, status, walking=False):
        # 팀 약속 (NavCommand.nav_enable: "True일 때만 Walk"):
        #   목표가 있을 때(nav_enable = true)만 master2ik를 보냄. false면 하나도 안 보냄 (멈추는 건 Taskplanner가 보냄)
        # nav_enable 이 false면 보행 명령(master2ik)을 절대 보내지 않음
        if status != 'MOVING' and not walking:
            self.smoother.reset()       # 멈췄다가 다시 걸을 때는 0부터 부드럽게
            self.angle = None
        if self.nav_enable and self.goal is not None:
            fp = self.follower.p
            x, y, yaw, _ = to_walk(cmd.linear.x, cmd.linear.y, cmd.angular.z,
                                   fp.max_move, fp.max_side_near, fp.max_turn, *self.ik_max)
            # 변화율 제한: 지난번 보낸 값에서 1초에 walk_rate 만큼만 바뀜 (멈춤은 바로)
            now = self.get_clock().now().nanoseconds * 1e-9
            dt = min(now - self.last_walk_time, 0.5) if self.last_walk_time is not None else 0.0
            x, y, yaw, flag = limit_walk(self.last_walk, (x, y, yaw), self.walk_rate, dt)
            if status == 'MOVING' and self.imu_guard.shaky:
                # 몸이 크게 흔들림: 회전만 0, x·y 와 flag 는 그대로 (최소 imu_calm_time 초)
                #   제자리 회전 중이었으면 0, 0, 0, flag 1. 끝나면 yaw 는 0부터 천천히 올라감
                yaw = 0.0
            self.last_walk, self.last_walk_time = (x, y, yaw), now
            self.walk_pub.publish(Master2IkMsg(x_length=x, y_length=y, yaw=yaw, flag=flag))
        else:
            self.last_walk, self.last_walk_time = (0.0, 0.0, 0.0), None   # 다시 걸을 때 0부터 올라가게
        # 도착 예상 시간: 가는 중(기다리는 중 포함)이면 남은 경로 길이 / 최대 앞걸음 속도
        #                  도착 0, 대기 0, 길 없음·위치 모름 -1
        if status in ('MOVING', 'WAITING'):
            eta = self.remain / max(self.follower.p.max_move, 1e-3)
        elif status in ('ARRIVED', 'IDLE'):
            eta = 0.0
        else:
            eta = -1.0
        fb = NavFeedback(status=STATUS_CODE[status], eta_seconds=float(eta))
        # 고개 숙인 동안(vision_mode 2, 3)만: 숙이기 직전에 기억한 꼬깔 전역 좌표 (x, y) 리스트
        #   (tp가 공 앞에서 고개 숙이고 킥 판단할 때 쓰라고). 평소에는 빈 리스트. 로봇에서 가까운 순서로 최대 3개
        #   humanoid_interfaces 의 NavFeedback 에 obstacles 칸이 아직 없으면 안 넣음 (빌드 전이어도 안 죽게)
        if self.feedback_has_obstacles and self.vision_mode in (2, 3):
            cones = nearest_cones(self.robot, self.obstacles, MAX_FEEDBACK_CONES)
            fb.obstacles = [Point(x=float(x), y=float(y), z=0.0) for x, y, _ in cones]
        self.feedback_pub.publish(fb)
        if status != self.last_status:      # 상태가 바뀔 때만 화면에 출력
            self.get_logger().info(f'상태: {status}')
            self.last_status = status

    # ---------------- 화면 표시 (UI) ----------------
    def publish_path(self):
        msg = Path()
        msg.header.frame_id = FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in (self.path or []):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def make_marker(self, ns, mid, mtype, r, g, b, a=1.0):
        m = Marker()
        m.header.frame_id = FRAME
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
        return m

    def publish_debug(self, carrot):
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = FRAME
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        # 기억한 꼬깔의 위험 범위 = 로봇 중심이 들어가면 안 되는 곳 (주황 원판)
        for k, (ox, oy) in enumerate(self.memory.confirmed()):
            m = self.make_marker('inflated', k, Marker.CYLINDER, 1.0, 0.45, 0.0, 0.45)
            m.pose.position.x, m.pose.position.y = float(ox), float(oy)
            m.scale.x = m.scale.y = 2.0 * self.planner.inflated_radius(self.cone_radius)
            m.scale.z = 0.01
            arr.markers.append(m)

        # 로봇 중심이 다닐 수 있는 범위 (필드 선 안쪽 boundary_margin, 주황 점선 대신 얇은 선)
        #   LEFT 진영만 다닐 때는 오른쪽 끝이 가운데선 왼쪽 금지선 (빨간색)
        b = self.planner.boundary_margin
        if b > 0.0 or self.planner.max_x is not None:
            hl, hw = self.field_l / 2.0 - b, self.field_w / 2.0 - b
            right = hl if self.planner.max_x is None else min(hl, self.planner.max_x)
            red = self.planner.max_x is not None
            m = self.make_marker('boundary', 0, Marker.LINE_STRIP, 1.0, 0.2 if red else 0.6, 0.1, 0.8)
            m.scale.x = 0.03 if red else 0.02
            m.points = [Point(x=x, y=y) for x, y in
                        [(-hl, -hw), (right, -hw), (right, hw), (-hl, hw), (-hl, -hw)]]
            arr.markers.append(m)

        # 공의 위험 범위 (연한 하얀 원판) = 로봇 중심이 들어가면 공을 밀게 되는 곳
        if self.ball is not None and self.avoid_ball:
            m = self.make_marker('ball_zone', 0, Marker.CYLINDER, 1.0, 1.0, 1.0, 0.2)
            m.pose.position.x, m.pose.position.y = float(self.ball[0]), float(self.ball[1])
            m.scale.x = m.scale.y = 2.0 * self.planner.inflated_radius(self.ball_radius)
            m.scale.z = 0.01
            arr.markers.append(m)

        # 다른 로봇의 위험 범위 (연한 보라 원판)
        mate = self.teammate_now()
        if mate is not None:
            m = self.make_marker('teammate', 0, Marker.CYLINDER, 0.6, 0.3, 0.9, 0.25)
            m.pose.position.x, m.pose.position.y = float(mate[0]), float(mate[1])
            m.scale.x = m.scale.y = 2.0 * self.planner.inflated_radius(self.teammate_radius)
            m.scale.z = 0.01
            arr.markers.append(m)

        # 당근 (노란 공)
        if carrot is not None:
            m = self.make_marker('carrot', 0, Marker.SPHERE, 1.0, 0.9, 0.0)
            m.pose.position.x, m.pose.position.y = float(carrot[0]), float(carrot[1])
            m.scale.x = m.scale.y = m.scale.z = 0.12
            arr.markers.append(m)

        # 목표 (빨간 화살표 = 도착 후 바라볼 방향)
        if self.goal is not None:
            m = self.make_marker('goal', 0, Marker.ARROW, 0.9, 0.1, 0.1)
            m.pose.position.x, m.pose.position.y = float(self.goal[0]), float(self.goal[1])
            m.pose.orientation.z = math.sin(self.goal[2] / 2.0)
            m.pose.orientation.w = math.cos(self.goal[2] / 2.0)
            m.scale.x, m.scale.y, m.scale.z = 0.4, 0.12, 0.12
            arr.markers.append(m)

        # 상태 글자 (로봇 위에 표시): 예) MOVING 2.35m
        if self.robot is not None:
            s = self.last_status
            r = 0.3 if s == 'ARRIVED' else 1.0     # 이동 중 흰색, 도착 초록, 막힘 빨강
            g = 0.3 if s == 'BLOCKED' else 1.0
            b = 1.0 if s in ('MOVING', 'IDLE', 'WAITING') else 0.3
            m = self.make_marker('status', 0, Marker.TEXT_VIEW_FACING, r, g, b)
            m.pose.position.x = float(self.robot[0])
            m.pose.position.y = float(self.robot[1]) + 0.45
            m.pose.position.z = 0.5
            m.scale.z = 0.25    # 글자 높이 (m)
            m.text = f'MOVING {self.remain:.2f}m' if s == 'MOVING' else s
            arr.markers.append(m)

        # 틀어진 각도 + 돌기/걷기 (UI 오른쪽 위 로봇 기준 화면에 글자로 표시, 지도에는 안 그림)
        #   각도: 가려는 쪽이 정면에서 몇 도 벗어났나 (turn_in_place 넘으면 돌기, walk_again 안이면 걷기)
        #   돌기/걷기: 이번에 보행으로 보낸 값 기준 (yaw 있으면 돌기, x·y 있으면 걷기)
        x, y, yaw = self.last_walk
        mode = '돌기' if yaw != 0.0 else ('걷기' if (x != 0.0 or y != 0.0) else '정지')
        if self.last_status == 'MOVING' and self.imu_guard.shaky:
            mode = '흔들림 회전 멈춤'
        deg = '-' if self.angle is None else f'{abs(math.degrees(self.angle)):.0f}도'
        m = self.make_marker('turn_info', 0, Marker.TEXT_VIEW_FACING, 1.0, 1.0, 1.0)
        m.text = f'틀어짐 {deg}   {mode}'
        arr.markers.append(m)

        self.debug_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # Ctrl+C 로 종료
    except Exception:
        if rclpy.ok():
            raise               # 실행 중에 난 진짜 오류는 그대로 보여줌
        # 종료하는 순간에 생긴 오류는 무시
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
