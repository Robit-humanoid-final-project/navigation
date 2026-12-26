"""
내비게이션 UI (실제 로봇용, 보기 전용)

  왼쪽   필드: 로봇, 꼬깔, 공, 다른 로봇, A-star 경로, 위험 범위, 당근, 목표 (Localization 맵 그림 위에)
         + 패스 계획 (UDP TeamData): 킥 위치, 공이 굴러갈 길(점선), 공 도착 예상, 리시버 좌표와 바라볼 방향
  오른쪽 위   로봇 기준 화면: 로봇이 바라보는 방향이 위쪽, 상태, 보행 명령(master2ik) 값, 틀어진 각도·돌기/걷기
  오른쪽 아래 기록 (상태 바뀐 것)

목표는 Taskplanner가 보냄 -> UI는 아무것도 안 보내고 보기만 함 (명령이 섞이지 않게)
튜닝: navigation_node.py 의 기본값을 바꾸고 다시 켜기, 또는 ros2 param set /navigation_node <이름> <값>

받는 토픽:  world_model (Localization: 로봇·공·꼬깔), nav_path, nav_feedback, nav_debug (내비게이션 그림),
            master2ik (보행으로 실제 나가는 값, 화면 표시용),
            /TeamData (우리 tp가 UDP로 보내는 값), /Team2Data (UDP로 받은 다른 로봇 값) -> 패스 계획
"""
import math
import os
import signal
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from humanoid_interfaces.msg import Master2IkMsg, NavFeedback, TeamData, WorldModel
from visualization_msgs.msg import Marker, MarkerArray

from python_qt_binding.QtCore import QPointF, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen, QPixmap, QPolygonF
from python_qt_binding.QtWidgets import (
    QApplication, QHBoxLayout, QMainWindow, QPlainTextEdit, QVBoxLayout, QWidget)

from robit_navigation.nav_core import field_to_robot

# 필드 크기 (m): Localization 맵(stadium_info.hpp)과 같은 값
FIELD_L, FIELD_W = 9.0, 6.0      # A, B: 필드 길이, 폭
GOAL_DEPTH, GOAL_WIDTH = 0.5, 1.8          # C, D: 골대 깊이, 폭
GOAL_AREA_L, GOAL_AREA_W = 1.0, 3.0        # E, F: 골 에어리어
PENALTY_AREA_L, PENALTY_AREA_W = 2.0, 4.0  # G, H: 페널티 에어리어
PENALTY_MARK = 1.5                         # I: 골라인에서 페널티 마크까지
CENTER_CIRCLE = 1.5                        # J: 센터서클 지름
BORDER = 1.0                               # K: 필드 선 바깥 여백
# 필드 그림: Localization 맵 이미지 (1100 x 800 px = 11 x 8m, 1m = 100px, 가운데 = 원점)
FIELD_MAP = 'field_map.png'
CONE_DRAW_R = 0.1                # 지금 보이는 꼬깔 그리는 반지름 (m)
PLAN_TIMEOUT = 1.0               # 패스 계획이 이 시간(s) 넘게 안 오면 안 그림
PLAN_COLOR = '#ffb020'           # 킥 위치, 공이 굴러갈 길, 공 도착 예상
RECEIVER_COLOR = '#2ee6b0'       # 리시버 좌표, 바라볼 방향
ROBOT_COLOR = '#1e63d6'

STATUS_COLOR = {'IDLE': '#ffffff', 'MOVING': '#ffe14d', 'ARRIVED': '#5dff7a', 'WAITING': '#4dd0ff',
                'BLOCKED': '#ff5a5a', 'NO_POSE': '#ff9a3c'}

STYLE = """
QWidget { background: #55575b; color: #f0f0f0; font-size: 13px; }
QPlainTextEdit { background: #ffffff; color: #111111; font-family: monospace; font-size: 12px; }
"""


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def qcolor(c, alpha_scale=1.0):
    return QColor(int(c.r * 255), int(c.g * 255), int(c.b * 255), int(min(1.0, c.a * alpha_scale) * 255))


# ======================================================================
class NavGuiNode(Node):
    """ROS2 부분: 토픽을 받아서 저장만 함 (보기 전용, 아무것도 안 보냄)"""

    def __init__(self):
        super().__init__('nav_gui_node')
        self.declare_parameter('robot', 'robot1')      # 로봇 이름 (화면 표시용), launch에서 줌
        self.name = self.get_parameter('robot').value

        self.robot = None          # 로봇 위치 (x, y, yaw), world_model
        self.ball = None           # 공 위치 (x, y), world_model (안 보이면 마지막 위치)
        self.seen_cones = []       # 지금 보이는 꼬깔 [(x, y)], world_model
        self.path = []             # A-star 경로
        self.status = '-'
        self.eta = -1.0
        self.walk = (0.0, 0.0, 0.0, 0.0)   # 보행으로 나가는 값 (x_length, y_length, yaw, flag)
        self.markers = {}          # (ns, id) -> Marker (내비게이션 그림)
        self.plan = None           # 패스 계획 (로봇 1이 정함, UDP TeamData)
        self.plan_time = None
        self.log = None            # 화면 기록 함수 (창에서 연결)

        self.create_subscription(WorldModel, 'world_model', self.on_world, 10)
        self.create_subscription(Path, 'nav_path', self.on_path, 10)
        self.create_subscription(NavFeedback, 'nav_feedback', self.on_feedback, 10)
        self.create_subscription(MarkerArray, 'nav_debug', self.on_markers, 10)
        self.create_subscription(Master2IkMsg, 'master2ik', self.on_walk, 10)
        # 패스 계획: 로봇 1(키커 쪽)이 정해서 UDP로 공유. 우리 tp가 보내는 값(/TeamData)과
        # 다른 로봇한테서 받은 값(/Team2Data) 중 coordination_valid 인 쪽을 씀 -> 키커, 리시버 UI 둘 다 보임
        self.create_subscription(TeamData, '/TeamData', self.on_team, 10)
        self.create_subscription(TeamData, '/Team2Data', self.on_team, 10)

    def on_world(self, m):
        """Localization 의 world_model (필드 기준)"""
        self.robot = (m.robot_pose.x, m.robot_pose.y, m.robot_pose.theta)
        if m.ball_detected:
            self.ball = (m.ball_pose.x, m.ball_pose.y)
        self.seen_cones = [(o.x, o.y) for o in m.obstacles]

    def on_path(self, m):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_feedback(self, m):
        """NavFeedback: 상태 숫자 -> 글자, 도착 예상 시간"""
        text = {0: 'IDLE', 1: 'MOVING', 2: 'ARRIVED', 3: 'BLOCKED'}.get(m.status, str(m.status))
        if m.status == 3 and self.robot is None:
            text = 'NO_POSE'    # 3 = 길 없음 또는 위치 모름 -> 위치를 한 번도 못 받았으면 위치 모름
        if text != self.status and self.log:
            self.log(f'상태: {text}')
        self.status = text
        self.eta = m.eta_seconds

    def on_walk(self, m):
        self.walk = (m.x_length, m.y_length, m.yaw, m.flag)

    def on_team(self, m):
        """UDP TeamData 의 패스 계획 (coordination_valid 일 때만, 값이 숫자가 아니면 버림)"""
        if not m.coordination_valid:
            return

        def point(ok, x, y):
            return (float(x), float(y)) if ok and math.isfinite(x) and math.isfinite(y) else None

        self.plan = {
            'kicker': int(m.kicker_id),
            'origin': point(True, m.kick_origin_x, m.kick_origin_y),
            'receive': point(m.receive_target_valid, m.receive_target_x, m.receive_target_y),
            'landing': point(m.pass_landing_valid, m.pass_landing_x, m.pass_landing_y),
        }
        self.plan_time = self.get_clock().now()

    def plan_now(self):
        """믿을 만한 패스 계획 (PLAN_TIMEOUT 넘게 안 왔으면 None)"""
        if self.plan is None:
            return None
        age = (self.get_clock().now() - self.plan_time).nanoseconds * 1e-9
        return self.plan if age < PLAN_TIMEOUT else None

    def on_markers(self, arr):
        for mk in arr.markers:
            if mk.action == Marker.DELETEALL:
                self.markers = {}
            elif mk.action == Marker.DELETE:
                self.markers.pop((mk.ns, mk.id), None)
            else:
                self.markers[(mk.ns, mk.id)] = mk


# ======================================================================
def load_field_map():
    """설치된 패키지의 Localization 맵 그림 (없으면 None -> 선으로 그림)"""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('robit_navigation'), 'resource', FIELD_MAP)
    except Exception:
        return None
    img = QPixmap(path)
    return None if img.isNull() else img


class FieldView(QWidget):
    """필드 그림 (필드 좌표: 오른쪽 +x, 위쪽 +y)"""

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setMinimumSize(360, 240)
        self.map_img = load_field_map()

    # 필드 m <-> 화면 픽셀
    def scale(self):
        return min(self.width() / (FIELD_L + 2 * BORDER), self.height() / (FIELD_W + 2 * BORDER))

    def to_px(self, x, y):
        s = self.scale()
        return QPointF(self.width() / 2 + x * s, self.height() / 2 - y * s)

    def to_field(self, p):
        s = self.scale()
        return (p.x() - self.width() / 2) / s, (self.height() / 2 - p.y()) / s

    # ---------- 그리기 ----------
    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        s = self.scale()
        p.fillRect(self.rect(), QColor('#2c323d'))
        if self.map_img is not None:
            # Localization 맵 그림을 필드 좌표에 맞춰 그림 (그림 전체 = 필드 + 바깥 여백 1m)
            top_left = self.to_px(-(FIELD_L / 2 + BORDER), FIELD_W / 2 + BORDER)
            p.drawPixmap(QRectF(top_left.x(), top_left.y(), (FIELD_L + 2 * BORDER) * s,
                                (FIELD_W + 2 * BORDER) * s), self.map_img, QRectF(self.map_img.rect()))
        else:
            self.draw_field(p, s)                                # 그림이 없으면 선으로 그림
        self.draw_markers(p, s)

        # 지금 보이는 꼬깔(주황 점)과 공(흰색) = world_model 값
        p.setPen(QPen(QColor(0, 0, 0, 120), 1))
        p.setBrush(QColor(255, 120, 0))
        for cx, cy in self.node.seen_cones:
            p.drawEllipse(self.to_px(cx, cy), max(CONE_DRAW_R * s, 3.0), max(CONE_DRAW_R * s, 3.0))
        if self.node.ball is not None:
            p.setBrush(QColor(255, 255, 255))
            p.drawEllipse(self.to_px(*self.node.ball), max(0.07 * s, 3.0), max(0.07 * s, 3.0))

        # A-star 경로, 로봇 (실제 크기 25 x 17cm 네모, 앞면 25cm)
        self.draw_plan(p, s)
        if len(self.node.path) >= 2:
            p.setPen(QPen(QColor(40, 110, 255), max(2.0, 0.03 * s)))
            p.setBrush(Qt.NoBrush)
            p.drawPolyline(QPolygonF([self.to_px(x, y) for x, y in self.node.path]))
        if self.node.robot is not None:
            self.draw_robot(p, *self.node.robot, s)

        # 로봇 이름 (왼쪽 위)
        p.setPen(QColor('#ffffff'))
        p.setFont(QFont('Sans', 14, QFont.Bold))
        p.drawText(10, 26, self.node.name)
        p.end()

    def draw_field(self, p, s):
        hl, hw = FIELD_L / 2, FIELD_W / 2
        line = QPen(QColor('#ffffff'), max(2.0, 0.05 * s))
        p.setPen(line)
        p.setBrush(Qt.NoBrush)

        def rect(x0, y0, x1, y1):
            a, b = self.to_px(x0, y1), self.to_px(x1, y0)
            p.drawRect(QRectF(a, b))

        rect(-hl, -hw, hl, hw)                                   # 바깥선
        p.drawLine(self.to_px(0, -hw), self.to_px(0, hw))        # 센터라인
        r = CENTER_CIRCLE / 2 * s                                # 센터서클
        p.drawEllipse(self.to_px(0, 0), r, r)

        def box(depth, width, outside=False):
            """골라인에 붙은 네모 (depth: 골라인에서 안쪽(또는 바깥쪽) 길이, width: 폭)"""
            for side in (-1, 1):
                gx = side * hl
                ex = gx + side * depth if outside else gx - side * depth
                rect(min(gx, ex), -width / 2, max(gx, ex), width / 2)

        box(GOAL_AREA_L, GOAL_AREA_W)                            # 골 에어리어
        box(PENALTY_AREA_L, PENALTY_AREA_W)                      # 페널티 에어리어
        box(GOAL_DEPTH, GOAL_WIDTH, outside=True)                # 골대 (필드 바깥쪽)
        for side in (-1, 1):
            p.setBrush(QColor('#ffffff'))
            p.drawEllipse(self.to_px(side * (hl - PENALTY_MARK), 0), 0.06 * s, 0.06 * s)   # 페널티 마크
            p.setBrush(Qt.NoBrush)

    def draw_markers(self, p, s):
        """내비게이션 그림 (nav_debug): 꼬깔·공 위험 범위, 다닐 수 있는 범위, 당근, 목표, 상태 글자"""
        def order(mk):
            # 연한 원판(위험 범위) -> 선 -> 물체 -> 화살표 -> 글자 순서로 그림
            rank = {Marker.CYLINDER: 2, Marker.LINE_STRIP: 1, Marker.LINE_LIST: 1,
                    Marker.SPHERE: 3, Marker.ARROW: 4, Marker.TEXT_VIEW_FACING: 5}.get(mk.type, 9)
            return (0 if mk.color.a < 0.5 and mk.type == Marker.CYLINDER else 1, rank)

        for (ns, _), mk in sorted(self.node.markers.items(), key=lambda kv: order(kv[1])):
            if ns == 'turn_info':
                continue        # 틀어짐·돌기/걷기는 지도에 안 그리고 로봇 기준 화면 글자로
            pos = mk.pose.position
            c = self.to_px(pos.x, pos.y)
            if mk.type in (Marker.CYLINDER, Marker.SPHERE):
                r = mk.scale.x / 2 * s
                p.setPen(Qt.NoPen if mk.color.a < 0.5 else QPen(QColor(0, 0, 0, 120), 1))
                p.setBrush(qcolor(mk.color, 1.6 if mk.color.a < 0.5 else 1.0))
                p.drawEllipse(c, max(r, 2.0), max(r, 2.0))
            elif mk.type in (Marker.LINE_STRIP, Marker.LINE_LIST):
                p.setPen(QPen(qcolor(mk.color), max(1.5, mk.scale.x * s)))
                pts = [self.to_px(q.x, q.y) for q in mk.points]
                if mk.type == Marker.LINE_STRIP and len(pts) >= 2:
                    p.drawPolyline(QPolygonF(pts))
                else:
                    for a, b in zip(pts[0::2], pts[1::2]):
                        p.drawLine(a, b)
            elif mk.type == Marker.ARROW:
                self.draw_arrow(p, pos.x, pos.y, yaw_of(mk.pose.orientation),
                                mk.scale.x, qcolor(mk.color), s)
            elif mk.type == Marker.TEXT_VIEW_FACING:
                p.setPen(qcolor(mk.color))
                p.setFont(QFont('Sans', 10, QFont.Bold))
                p.drawText(c - QPointF(30, 0), mk.text)

    def draw_plan(self, p, s):
        """패스 계획 (UDP): 킥 위치, 공이 굴러갈 길(점선), 공 도착 예상, 리시버 좌표 + 바라볼 방향"""
        plan = self.node.plan_now()
        if plan is None:
            return
        origin, receive, landing = plan['origin'], plan['receive'], plan['landing']
        amber, teal = QColor(PLAN_COLOR), QColor(RECEIVER_COLOR)
        p.setFont(QFont('Sans', 9, QFont.Bold))
        r = max(0.12 * s, 5.0)
        if origin is not None and landing is not None:
            pen = QPen(amber, max(2.0, 0.03 * s))
            pen.setStyle(Qt.DashLine)
            p.setPen(pen)
            p.drawLine(self.to_px(*origin), self.to_px(*landing))       # 공이 굴러갈 길
        if origin is not None:
            p.setPen(QPen(amber, 2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(self.to_px(*origin), r, r)                    # 킥 위치 (공)
            p.drawText(self.to_px(*origin) + QPointF(r + 3, -r), f'킥 robot{plan["kicker"]}')
        if landing is not None:
            p.setPen(QPen(amber, 2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(self.to_px(*landing), r, r)                   # 공 도착 예상
            p.drawText(self.to_px(*landing) + QPointF(r + 3, -r), '공 도착')
        if receive is not None:
            p.setPen(QPen(QColor(0, 0, 0, 120), 1))
            p.setBrush(teal)
            p.drawEllipse(self.to_px(*receive), r, r)                   # 리시버 좌표
            if landing is not None and math.hypot(landing[0] - receive[0], landing[1] - receive[1]) > 1e-3:
                yaw = math.atan2(landing[1] - receive[1], landing[0] - receive[0])
                self.draw_arrow(p, receive[0], receive[1], yaw, 0.45, teal, s)   # 바라볼 방향
            p.setPen(teal)
            p.drawText(self.to_px(*receive) + QPointF(r + 3, r + 10), '리시버')

    def draw_robot(self, p, x, y, yaw, s):
        c, sn = math.cos(yaw), math.sin(yaw)

        def corner(f, l):     # 로봇 기준 (앞, 왼쪽) -> 화면
            return self.to_px(x + c * f - sn * l, y + sn * f + c * l)

        body = QPolygonF([corner(0.085, 0.125), corner(0.085, -0.125),
                          corner(-0.085, -0.125), corner(-0.085, 0.125)])
        p.setPen(QPen(QColor('#ffe14d'), 3))
        p.setBrush(QColor(ROBOT_COLOR))
        p.drawPolygon(body)
        p.setPen(QPen(QColor('#ffffff'), 3))
        p.drawLine(self.to_px(x, y), corner(0.3, 0.0))    # 바라보는 방향

    def draw_arrow(self, p, x, y, yaw, length, col, s):
        tip = (x + length * math.cos(yaw), y + length * math.sin(yaw))
        left = (tip[0] - 0.15 * math.cos(yaw - 0.5), tip[1] - 0.15 * math.sin(yaw - 0.5))
        right = (tip[0] - 0.15 * math.cos(yaw + 0.5), tip[1] - 0.15 * math.sin(yaw + 0.5))
        p.setPen(QPen(col, max(3.0, 0.06 * s)))
        p.drawLine(self.to_px(x, y), self.to_px(*tip))
        p.setBrush(col)
        p.drawPolygon(QPolygonF([self.to_px(*tip), self.to_px(*left), self.to_px(*right)]))


# ======================================================================
class RobotView(QWidget):
    """로봇 기준 화면: 로봇이 가운데 아래, 바라보는 방향이 위쪽"""

    RANGE = 3.0    # 위쪽으로 보이는 거리 (m)

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setMinimumSize(240, 180)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#000000'))
        w, h = self.width(), self.height()
        s = h * 0.8 / self.RANGE
        ox, oy = w / 2, h * 0.85               # 로봇 위치 (화면)

        def px(front, left):                   # 로봇 기준 (앞, 왼쪽) -> 화면
            return QPointF(ox - left * s, oy - front * s)

        # 거리 눈금 (1m, 2m, 3m)
        p.setPen(QPen(QColor(70, 70, 70), 1))
        p.setBrush(Qt.NoBrush)
        p.setFont(QFont('Sans', 8))
        for d in (1, 2, 3):
            p.drawEllipse(QPointF(ox, oy), d * s, d * s)
            p.drawText(QPointF(ox + 4, oy - d * s + 12), f'{d}m')

        robot = self.node.robot
        if robot is not None:
            # 카메라 시야 (60도)
            p.setPen(QPen(QColor(90, 150, 255, 160), 1))
            for a in (-30, 30):
                r = math.radians(a)
                p.drawLine(px(0, 0), px(3 * math.cos(r), 3 * math.sin(r)))
            # 내비게이션이 아는 위험 범위, 당근, 목표 (필드 -> 로봇 기준)
            for (ns, _), mk in self.node.markers.items():
                if ns not in ('inflated', 'ball_zone', 'teammate', 'carrot', 'goal'):
                    continue
                f, l = field_to_robot(robot, mk.pose.position.x, mk.pose.position.y)
                r = mk.scale.x / 2 * s
                if ns in ('inflated', 'ball_zone', 'teammate'):
                    p.setPen(Qt.NoPen)
                    p.setBrush(qcolor(mk.color, 1.6))
                    p.drawEllipse(px(f, l), r, r)
                elif ns == 'carrot':
                    p.setPen(Qt.NoPen)
                    p.setBrush(QColor(255, 230, 0))
                    p.drawEllipse(px(f, l), 6, 6)
                else:
                    p.setPen(QPen(QColor(230, 40, 40), 2))
                    p.setBrush(Qt.NoBrush)
                    p.drawEllipse(px(f, l), 8, 8)
            if self.node.ball is not None:
                f, l = field_to_robot(robot, *self.node.ball)
                p.setPen(Qt.NoPen)
                p.setBrush(QColor('#ffffff'))
                p.drawEllipse(px(f, l), max(4.0, 0.07 * s), max(4.0, 0.07 * s))
            if len(self.node.path) >= 2:
                p.setPen(QPen(QColor(40, 110, 255), 2))
                p.setBrush(Qt.NoBrush)
                p.drawPolyline(QPolygonF([px(*field_to_robot(robot, x, y)) for x, y in self.node.path]))

        # 로봇 (25 x 17cm 네모, 앞면 25cm)
        p.setPen(QPen(QColor(60, 220, 90), 2))
        p.setBrush(QColor(60, 220, 90, 90))
        p.drawRect(QRectF(px(0.085, 0.125), px(-0.085, -0.125)))

        # 보행 명령 화살표 (master2ik x, y 값, 25 = 1m 길이)
        wx, wy, wyaw, flag = self.node.walk
        if flag > 0.5 and abs(wx) + abs(wy) > 1e-3:
            p.setPen(QPen(QColor(255, 220, 0), 4))
            p.drawLine(px(0, 0), px(wx / 25.0, wy / 25.0))

        # 글자: 상태, 보행 명령, 위치, 도착 예상
        st = self.node.status
        p.setPen(QColor(STATUS_COLOR.get(st, '#ffffff')))
        p.setFont(QFont('Sans', 18, QFont.Bold))
        p.drawText(14, 32, st)
        p.setPen(QColor('#dddddd'))
        p.setFont(QFont('Sans', 10))
        p.drawText(14, 56, f'보행  x {wx:+.1f}   y {wy:+.1f}   yaw {wyaw:+.1f}   flag {flag:.0f}')
        if robot is not None:
            p.drawText(14, 76, f'로봇 ({robot[0]:+.2f}, {robot[1]:+.2f})  {math.degrees(robot[2]):+.0f}도')
        eta = self.node.eta
        p.drawText(14, 96, f'도착 예상 {eta:.1f} 초' if eta >= 0 else '도착 예상 -')
        info = self.node.markers.get(('turn_info', 0))
        p.drawText(14, 116, info.text if info is not None else '틀어짐 -   정지')
        p.setPen(QColor('#888888'))
        p.drawText(w - 170, 20, f'{self.node.name} 기준 화면')
        p.end()


# ======================================================================
class MainWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        node.log = self.log
        self.setWindowTitle(f'Navigation ({node.name})')
        self.setStyleSheet(STYLE)

        self.field = FieldView(node)
        self.robot_view = RobotView(node)
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)

        right = QVBoxLayout()
        right.addWidget(self.robot_view, 2)
        right.addWidget(self.text, 1)
        root = QHBoxLayout()
        root.addWidget(self.field, 3)      # 필드를 크게
        root.addLayout(right, 2)
        body = QWidget()
        body.setLayout(root)
        self.setCentralWidget(body)
        self.resize(960, 560)           # 처음 창 크기 (가로, 세로 px)

        self.redraw = QTimer(self)
        self.redraw.timeout.connect(self.refresh)
        self.redraw.start(50)           # 1초에 20번 다시 그림
        self.log(f'Navigation UI 시작 ({node.name}, 보기 전용)')

    def refresh(self):
        for _ in range(20):                            # ROS2 메시지 처리 (쌓인 것까지)
            rclpy.spin_once(self.node, timeout_sec=0.0)
        self.field.update()
        self.robot_view.update()

    def log(self, text):
        self.text.appendPlainText(text)


def main(args=None):
    rclpy.init(args=args)
    node = NavGuiNode()
    app = QApplication(sys.argv)
    win = MainWindow(node)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())   # Ctrl+C 로 종료
    try:
        app.exec_()
    finally:
        node.destroy_node()      # 보기 전용이라 닫아도 로봇에 아무것도 안 보냄
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
