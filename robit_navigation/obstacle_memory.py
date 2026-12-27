"""
꼬깔 기억하기 (ROS2와 상관없는 순수 계산)

Localization(world_model)은 지금 카메라에 보이는 꼬깔만 필드 기준으로 알려준다.
그대로 쓰면 로봇이 고개를 돌리거나 꼬깔을 지나치는 순간 꼬깔이 사라져서
A-star가 그쪽으로 길을 낼 수 있다. 그래서:
  1. 받은 꼬깔을 필드 기준으로 기억한다
  2. 같은 꼬깔을 다시 보면 위치를 조금씩 보정한다 (Vision 오차 줄이기)
  3. 두 번 이상 본 꼬깔만 진짜로 인정한다 (한 번 잘못 본 것 무시)
  4. 카메라에 보여야 할 곳인데 한동안 안 보이면 지운다 (잘못 본 것 / 치워진 꼬깔)
  5. 카메라 밖이어도 아주 오래(max_unseen_time) 다시 안 보이면 지운다
     (내 위치가 잠깐 틀렸을 때 엉뚱한 곳에 찍힌 "유령 꼬깔"이 계속 남지 않게)
     단, 카메라 밖 + 로봇 가까이(near_keep_dist 안)는 near_keep_time 동안 기억한다
     (로봇이 지나가거나 고개를 돌려서 옆·뒤로 빠진 진짜 꼬깔. 유령은 대부분 카메라 앞에 생겨서 5번으로 바로 지워짐)
  6. 필드 밖에 보인 꼬깔은 버린다 (꼬깔은 필드 안에만 있음)
꼬깔 위치를 고정하지는 않는다: 내 위치가 틀린 순간에 고정되면 틀린 위치가 계속 남기 때문
(RoboCup Bit-Bots robot_filter 도 고정 없이 새로 본 위치로 바꾸고 10초 안 보이면 지움)
"""
import math
from dataclasses import dataclass

from robit_navigation.nav_core import field_to_robot


@dataclass
class ObstacleMemoryParams:
    merge_dist: float = 0.5                 # 이 거리 안이면 같은 꼬깔로 봄 (m)
    min_hits: int = 2                       # 몇 번 봐야 진짜 꼬깔로 인정할지
    forget_time: float = 2.0                # 보여야 할 곳에서 이만큼 안 보이면 지움 (s)
    view_half_angle: float = math.radians(30.0)   # 카메라 시야 절반 (전체 60도)
    view_range: float = 3.0                 # 카메라가 꼬깔을 볼 수 있는 거리 (m)
    view_min_range: float = 0.0             # 이것보다 가까운 꼬깔은 카메라에 안 잡힘 (m), 시야 밖으로 봄
    smoothing: float = 0.3                  # 다시 볼 때 위치를 얼마나 새 값 쪽으로 옮길지 (0~1)
    max_unseen_time: float = 10.0           # 카메라 밖이어도 이만큼 다시 안 보이면 지움 (s), 0 = 안 지움
    near_keep_dist: float = 1.0             # 카메라 밖이어도 로봇에서 이 거리 안이면 (m)
    near_keep_time: float = 0.0             # 이만큼 기억 (s), 0 = 안 씀 (max_unseen_time 규칙 그대로)
    field_half_x: float = 0.0               # 필드 절반 길이 (m), 이 밖에 보인 꼬깔은 버림, 0 = 검사 안 함
    field_half_y: float = 0.0               # 필드 절반 폭 (m)


def nearest_cones(robot, cones, n):
    """cones [(x, y, ...), ...] 중 로봇에서 가까운 순서로 최대 n개. 로봇 위치를 모르면 앞에서부터 n개"""
    if robot is None:
        return list(cones)[:n]
    return sorted(cones, key=lambda c: math.hypot(c[0] - robot[0], c[1] - robot[1]))[:n]


class ObstacleMemory:
    def __init__(self, params=None):
        self.p = params or ObstacleMemoryParams()
        self.tracks = []    # [{'x', 'y', 'hits', 'last_seen'}, ...]  필드 기준

    def clear(self):
        self.tracks = []

    def in_field(self, fx, fy):
        """이 점(필드 기준)이 필드 안인지 (필드 크기를 안 줬으면 항상 True)"""
        return ((self.p.field_half_x <= 0.0 or abs(fx) <= self.p.field_half_x)
                and (self.p.field_half_y <= 0.0 or abs(fy) <= self.p.field_half_y))

    def in_view(self, robot, fx, fy):
        """이 점(필드 기준)이 지금 카메라 시야 안인지
        (view_min_range 보다 가까우면 시야 밖으로 봄: 카메라가 아래를 못 봐서 가까운 꼬깔은 거의 안 잡힘)"""
        front, left = field_to_robot(robot, fx, fy)
        d = math.hypot(front, left)
        return (self.p.view_min_range <= d < self.p.view_range
                and abs(math.atan2(left, front)) < self.p.view_half_angle)

    def confirmed(self):
        """경로 계획에 쓰는 꼬깔 [(x, y), ...] (필드 기준) = min_hits 번 이상 본 것"""
        return [(t['x'], t['y']) for t in self.tracks if t['hits'] >= self.p.min_hits]

    def update_field(self, robot, seen, now, hold=False):
        """
        robot: 지금 내 위치 (x, y, yaw), seen: 이번에 보인 꼬깔 [(x, y), ...] (필드 기준)
        hold: True면 기억을 그대로 멈춤 (카메라가 아래를 볼 때)
              - 안 지움: 앞쪽 꼬깔이 안 보이는 게 당연함
              - 새로 보이는 것도 무시: 숙인 카메라는 공·발·바닥을 꼬깔로 잘못 보거나 거리가 틀려서 여기저기 깔림
              - 안 보인 시간도 안 셈: 고개 들면 그때부터 다시 셈
        반환: 계획에 쓰는 꼬깔 목록이 바뀌었으면 True (경로를 다시 짜야 함)
        """
        if hold:
            for t in self.tracks:
                t['last_seen'] = now
            return False
        before = self.confirmed()
        updated = set()

        for fx, fy in seen:
            if not self.in_field(fx, fy):
                continue        # 필드 밖 = 잘못 본 것 (또는 내 위치가 틀림)
            # 1. 기억 중인 꼬깔 중 가장 가까운 것 찾기
            best, best_d = None, self.p.merge_dist
            for k, t in enumerate(self.tracks):
                d = math.hypot(t['x'] - fx, t['y'] - fy)
                if d < best_d:
                    best, best_d = k, d

            if best is not None:
                # 같은 꼬깔: 위치를 새 값 쪽으로 조금 옮겨서 오차를 줄임
                t = self.tracks[best]
                t['hits'] += 1
                t['last_seen'] = now
                t['x'] += self.p.smoothing * (fx - t['x'])
                t['y'] += self.p.smoothing * (fy - t['y'])
                updated.add(best)
            else:
                # 처음 보는 꼬깔: 새로 기억 (아직 1번만 봐서 진짜로는 인정 안 함)
                self.tracks.append({'x': fx, 'y': fy, 'hits': 1, 'last_seen': now})
                updated.add(len(self.tracks) - 1)

        # 2. 지우기: 카메라 앞인데 forget_time 동안 안 보임,
        #           카메라 밖 + 로봇 가까이(near_keep_dist)면 near_keep_time 동안 안 보임,
        #           카메라 밖 + 멀면 max_unseen_time 동안 안 보임
        def keep(k, t):
            if k in updated:
                return True
            unseen = now - t['last_seen']
            if self.in_view(robot, t['x'], t['y']):
                # 카메라 앞인데 안 보임: forget_time 지나면 지움 (유령 꼬깔 바로 제거)
                return unseen <= self.p.forget_time and (
                    self.p.max_unseen_time <= 0.0 or unseen <= self.p.max_unseen_time)
            if (self.p.near_keep_time > 0.0 and
                    math.hypot(t['x'] - robot[0], t['y'] - robot[1]) <= self.p.near_keep_dist):
                # 카메라 밖 + 로봇 가까이: 옆·뒤로 빠진 진짜 꼬깔이라 near_keep_time 동안 기억
                return unseen <= self.p.near_keep_time
            # 카메라 밖 + 멂: max_unseen_time 지나면 지움 (0 = 안 지움)
            return self.p.max_unseen_time <= 0.0 or unseen <= self.p.max_unseen_time
        self.tracks = [t for k, t in enumerate(self.tracks) if keep(k, t)]

        # 3. 계획에 쓰는 꼬깔 목록이 바뀌었는지 (개수가 달라졌거나 10cm 넘게 움직였으면)
        after = self.confirmed()
        if len(before) != len(after):
            return True
        return any(math.hypot(a[0] - b[0], a[1] - b[1]) > 0.10 for a, b in zip(before, after))
