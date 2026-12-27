"""
몸이 크게 흔들리면 잠깐 회전 멈춤 (ImuGuard)

  /Imu 의 pitch, roll (도) 을 최근 window 초 동안 평균 내서 평소 기울기로 씀
  지금 값이 평균에서 jump_deg 넘게 벗어나면 -> 흔들림 (shaky = True)
    -> 내비게이션이 걷는 중(MOVING)이면 yaw 만 0 으로 보냄 (x, y, flag 는 그대로)
  calm_time 초 동안 다시 jump_deg 를 안 넘으면 -> 끝 (shaky = False), 그래서 최소 calm_time 초는 유지
  max_hold 초 넘게 흔들림이 이어지면 평소 기울기를 새로 잡고 끝냄 (계속 회전을 막지 않게)

  IMU 오류로 잠깐 튀는 값은 버림 (rosbag: 0.05초쯤 roll 이 딱 ±90, pitch 180 으로 튐)
    - |pitch| 또는 |roll| 이 glitch_deg 넘음
    - 한 번에 step_deg 넘게 바뀜
  흔들리는 동안 들어온 값은 평균에 안 넣음 (평소 기울기가 안 바뀌게)

  rosbag (12/26 pitch_mcl, 걷는 중) 평균에서 벗어난 정도: 99% 12~16도, 99.9% 17~20도, 최대 24~25도
    -> jump_deg 25 = 평소 걸을 때는 거의 안 걸림
"""

import math
from collections import deque


class ImuGuard:
    def __init__(self, window=2.0, jump_deg=25.0, calm_time=1.0, max_hold=3.0,
                 glitch_deg=80.0, step_deg=30.0):
        self.window = window
        self.jump_deg = jump_deg
        self.calm_time = calm_time
        self.max_hold = max_hold
        self.glitch_deg = glitch_deg
        self.step_deg = step_deg
        self.hist = deque()          # (t, pitch, roll) 평소 값
        self.last = None             # 마지막으로 받은 정상 값 (pitch, roll)
        self.shaky = False
        self.shaky_since = None
        self.last_jump = None        # 마지막으로 jump_deg 를 넘은 시각
        self.dev = 0.0               # 지금 평균에서 벗어난 정도 (도, 화면 표시용)

    def update(self, pitch, roll, t):
        """값 하나 받기. 반환: 지금 흔들리는 중인지"""
        if not (math.isfinite(pitch) and math.isfinite(roll)):
            return self.shaky
        if abs(pitch) > self.glitch_deg or abs(roll) > self.glitch_deg:
            return self.shaky                         # IMU 오류값
        if self.last is not None and (abs(pitch - self.last[0]) > self.step_deg
                                      or abs(roll - self.last[1]) > self.step_deg):
            self.last = (pitch, roll)                 # 한 번에 크게 튐 -> 이번 값은 버림
            return self.shaky
        self.last = (pitch, roll)

        if self.shaky and t - self.shaky_since >= self.max_hold:
            self.shaky = False                        # 너무 오래 -> 평소 기울기 새로 잡기
            self.hist.clear()

        while self.hist and t - self.hist[0][0] > self.window:
            self.hist.popleft()
        if not self.hist or t - self.hist[0][0] < 0.5 * self.window:
            if not self.shaky:                        # 평균 낼 만큼 아직 안 쌓임: 쌓기만
                self.hist.append((t, pitch, roll))
            return self.shaky
        mp = sum(h[1] for h in self.hist) / len(self.hist)
        mr = sum(h[2] for h in self.hist) / len(self.hist)
        self.dev = max(abs(pitch - mp), abs(roll - mr))

        if self.dev > self.jump_deg:
            self.last_jump = t
            if not self.shaky:
                self.shaky, self.shaky_since = True, t
        elif not self.shaky:
            self.hist.append((t, pitch, roll))

        if self.shaky and t - self.last_jump >= self.calm_time:
            self.shaky = False                        # calm_time 동안 안 넘음 -> 끝
        return self.shaky
