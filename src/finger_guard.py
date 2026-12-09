"""엄지 보호 (11/27~) — 엄지 뿌리 짐벌(Amazing Hand Parts - Gimbal.stl)이 다시 부러지지 않게.
teleop.py 가 기본으로 켠다 (끄기: --no-thumb-guard). 로봇 없이 확인: python src/check_finger_guard.py

왜: 11/25 정식 기록 두 번째(demo_1125_180114)에서 엄지 뿌리 짐벌이 부러짐.
    노션: 물체가 엄지 뿌리에 얹힌 채로 엄지를 계속 굽히는 힘이 들어간 게 원인으로 보임 (추정).
그 기록에서 잰 것 (시범 기록의 goal_7·8 = 보낸 각도, pos_7·8 = 서보 실제 각도):
  - 엄지 힘센서는 내내 91 이하 (100 넘은 순간 0) → 손끝 센서라 엄지 뿌리에 걸리는 힘은 못 봄. 그래서 힘센서는 안 씀
  - 쥐고 버틸 때 '명령보다 덜 굽혀진 각도'(막혀서 미는 정도): 중간 4.5° · 상위 5% 8.3° · 최대 13.2°
    (같은 날 첫 기록 demo_1125_165646 은 0.9° · 5.1°, 빈손은 상위 5% 0.7°)
  - 쥘 때 엄지 명령이 0.3초에 50° 넘게 뜀 (초당 150° 넘는 순간 2.9%), 서보 실제 속도도 최대 약 400°/s
새 기준 (11/27 엄지 부품 교체 후 · "지금을 새로운 기준으로" · 엄지만 −30°↔40° 시험, src/logs/thumb_load_bench_*_1127_*.csv):
  - 빈손으로 멈춰 있어도 서보가 덜 감: 40°에서 서보 7 3.4~4.0° · 8 4.5~4.8° (부하 20~28%), −30°에서 3.3~3.6° · 1.7° (부하 10~22%)
  - 그래서 BLOCK_DEG 6° 까지 여유가 약 1.2° (두 번 시험에서 빈손 막힘 0번). 빈손에서 THUMB GUARD 가 뜨면 이 값과 먼저 비교
  - 텔레옵 페트병 쥐기(thumb_load_1127_151320.csv): 쥘 때 막힘 3번 + 주먹 보정 때 1번, 빈손 움직임 0번, 손 펴면 매번 풀림.
    막힌 동안 미는 힘 중간 32~34% (막히기 직전 0.2초는 60~80%). 병은 세 번 다 잡힘 (실물 확인)

보호 두 가지 (11/27 선택):
  1) 속도 제한: 엄지 굽힘이 커지는 쪽(쥐기)은 초당 CLOSE_SPEED°까지, 벌림은 양쪽 다 초당 SIDE_SPEED°까지.
     펴는 쪽은 그대로 (놓을 때·과열 방지로 펼 때 늦지 않게)
  2) 막히면 더 안 굽히기: 서보 7·8 을 따로 본다. 한 서보가 명령보다 BLOCK_DEG 넘게 못 따라온 채로
     BLOCK_SEC 동안 거의 안 움직이면(STILL_DEG 안쪽) '막힘' → 그 서보 명령을 '실제 각도 + BLOCK_DEG' 까지만 보낸다
     (미는 쪽으로 더 안 감). 사람이 손을 펴서 명령이 실제 각도 쪽으로 RELEASE_DEG 안까지 돌아오면 풀림.
     물체가 밀려나면 실제 각도를 따라 조금씩 감.
     + 같이 막기 (11/27): 한 서보가 막히면 다른 서보도 같은 쪽(굽히는 중이었으면 굽히는 쪽)으로 '실제 각도 + BLOCK_DEG' 까지만.
       왜: 11/27 텔레옵(thumb_load_1127_153245.csv)에서 서보 7 이 막힌 뒤에도 서보 8 은 움직이는 중이라 막힘으로 안 잡혀
       0.4~0.7초 동안 부하 60~92% 로 더 밀고 엄지가 14°→29° 더 굽음.
       멈추게 하는 건 아님: 그립을 고치다 잠깐 막힌 거면 물체가 비키는 만큼 두 서보 다 실제 각도를 따라 조금씩 가고
       (세게는 안 밂), 명령까지 가면 저절로 풀림. 손을 조금만 펴도 바로 풀림. 막힌 서보가 풀리면 같이 막은 서보도 같이 풀림.
       실물(11/27 물병 3·큐브 4, thumb_load_1127_155637.csv): 한 서보만 막혔을 때 다른 서보 앞섬 최대 28.6° → 6.0°,
       미는 힘 중간 45% → 29%. 남은 빈틈 = 처음 닿고 막힘으로 잡히기 전 0.2~0.45초 (80~100% 까지 밂). 빈손에서 빨리 쥘 때도
       94% 가 나와서(thumb_load_1127_151320.csv 44.5초) 부하만으로는 닿음을 못 가림 → 더 안 고침
     ⚠️ SCS0009 는 명령과 실제 각도의 차이가 클수록 세게 민다고 보고(추정) 그 차이를 묶는다. 미는 힘이 몇 N 인지는 모름.
  실제 각도는 서보 7·8 에서 READ_EVERY 초마다 읽는다 (11/25 기록: 서보 8개 한 번 읽기 약 4 ms).
  못 읽으면(통신 오류, STALE_SEC 넘게 새 값 없음) 2)는 쉬고 1)만 한다. 기록은 멈추지 않는다.

C안(--with-c, 원본 그대로 보내는 비교용)은 이 보호를 안 거친다 (다른 안전장치와 같음).

엄지 부하 따로 기록 (11/27 요청 · LoadLog · 실물이면 기본 켬, 끄기 --no-thumb-load):
  서보 7·8 의 부하·전압·온도를 실물에 보낼 때마다(초당 약 15~20번) src/logs/thumb_load_<날짜>.csv 에 적는다.
  제어(위 보호)에는 안 쓴다. 시범 기록(demo_*.csv) 열은 그대로.
  load = 서보가 내는 힘 크기. Feetech SC/SCS 표: 모터 PWM 0.1% 단위 0~1000, BIT10 = 방향 → 여기서 −1000~+1000 으로 풂.
     rustypot 1.11 표도 present_load = 주소 60, 2바이트, sign_bit 10. 이 서보는 큰 자리 바이트가 먼저(rustypot 'BigEndian').
     11/27 실물 확인(엄지만 −30°↔40°): 1000 넘는 값 없음(빨리 펼 때 딱 1000), 부호 = (명령 − 실제 각도)의 반대, 서보 7·8 같음
     → 엄지를 굽히는 쪽으로 미는 힘 = −load_7 = +load_8. ⚠️ 몇 N 인지는 모름 → 원본 2바이트(raw_7·8)도 같이 남김
"""
import csv
import math
import time
from collections import deque
from pathlib import Path

THUMB_IDS = (7, 8)       # 엄지 서보 (모터1, 모터2) — hardware/bringup/servo_bus.py FINGERS["Thumb"]
CLOSE_DIR = {7: +1, 8: -1}   # 서보 각도가 이쪽으로 가면 엄지가 굽음 (to_servo: 모터1 = +굽힘, 모터2 = −굽힘)
HOLD_OTHER = True        # 같이 막기 (11/27): 한 서보가 막히면 다른 서보도 같은 쪽으로 '실제 각도 + BLOCK_DEG' 까지만

CLOSE_SPEED = 150.0      # °/s 엄지 굽힘이 커지는 쪽 최대 (공통 출력 단계는 400)
SIDE_SPEED = 60.0        # °/s 벌림(옆 움직임) 최대, 양쪽. 11/27: 150 → 60
                         # 근거: 검지가 옆으로 훨씬 많이 흔들림 (옆 명령 빠르기 상위 5% 초당 106~128°, 중지 32~37°, 약지 55~64°)
                         # 옆으로 막혀 민 적은 없음 → 움직임 힘이 쌓여 검지 짐벌 축이 부러진 것으로 추정. 20° 벌리는 데 약 0.33초
BLOCK_DEG = 6.0          # 서보가 명령보다 이만큼 넘게 못 따라오면 막힘 후보 (11/25: 버틸 때 중간 4.5°, 빈손 상위 5% 0.7° · 11/27 새 기준: 빈손 최대 4.8°)
BLOCK_SEC = 0.2          # 막힘 후보이면서 거의 안 움직이는 시간이 이만큼 이어지면 막힘 (그동안은 그대로 밈 — 0.3초는 드라이런에서 0.6초 밈)
STILL_DEG = 1.5          # BLOCK_SEC 동안 실제 각도가 이보다 덜 움직이면 '안 움직임'
RELEASE_DEG = 3.0        # 막힘 중 명령이 실제 각도에서 이 안쪽으로 돌아오면 풀림
OPEN_SPEED = 150.0       # °/s 펴는 쪽 굽힘 최대 (11/27 "민첩한 것보다 안전한 게 나아" — 전엔 펴는 쪽은 안 묶었음)
START_SPEED = 40.0       # °/s 천천히 움직이는 때(켜고 처음·손이 다시 보일 때·O/F 뒤)의 굽힘·벌림 최대, 양쪽
SOFT_SEC = 2.0           # 손이 다시 보이거나 O/F 를 누른 뒤 이만큼은 천천히
LEAD_MAX = 20.0          # 굽는 쪽으로는 서보에 보내는 각도가 실제 각도보다 이만큼 넘게 앞서지 않게 (막힘과 상관없이 늘, 11/27)
                         # 근거: 시범 기록 13개에서 검지는 쥘 때 명령이 상위 5% 16~23°, 최대 88° 앞섬 (중지·약지보다 큼) → 엄지 다음 검지가 부러짐
                         # 크게 앞서면 서보가 따라가려고 힘을 다 써서 쾅 닿음. 펴는 쪽은 안 묶음
READ_EVERY = 0.05        # 실제 각도 읽는 간격(초) = 실물에 보내는 간격과 같음
STALE_SEC = 0.3          # 이보다 오래된 실제 각도는 안 씀


FINGER_KO = {"Thumb": "엄지", "Index": "검지", "Middle": "중지", "Ring": "약지"}


def to_servo(bend, side, offset, ids=THUMB_IDS):
    """굽힘·벌림(°) → (모터1°, 모터2°). retarget_angle.servo_deg 와 같은 식 (모터1 = 영점 + 굽힘 + 벌림, 모터2 = 영점 − 굽힘 + 벌림)
    ids = 그 손가락 서보 (기본 엄지 7·8). 손가락 4개 모두 같은 식"""
    m1, m2 = ids
    return offset.get(m1, 0.0) + bend + side, offset.get(m2, 0.0) - bend + side


def from_servo(a1, a2, offset, ids=THUMB_IDS):
    """to_servo 의 거꾸로 → (굽힘, 벌림)"""
    m1, m2 = ids
    u1, u2 = a1 - offset.get(m1, 0.0), a2 - offset.get(m2, 0.0)
    return (u1 - u2) / 2.0, (u1 + u2) / 2.0


def make_reader(dev, ids=THUMB_IDS):
    """서보 실제 각도(°)를 읽는 함수 (기본 엄지 7·8). dev = rustypot 컨트롤러(실물) 또는 SimRemi(가상, 같은 이름의 함수).
    demo_recorder.ServoReader 와 같은 방식 (되면 한 번에 읽기 sync_read, 아니면 하나씩)"""
    sync = False
    try:
        sync = bool(dev.supports_sync_read())
    except Exception:
        sync = False
    ids = list(ids)

    def read():
        if sync:
            return {sid: math.degrees(float(v)) for sid, v in zip(ids, dev.sync_read_present_position(ids))}
        out = {}
        for sid in ids:
            v = dev.read_present_position(sid)
            if isinstance(v, (list, tuple)):
                v = v[0]
            out[sid] = math.degrees(float(v))
        return out
    return read


class FingerGuard:
    """손가락 하나(서보 2개)의 보호. 프레임마다 guard.step(...) 으로 굽힘·벌림 명령을 고친다.
    ids = (모터1, 모터2) · read = 실제 각도 읽는 함수 ({서보: °}, 다른 서보가 섞여 있어도 됨, 없으면 1번 속도 제한만)
    offset = 서보 영점(°) — 실물은 servo_bus.OFFSET_DEG, 가상 REMI 는 없음({}). say = 터미널 출력 · name = 터미널에 쓸 이름
    11/27 엄지 다음 검지 뿌리 짐벌도 부러짐 → 손가락 4개 모두 같은 보호 (teleop)"""

    def __init__(self, ids=THUMB_IDS, read=None, offset=None, bend_range=(-30.0, 65.0), side_max=20.0, say=print, name="엄지"):
        self.ids, self.name = tuple(ids), name
        self.close_dir = {self.ids[0]: +1, self.ids[1]: -1}   # 서보 각도가 이쪽으로 가면 굽음 (모터1 = +굽힘, 모터2 = −굽힘)
        self.read, self.offset = read, dict(offset or {})
        self.bend_range, self.side_max, self.say = bend_range, side_max, say
        self.pos, self.pos_t = {}, -math.inf             # 마지막 실제 각도 · 읽은 시각
        self.next_read = -math.inf
        self.hist = {sid: deque() for sid in self.ids}  # (시각, 실제 각도) — 안 움직임 판단용
        self.over_since = {sid: None for sid in self.ids}   # 막힘 후보가 된 시각
        self.block_dir = {sid: 0 for sid in self.ids}   # 막힘: +1 / −1 = 미는 쪽, 0 = 안 막힘
        self.hold_dir = {sid: 0 for sid in self.ids}    # 같이 막음 (다른 서보가 막혀서): +1 / −1 = 더 안 가는 쪽
        self.blocks = 0                                 # 막힘 횟수 (서보마다 따로 셈)
        self.capped = 0                                 # 앞섬을 묶은 프레임 수
        self.soft_until = -math.inf                     # 이 시각까지는 천천히 (START_SPEED)
        self.fails = 0
        self.stale_warned = False

    def settings(self):
        """기록 옆 .json 에 남기는 값"""
        return {"close_speed": CLOSE_SPEED, "open_speed": OPEN_SPEED, "start_speed": START_SPEED, "side_speed": SIDE_SPEED, "block_deg": BLOCK_DEG, "block_sec": BLOCK_SEC,
                "still_deg": STILL_DEG, "release_deg": RELEASE_DEG, "hold_other": HOLD_OTHER, "lead_max": LEAD_MAX,
                "reads_servo": self.read is not None}

    @property
    def blocked(self):
        """막고 있는 서보 (그 서보가 막힘 + 같이 막음)"""
        return [sid for sid in self.ids if self.block_dir[sid] or self.hold_dir[sid]]

    def state(self, sid):
        """기록용: ±1 = 그 서보가 막힘, ±2 = 다른 서보가 막혀서 같이 막음, 0 = 안 막음"""
        return self.block_dir[sid] or 2 * self.hold_dir[sid]

    def _update_pos(self, now):
        if self.read is None or now < self.next_read:
            return
        self.next_read = now + READ_EVERY
        try:
            got = self.read()
        except Exception as e:                           # 한 번 실패해도 계속 (이번엔 막힘 판단 쉼)
            self.fails += 1
            if self.fails in (1, 10, 100):
                self.say(f"{self.name} 보호: 서보 {self.ids[0]}·{self.ids[1]} 각도 읽기 실패 {self.fails}번 ({e}) — 그동안은 속도 제한만")
            return
        if any(not math.isfinite(got.get(sid, math.nan)) for sid in self.ids):
            return
        self.pos, self.pos_t = {sid: got[sid] for sid in self.ids}, now
        for sid in self.ids:
            h = self.hist[sid]
            h.append((now, got[sid]))
            while h and h[0][0] < now - BLOCK_SEC - READ_EVERY:
                h.popleft()

    def _still(self, sid, now):
        """BLOCK_SEC 동안 실제 각도가 STILL_DEG 보다 덜 움직였나 (그만큼 기록이 쌓였을 때만)"""
        h = [p for t, p in self.hist[sid] if t >= now - BLOCK_SEC - 1e-9]
        old = [t for t, _ in self.hist[sid] if t <= now - BLOCK_SEC + READ_EVERY + 1e-9]
        return bool(old) and len(h) >= 2 and max(h) - min(h) < STILL_DEG

    def soften(self, until):
        """until 시각까지 굽힘·벌림을 양쪽 다 초당 START_SPEED° 로 천천히 (켜고 처음·손이 다시 보일 때·O/F 뒤, 11/27)"""
        self.soft_until = max(self.soft_until, until)

    def step(self, now, dt, prev_bend, prev_side, bend, side):
        """prev = 직전 프레임에 보낸 굽힘·벌림, bend·side = 이번 프레임 명령 (공통 출력 단계·과열 방지 뒤) → 고친 (굽힘, 벌림)"""
        # 1) 속도 제한: 쥐는 쪽 CLOSE_SPEED · 펴는 쪽 OPEN_SPEED · 벌림 SIDE_SPEED (천천히 하는 때는 모두 START_SPEED)
        soft = now < self.soft_until
        if bend > prev_bend:
            bend = min(bend, prev_bend + (START_SPEED if soft else CLOSE_SPEED) * dt)
        else:
            bend = max(bend, prev_bend - (START_SPEED if soft else OPEN_SPEED) * dt)
        ds = (min(SIDE_SPEED, START_SPEED) if soft else SIDE_SPEED) * dt
        side = prev_side + min(max(side - prev_side, -ds), ds)

        # 2) 막히면 더 안 굽히기 (실제 각도가 있을 때만)
        self._update_pos(now)
        if now - self.pos_t > STALE_SEC:
            if self.read is not None and self.pos_t > -math.inf and not self.stale_warned:
                self.say(f"{self.name} 보호: 서보 {self.ids[0]}·{self.ids[1]} 실제 각도가 안 들어와요 — 들어올 때까지 속도 제한만")
                self.stale_warned = True
            for sid in self.ids:                        # 판단할 근거가 없으면 막힘을 풀고 처음부터 다시 잰다
                self.block_dir[sid], self.hold_dir[sid], self.over_since[sid] = 0, 0, None
            return bend, side
        self.stale_warned = False
        goal = dict(zip(self.ids, to_servo(bend, side, self.offset, self.ids)))
        for sid in self.ids:
            err = goal[sid] - self.pos[sid]              # + = 서보가 명령보다 덜 감 (그쪽으로 미는 중)
            d = self.block_dir[sid]
            if d:
                if d * err < RELEASE_DEG:                # 명령이 실제 각도 쪽으로 돌아옴 (손을 폄) → 풀림
                    self.block_dir[sid], self.over_since[sid] = 0, None
                    self.say(f"{self.name} 보호: 서보 {sid} 막힘 풀림")
                else:
                    lim = self.pos[sid] + d * BLOCK_DEG          # 미는 쪽으로는 실제 각도 + BLOCK_DEG 까지만 (명령이 그 안이면 명령 그대로)
                    if d * (goal[sid] - lim) > 0:
                        goal[sid] = lim
                continue
            if abs(err) > BLOCK_DEG:
                s = 1 if err > 0 else -1
                if self.over_since[sid] is None or self.over_since[sid][1] != s:
                    self.over_since[sid] = (now, s)
                if now - self.over_since[sid][0] >= BLOCK_SEC - 1e-9 and self._still(sid, now):
                    self.block_dir[sid] = s
                    self.blocks += 1
                    goal[sid] = self.pos[sid] + s * BLOCK_DEG
                    others = [o for o in self.ids if o != sid and not self.block_dir[o]] if HOLD_OTHER else []
                    self.say(f"{self.name} 보호: 서보 {sid} 막힘 (명령보다 {abs(err):.0f}° 덜 감, {BLOCK_SEC:.1f}초) → 더 안 굽힘"
                             + (f" · 서보 {'·'.join(map(str, others))}도 같이 막음" if others else "")
                             + f" · 손을 펴면 풀려요 · 막힘 {self.blocks}번째")
            else:
                self.over_since[sid] = None
        # 같이 막기: 안 막힌 서보도 막힌 서보와 같은 쪽(굽힘/펴기)으로는 '실제 각도 + BLOCK_DEG' 까지만 (멈추게 하진 않음)
        for o in self.ids:
            self.hold_dir[o] = 0
            if self.block_dir[o] or not HOLD_OTHER:
                continue
            for a in self.ids:
                if a != o and self.block_dir[a]:
                    d = self.block_dir[a] * self.close_dir[a] * self.close_dir[o]
                    self.hold_dir[o] = d
                    lim = self.pos[o] + d * BLOCK_DEG
                    if d * (goal[o] - lim) > 0:
                        goal[o] = lim
        # 3) 앞섬 묶기: 굽는 쪽으로는 실제 각도 + LEAD_MAX 까지만 (빠르게 쥘 때 서보가 힘을 다 써서 쾅 닿지 않게, 펴는 쪽은 그대로)
        capped = False
        for sid in self.ids:
            c = self.close_dir[sid]
            lim = self.pos[sid] + c * LEAD_MAX
            if c * (goal[sid] - lim) > 0:
                goal[sid] = lim
                capped = True
        self.capped += capped
        if not capped and not any(self.block_dir.values()):
            return bend, side
        b, s = from_servo(goal[self.ids[0]], goal[self.ids[1]], self.offset, self.ids)
        b = min(max(b, self.bend_range[0]), self.bend_range[1])
        s = min(max(s, -self.side_max), self.side_max)
        return b, s


class ThumbGuard(FingerGuard):
    """엄지(서보 7·8) 보호 — 11/27 처음 만든 이름 그대로 (check_finger_guard.py·부하 기록이 씀)"""

    def __init__(self, read=None, offset=None, bend_range=(-30.0, 65.0), side_max=20.0, say=print):
        super().__init__(THUMB_IDS, read, offset, bend_range, side_max, say, "엄지")


class SharedReader:
    """여러 손가락 보호가 같은 프레임에 부를 때 서보를 한 번만 읽게 (READ_EVERY 의 절반 안이면 지난 값)"""

    def __init__(self, read, every=READ_EVERY / 2, clock=time.monotonic):
        self.read, self.every, self.clock = read, every, clock      # clock = 시계 (시험에서는 가짜 시계)
        self.last, self.t = None, -math.inf

    def __call__(self):
        now = self.clock()
        if self.last is None or now - self.t >= self.every:
            self.last = self.read()                      # 실패하면 예외 그대로 → 각 손가락 보호가 실패로 셈
            self.t = now
        return self.last


# ── 엄지 부하 따로 기록 (11/27, 제어에는 안 씀) ──
LOAD_ADDR, LOAD_LEN = 60, 4   # SCS0009 (rustypot 1.11 registers()): present_load 60·61 · present_voltage 62 · present_temperature 63
LOAD_FAILS_OFF = 20           # 연속으로 이만큼 못 읽으면 부하 기록만 멈춤 (손 움직임·시범 기록은 계속)
TEMP_WARN = 50                # 엄지 서보 7·8 중 하나가 이 온도(°C)가 되면 '쉬었다 해요' 경고 (터미널·캠 화면). 학습·제어에는 안 씀
                              # 11/27 첫 정식 수집 16분: 24→42°C (분당 약 1°C, 끝으로 갈수록 느려짐)
                              # 서보 8개에 저장된 한도(max_temperature_limit) = 70°C (11/27 읽음) → 20°C 여유. 짐벌 PLA 도 고려
TEMP_CLEAR = TEMP_WARN - 3    # 경고 뒤 이 온도까지 내려가면 다시 경고할 수 있게


def decode_load(hi, lo):
    """present_load 2바이트(주소 60 = 큰 자리, 61 = 작은 자리) → −1000~+1000 (0.1% 단위). BIT10 = 방향 (Feetech 표)"""
    v = (hi << 8) | lo
    mag = v & 0x3FF
    return -mag if v & 0x400 else mag


def make_load_reader(dev):
    """서보 7·8 의 부하·전압·온도를 한 번에 읽는 함수 (원본 바이트를 읽어 여기서 풂). dev = rustypot 컨트롤러.
    되면 한 번에 읽기(sync), 아니면 하나씩 — make_reader 와 같은 방식"""
    sync = False
    try:
        sync = bool(dev.supports_sync_read())
    except Exception:
        sync = False
    ids = list(THUMB_IDS)

    def read():
        got = (dev.sync_read_raw_data(ids, LOAD_ADDR, LOAD_LEN) if sync
               else [dev.read_raw_data(sid, LOAD_ADDR, LOAD_LEN) for sid in ids])
        out = {}
        for sid, b in zip(ids, got):
            b = list(b)
            if len(b) < LOAD_LEN:
                raise IOError(f"서보 {sid} 응답 {len(b)}바이트")
            out[sid] = {"load": decode_load(b[0], b[1]), "volt": b[2] / 10.0, "temp": b[3], "raw": f"{b[0]:02x}{b[1]:02x}"}
        return out
    return read


def read_temp_limit(dev):
    """서보 7·8 에 저장된 최고 온도 한도(°C, EEPROM max_temperature_limit) — 읽기만. 못 읽으면 빈 dict"""
    out = {}
    for sid in THUMB_IDS:
        try:
            v = dev.read_register(sid, "max_temperature_limit")
            out[sid] = int(v[0] if isinstance(v, (list, tuple)) else v)
        except Exception:
            pass
    return out


class LoadLog:
    """엄지 서보 7·8 부하를 따로 csv 에 적는다. teleop 가 실물에 보낼 때마다 tick(...) (초당 약 15~20번).
    t = teleop_*.csv 의 t 와 같은 시계 · demo_t = demo_*.csv 의 t (시범 기록 중일 때) · goal = 이번에 보낸 서보 각도(°)
    pos = 실제 각도(°, 엄지 보호가 읽은 값 → 없으면 여기서 읽음) · load = −1000~+1000 (0.1%) · temp = °C · volt = V
    blocked = 엄지 보호가 막고 있는 쪽 (±1 = 그 서보가 막힘, ±2 = 다른 서보가 막혀서 같이 막음, 0 = 안 막음)
    raw = present_load 원본 2바이트 (16진수)"""
    HEADER = ["t", "rec", "demo_t", "episode", "object", "goal_7", "goal_8", "pos_7", "pos_8", "load_7", "load_8",
              "temp_7", "temp_8", "volt_7", "volt_8", "blocked_7", "blocked_8", "raw_7", "raw_8"]

    def __init__(self, path, read_load, read_pos=None, offset=None, say=print):
        self.path = Path(path)
        self.read_load, self.read_pos, self.offset, self.say = read_load, read_pos, dict(offset or {}), say
        self.f = open(self.path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.HEADER)
        self.rows, self.fails, self.streak, self.stopped = 0, 0, 0, False
        self.peak = {sid: 0 for sid in THUMB_IDS}
        self.ms_sum = 0.0
        self.last_flush = -math.inf
        self.temp, self.temp_max, self.hot = {}, 0, False   # 지금 온도 · 가장 높았던 온도 · 경고 중

    def tick(self, now, t, bend, side, guard=None, rec=False, demo=None):
        """now = time.monotonic() · t = now − (teleop 시작 시각) · bend·side = 이번에 보낸 엄지 굽힘·벌림"""
        if self.stopped:
            return
        t1 = time.perf_counter()
        try:
            ld = self.read_load()
        except Exception as e:                           # 못 읽어도 손·기록은 그대로
            self.fails += 1
            self.streak += 1
            if self.fails in (1, 10, 100):
                self.say(f"엄지 부하 기록: 서보 7·8 부하 읽기 실패 {self.fails}번 ({e})")
            if self.streak >= LOAD_FAILS_OFF:
                self.stopped = True
                self.say(f"엄지 부하 기록: {LOAD_FAILS_OFF}번 연달아 못 읽어서 부하 기록만 멈춰요 (손·시범 기록은 그대로)")
            return
        self.ms_sum += (time.perf_counter() - t1) * 1000.0
        self.streak = 0
        pos = {}
        if guard is not None and guard.read is not None and now - guard.pos_t <= STALE_SEC:
            pos = guard.pos                              # 엄지 보호가 방금 읽은 실제 각도 (같은 선을 두 번 안 읽게)
        elif self.read_pos is not None:
            try:
                pos = self.read_pos()
            except Exception:
                pos = {}
        goal = dict(zip(THUMB_IDS, to_servo(bend, side, self.offset)))
        ep = getattr(demo, "episode", 0) if demo is not None and getattr(demo, "in_episode", False) else 0
        obj = demo.meta["episodes"][str(ep)]["object"] if ep else 0
        demo_t0 = getattr(demo, "t0", None) if demo is not None else None
        bd = {s: guard.state(s) for s in THUMB_IDS} if guard is not None else {}
        ids = THUMB_IDS
        self.w.writerow([f"{t:.4f}", int(bool(rec)), f"{now - demo_t0:.4f}" if demo_t0 is not None else "", ep, obj]
                        + [f"{goal[s]:.2f}" for s in ids]
                        + [f"{pos[s]:.2f}" if s in pos else "" for s in ids]
                        + [ld[s]["load"] for s in ids] + [ld[s]["temp"] for s in ids] + [f"{ld[s]['volt']:.1f}" for s in ids]
                        + [bd.get(s, 0) for s in ids] + [ld[s]["raw"] for s in ids])
        self.rows += 1
        for s in ids:
            self.peak[s] = max(self.peak[s], abs(ld[s]["load"]))
        self.temp = {s: ld[s]["temp"] for s in ids}
        hot = max(self.temp.values())
        self.temp_max = max(self.temp_max, hot)
        if not self.hot and hot >= TEMP_WARN:            # 온도 경고 (11/27 제안: 학습엔 안 넣고 쉬라는 경고만)
            self.hot = True
            self.say(f"⚠️ 엄지 서보 {hot}°C (경고 {TEMP_WARN}°C) — 이번 잡기 끝나면 R(기록 끝) → Q 로 끄고 몇 분 식혀요")
        elif self.hot and hot <= TEMP_CLEAR:
            self.hot = False
            self.say(f"엄지 서보 {hot}°C 로 내려감 — 온도 경고 풀림")
        if now - self.last_flush >= 1.0:                 # 1초마다 파일에 씀 (갑자기 꺼져도 남게)
            self.f.flush()
            self.last_flush = now

    def summary(self):
        ok = self.rows
        return (f"{ok}줄 · 가장 큰 부하 서보 7 {self.peak[7] / 10:.0f}% · 서보 8 {self.peak[8] / 10:.0f}%"
                + (f" · 한 번 읽기 {self.ms_sum / ok:.1f} ms" if ok else "")
                + (f" · 최고 온도 {self.temp_max}°C" if ok else "")
                + (f" · 읽기 실패 {self.fails}번" if self.fails else "")
                + (" · 중간에 멈춤" if self.stopped else ""))

    def close(self):
        if not self.f.closed:
            self.f.close()
