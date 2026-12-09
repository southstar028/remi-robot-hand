"""엄지 보호(finger_guard.py) 로봇 없이 확인 — python src/check_finger_guard.py
  1) 가짜 서보로 시험 6가지 (속도 제한 · 빈손에선 안 걸림 · 물체에 막히면 더 안 굽힘 · 손 펴면 풀림 · 읽기 실패 · 영점)
  2) 엄지 부하 따로 기록 (가짜 서보: 바이트 풀기 · 파일 열 · 읽기 실패)
  3) src/logs 에 11/25 기록이 있으면 그대로 다시 돌려 '그때 켜져 있었다면' 몇 번 걸렸을지 (기록은 안 고침)
     ⚠️ 3)은 기록된 각도를 그대로 쓰는 계산이라, 실제로 켰을 때(막아서 서보 각도가 달라짐)와는 다를 수 있음
"""
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import finger_guard as TG

OFFSET = {7: 0.0, 8: 8.0}            # servo_bus.py 엄지 영점 (11/20)
DT = 1 / 30                          # 손 추적 한 프레임 (약 30 프레임/초)
fails = []


def check(name, ok, detail=""):
    print(f"  {'OK ' if ok else 'XX '} {name}" + (f"  ({detail})" if detail else ""))
    if not ok:
        fails.append(name)


class FakeThumb:
    """가짜 엄지 서보 2개: 명령 쪽으로 초당 400°까지 따라감. wall = 이 굽힘(°)보다 더 못 굽음 (물체에 막힘)
    servo_wall = {서보: (각도, 쪽)} 그 서보만 그 각도에서 그쪽(+1/−1)으로 더 못 감 (11/27 텔레옵처럼 한 서보만 먼저 막힘)
    servo_slow = {서보: (각도, 쪽, 초당°)} 그 각도를 넘어 그쪽으로는 천천히만 감 (물체를 밀며 조금씩 움직임 → '멈춤'이 아니라 막힘으로 안 잡힘)"""

    def __init__(self, bend=-30.0, side=0.0, wall=None, servo_wall=None, servo_slow=None):
        self.pos = dict(zip(TG.THUMB_IDS, TG.to_servo(bend, side, OFFSET)))
        self.goal = dict(self.pos)
        self.wall = wall
        self.servo_wall = servo_wall or {}
        self.servo_slow = servo_slow or {}
        self.broken = False
        self.t = 0.0                                 # 가짜 시계 (run 을 여러 번 불러도 이어짐)

    def send(self, bend, side):
        self.goal = dict(zip(TG.THUMB_IDS, TG.to_servo(bend, side, OFFSET)))

    def move(self, dt):
        new = {}
        for sid in TG.THUMB_IDS:
            s, want = 400.0 * dt, self.goal[sid] - self.pos[sid]
            if sid in self.servo_slow:
                lim, d, v = self.servo_slow[sid]
                if d * want > 0 and d * (self.pos[sid] - lim) >= 0:
                    s = v * dt
            new[sid] = self.pos[sid] + max(-s, min(s, want))
        if self.wall is not None:
            b, sd = TG.from_servo(new[7], new[8], OFFSET)
            if b > self.wall:
                new = dict(zip(TG.THUMB_IDS, TG.to_servo(self.wall, sd, OFFSET)))
        for sid, (lim, d) in self.servo_wall.items():
            if d * (new[sid] - lim) > 0:
                new[sid] = lim
        self.pos = new

    def read(self):
        if self.broken:
            raise IOError("가짜 통신 오류")
        return dict(self.pos)


def run(guard, servo, wants, quiet=True):
    """wants = [(굽힘, 벌림)] 프레임마다 사람에게서 온 명령
    → 프레임마다 (보낸 굽힘, 보낸 벌림, 실제 굽힘, 막고 있는 서보, 서보 명령, 움직인 뒤 서보 실제, 보내기 전 서보 실제)"""
    sent_b, sent_s = TG.from_servo(servo.pos[7], servo.pos[8], OFFSET)
    out, t = [], servo.t
    for wb, ws in wants:
        t += DT
        # teleop 처럼: 공통 출력 단계(초당 400°)를 거친 다음 엄지 보호
        s400 = 400.0 * DT
        b = sent_b + max(-s400, min(s400, wb - sent_b))
        sd = sent_s + max(-s400, min(s400, ws - sent_s))
        sent_b, sent_s = guard.step(t, DT, sent_b, sent_s, b, sd)
        before = dict(servo.pos)
        servo.send(sent_b, sent_s)
        servo.move(DT)
        out.append((sent_b, sent_s, TG.from_servo(servo.pos[7], servo.pos[8], OFFSET)[0], list(guard.blocked),
                    dict(servo.goal), dict(servo.pos), before))
    servo.t = t
    return out


def synthetic():
    print("1) 가짜 서보 시험")
    quiet = lambda s: None

    # a. 속도 제한: 편 손(−30°) → 한 프레임에 65° 쥐기 명령
    g = TG.ThumbGuard(None, OFFSET, say=quiet)
    b, s = g.step(0.0, DT, -30.0, 0.0, 65.0, 20.0)
    check("쥐는 쪽 굽힘은 한 프레임에 초당 150°만큼만", abs(b - (-30.0 + 150.0 * DT)) < 1e-6, f"−30° → {b:.1f}°")
    check(f"벌림도 초당 {TG.SIDE_SPEED:.0f}°만큼만", abs(s - TG.SIDE_SPEED * DT) < 1e-6, f"0° → {s:.1f}°")
    b, s = g.step(0.0, DT, 65.0, 20.0, -30.0, 0.0)
    check(f"펴는 쪽 굽힘도 초당 {TG.OPEN_SPEED:.0f}°까지 (11/27~)", abs(b - (65.0 - TG.OPEN_SPEED * DT)) < 1e-6, f"65° → {b:.1f}°")
    g2 = TG.ThumbGuard(None, OFFSET, say=quiet)
    g2.soften(1.0)                                   # 켜고 처음·손이 다시 보일 때·O/F 뒤
    b1, s1 = g2.step(0.5, DT, -30.0, 0.0, 65.0, 20.0)
    b2, _ = g2.step(0.5, DT, 65.0, 0.0, -30.0, 0.0)
    b3, _ = g2.step(1.5, DT, -30.0, 0.0, 65.0, 0.0)
    check(f"천천히 하는 때는 굽힘·펴기·벌림 모두 초당 {TG.START_SPEED:.0f}°, 지나면 원래대로",
          abs(b1 - (-30.0 + TG.START_SPEED * DT)) < 1e-6 and abs(s1 - TG.START_SPEED * DT) < 1e-6
          and abs(b2 - (65.0 - TG.START_SPEED * DT)) < 1e-6 and abs(b3 - (-30.0 + TG.CLOSE_SPEED * DT)) < 1e-6,
          f"쥐기 {b1:.1f}° · 벌림 {s1:.1f}° · 펴기 {b2:.1f}° · 지난 뒤 {b3:.1f}°")
    out = run(TG.ThumbGuard(None, OFFSET, say=quiet), FakeThumb(), [(65.0, 0.0)] * 30)
    k = next(i for i, o in enumerate(out) if o[0] >= 65.0 - 1e-6)
    check("−30° → 65° 쥐기가 약 0.63초 (지금은 0.24초)", 0.55 <= (k + 1) * DT <= 0.7, f"{(k + 1) * DT:.2f}초")

    # b. 빈손: 쥐었다 폈다 3번, 막힘 없어야
    wants = ([(40.0, 15.0)] * 40 + [(-30.0, 0.0)] * 40) * 3
    fake = FakeThumb()
    g = TG.ThumbGuard(fake.read, OFFSET, say=quiet)
    out = run(g, fake, wants)
    check("빈손으로 쥐었다 폈다 3번: 막힘 0번", g.blocks == 0, f"막힘 {g.blocks}번")
    check("빈손: 명령한 굽힘까지 감", max(o[0] for o in out) >= 40.0 - 1e-6, f"최대 {max(o[0] for o in out):.1f}°")

    # c. 물체에 막힘: 엄지가 20°에서 더 못 굽는데 사람은 50°로 꽉 쥠 (2초)
    fake = FakeThumb(wall=20.0)
    g = TG.ThumbGuard(fake.read, OFFSET, say=quiet)
    out = run(g, fake, [(50.0, 0.0)] * 60)
    first = next((i for i, o in enumerate(out) if o[3]), None)
    stop = next(i for i, o in enumerate(out) if o[2] >= 20.0 - 1e-6)        # 엄지가 물체에 닿아 멈춘 프레임
    late = (first - stop) * DT if first is not None else math.inf
    check("엄지가 막혀 멈춘 뒤 0.35초 안에 막힘으로 봄", late <= 0.35,
          f"멈춘 뒤 {late:.2f}초 (그동안은 그대로 밈)" if first is not None else "안 걸림")
    err = max(abs(fake.goal[sid] - fake.pos[sid]) for sid in TG.THUMB_IDS)
    check(f"막힌 뒤 서보 명령 − 실제 차이가 {TG.BLOCK_DEG:.0f}° 이하 (안 막으면 30°)", err <= TG.BLOCK_DEG + 1e-6, f"{err:.1f}°")
    check("막힌 동안 보낸 굽힘이 50°까지 안 감", out[-1][0] < 30.0, f"마지막 {out[-1][0]:.1f}°")
    # d. 손을 펴면 풀리고 펴짐
    out2 = run(g, fake, [(-30.0, 0.0)] * 30)
    check("손을 펴면 막힘이 풀림", not g.blocked, f"막힌 서보 {g.blocked}")
    check("그리고 끝까지 펴짐 (−30°)", abs(out2[-1][0] + 30.0) < 1e-6, f"{out2[-1][0]:.1f}°")
    # 물체를 뺀 뒤 다시 쥐면 다시 끝까지 감
    fake.wall = None
    out3 = run(g, fake, [(50.0, 0.0)] * 40)
    check("물체를 빼고 다시 쥐면 50°까지 감", out3[-1][0] >= 50.0 - 1e-6, f"{out3[-1][0]:.1f}°, 막힘 누적 {g.blocks}번")

    # e. 읽기 실패: 멈추지 않고 속도 제한만
    fake = FakeThumb(wall=20.0)
    msgs = []
    g = TG.ThumbGuard(fake.read, OFFSET, say=msgs.append)
    fake.broken = True
    try:
        out = run(g, fake, [(50.0, 0.0)] * 40)
        crashed = False
    except Exception:
        crashed = True
    check("서보 읽기가 계속 실패해도 멈추지 않음", not crashed)
    check("그때는 막힘 판단 안 함 (속도 제한만)", g.blocks == 0 and any("실패" in m for m in msgs), f"알림 {len(msgs)}개")

    # g. 같이 막기 (11/27): 서보 7 만 물체에 먼저 막히고, 사람은 계속 쥐면서 엄지를 안쪽으로 모음 (11/27 텔레옵 37초처럼)
    # 서보 8 은 0° 를 넘어 굽는 쪽(−)으로는 초당 40° 로만 감 = 병을 밀며 조금씩 움직임 (실제: 0.4~0.7초 동안 부하 60~92%)
    wants = [(15.0 + i * 2.5, 15.0 - i * 1.5) for i in range(14)] + [(50.0, -5.0)] * 60

    def lead8(hold):
        """서보 7 이 막힌 뒤 서보 8 에 보낸 명령이 실제 각도보다 굽는 쪽으로 얼마나 앞섰나 (= 막히면 그만큼 밂)"""
        TG.HOLD_OTHER = hold
        try:
            fk = FakeThumb(servo_wall={7: (20.0, +1)}, servo_slow={8: (0.0, -1, 40.0)})
            gg = TG.ThumbGuard(fk.read, OFFSET, say=quiet)
            o_ = run(gg, fk, wants)
        finally:
            TG.HOLD_OTHER = True
        k = next((i for i, o in enumerate(o_) if 7 in o[3]), None)
        if k is None:
            return math.inf, fk, gg, o_, k
        lead = max(TG.CLOSE_DIR[8] * (o[4][8] - o[6][8]) for o in o_[k + 1:])
        return lead, fk, gg, o_, k
    off8, _, _, _, _ = lead8(False)
    push8, fake, g, out, k = lead8(True)
    check("서보 7 만 막혀도 서보 8 이 굽는 쪽으로 6° 넘게 안 앞섬", push8 <= TG.BLOCK_DEG + 1e-6,
          f"서보 7 막힌 뒤 서보 8 명령−실제 최대 {push8:.1f}° (같이 안 막으면 {off8:.1f}°)")
    moved = TG.CLOSE_DIR[8] * (out[-1][5][8] - out[k][5][8]) if k is not None else 0.0
    check("같이 막아도 서보 8 은 멈추지 않고 6° 안쪽으로 앞선 채 계속 감", moved >= 10.0,
          f"서보 7 막힌 뒤 서보 8 이 굽는 쪽으로 {moved:.0f}° 더 감")
    out2 = run(g, fake, [(-30.0, 0.0)] * 30)
    check("손을 펴면 둘 다 풀림", not g.blocked and abs(out2[-1][0] + 30.0) < 1e-6, f"막힌 서보 {g.blocked} · {out2[-1][0]:.1f}°")

    # h. 그립을 고치다 잠깐 막힘: 막힌 채로 물체가 비키면 손을 안 펴도 명령까지 가고 저절로 풀림
    fake = FakeThumb(wall=20.0)
    g = TG.ThumbGuard(fake.read, OFFSET, say=quiet)
    run(g, fake, [(50.0, 0.0)] * 30)
    was = list(g.blocked)
    fake.wall = None
    out = run(g, fake, [(50.0, 0.0)] * 40)
    push = max(max(abs(o[4][sid] - o[6][sid]) for sid in TG.THUMB_IDS) for o in out)
    check("잠깐 막힌 뒤 물체가 비키면 손 안 펴도 50°까지 가고 풀림",
          was and not g.blocked and out[-1][0] >= 50.0 - 1e-6 and out[-1][2] >= 50.0 - 1e-6,
          f"막혔던 서보 {was} → 지금 {g.blocked} · 보낸 {out[-1][0]:.1f}° · 실제 {out[-1][2]:.1f}°")
    check("따라가는 동안에도 서보 명령−실제 6° 이하 (세게 안 밂)", push <= TG.BLOCK_DEG + 1e-6, f"최대 {push:.1f}°")

    # i. 앞섬 묶기 (11/27): 서보가 느리게 따라와도 굽는 쪽으로는 명령이 실제보다 LEAD_MAX 넘게 안 앞섬, 펴는 쪽은 안 묶음
    fake = FakeThumb(servo_slow={7: (-200.0, +1, 50.0), 8: (200.0, -1, 50.0)})     # 굽는 쪽으로 초당 50°만 (느린 서보)
    g = TG.ThumbGuard(fake.read, OFFSET, say=quiet)
    out = run(g, fake, [(65.0, 0.0)] * 60)
    lead = max(max(TG.CLOSE_DIR[sid] * (o[4][sid] - o[6][sid]) for sid in TG.THUMB_IDS) for o in out)
    check(f"느린 서보: 굽는 쪽 명령이 실제보다 {TG.LEAD_MAX:.0f}° 넘게 안 앞섬 (그래도 끝까지 감)",
          lead <= TG.LEAD_MAX + 1e-6 and out[-1][2] >= 60.0 and g.blocks == 0,
          f"최대 {lead:.1f}° · 실제 굽힘 {out[-1][2]:.0f}° · 막힘 {g.blocks}번")
    b, _ = g.step(fake.t + DT, DT, 65.0, 0.0, -30.0, 0.0)            # 다 쥔 상태에서 한 번에 펴기 명령
    check("펴는 쪽은 앞섬을 안 묶음 (펴는 속도 제한만)", abs(b - (65.0 - TG.OPEN_SPEED * DT)) < 1e-6, f"65° → {b:.1f}°")

    # f. 영점: 굽힘·벌림 ↔ 서보 각도 (retarget_angle.servo_deg 와 같은 식)
    a1, a2 = TG.to_servo(25.0, -7.0, OFFSET)
    check("영점 7:0 · 8:8 반영", (a1, a2) == (18.0, -24.0), f"굽힘 25° 벌림 −7° → 서보 7 {a1:+.0f}° · 서보 8 {a2:+.0f}°")
    b, s = TG.from_servo(a1, a2, OFFSET)
    check("거꾸로 계산", abs(b - 25.0) < 1e-9 and abs(s + 7.0) < 1e-9)
    try:
        import retarget_angle as A                       # 실제로 서보에 보내는 식과 같은지 (opencv·mediapipe 필요)
        same = A.servo_deg("Thumb", 25.0, -7.0, OFFSET) == (a1, a2) and A.FINGERS_IDS["Thumb"] == TG.THUMB_IDS
        check("retarget_angle.servo_deg 와 같은 식 · 엄지 = 서보 7·8", same)
    except ImportError as e:
        print(f"  --  retarget_angle 비교 건너뜀 ({e})")


class FakeCtl:
    """가짜 rustypot 컨트롤러 (엄지 서보 7·8): 부하 원본 바이트 읽기만. sync = 한 번에 읽기 되는지"""

    def __init__(self, sync, load=None):
        self.sync, self.broken = sync, False
        self.load = load or {7: 0, 8: 0}             # −1000~+1000
        self.temp = {7: 38, 8: 39}                   # °C

    def supports_sync_read(self):
        return self.sync

    def _bytes(self, sid):
        v = abs(self.load[sid]) | (0x400 if self.load[sid] < 0 else 0)
        return [v >> 8, v & 0xFF, 74, self.temp[sid]]   # 부하 2바이트(큰 자리 먼저) · 7.4 V · 온도

    def read_raw_data(self, sid, addr, length):
        if self.broken:
            raise IOError("가짜 통신 오류")
        assert (addr, length) == (TG.LOAD_ADDR, TG.LOAD_LEN)
        return self._bytes(sid)

    def sync_read_raw_data(self, ids, addr, length):
        if not self.sync:
            raise RuntimeError("이 서보는 한 번에 읽기 안 됨")
        return [self.read_raw_data(sid, addr, length) for sid in ids]


def load_log():
    print("\n2) 엄지 부하 따로 기록 (가짜 서보)")
    import tempfile
    check("부하 풀기: 0x01F4 = +500 · 0x05F4 = −500 (BIT10 = 방향)",
          TG.decode_load(0x01, 0xF4) == 500 and TG.decode_load(0x05, 0xF4) == -500 and TG.decode_load(0x03, 0xE8) == 1000)
    with tempfile.TemporaryDirectory() as d:
        for sync in (True, False):
            ctl = FakeCtl(sync, {7: 420, 8: -137})
            fake = FakeThumb(wall=20.0)
            g = TG.ThumbGuard(fake.read, OFFSET, say=lambda s: None)
            run(g, fake, [(50.0, 0.0)] * 30)          # 막힌 상태로 만들어 두고
            path = Path(d) / f"thumb_load_{int(sync)}.csv"
            lg = TG.LoadLog(path, TG.make_load_reader(ctl), fake.read, OFFSET, say=lambda s: None)
            demo = type("Demo", (), {"episode": 3, "in_episode": True, "t0": 1.0,
                                     "meta": {"episodes": {"3": {"object": 2}}}})()
            g.step(1.0, DT, 20.0, 0.0, 50.0, 0.0)
            lg.tick(g.pos_t, 5.0, 20.0, 0.0, g, rec=True, demo=demo)
            lg.tick(g.pos_t + 0.05, 5.05, 20.0, 0.0, None, rec=False, demo=None)   # 엄지 보호 끔 → 여기서 각도 읽음
            lg.close()
            rows = list(csv.DictReader(open(path, encoding="utf-8")))
            r = rows[0]
            check(f"{'한 번에' if sync else '하나씩'} 읽기: 헤더·부하·온도·전압·원본 바이트",
                  list(rows[0].keys()) == TG.LoadLog.HEADER and (r["load_7"], r["load_8"]) == ("420", "-137")
                  and (r["temp_7"], r["volt_8"], r["raw_8"]) == ("38", "7.4", "0489"), str(dict(r)))
            check(f"{'한 번에' if sync else '하나씩'} 읽기: 시범 기록 번호·물체·막힘 표시·각도",
                  (r["rec"], r["episode"], r["object"], r["blocked_7"]) == ("1", "3", "2", str(g.state(7)))
                  and g.block_dir[7] != 0 and r["pos_7"] != "" and rows[1]["pos_7"] != "" and rows[1]["episode"] == "0",
                  f"막힘 {g.block_dir} · 줄 {len(rows)}")
        # 읽기가 계속 실패: 손·기록은 계속, 20번 연달아면 부하 기록만 멈춤
        ctl = FakeCtl(True)
        ctl.broken = True
        msgs = []
        lg = TG.LoadLog(Path(d) / "thumb_load_fail.csv", TG.make_load_reader(ctl), None, OFFSET, say=msgs.append)
        try:
            for i in range(30):
                lg.tick(i * 0.05, i * 0.05, 0.0, 0.0)
            crashed = False
        except Exception:
            crashed = True
        lg.close()
        check("부하 읽기가 계속 실패해도 멈추지 않고, 20번 연달아면 부하 기록만 멈춤",
              not crashed and lg.stopped and lg.fails == TG.LOAD_FAILS_OFF and lg.rows == 0, f"알림 {len(msgs)}개 · {lg.summary()}")
        # 온도 경고: 기준 넘으면 한 번 알림, 3°C 내려가면 풀림, 다시 넘으면 또 알림 (기록 파일 열은 그대로)
        ctl = FakeCtl(True)
        msgs = []
        lg = TG.LoadLog(Path(d) / "thumb_load_temp.csv", TG.make_load_reader(ctl), None, OFFSET, say=msgs.append)
        seq = [40, TG.TEMP_WARN - 1, TG.TEMP_WARN, TG.TEMP_WARN + 2, TG.TEMP_WARN + 1, TG.TEMP_CLEAR, 45, TG.TEMP_WARN]
        hot = []
        for i, tc in enumerate(seq):
            ctl.temp = {7: tc, 8: tc - 2}
            lg.tick(i * 0.05, i * 0.05, 0.0, 0.0)
            hot.append(lg.hot)
        lg.close()
        warn = [m for m in msgs if "°C" in m and "경고" in m and "풀림" not in m]
        check(f"엄지 온도 {TG.TEMP_WARN}°C 넘으면 쉬라는 경고 (한 번만) · {TG.TEMP_CLEAR}°C 로 내려가면 풀림",
              hot == [False, False, True, True, True, False, False, True] and len(warn) == 2 and lg.temp_max == TG.TEMP_WARN + 2,
              f"경고 {len(warn)}번 · 상태 {hot} · 최고 {lg.temp_max}°C")


def all_fingers():
    print("\n2b) 손가락 4개 보호 (11/27 검지 짐벌도 부러짐 → 검지·중지·약지도 같은 보호)")
    off = {1: -7.0, 2: 5.0, 3: 0.0, 4: 0.0, 5: 0.0, 6: 7.0, 7: 0.0, 8: 8.0}     # servo_bus.py 영점
    ids_of = {"Index": (1, 2), "Middle": (3, 4), "Ring": (5, 6), "Thumb": (7, 8)}
    pos = {sid: 0.0 for sid in off}
    goal = dict(pos)
    reads = {"n": 0}

    def read_all():
        reads["n"] += 1
        return dict(pos)
    clock = {"t": 0.0}
    shared = TG.SharedReader(read_all, clock=lambda: clock["t"])
    quiet = lambda s: None
    g = {f: TG.FingerGuard(ids, shared, off, bend_range=(-30.0, 85.0 if f != "Thumb" else 65.0), side_max=20.0,
                           say=quiet, name=TG.FINGER_KO[f]) for f, ids in ids_of.items()}
    sent = {f: (-30.0, 0.0) for f in g}
    for f, (a, b) in ids_of.items():                       # 편 손에서 시작
        pos[a], pos[b] = TG.to_servo(-30.0, 0.0, off, (a, b))
    wall = {"Index": 20.0}                                 # 검지만 물체에 막힘 (굽힘 20°)
    t, n0 = 0.0, 0
    lead = 0.0
    for k in range(90):                                    # 3초 동안 다 쥐기 (85°)
        t += DT
        clock["t"] = t
        n0 = reads["n"]
        for f in g:
            b, sd = sent[f]
            b400 = b + max(-400 * DT, min(400 * DT, 85.0 - b))
            sent[f] = g[f].step(t, DT, b, sd, b400, 0.0)
        if k == 10:
            one_read = reads["n"] - n0                     # 한 프레임에 서보 읽기 몇 번
        for f, (a, b) in ids_of.items():                   # 가짜 서보: 초당 400°까지 따라감, 검지는 20°에서 막힘
            ga, gb = TG.to_servo(*sent[f], off, (a, b))
            if f == "Index":
                lead = max(lead, max(abs(ga - pos[a]), abs(gb - pos[b])) if g[f].block_dir[a] or g[f].block_dir[b] else 0.0)
            for sid, gv in ((a, ga), (b, gb)):
                pos[sid] += max(-400 * DT, min(400 * DT, gv - pos[sid]))
            if f in wall:
                bb, ss = TG.from_servo(pos[a], pos[b], off, (a, b))
                if bb > wall[f]:
                    pos[a], pos[b] = TG.to_servo(wall[f], ss, off, (a, b))
    check("검지가 물체에 막히면 검지만 막힘 (중지·약지·엄지는 빈손이라 안 막힘)",
          g["Index"].blocks > 0 and all(g[f].blocks == 0 for f in ("Middle", "Ring", "Thumb")),
          " · ".join(f"{TG.FINGER_KO[f]} {g[f].blocks}번" for f in g))
    check("막힌 검지는 명령이 실제 각도보다 6° 넘게 안 앞섬", lead <= TG.BLOCK_DEG + 1e-6, f"최대 {lead:.1f}°")
    check("중지·약지는 끝까지 쥠 (85°), 쥐는 속도는 초당 150°", all(abs(sent[f][0] - 85.0) < 1e-6 for f in ("Middle", "Ring")),
          f"중지 {sent['Middle'][0]:.0f}° · 약지 {sent['Ring'][0]:.0f}°")
    check("서보 8개는 한 프레임에 한 번만 읽음 (손가락 4개가 나눠 씀)", one_read <= 1, f"{one_read}번")
    for k in range(40):                                    # 손 펴기
        t += DT
        clock["t"] = t
        for f in g:
            b, sd = sent[f]
            sent[f] = g[f].step(t, DT, b, sd, max(-30.0, b - 400 * DT), 0.0)
        for f, (a, b) in ids_of.items():
            ga, gb = TG.to_servo(*sent[f], off, (a, b))
            pos[a] += max(-400 * DT, min(400 * DT, ga - pos[a]))
            pos[b] += max(-400 * DT, min(400 * DT, gb - pos[b]))
    check("손을 펴면 검지 막힘도 풀림", not g["Index"].blocked and abs(sent["Index"][0] + 30.0) < 1e-6, f"{sent['Index'][0]:.0f}°")


def replay(stem):
    """기록된 보낸 각도(goal_7·8)와 실제 각도(pos_7·8)로 막힘 판단만 다시 계산 (초당 10번 기록)"""
    rows = list(csv.DictReader(open(f"{stem}.csv", encoding="utf-8")))
    meta = json.loads(Path(f"{stem}.json").read_text(encoding="utf-8"))
    off = {7: 0.0, 8: 8.0}
    cur = {"pos": None}
    g = TG.ThumbGuard(lambda: cur["pos"], off, say=lambda s: None)
    hits, cut = {}, {}
    for r in rows:
        try:
            t = float(r["t"])
            g7, g8, p7, p8 = (float(r[k]) for k in ("goal_7", "goal_8", "pos_7", "pos_8"))
        except ValueError:
            continue
        if any(math.isnan(v) for v in (g7, g8, p7, p8)):
            continue
        cur["pos"] = {7: p7, 8: p8}
        g.next_read = -math.inf                      # 기록 한 줄 = 한 번 읽기
        b, s = TG.from_servo(g7, g8, off)
        before = g.blocks
        nb, ns = g.step(t, 0.1, b, s, b, s)         # 속도 제한은 빼고 (prev = 지금 값) 막힘만
        ep = int(r["episode"])
        if g.blocks > before:
            hits[ep] = hits.get(ep, 0) + 1
        if g.blocked:
            cut[ep] = max(cut.get(ep, 0.0), b - nb)
    eps = meta["episodes"]
    print(f"\n3) {Path(stem).name}: 잡기 {len(eps)}번 중 막힘이 걸렸을 잡기 {len([e for e in hits if e > 0])}번 "
          f"(잡기 밖 {hits.get(0, 0)}번)")
    for e in sorted(k for k in hits if k > 0):
        info = eps.get(str(e), {})
        print(f"   잡기 {e:2d} {info.get('name', '?'):7s} 막힘 {hits[e]}번 · 덜 굽힌 만큼 최대 {cut.get(e, 0):.1f}°"
              f" · 결과 {'Y' if info.get('success') else 'N' if info.get('success') is False else '-'}")


def replay_speed(path):
    """손 추적 기록(초당 약 30번)의 엄지 보낸 굽힘에 속도 제한만 걸어 보기"""
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    prev_t, prev = None, None
    changed, worst, n = 0, 0.0, 0
    for r in rows:
        t, b = float(r["t"]), float(r["Thumb_sent_deg"])
        if prev is None:
            prev_t, prev = t, b
            continue
        dt = min(max(t - prev_t, 1e-3), 0.2)
        lim = b if b <= prev else min(b, prev + TG.CLOSE_SPEED * dt)
        changed += lim != b
        worst = max(worst, b - lim)
        n += 1
        prev_t, prev = t, lim
    print(f"   {Path(path).name}: 엄지 굽힘 명령 {n}프레임 중 속도 제한에 걸린 프레임 {100 * changed / max(n, 1):.1f}% · "
          f"가장 많이 늦춘 순간 {worst:.0f}°")


if __name__ == "__main__":
    synthetic()
    load_log()
    all_fingers()
    logs = Path(__file__).resolve().parent / "logs"
    for stem in ("demo_1125_165646", "demo_1125_180114"):
        if (logs / f"{stem}.csv").exists():
            replay(str(logs / stem))
    for name in ("teleop_1125_165646.csv", "teleop_1125_180114.csv"):
        if (logs / name).exists():
            replay_speed(str(logs / name))
    print("\n" + ("모두 통과" if not fails else f"실패 {len(fails)}개: {fails}"))
    sys.exit(1 if fails else 0)
