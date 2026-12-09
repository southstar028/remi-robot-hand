"""정책 창 오른쪽 모니터 패널 (11/30) — 터미널 출력과 이번 실행의 물체별 진행을 로봇 눈 화면 옆에 붙인다.

policy_run.py 가 기본으로 켠다 (끄기: --no-monitor). 화면 표시만 하고 로봇 명령·모델 입력·기록 파일과는 상관없다.
패널은 내용이 바뀔 때만 다시 그린다 (한글 글자 그리기가 매 화면마다 돌지 않게).
"""
import sys
import threading
from collections import deque

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

PANEL_W = 560
FONT = r"C:\Windows\Fonts\malgun.ttf"
FONT_B = r"C:\Windows\Fonts\malgunbd.ttf"
MODEL_LABEL = {"ACT": "A454  ACT", "ACT_FSR": "B454  ACT + 힘센서",
               "Diffusion": "C454  디퓨전", "Diffusion_FSR": "D454  디퓨전 + 힘센서"}
BG, WHITE, GRAY, DIM, GREEN, AMBER = (24, 24, 24), (240, 240, 240), (170, 170, 170), (80, 80, 80), (120, 220, 140), (255, 210, 120)


class LogBuffer:
    """터미널에 찍힌 줄을 모아 둔다 (stdout·stderr 둘 다)"""

    def __init__(self, maxlen=300):
        self.lines = deque(maxlen=maxlen)
        self.lock = threading.Lock()

    def add(self, line):
        with self.lock:
            self.lines.append(line)

    def tail(self, n):
        with self.lock:
            return list(self.lines)[-n:]


class Tee:
    """원래 터미널에는 그대로 쓰고, 다 찬 줄만 LogBuffer 에도 넣는다"""

    def __init__(self, stream, buf):
        self.stream, self.buf, self.part = stream, buf, ""

    def write(self, s):
        try:
            self.stream.write(s)
        except Exception:
            pass
        self.part += s
        while "\n" in self.part:
            line, self.part = self.part.split("\n", 1)
            line = line.rstrip("\r")
            if line.strip():
                self.buf.add(line)
        return len(s)

    def flush(self):
        try:
            self.stream.flush()
        except Exception:
            pass

    def __getattr__(self, k):
        return getattr(self.stream, k)


def install_tee():
    buf = LogBuffer()
    sys.stdout = Tee(sys.stdout, buf)
    sys.stderr = Tee(sys.stderr, buf)
    return buf


def wrap(d, text, font, width):
    out, cur = [], ""
    for ch in text:
        if cur and d.textlength(cur + ch, font=font) > width:
            out.append(cur)
            cur = ch
        else:
            cur += ch
    out.append(cur)
    return out


class Panel:
    def __init__(self, name, objs, goals, height=720):
        """objs = [(번호, 이름)], goals = {번호: 이번 실행 목표 횟수}"""
        self.name, self.objs, self.goals, self.h = name, objs, goals, height
        self.f = ImageFont.truetype(FONT, 21)
        self.fs = ImageFont.truetype(FONT, 17)
        self.fb = ImageFont.truetype(FONT_B, 26)
        self.fm = ImageFont.truetype(FONT_B, 22)
        self.key, self.img = None, None

    def render(self, status, phase, obj, run_n, run_s, log_lines):
        key = (status, phase, obj, tuple(run_n.items()), tuple(run_s.items()), tuple(log_lines))
        if key == self.key:
            return self.img
        im = Image.new("RGB", (PANEL_W, self.h), BG)
        d = ImageDraw.Draw(im)
        x, y, w = 20, 14, PANEL_W - 40
        d.text((x, y), "REMI 혼자 쥐기 시험", font=self.fb, fill=WHITE)
        y += 38
        d.text((x, y), MODEL_LABEL.get(self.name, self.name), font=self.fm, fill=GREEN)
        y += 36
        for line in wrap(d, "지금: " + str(status), self.f, w)[:3]:
            d.text((x, y), line, font=self.f, fill=AMBER if phase in ("check", "run", "judge") else WHITE)
            y += 28
        y += 6
        d.line((x, y, x + w, y), fill=DIM)
        y += 10
        d.text((x, y), "이번 실행", font=self.fm, fill=GRAY)
        y += 34
        tn = ts = 0
        for k, ko in self.objs:
            n, s, g = run_n.get(k, 0), run_s.get(k, 0), self.goals.get(k, 10)
            tn, ts = tn + n, ts + s
            cur = k == obj
            col = GREEN if n >= g else (WHITE if cur else GRAY)
            d.text((x, y), ("▶ " if cur else "    ") + f"{k} {ko}", font=self.f, fill=col)
            d.text((x + 200, y), f"{n} / {g}", font=self.f, fill=col)
            d.text((x + 300, y), f"성공 {s}" + ("   다음 물체로" if cur and n >= g else ""), font=self.f, fill=col)
            y += 30
        d.text((x, y), f"합계 {tn}번, 성공 {ts}번", font=self.f, fill=WHITE)
        y += 36
        d.line((x, y, x + w, y), fill=DIM)
        y += 10
        d.text((x, y), "터미널", font=self.fm, fill=GRAY)
        y += 32
        lh = 23
        rows = []
        for line in log_lines:
            rows += wrap(d, line, self.fs, w)
        for line in rows[-max((self.h - y - 8) // lh, 1):]:
            d.text((x, y), line, font=self.fs, fill=GRAY)
            y += lh
        self.key, self.img = key, cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR)
        return self.img
