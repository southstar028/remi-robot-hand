"""compare_replay_robot.py 로 찍은 A안·B안·C안 영상을 같은 순간끼리 맞춰 한 화면에 나란히 (+ 왼쪽에 사람 손 21점) → 발표용 mp4 (H.264)

  py -3.12 src/compare_video_real.py src/logs/replay_<기록 이름>
  py -3.12 src/compare_video_real.py <폴더> --out abc_same_input.mp4
맞추는 법: 각 영상의 json 에 "재생이 시작된 장면 번호(play_start_frame)"가 있다 → 거기부터 같은 길이만큼 잘라 나란히.
  세 영상 모두 같은 기록·같은 구간을 같은 시계로 다시 튼 것이라, 장면 i 는 세 영상 모두 기록의 같은 순간이다.
  (로봇 카메라 지연은 세 번 모두 같다고 봄. 손 그림은 기록 그대로라 로봇보다 그 지연만큼 앞서 보일 수 있음)
결과: <폴더>/abc_side_by_side.mp4 + abc_poster.png (가운데 장면, 슬라이드 미리보기용)
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from compare_replay_robot import load_log  # noqa: E402

CONN = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
        (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20)]   # MediaPipe 손 연결
TIPS = (4, 8, 12, 16, 20)
INK, GREEN, GREY = (0, 0, 0), (31, 122, 77), (120, 120, 120)   # 밤티: 검정 + 녹색 하나 (RGB)
LABEL = {"A": ("A안", "굽힘 비율 그대로"), "B": ("B안", "손끝 위치 + 엄지·검지 집기"), "C": ("C안", "제작사 공식 방식")}
FONT = r"C:\Windows\Fonts\malgun.ttf"
FONT_B = r"C:\Windows\Fonts\malgunbd.ttf"


def font(px, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT, px)


def header(widths, labels, height=110):
    """칸마다 굵은 제목 + 작은 설명 (B안 제목만 녹색 = 우리가 고른 방식)"""
    W = sum(widths)
    img = Image.new("RGB", (W, height), "white")
    d = ImageDraw.Draw(img)
    x = 0
    for w, (title, sub, color) in zip(widths, labels):
        d.text((x + 18, 14), title, font=font(40, True), fill=color)
        d.text((x + 18, 66), sub, font=font(24), fill=INK)
        x += w
    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def footer(W, text, height=56):
    img = Image.new("RGB", (W, height), "white")
    ImageDraw.Draw(img).text((18, 13), text, font=font(24), fill=GREY)
    return cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def hand_panel(pts, w, h, box, ok):
    """화면 좌표 21점 (원래 카메라 기준) → 거울로 뒤집어 (사람이 본 대로) 흰 칸에 그리기. box = 구간 전체 손 범위 (x0, y0, x1, y1)"""
    img = np.full((h, w, 3), 255, np.uint8)
    if not ok:
        cv2.putText(img, "hand lost", (20, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (150, 150, 150), 2, cv2.LINE_AA)
        return img
    x0, y0, x1, y1 = box
    s = min((w - 60) / max(x1 - x0, 1e-6), (h - 60) / max(y1 - y0, 1e-6))
    ox, oy = (w - s * (x1 - x0)) / 2, (h - s * (y1 - y0)) / 2
    P = [(int(ox + s * (x - x0)), int(oy + s * (y - y0))) for x, y in pts]
    for a, b in CONN:
        cv2.line(img, P[a], P[b], (40, 40, 40), 4, cv2.LINE_AA)
    for i, p in enumerate(P):
        cv2.circle(img, p, 9 if i in TIPS else 6, (77, 122, 31) if i in (4, 8) else (40, 40, 40), -1, cv2.LINE_AA)
    return img


def fit(img, w, h):
    """비율 유지해 (w, h) 흰 칸 가운데에"""
    out = np.full((h, w, 3), 255, np.uint8)
    if img is None:
        return out
    s = min(w / img.shape[1], h / img.shape[0])
    r = cv2.resize(img, (max(1, int(img.shape[1] * s)), max(1, int(img.shape[0] * s))), interpolation=cv2.INTER_AREA)
    y, x = (h - r.shape[0]) // 2, (w - r.shape[1]) // 2
    out[y:y + r.shape[0], x:x + r.shape[1]] = r
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("folder", help="compare_replay_robot.py 결과 폴더 (A.mp4·A.json, B…, C…)")
    ap.add_argument("--modes", default="A,B,C")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-hand", action="store_true", help="사람 손 칸 빼기")
    ap.add_argument("--no-mirror", action="store_true", help="사람 손을 거울로 뒤집지 않고 웹캠 원래 방향대로 (11/30: 좌우 반대로)")
    ap.add_argument("--lead", type=float, default=0.5, help="재생 앞뒤로 붙일 초")
    ap.add_argument("--panel-h", type=int, default=900, help="칸 높이(픽셀)")
    ap.add_argument("--cam-aspect", type=float, default=4 / 3, help="원격조작 웹캠 가로/세로 (기본 640x480 = 4/3)")
    ap.add_argument("--note", default="같은 원격조작 기록 하나를 A, B, C안으로 차례로 REMI에 다시 보냄 · 세 방식 모두 같은 안전 단계")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    folder = Path(a.folder)
    modes = [m.strip().upper() for m in a.modes.split(",")]
    metas = {}
    for m in modes:
        js = folder / f"{m}.json"
        if not js.exists():
            sys.exit(f"{js.name} 가 없어요 → compare_replay_robot.py --mode {m} 먼저")
        metas[m] = json.loads(js.read_text(encoding="utf-8"))
        if metas[m]["play_start_frame"] is None:
            sys.exit(f"{m}: 재생 전에 끝난 녹화예요 → 다시 찍기")
    base = metas[modes[0]]
    for m in modes[1:]:
        if (metas[m]["log"], round(metas[m]["start"], 2), round(metas[m]["end"], 2)) != \
                (base["log"], round(base["start"], 2), round(base["end"], 2)):
            sys.exit(f"{modes[0]}·{m} 의 기록이나 구간이 달라요 → 같은 --start --end 로 다시 찍기")
    fps, T = base["fps"], base["duration"]
    lead = int(round(a.lead * fps))
    n_play = int(round(T * fps))
    N = n_play + 2 * lead

    # 칸 크기: 첫 영상 비율로 (세로 Camo 면 좁고 높은 칸)
    sw, sh = base["size"]
    PH = a.panel_h
    PW = int(min(PH, round(PH * sw / sh)))
    caps, first_idx = {}, {}
    for m in modes:
        caps[m] = cv2.VideoCapture(str(folder / f"{m}.mp4"))
        first_idx[m] = int(round(metas[m]["play_start_frame"])) - lead     # 음수면 앞을 흰 장면으로
        skip = max(0, first_idx[m])
        for _ in range(skip):
            caps[m].read()

    # 손 (기록 그대로)
    show_hand = not a.no_hand
    if show_hand:
        L = load_log(base["log"])
        t_rel = L["t"] - L["t"][0]
        sel = (t_rel >= base["start"] - 0.5) & (t_rel <= base["end"] + 0.5)
        xy = L["norm"][:, :, :2].copy()
        xy[:, :, 0] = (xy[:, :, 0] if a.no_mirror else 1.0 - xy[:, :, 0]) * a.cam_aspect   # 거울(기본) + 웹캠 가로세로 비율
        box = (np.nanmin(xy[sel, :, 0]), np.nanmin(xy[sel, :, 1]), np.nanmax(xy[sel, :, 0]), np.nanmax(xy[sel, :, 1]))

    widths = ([PW] if show_hand else []) + [PW] * len(modes)
    labels = ([("사람 손", "원격조작 기록 (웹캠 21점)", INK)] if show_hand else []) + \
             [(LABEL[m][0], LABEL[m][1], GREEN if m == "B" else INK) for m in modes]
    head = header(widths, labels)
    foot = footer(sum(widths), a.note)
    W, H = sum(widths), head.shape[0] + PH + foot.shape[0]
    W -= W % 2
    H -= H % 2
    out = Path(a.out) if a.out else folder / "abc_side_by_side.mp4"
    tmp = out.with_name(out.stem + "_tmp.mp4")
    vw = cv2.VideoWriter(str(tmp), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    last = {m: None for m in modes}
    poster = None
    for i in range(N):
        cols = []
        if show_hand:
            tau = min(max((i - lead) / fps, 0.0), T)
            tq = base["start"] + tau
            j = int(np.argmin(np.abs(t_rel - tq)))
            ok = abs(t_rel[j] - tq) < 0.3 and not np.any(np.isnan(xy[j]))
            cols.append(hand_panel(xy[j], PW, PH, box, ok))
        for m in modes:
            if first_idx[m] + i >= 0:
                got, img = caps[m].read()
                if got:
                    last[m] = img
            cols.append(fit(last[m], PW, PH))
        frame = np.vstack([head, np.hstack(cols), foot])[:H, :W]
        sec = max(0.0, (i - lead) / fps)
        cv2.putText(frame, f"{int(sec // 60)}:{sec % 60:04.1f}", (W - 130, H - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (120, 120, 120), 2, cv2.LINE_AA)
        for k in range(1, len(widths)):                                       # 칸 사이 가는 선
            x = sum(widths[:k])
            cv2.line(frame, (x, head.shape[0]), (x, head.shape[0] + PH), (210, 210, 210), 1)
        vw.write(frame)
        if i == lead + n_play // 2:
            poster = frame.copy()
    vw.release()
    for c in caps.values():
        c.release()

    ff = shutil.which("ffmpeg")
    if ff:
        subprocess.run([ff, "-v", "error", "-y", "-i", str(tmp), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                        "-movflags", "+faststart", str(out)], check=True)
        tmp.unlink()
    else:
        tmp.replace(out)
        print("⚠️ ffmpeg 가 없어 mp4v 그대로 저장 (파워포인트에서 안 열리면 ffmpeg 로 H.264 변환)")
    if poster is not None:
        cv2.imwrite(str(out.with_name("abc_poster.png")), poster)
    print(f"→ {out} ({W}x{H}, {N / fps:.1f}초) · 미리보기 {out.with_name('abc_poster.png').name}")
    for m in modes:
        if metas[m]["heat_events"]:
            print(f"⚠️ {m}: 과열 방지로 손가락을 편 적 있음 {metas[m]['heat_events']} → 기록과 달라진 구간이 있어요")
        if metas[m]["lost_frames"]:
            print(f"⚠️ {m}: 로봇 카메라 끊김 {metas[m]['lost_frames']}장")


if __name__ == "__main__":
    main()
