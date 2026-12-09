"""리타게팅 A안 vs B안 vs C안(제작사 공식 방식) 비교 — teleop.py 기록(R 키)으로 경과보고서 2 · 7장 표 숫자와 그래프를 만든다

  python src/compare_retargeting.py                       가장 최근 기록 (src/logs/teleop_*.csv)
  python src/compare_retargeting.py logs/teleop_1113_153000.csv [다른 기록 …]   여러 개면 합쳐서
  python src/compare_retargeting.py --no-official         C안 빼고 (빠름)

결과: 화면 출력 + 기록 파일 옆에 compare_<기록이름>.csv (표) + compare_<기록이름>.png (집기 간격 그래프)

세 방식 — 같은 손동작(같은 인식 결과)으로 계산한 값이라 공정한 비교다:
  A안 = 굽힘 비율 (retarget_angle.py)        ┐ 기록할 때 같은 프레임에서 둘 다 계산 (로봇에는 둘 중 하나만 보냄 = mode 열)
  B안 = 손끝 위치 + 집기 간격 (teleop.py) ┘
  C안 = 제작사 공식 웹캠 데모 방식 (retarget_pollen_ik.py: 손끝 벡터 × 1.5 + 고정 위치 → mink IK)
        이 기록의 인식 결과를 같은 시간 간격(원본처럼 2 ms마다 IK 한 걸음)으로 다시 돌려 계산한다.
        pip install mink quadprog 필요 · 11/13 이후 기록(화면 좌표 nlm 열이 있는 기록)만 됨
비교 항목:
  손끝 오차 (검지·중지·약지) — 그 각도에서 로봇 손끝이 B안 목표 위치에서 떨어진 거리(mm). 모델 계산값.
      B안 목표가 기준이라 B가 유리한 게 당연하다 → 아래 항목과 같이 본다. C안은 자기 목표(× 1.5 + 고정 위치)로
      가므로 C안 숫자는 "사람 손 크기에 맞춘 위치와 얼마나 다른가"로만 읽는다.
      집는 중엔 B안이 엄지와 만나려고 검지 위치를 양보하므로 검지는 "집기 아닐 때만" 줄을 따로 본다
  집기 — 집기 손 모양(중지·약지는 펴 있음)에서 사람 엄지-검지가 25 mm 이하(손끝끼리)·35 mm 이하(지문 쪽 포함)일 때 로봇 엄지-검지 손끝 점 간격. 세 방식 같은 기준.
      "닿음" = 20 mm 이하 (손끝 점이 껍데기 안쪽이라 15 mm ≈ 살짝 닿음). 실제로 닿았는지는 영상으로 확인
  떨림 — 굽힘 각도에서 앞뒤 5프레임 평균을 뺀 나머지의 RMS(°). 움직임은 빼고 잔떨림만 본다
  건너뜀 — 한 프레임에 15° 넘게 움직인 횟수와 움직임 빠르기 99%(°/s). "휙" 따라가는 정도
      (11/13 오후부터 A·B는 공통 출력 단계 = 화면 밖 손가락 유지·천천히 연결·초당 400° 제한을 거친 값)
  벌림 — 옆으로 벌린 각도 크기 평균. A·B는 0 고정, C안만 씀
  굽힘 범위 밖 — 굽힘이 −30~90°(안전 범위) 밖으로 나간 프레임 비율. A·B는 코드가 막는다
  계산 시간 — B안 최적화 1번(ms), C안 IK 한 프레임치(ms, 기록 재생 때 잰 값). A안은 계산이 거의 없음.
      카메라→서보 전체 지연은 영상으로 따로 재야 함
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LOGS = HERE / "logs"
LONG = ("Index", "Middle", "Ring")
FINGERS = ("Index", "Middle", "Ring", "Thumb")
TOUCH_H = 25.0     # 사람이 붙였다고 보는 간격 (teleop.TOUCH)
TOUCH_R = 20.0     # 로봇이 닿았다고 보는 손끝 점 간격 (teleop.PINCH_HOT 와 같은 기준)
NEAR_H, NEAR_R = 35.0, 25.0   # 시험 번호가 있는 기록: 집기 시험에서 사람 35 mm 이하 = 가장 가까이 붙인 구간 · 로봇 25 mm 이하도 같이 봄
SAFE = (-30.0, 90.0)
COLOR = {"goal": "#111111", "A": "#9A9A9A", "B": "#1F7A4D", "C": "#8A5CC2"}   # B·C 색약 시뮬 ΔE 17 (dataviz 검사)


def read_one(p):
    with open(p, encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return None
    d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "mode"}
    d["mode"] = np.array([r["mode"] for r in rows])
    return d


def _pts(d, prefix):
    return np.stack([np.stack([d[f"{prefix}{i}_{c}"] for c in "xyz"], -1) for i in range(21)], 1)   # [n, 21, 3]


def add_official(d, name):
    """C안 열을 d에 더한다. 못 하면 이유(문자열)"""
    if "nlm0_x" not in d:
        return "화면 좌표가 없는 예전 기록 (새로 기록하면 C안도 나와요)"
    try:
        import mink  # noqa: F401
        import quadprog  # noqa: F401
    except ImportError:
        return "pip install mink quadprog 하면 C안(공식 방식)도 계산해요"
    import retarget_pollen_ik as C
    n = len(d["t"])
    print(f"C안(공식 방식) 계산 중: {name} {n}프레임 … (기록 1초에 약 0.6초)")
    r = C.replay(d["t"], _pts(d, "lm"), _pts(d, "nlm"))
    for f in FINGERS:
        d[f"{f}_c_deg"], d[f"{f}_c_abd_deg"] = r["flex"][f], r["abd"][f]
    for f in LONG:
        tgt = np.stack([d[f"{f}_tgt_{c}"] for c in "xyz"], -1)
        d[f"{f}_err_c_mm"] = np.linalg.norm(r["tips"][f] - tgt, axis=1)
    d["gap_c_mm"] = np.linalg.norm(r["tips"]["Index"] - r["tips"]["Thumb"], axis=1)
    d["c_ms"] = r["ms"].astype(float)
    d["c_ms"][0] = np.nan                      # 첫 프레임 = 준비 1초치 계산이라 시간 통계에서 뺌
    d["c_steps"] = r["steps"].astype(float)
    return None


def read(paths, official=True):
    parts, why = [], []
    for k, p in enumerate(paths):
        d = read_one(p)
        if d is None:
            print(f"{p.name}: 비어 있음 — 건너뜀")
            continue
        if official:
            reason = add_official(d, p.name)
            if reason:
                why.append(f"{p.name}: {reason}")
        d["file"] = np.full(len(d["t"]), float(k))
        parts.append(d)
    if not parts:
        sys.exit("기록이 비어 있어요")
    keys = set().union(*parts)
    n_all = sum(len(p["t"]) for p in parts)
    out = {}
    for key in keys:                           # C안이 없는 기록은 그 열을 빈 값(nan)으로
        if key == "mode":
            out[key] = np.concatenate([p["mode"] for p in parts])
        else:
            out[key] = np.concatenate([p.get(key, np.full(len(p["t"]), np.nan)) for p in parts])
    assert len(out["t"]) == n_all
    return out, (why if official else ["--no-official"])


def jitter(x, t, file):
    """앞뒤 5프레임 평균을 뺀 잔떨림 RMS. 기록이 끊긴 곳(0.3초 넘게 빔)과 파일 경계는 따로 계산"""
    res = []
    breaks = np.where((np.diff(t) > 0.3) | (np.diff(file) != 0))[0] + 1
    for seg in np.split(x, breaks):
        if len(seg) < 7 or not np.isfinite(seg).all():
            continue
        ma = np.convolve(seg, np.ones(5) / 5, mode="valid")
        res.append(seg[2:-2] - ma)
    return float(np.sqrt(np.mean(np.concatenate(res) ** 2))) if res else float("nan")


def jumps(x, t, file, big=15.0):
    """(한 프레임에 big° 넘게 움직인 횟수, 움직임 빠르기 99% °/s). 기록이 끊긴 곳·파일 경계는 뺀다"""
    dx, dt = np.abs(np.diff(x)), np.diff(t)
    ok = (dt > 0) & (dt <= 0.3) & (np.diff(file) == 0) & np.isfinite(dx)
    if not ok.any():
        return float("nan"), float("nan")
    return float(np.sum(dx[ok] >= big)), float(np.percentile(dx[ok] / dt[ok], 99))


def _mean(x):
    return float(np.nanmean(x)) if np.isfinite(x).any() else float("nan")


def _p95(x):
    return float(np.nanpercentile(x, 95)) if np.isfinite(x).any() else float("nan")


def summarize(d):
    t, fl = d["t"], d["file"]
    n = len(t)
    nan = np.full(n, np.nan)
    col = lambda k: d.get(k, nan)                                        # noqa: E731
    has_c = np.isfinite(col("gap_c_mm")).any()
    out = []   # (항목, 손가락/조건, A, B, C, 단위)
    for f in LONG:
        ea, eb, ec = col(f"{f}_err_a_mm"), col(f"{f}_err_b_mm"), col(f"{f}_err_c_mm")
        out.append(("손끝 오차 평균", f, _mean(ea), _mean(eb), _mean(ec), "mm"))
        out.append(("손끝 오차 95%", f, _p95(ea), _p95(eb), _p95(ec), "mm"))
    # 집기 = 손 모양으로 고른다: 중지·약지는 펴 있고(A안 각도 27.5° = 비율 0.5 아래) 엄지·검지만 가까움.
    # 주먹·컵 모양도 엄지 끝이 검지 끝에 닿아 "붙임"으로 잡히기 때문 (11/13 오후 기록: 25 mm 이하 96프레임 중 집기 모양 12)
    shape = (col("Middle_a_deg") < 27.5) & (col("Ring_a_deg") < 27.5)
    sets = [(shape & (d["human_pinch_mm"] <= TOUCH_H), f"손끝끼리 · 사람 {TOUCH_H:.0f} mm 이하"),
            (shape & (d["human_pinch_mm"] <= NEAR_H), f"지문 쪽 집기 포함 · 사람 {NEAR_H:.0f} mm 이하")]
    pinch, where = sets[0]
    k = int(pinch.sum())
    near = (col("pinch_mix") if "pinch_mix" in d else col("pinch_weight")) > 0   # B안이 집기 간격을 맞추는 중 → 검지 위치를 일부 양보 (11/13 오후 전 기록은 pinch_weight)
    if near.any() and (~near).any():
        out.append(("검지 오차 평균", "집기 아닐 때만", _mean(col("Index_err_a_mm")[~near]),
                    _mean(col("Index_err_b_mm")[~near]), _mean(col("Index_err_c_mm")[~near]), "mm"))
    if k or sets[1][0].any():
        for sel, lab in sets:
            if not sel.any():
                continue
            g = [col(f"gap_{m}_mm")[sel] for m in "abc"]
            out.append(("집기 간격 평균", f"{lab} {int(sel.sum())}프레임", *[_mean(x) for x in g], "mm"))
            for lim in (TOUCH_R, NEAR_R):
                out.append(("집기 닿음 비율", f"로봇 간격 {lim:.0f} mm 이하",
                            *[100 * float(np.mean(x <= lim)) if np.isfinite(x).any() else np.nan for x in g], "%"))
    else:
        out.append(("집기", "사람이 붙인 프레임 없음 (엄지·검지를 붙여 보세요)", np.nan, np.nan, np.nan, ""))
    for f in FINGERS:
        out.append(("떨림 RMS", f, *[jitter(col(f"{f}_{m}_deg"), t, fl) for m in "abc"], "°"))
    for f in FINGERS:
        out.append(("한 프레임에 15° 넘게 움직임", f, *[jumps(col(f"{f}_{m}_deg"), t, fl)[0] for m in "abc"], "번"))
    for f in FINGERS:
        out.append(("움직임 빠르기 99%", f, *[jumps(col(f"{f}_{m}_deg"), t, fl)[1] for m in "abc"], "°/s"))
    if has_c:
        for f in FINGERS:
            out.append(("벌림 크기 평균", f, 0.0, 0.0, _mean(np.abs(col(f"{f}_c_abd_deg"))), "°"))
    outside = []
    for m in "abc":
        ang = np.stack([col(f"{f}_{m}_deg") for f in FINGERS], 1)
        bad = ((ang < SAFE[0] - 0.5) | (ang > SAFE[1] + 0.5)).any(axis=1)
        outside.append(100 * float(np.mean(bad)) if np.isfinite(ang).all() else np.nan)
    out.append(("굽힘 범위 밖", f"{SAFE[0]:.0f}~{SAFE[1]:.0f}° 넘은 프레임", *outside, "%"))
    out.append(("계산 시간 평균", "B 최적화 1번 · C IK 1프레임", np.nan, _mean(d["solve_ms"]), _mean(col("c_ms")), "ms"))
    out.append(("계산 시간 95%", "B 최적화 1번 · C IK 1프레임", np.nan, _p95(d["solve_ms"]), _p95(col("c_ms")), "ms"))
    dur = sum(float(np.ptp(t[fl == i])) for i in np.unique(fl))
    meta = (f"{n}프레임 · {dur:.0f}초 · 초당 {n / max(dur, 1e-6):.0f}프레임 · 로봇에 보낸 방식 "
            f"A {np.mean(d['mode'] == 'A') * 100:.0f}% / B {np.mean(d['mode'] == 'B') * 100:.0f}%"
            + (f" / C {np.mean(d['mode'] == 'C') * 100:.0f}% (실물에 보낸 C는 c_live 열, 표의 C안은 기록을 다시 돌린 값)"
               if (d["mode"] == "C").any() else ""))
    if has_c:
        meta += f"\nC안: 기록을 다시 돌려 계산 · 프레임당 IK 평균 {np.nanmean(col('c_steps')[1:]):.0f}걸음 (원본처럼 2 ms마다 1걸음)"
    return out, meta


def plot(d, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False,
                         "axes.spines.top": False, "axes.spines.right": False})
    fl = d["file"]
    off, tt = 0.0, []
    for i in np.unique(fl):                    # 여러 기록이면 1초 띄워 이어서 그림
        seg = d["t"][fl == i] - d["t"][fl == i][0]
        tt.append(seg + off)
        off += seg[-1] + 1.0
    t = np.concatenate(tt)
    fig, ax = plt.subplots(figsize=(8, 3.4), dpi=150)
    ax.plot(t, d["pinch_goal_mm"], color=COLOR["goal"], lw=1.2, ls="--", label="목표 (사람 간격을 로봇 크기로)")
    ax.plot(t, d["gap_a_mm"], color=COLOR["A"], lw=1.4, label="A안 (굽힘 비율)")
    gc = d.get("gap_c_mm")
    if gc is not None and np.isfinite(gc).any():
        ax.plot(t, gc, color=COLOR["C"], lw=1.6, ls="-.", label="C안 (제작사 공식: 손끝 IK)")
    ax.plot(t, d["gap_b_mm"], color=COLOR["B"], lw=1.8, label="B안 (손끝 위치 + 집기 간격)")
    ax.axhline(TOUCH_R, color=COLOR["B"], lw=0.6, alpha=0.5)
    ax.text(t[-1], TOUCH_R, " 닿음", va="center", color="#444444", fontsize=8)
    ax.set_xlabel("시간 (초)")
    ax.set_ylabel("로봇 엄지-검지 간격 (mm)")
    top = np.nanmax([np.nanmax(d["gap_a_mm"]), np.nanmax(gc) if gc is not None and np.isfinite(gc).any() else 0])
    ax.set_ylim(0, min(200, max(80, top * 1.05)))
    ax.legend(frameon=False, fontsize=8, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def _fmt(v):
    return "-" if v is None or np.isnan(v) else f"{v:.1f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="*")
    ap.add_argument("--no-official", action="store_true", help="C안(제작사 공식 방식) 계산 빼기")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    paths = [Path(p) for p in args.paths]
    if not paths:
        found = sorted(LOGS.glob("teleop_*.csv"))
        if not found:
            sys.exit(f"기록이 없어요: {LOGS}\\teleop_*.csv → teleop.py 실행 중 R 키로 기록")
        paths = [found[-1]]
    d, why = read(paths, official=not args.no_official)
    rows, meta = summarize(d)
    name = paths[0].stem.replace("teleop_", "") + (f"_외{len(paths) - 1}" if len(paths) > 1 else "")
    print(f"\n기록: {', '.join(p.name for p in paths)}\n{meta}")
    for w in why:
        print(f"C안 없음 — {w}")
    print(f"\n{'항목':14s} {'손가락/조건':24s} {'A안':>7s} {'B안':>7s} {'C안':>7s}")
    for item, who, a, b, c, unit in rows:
        print(f"{item:14s} {who:24s} {_fmt(a):>7s} {_fmt(b):>7s} {_fmt(c):>7s} {unit}")
    out_dir = paths[0].parent                     # 기록 파일 옆에 저장
    out_csv = out_dir / f"compare_{name}.csv"
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["항목", "손가락/조건", "A안", "B안", "C안(공식)", "단위"])
        for item, who, a, b, c, unit in rows:
            w.writerow([item, who, *["" if np.isnan(v) else f"{v:.2f}" for v in (a, b, c)], unit])
    out_png = out_dir / f"compare_{name}.png"
    plot(d, out_png)
    print(f"\n저장: {out_csv} · {out_png.name}")


if __name__ == "__main__":
    main()
