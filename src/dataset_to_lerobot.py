"""11/28 시범 기록 → 모방학습 데이터셋 (LeRobot 형식, ACT · Diffusion Policy 모두 이걸로 학습) (11/17, 11/28 고침)

쓸 기록과 뺄 잡기는 src/dataset_rules.py 가 정한다 (logs/who_1128.txt 의 정식 기록 10개,
logs/exclude_1128.txt 의 제외 목록, 물체마다 테스트 20개를 사람 고르게). 한 번 만들어서 드라이브로 같이 쓴다.

실행 (레포 폴더):
  python src/dataset_to_lerobot.py                          확인만: 잡기 몇 번, 물체 × 사람, 학습/테스트 표 (lerobot 없어도 됨)
  python src/dataset_to_lerobot.py --out data/remi_1128     데이터셋 만들기 (pip install "lerobot[dataset]==0.7.0")
옵션:
  --logs DIR           기록 폴더 (기본 src/logs). who_1128.txt · exclude_1128.txt · demo_*.csv/json/mp4 가 여기
  --variants plain,fsr plain = 서보 실제 각도 8개, fsr = 거기에 힘센서 4개 (기본 둘 다)
  --small N            시험용 작은 데이터셋: 물체마다 학습 N개 · 테스트 1개 (학습 몇 걸음 시험)
  --size 360x640       학습용 사진 크기 (기본 = 기록 비율 그대로 긴 변 640, 갤럭시 세로 720x1280 → 360x640)
  --npz DIR            lerobot 없이 잡기마다 숫자만 .npz 로 (사진은 mp4 장 번호로만)
  --save-split FILE    확인만 할 때도 학습/테스트 나누기를 csv 로 저장

--out 폴더 안:
  train/  test/            plain (조건 A ACT, C Diffusion)
  train_fsr/  test_fsr/    fsr   (조건 B ACT, D Diffusion)
  split.csv                데이터셋 잡기 번호(ds_episode) ↔ 원본 파일·잡기 번호·물체·사람
  README.txt               만든 날, 개수 표

데이터셋 한 순간(frame):
  observation.images.robot  로봇 카메라 사진 (RGB)
  observation.state         서보 실제 각도 8개 (°) [+ 힘센서 4개: 지금까지 5장 중앙값, 50 이하 0 (dataset_rules.FsrFilter)]
  action                    로봇에 보낸 서보 각도 8개 (°)
  task                      "grasp the cup" 처럼 물체 이름 (ACT 는 안 쓰지만 형식상 필요)
기록 간격이 조금씩 들쭉날쭉해서, 잡기마다 일정한 간격(10 Hz)으로 가장 가까운 줄을 골라 맞춘다.
"""
import argparse
import csv
import datetime as dt
import json
import math
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import dataset_rules  # noqa: E402

SERVO_IDS = (1, 2, 3, 4, 5, 6, 7, 8)
FINGERS = ("Index", "Middle", "Ring", "Thumb")
MIN_STEPS = 5                     # 이보다 짧은 잡기는 버림 (스페이스를 두 번 연달아 누른 것)
DS_NAMES = {("train", "plain"): "train", ("test", "plain"): "test",
            ("train", "fsr"): "train_fsr", ("test", "fsr"): "test_fsr"}


def load_session(csv_path):
    """demo_<날짜>.csv + .json → (열 배열들, 메타). mp4 는 나중에 필요한 장만 읽는다"""
    csv_path = Path(csv_path)
    meta_path, mp4_path = csv_path.with_suffix(".json"), csv_path.with_suffix(".mp4")
    for p in (csv_path, meta_path, mp4_path):
        if not p.exists():
            sys.exit(f"{p} 이 없어요 (기록 폴더 확인: --logs)")
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    col = {k: np.array([float(r[k]) if r[k] not in ("", "nan") else math.nan for r in rows])
           for k in rows[0].keys() if k != "mode"}
    col["_mp4"] = mp4_path
    return col, meta


def resample(t, idx, fps):
    """잡기 안의 줄들(idx, 시각 t)을 일정 간격 1/fps 로 맞춘다 → 고른 줄 번호, 시간 차이(ms)"""
    ts = t[idx]
    grid = np.arange(ts[0], ts[-1] + 1e-9, 1.0 / fps)
    j = np.clip(np.searchsorted(ts, grid), 1, len(ts) - 1)
    j = np.where(np.abs(ts[j - 1] - grid) <= np.abs(ts[j] - grid), j - 1, j)
    return idx[j], np.abs(ts[j] - grid) * 1000.0


def state_action(col, rows):
    """→ 서보 실제 각도(8), 힘센서(4), 보낸 각도(8), 서보를 못 읽어서 보낸 각도로 채웠는지"""
    goal = np.stack([col[f"goal_{s}"][rows] for s in SERVO_IDS], 1).astype(np.float32)
    pos = np.stack([col[f"pos_{s}"][rows] for s in SERVO_IDS], 1).astype(np.float32)
    used_goal = bool(np.isnan(pos).all())
    if used_goal:                                        # 서보를 못 읽은 기록
        pos = goal.copy()
    elif np.isnan(pos).any():                            # 가끔 읽기 실패 → 직전 값으로
        for k in range(1, len(pos)):
            bad = np.isnan(pos[k])
            pos[k, bad] = pos[k - 1, bad]
        pos = np.where(np.isnan(pos), goal, pos)
    fsr = np.stack([col[f"fsr_{f}"][rows] for f in FINGERS], 1).astype(np.float32)
    return pos, fsr, goal, used_goal


def episode_frames(mp4, jobs, size):
    """영상을 처음부터 한 번만 읽으며 잡기마다 필요한 장을 넘긴다 (잡기마다 처음부터 다시 읽으면 수십 배 느림)

    jobs = [(열쇠, 장 번호 배열)] (영상 순서대로) → (열쇠, {장 번호: RGB 사진}, 못 찾은 장 목록) 을 하나씩"""
    cap, i = cv2.VideoCapture(str(mp4)), 0
    for key, wanted in jobs:
        need = sorted(set(int(w) for w in wanted))
        if need and need[0] < i:                         # 순서가 뒤로 가면 처음부터 다시 (보통은 없음)
            cap.release()
            cap, i = cv2.VideoCapture(str(mp4)), 0
        got, k = {}, 0
        while k < len(need):
            if not cap.grab():
                break
            if i == need[k]:
                ok, img = cap.retrieve()
                if ok:
                    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
                    got[i] = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                k += 1
            i += 1
        yield key, got, [w for w in need if w not in got]
    cap.release()


def open_lerobot(root, fps, n_state, size):
    try:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
    except ImportError as e:
        sys.exit(f"lerobot 을 못 불러와요 ({e})\n→ pip install \"lerobot[dataset]==0.7.0\" (Colab 에서). 숫자만 보려면 --npz 폴더")
    w, h = size
    state_names = [f"servo{s}_pos_deg" for s in SERVO_IDS] + [f"fsr_{f}" for f in FINGERS][: n_state - 8]
    features = {
        "observation.images.robot": {"dtype": "video", "shape": (h, w, 3), "names": ["height", "width", "channels"]},
        "observation.state": {"dtype": "float32", "shape": (n_state,), "names": state_names},
        "action": {"dtype": "float32", "shape": (8,), "names": [f"servo{s}_goal_deg" for s in SERVO_IDS]},
    }
    root = Path(root)
    return LeRobotDataset.create(repo_id=f"local/remi_1128_{root.name}", fps=int(round(fps)), features=features,
                                 root=root, robot_type="remi_amazinghand", use_videos=True)


def pick_small(items, n_train, seed):
    """시험용: 물체마다 학습 n_train 개 · 테스트 1개만 남긴다"""
    rng = np.random.default_rng(seed)
    keep = []
    for obj in sorted({it["obj"] for it in items}):
        for split, n in (("train", n_train), ("test", 1)):
            pool = [it for it in items if it["obj"] == obj and it["split"] == split]
            keep += [pool[int(k)] for k in sorted(rng.choice(len(pool), min(n, len(pool)), replace=False))]
    return keep


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default=str(dataset_rules.LOGS), help="기록 폴더 (who_1128.txt · exclude_1128.txt · demo_* 가 있는 곳)")
    ap.add_argument("--out", default=None, help="데이터셋 폴더 (없으면 확인만)")
    ap.add_argument("--npz", default=None, help="lerobot 없이 잡기마다 숫자만 .npz 로 저장할 폴더")
    ap.add_argument("--variants", default="plain,fsr", help="plain = 서보 각도 8 · fsr = + 힘센서 4")
    ap.add_argument("--with-fsr", action="store_true", help="(예전 옵션) = --variants fsr")
    ap.add_argument("--fps", type=float, default=None, help="데이터셋 간격 (기본 = 기록 간격 10 Hz)")
    ap.add_argument("--size", default=None, help="학습용 사진 크기 (기본 = 기록 비율 그대로 긴 변 640)")
    ap.add_argument("--test-per-object", type=int, default=dataset_rules.TEST_PER_OBJECT)
    ap.add_argument("--seed", type=int, default=dataset_rules.SEED)
    ap.add_argument("--small", type=int, default=0, help="시험용: 물체마다 학습 N개 · 테스트 1개")
    ap.add_argument("--save-split", default=None, help="학습/테스트 나누기를 이 csv 로도 저장")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    variants = ["fsr"] if args.with_fsr else [v.strip() for v in args.variants.split(",") if v.strip()]
    if not set(variants) <= {"plain", "fsr"}:
        sys.exit("--variants 는 plain, fsr 중에서")
    logs = Path(args.logs)

    # 1) 어떤 잡기를 쓰나 (dataset_rules 규칙) + 학습/테스트 나누기
    people, practice = dataset_rules.read_who(logs / dataset_rules.WHO_FILE)
    items, skipped = dataset_rules.grasps(logs)
    items = dataset_rules.split_test(items, args.test_per_object, args.seed)
    print(f"기록 {len(people)}개 ({logs / dataset_rules.WHO_FILE})" + (f" · 연습이라 뺀 파일 {', '.join(practice)}" if practice else ""))
    if args.small:
        items = pick_small(items, args.small, args.seed)
        print(f"⚠️ 시험용 작은 데이터셋: 물체마다 학습 {args.small} · 테스트 1")

    sessions = {stem: load_session(logs / f"{stem}.csv") for stem in people}
    fps = args.fps or float(next(iter(sessions.values()))[1]["fps"])

    rec_sizes = {}
    for stem, (col, meta) in sessions.items():
        cap = cv2.VideoCapture(str(col["_mp4"]))
        rec_sizes[stem] = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        cap.release()
    if len(set(rec_sizes.values())) > 1:
        sys.exit("⚠️ 기록 영상 크기가 섞여 있어요 → " + ", ".join(f"{k} {w}x{h}" for k, (w, h) in rec_sizes.items()))
    w0, h0 = next(iter(rec_sizes.values()))
    if args.size:
        size = tuple(int(v) for v in args.size.lower().split("x"))
    else:
        s = 640 / max(w0, h0)
        size = (int(round(w0 * s / 2)) * 2, int(round(h0 * s / 2)) * 2)        # 영상 저장은 짝수 크기여야 함
    print(f"학습용 사진 크기 {size[0]}x{size[1]} (기록 {w0}x{h0}) · 간격 {fps:g} Hz")

    # 2) 잡기마다 줄 고르기
    plan, short, all_dt = [], 0, []
    for it in items:
        col, meta = sessions[it["stem"]]
        idx = np.flatnonzero(col["episode"] == it["ep"])
        if len(idx) < MIN_STEPS:
            short += 1
            continue
        rows, dt_ms = resample(col["t"], idx, fps)
        it["rows"], it["frames"] = rows, len(rows)
        all_dt.append(dt_ms)
        plan.append(it)
    for stem, (col, meta) in sessions.items():
        dtt = np.diff(col["t"])
        n_pos_nan = int(np.isnan(np.stack([col[f"pos_{s}"] for s in SERVO_IDS])).all(0).sum())
        n_use = sum(1 for it in plan if it["stem"] == stem)
        print(f"  {stem} {people[stem]}: {len(col['t'])}줄 · 잡기 {len(meta['episodes'])}번 중 {n_use}번 씀 · "
              f"간격 평균 {dtt.mean() * 1000:.0f} ms (최대 {dtt.max() * 1000:.0f}) · 서보 못 읽은 줄 {n_pos_nan}")
    print(f"\n쓸 잡기 {len(plan)}번" + (f" (너무 짧아 뺀 것 {short})" if short else ""))
    print("  뺀 것: " + " · ".join(f"{k} {v}" for k, v in skipped.items()))
    print(dataset_rules.table(plan))
    n_frames = Counter()
    for it in plan:
        n_frames[it["split"]] += it["frames"]
    print(f"  순간 수: 학습 {n_frames['train']} · 테스트 {n_frames['test']} · 잡기 평균 {np.mean([it['frames'] for it in plan]) / fps:.1f}초")
    if all_dt:
        cat = np.concatenate(all_dt)
        print(f"  일정 간격으로 맞출 때 시간 차이: 중앙 {np.median(cat):.0f} ms · 최대 {cat.max():.0f} ms")
    fsr_all = np.concatenate([state_action(sessions[it["stem"]][0], it["rows"])[1] for it in plan])
    fsr_cl = np.concatenate([dataset_rules.fsr_clean(state_action(sessions[it["stem"]][0], it["rows"])[1]) for it in plan])
    print(f"  힘센서 빈 값(→ 0 으로 채움): {np.isnan(fsr_all).mean() * 100:.2f}% · 0인 값: 보정 전 "
          f"{(np.nan_to_num(fsr_all) == 0).mean() * 100:.0f}% → 보정 뒤 {(fsr_cl == 0).mean() * 100:.0f}% "
          f"(중앙값 {dataset_rules.FSR_MEDIAN}장, {dataset_rules.FSR_FLOOR:g} 이하 0)")

    # 데이터셋 잡기 번호: 학습·테스트 각각 0부터 (plain 과 fsr 은 같은 순서 = 같은 번호)
    order = sorted(plan, key=lambda it: (list(people).index(it["stem"]), it["ep"]))
    counters = Counter()
    for it in order:
        it["ds_episode"] = counters[it["split"]]
        counters[it["split"]] += 1
    split_rows = [dict(split=it["split"], ds_episode=it["ds_episode"], file=it["stem"], grasp=it["ep"],
                       object=it["obj"], name=it["name"], person=it["person"], frames=it["frames"]) for it in order]

    def write_split(path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, fieldnames=list(split_rows[0]))
            wr.writeheader()
            wr.writerows(split_rows)
        print(f"나누기 저장 → {path}")

    if args.save_split:
        write_split(args.save_split)
    if not (args.out or args.npz):
        print("\n확인만 했어요. 만들려면 --out 폴더 (lerobot 필요) 또는 --npz 폴더")
        return

    # 3) 만들기: 영상 하나를 한 번만 읽고, 잡기마다 학습/테스트 × plain/fsr 데이터셋에 넣는다
    out = Path(args.out) if args.out else None
    datasets = {}
    if out:
        if out.exists() and any(out.iterdir()):
            sys.exit(f"{out} 가 이미 있어요 → 다른 --out 이름으로 (덮어쓰지 않음)")
        out.mkdir(parents=True, exist_ok=True)
        for split in ("train", "test"):
            if not counters[split]:
                continue
            for v in variants:
                datasets[(split, v)] = open_lerobot(out / DS_NAMES[(split, v)], fps, 12 if v == "fsr" else 8, size)
        write_split(out / "split.csv")
    if args.npz:
        for split in ("train", "test"):
            (Path(args.npz) / split).mkdir(parents=True, exist_ok=True)

    done, t_start = 0, dt.datetime.now()
    for stem in people:
        its = [it for it in order if it["stem"] == stem]
        if not its:
            continue
        col, _ = sessions[stem]
        for it in its:
            if args.npz:
                pos, fsr, goal, _ = state_action(col, it["rows"])
                np.savez(Path(args.npz) / it["split"] / f"{stem}_ep{it['ep']:03d}.npz",
                         state=pos, fsr=dataset_rules.fsr_clean(fsr), fsr_raw=np.nan_to_num(fsr, nan=0.0), action=goal,
                         frame=col["frame"][it["rows"]].astype(int), t=col["t"][it["rows"]],
                         object=it["obj"], person=it["person"], ds_episode=it["ds_episode"], mp4=str(col["_mp4"]))
        if not datasets:
            done += len(its)
            continue
        jobs = [(k, col["frame"][it["rows"]]) for k, it in enumerate(its)]
        for k, imgs, missing in episode_frames(col["_mp4"], jobs, size):
            it = its[k]
            if missing:
                sys.exit(f"{stem} 잡기 {it['ep']}: 영상에 없는 장 {len(missing)}개 → 잡기 번호가 어긋나니 멈춤 (영상 확인)")
            pos, fsr, goal, used_goal = state_action(col, it["rows"])
            if used_goal:
                sys.exit(f"{stem}: 서보 실제 각도가 없어요 (--robot 없이 찍은 기록?)")
            fsr = dataset_rules.fsr_clean(fsr)                       # 중앙값 5장 + 50 이하 0 (policy_run 과 같은 보정)
            task = f"grasp the {it['name']}"
            for v in variants:
                ds = datasets[(it["split"], v)]
                state = np.concatenate([pos, fsr], 1) if v == "fsr" else pos
                for j, r in enumerate(it["rows"]):
                    ds.add_frame({"observation.images.robot": imgs[int(col["frame"][r])],
                                  "observation.state": state[j], "action": goal[j], "task": task})
                ds.save_episode()
            done += 1
            el = (dt.datetime.now() - t_start).total_seconds()
            print(f"  [{done}/{len(order)}] {stem} 잡기 {it['ep']} ({it['name']}, {it['person']}, {it['split']}) "
                  f"· {it['frames']}순간 · 남은 시간 약 {el / done * (len(order) - done) / 60:.0f}분", flush=True)
    for ds in datasets.values():
        ds.finalize()
    if out:
        (out / "README.txt").write_text(
            f"REMI 11/28 잡기 데이터셋 ({dt.datetime.now():%Y-%m-%d %H:%M} 만듦, dataset_to_lerobot.py)\n"
            f"기록 {len(people)}개 · 사진 {size[0]}x{size[1]} · {fps:g} Hz · 시드 {args.seed} · 물체마다 테스트 {args.test_per_object}"
            + (f" · 시험용 small={args.small}" if args.small else "") + "\n"
            f"plain = state 서보 실제 각도 8 / fsr = state 서보 8 + 힘센서 4 (검지, 중지, 약지, 엄지)\n"
            f"힘센서 보정: 지금까지 {dataset_rules.FSR_MEDIAN}장 중앙값, {dataset_rules.FSR_FLOOR:g} 이하 0 (dataset_rules.FsrFilter, policy_run 과 같음)\n\n"
            + dataset_rules.table(plan) + "\n", encoding="utf-8")
    print(f"\n완료 ({(dt.datetime.now() - t_start).total_seconds() / 60:.1f}분)"
          + (f" → {out} ({', '.join(DS_NAMES[k] for k in datasets)})" if out else "")
          + (f" · npz → {args.npz}" if args.npz else ""))


if __name__ == "__main__":
    main()
