"""학습한 정책을 테스트 잡기(물체마다 20, 처음 본 시범)로 재는 오프라인 평가 (11/28)

로봇 없이 잰다: 테스트 시범의 사진·서보 각도를 그대로 넣고, 정책이 낸 서보 각도를 사람이 실제로 보낸 각도와 비교한다.
네 조건(A ACT, B ACT+힘센서, C Diffusion, D Diffusion+힘센서)을 같은 잡기, 같은 기준으로 잰다.

서보 각도 입력 (--state):
  self (기본)  서보 각도 입력 = 정책이 바로 전에 보낸 각도 (로봇에서 돌릴 때처럼 서보가 명령을 따라간다고 봄).
               힘센서(B, D)는 정책 손이 처음보다 10° 넘게 쥔 뒤부터만 기록 값을 넣고, 그 전엔 0.
  recorded     기록된 서보 각도를 그대로 넣음. ⚠️ 이러면 "지금 자세 그대로 보내기"(hold)만 해도
               각도 오차 3° 정도 · 제때 쥔 비율 100% 가 나옴 (11/29 시험) → 정책이 뭘 배웠는지 못 가려서 발표 숫자로 안 씀
  ⚠️ 어느 쪽이든 사진은 기록 그대로라 사진 속 로봇 손은 사람이 조종한 대로 움직임 → 오프라인 숫자는
     "사람 시범과 얼마나 비슷하게 쥐는가"이지 로봇 혼자 쥐기 성공률이 아님 (그건 policy_run.py 로 실물에서)

재는 것 (잡기마다 → 조건마다 평균):
  각도 오차       정책이 낸 서보 각도와 사람이 보낸 각도의 차이 평균 (°, 서보 8개 · 모든 순간)
  굽힘 오차       손가락 굽힘(두 서보 차이의 절반)으로 본 차이 평균 (°)
  쥐기 시점 오차  손이 쥐는 쪽으로 30% 닫힌 순간이 사람 시범과 몇 초 다른지 (음수 = 일찍 쥠)
  제때 쥔 비율    쥐기 시점 오차가 ±0.5초 안인 잡기 비율 (안 쥔 잡기는 실패로 셈)

실행 (lerobot 0.7.0 이 깔린 곳, 학습한 Colab 에서):
  python src/policy_eval_offline.py --policy <체크포인트>/pretrained_model --data <데이터셋>/test --name A --out eval
  python src/policy_eval_offline.py --policy hold --data <데이터셋>/test --name 기준 --out eval     (비교 기준: 지금 자세 그대로)
  python src/policy_eval_offline.py compare eval                                                   네 조건 표 + 그림
  힘센서 조건(B, D)은 --data <데이터셋>/test_fsr
결과: <out>/offline_<이름>.csv (잡기마다), offline_<이름>.json (요약), compare 하면 offline_compare.csv · offline_compare.png
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

FPS = 10.0
ONSET_FRAC = 0.3          # 쥐는 쪽으로 이만큼(사람 시범의 펼친 자세 → 가장 쥔 자세) 닫힌 순간 = 쥐기 시점
ON_TIME_S = 0.5           # 쥐기 시점 오차가 이 안이면 "제때 쥠"
MIN_CLOSE_DEG = 10.0      # 사람 시범에서 이만큼도 안 닫혔으면 쥐기 시점을 안 잼
OBJ_KO = {1: "컵", 2: "페트병", 3: "공", 4: "큐브"}


def closure(act):
    """서보 각도 (N, 8) → 손 전체 굽힘 (N,) = 손가락 4개 굽힘 평균. 굽힘 = (모터1 − 모터2) / 2 (finger_guard.from_servo, 영점은 빼면 같음)"""
    a = np.asarray(act, dtype=np.float64)
    return ((a[:, 0::2] - a[:, 1::2]) / 2.0).mean(1)


def bends(act):
    a = np.asarray(act, dtype=np.float64)
    return (a[:, 0::2] - a[:, 1::2]) / 2.0


def onset(c, thr):
    i = np.flatnonzero(c >= thr)
    return int(i[0]) if len(i) else None


def score_episode(pred, gt):
    """한 잡기 점수 → dict"""
    pred, gt = np.asarray(pred, np.float64), np.asarray(gt, np.float64)
    out = {"mae_deg": float(np.abs(pred - gt).mean()), "bend_mae_deg": float(np.abs(bends(pred) - bends(gt)).mean())}
    cg, cp = closure(gt), closure(pred)
    c0, c1 = float(np.median(cg[:5])), float(cg.max())
    if c1 - c0 < MIN_CLOSE_DEG:
        out.update(onset_gt_s=math.nan, onset_pred_s=math.nan, onset_err_s=math.nan, on_time="")
        return out
    thr = c0 + ONSET_FRAC * (c1 - c0)
    og, op = onset(cg, thr), onset(cp, thr)
    out["onset_gt_s"] = og / FPS
    out["onset_pred_s"] = op / FPS if op is not None else math.nan
    out["onset_err_s"] = (op - og) / FPS if op is not None else math.nan
    out["on_time"] = int(op is not None and abs(op - og) / FPS <= ON_TIME_S)
    return out


def summarize(rows):
    def agg(rs):
        mae = [r["mae_deg"] for r in rs]
        bend = [r["bend_mae_deg"] for r in rs]
        timed = [r for r in rs if r["on_time"] != ""]
        errs = [abs(r["onset_err_s"]) for r in timed if not math.isnan(r["onset_err_s"])]
        return {"n": len(rs), "mae_deg": round(float(np.mean(mae)), 2), "bend_mae_deg": round(float(np.mean(bend)), 2),
                "onset_abs_err_s_median": round(float(np.median(errs)), 2) if errs else None,
                "on_time_rate": round(100.0 * sum(int(r["on_time"]) for r in timed) / len(timed), 1) if timed else None,
                "never_closed": sum(1 for r in timed if math.isnan(r["onset_err_s"]))}
    out = {"all": agg(rows)}
    for o in sorted({r["object"] for r in rows}):
        out[OBJ_KO.get(int(o), str(o))] = agg([r for r in rows if r["object"] == o])
    return out


def load_split(data):
    """데이터셋 폴더 옆 split.csv → {ds_episode: 행}"""
    p = Path(data).parent / "split.csv"
    split = Path(data).name.replace("_fsr", "")
    if not p.exists():
        return {}
    with open(p, encoding="utf-8") as f:
        return {int(r["ds_episode"]): r for r in csv.DictReader(f) if r["split"] == split}


def episode_ranges(ds):
    """→ [(잡기 번호, 처음 줄, 끝 줄+1)]"""
    eps = ds.meta.episodes
    out = []
    for i in range(len(eps)):
        e = eps[i]
        out.append((int(e["episode_index"]), int(e["dataset_from_index"]), int(e["dataset_to_index"])))
    return out


def load_policy(path, device):
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors
    cfg = PreTrainedConfig.from_pretrained(path)
    cfg.device = device
    policy = get_policy_class(cfg.type).from_pretrained(path, config=cfg)
    policy.to(device)
    policy.eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=path,
                                         preprocessor_overrides={"device_processor": {"device": device}})
    return cfg, policy, pre, post


def run(args):
    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    device = args.device or ("cuda" if torch.cuda.is_available() else "cpu")
    data = Path(args.data)
    ds = LeRobotDataset(f"local/remi_1128_{data.name}", root=data)
    split = load_split(data)
    n_state = ds.meta.features["observation.state"]["shape"][0]
    hold = args.policy == "hold"
    if not hold:
        cfg, policy, pre, post = load_policy(args.policy, device)
        want = cfg.input_features["observation.state"].shape[0]
        if want != n_state:
            sys.exit(f"정책은 state {want}개(힘센서 {'있음' if want == 12 else '없음'})인데 데이터는 {n_state}개 → "
                     f"--data 를 {'test_fsr' if want == 12 else 'test'} 로")
    ranges = episode_ranges(ds)
    if args.limit:
        ranges = ranges[: args.limit]
    rows, t0 = [], time.time()
    traj = {"ep": [], "start": [], "pred": [], "gt": []}           # --save-traj
    for k, (ep, a, b) in enumerate(ranges, 1):
        torch.manual_seed(args.seed + ep)                  # Diffusion 은 뽑을 때마다 조금 달라서 잡기마다 시드 고정
        if not hold:
            policy.reset()
        pred, gt, prev, c_start = [], [], None, None
        for i in range(a, b):
            fr = ds[i]
            gt.append(fr["action"].numpy())
            state = fr["observation.state"].clone()
            if c_start is None:
                c_start = float(closure(state[None, :8].numpy())[0])
            if args.state == "self" and prev is not None:  # 서보 = 정책이 바로 전에 보낸 각도
                state[:8] = torch.as_tensor(prev, dtype=state.dtype)
                if n_state > 8 and float(closure(prev[None])[0]) - c_start < MIN_CLOSE_DEG:
                    state[8:] = 0.0                         # 아직 안 쥐었으면 손끝에 닿을 수 없음
            if hold:                                        # 기준: 지금 서보 각도를 그대로 보냄 (아무것도 안 배운 정책)
                act_np = state.numpy()[:8].copy()
            else:
                obs = {"observation.images.robot": fr["observation.images.robot"].unsqueeze(0),
                       "observation.state": state.unsqueeze(0), "task": [fr.get("task", "")]}
                with torch.inference_mode():
                    act = post(policy.select_action(pre(obs)))
                act_np = act.squeeze(0).float().cpu().numpy()
            pred.append(act_np)
            prev = act_np
        s = split.get(ep, {})
        row = {"condition": args.name, "ds_episode": ep, "file": s.get("file", ""), "grasp": s.get("grasp", ""),
               "object": int(s.get("object", 0) or 0), "person": s.get("person", ""), "frames": b - a}
        row.update(score_episode(np.stack(pred), np.stack(gt)))
        rows.append(row)
        if args.save_traj:
            traj["ep"].append(ep)
            traj["start"].append(sum(len(p) for p in traj["pred"]))
            traj["pred"].append(np.stack(pred).astype(np.float32))
            traj["gt"].append(np.stack(gt).astype(np.float32))
        el = time.time() - t0
        print(f"  [{k}/{len(ranges)}] 잡기 {ep} {OBJ_KO.get(row['object'], '')} {row['person']} · 각도 오차 {row['mae_deg']:.1f}° · "
              f"쥐기 시점 오차 {row['onset_err_s']:+.1f}초 · 남은 시간 약 {el / k * (len(ranges) - k) / 60:.0f}분", flush=True)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / f"offline_{args.name}.csv", "w", newline="", encoding="utf-8-sig") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    summary = {"condition": args.name, "policy": str(args.policy), "data": str(data), "episodes": len(rows),
               "state_input": args.state,
               "onset_frac": ONSET_FRAC, "on_time_s": ON_TIME_S, "result": summarize(rows)}
    (out / f"offline_{args.name}.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    if args.save_traj:   # 잡기 k 의 순간들 = pred[start[k] : start[k] + frames]
        np.savez_compressed(out / f"traj_{args.name}.npz", ep=np.array(traj["ep"]), start=np.array(traj["start"]),
                            pred=np.concatenate(traj["pred"]), gt=np.concatenate(traj["gt"]))
        print(f"→ {out / f'traj_{args.name}.npz'}")
    a = summary["result"]["all"]
    print(f"\n{args.name}: 잡기 {a['n']} · 각도 오차 {a['mae_deg']}° · 굽힘 오차 {a['bend_mae_deg']}° · "
          f"쥐기 시점 오차 중앙 {a['onset_abs_err_s_median']}초 · 제때 쥔 비율 {a['on_time_rate']}% · 안 쥠 {a['never_closed']}")
    print(f"→ {out / f'offline_{args.name}.csv'}, .json")


def compare(folder):
    folder = Path(folder)
    res = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(folder.glob("offline_*.json"))]
    if not res:
        sys.exit(f"{folder} 에 offline_*.json 이 없어요")
    keys = [("mae_deg", "각도 오차(°)"), ("bend_mae_deg", "굽힘 오차(°)"),
            ("onset_abs_err_s_median", "쥐기 시점 오차 중앙(초)"), ("on_time_rate", "제때 쥔 비율(%)"), ("never_closed", "안 쥠")]
    lines = []
    modes = {r.get("state_input", "?") for r in res}
    if len(modes) > 1:
        print(f"⚠️ 서보 입력 방식이 섞여 있어요 ({', '.join(sorted(modes))}) → 같은 방식끼리만 비교하세요")
    for r in res:
        for part, v in r["result"].items():
            lines.append({"condition": r["condition"], "part": part, **{k: v[k] for k, _ in keys}, "n": v["n"]})
    with open(folder / "offline_compare.csv", "w", newline="", encoding="utf-8-sig") as f:
        wr = csv.DictWriter(f, fieldnames=list(lines[0]))
        wr.writeheader()
        wr.writerows(lines)
    print("조건".ljust(8) + "".join(name.rjust(16) for _, name in keys))
    for r in res:
        a = r["result"]["all"]
        print(str(r["condition"]).ljust(8) + "".join(str(a[k]).rjust(16) for k, _ in keys))
    print(f"→ {folder / 'offline_compare.csv'}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    for fam in ("Malgun Gothic", "NanumGothic", "AppleGothic"):
        if any(fam == f.name for f in matplotlib.font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    names = [str(r["condition"]) for r in res]
    fig, axes = plt.subplots(1, 2, figsize=(8.0, 3.2))
    for ax, (k, label) in zip(axes, [("mae_deg", "각도 오차 (°, 낮을수록 좋음)"), ("on_time_rate", "제때 쥔 비율 (%, 높을수록 좋음)")]):
        vals = [r["result"]["all"][k] or 0 for r in res]
        ax.bar(names, vals, color=["#222222", "#2e7d32", "#777777", "#555555", "#aaaaaa"][: len(names)])
        for x, v in enumerate(vals):
            ax.text(x, v, f"{v:g}", ha="center", va="bottom")
        ax.set_title(label, fontsize=11)
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(folder / "offline_compare.png", dpi=200)
    print(f"→ {folder / 'offline_compare.png'}")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "compare":
        ap = argparse.ArgumentParser()
        ap.add_argument("cmd")
        ap.add_argument("folder")
        compare(ap.parse_args().folder)
        return
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True, help="체크포인트의 pretrained_model 폴더, 또는 hold (지금 자세 그대로 = 비교 기준)")
    ap.add_argument("--data", required=True, help="테스트 데이터셋 폴더 (…/test 또는 …/test_fsr)")
    ap.add_argument("--name", required=True, help="조건 이름 (A, B, C, D, 기준)")
    ap.add_argument("--out", default="eval")
    ap.add_argument("--device", default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--state", choices=("self", "recorded"), default="self",
                    help="서보 각도 입력: self = 정책이 바로 전에 보낸 각도 (기본) · recorded = 기록 그대로 (비교용)")
    ap.add_argument("--limit", type=int, default=0, help="시험용: 처음 몇 잡기만")
    ap.add_argument("--save-traj", action="store_true",
                    help="순간마다 정책 각도·사람 각도를 <out>/traj_<이름>.npz 로 저장 (11/29, 잡기 영상용)")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    run(args)


if __name__ == "__main__":
    main()
