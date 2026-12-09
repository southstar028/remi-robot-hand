"""REMI 잡기 모방학습 한 조건 돌리기 (Colab · 아무 GPU 컴퓨터) (11/28, 11/29 드라이브 저장 방식 고침)

조건 (데이터셋은 dataset_to_lerobot.py --out 으로 한 번 만든 것을 같이 씀):
  A  ACT        사진 + 서보 각도              → <data>/train
  B  ACT        사진 + 서보 각도 + 힘센서     → <data>/train_fsr
  C  Diffusion  사진 + 서보 각도              → <data>/train
  D  Diffusion  사진 + 서보 각도 + 힘센서     → <data>/train_fsr

실행:
  python src/policy_train.py A --data /content/remi_1128 --save /content/drive/MyDrive/remi_train/runs
  python src/policy_train.py A --data ... --print          lerobot-train 한 줄 명령만 보기
  python src/policy_train.py A --data ... --steps 200      속도 재기 (걸음당 시간이 찍힘)
하는 일:
  1) 학습은 이 컴퓨터 폴더(--work)에. lerobot 이 checkpoints/last 를 바로가기(심볼릭 링크)로 만드는데
     구글 드라이브·윈도우는 그걸 못 담아서, 드라이브에 바로 학습하면 안 됨
  2) --save-every 걸음(기본 10000)마다 모델 파일(pretrained_model, ACT 약 0.2GB · Diffusion 약 1GB)만 --save 로 복사.
     드라이브에서는 아무것도 지우지 않음: Colab 에서 드라이브 파일을 지우면 휴지통으로 가서 용량을 계속 차지함 (11/29).
     학습이 다 끝나도 드라이브에 ACT 약 1GB · Diffusion 약 4GB
  3) 같은 Colab 세션에서 다시 실행하면 이 컴퓨터의 체크포인트에서 그대로 이어서 (최적화 상태까지)
  4) Colab 이 끊겨서 새로 시작하면 --save 에 있는 가장 최근 모델에서 남은 걸음만큼 이어서 학습
     (모델 값은 이어지고 최적화 상태는 새로 시작. 걸음 번호는 드라이브 폴더 이름으로 이어짐)
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

CONDS = {
    "A": ("act", "train"),
    "B": ("act", "train_fsr"),
    "C": ("diffusion", "train"),
    "D": ("diffusion", "train_fsr"),
}
# 기록이 10 Hz 라서 (lerobot 기본값은 50 Hz 기준)
ACT_ARGS = ["--policy.chunk_size=10", "--policy.n_action_steps=10"]                    # 1초 묶음
DIFF_ARGS = ["--policy.horizon=16", "--policy.n_action_steps=8", "--policy.n_obs_steps=2",
             "--policy.drop_n_last_frames=7",                                         # = horizon − n_action_steps − n_obs_steps + 1
             "--policy.resize_shape=[320,180]", "--policy.crop_ratio=0.9",            # 640x360 → 320x180 로 줄이고 90% 무작위 자르기
             "--policy.noise_scheduler_type=DDIM", "--policy.num_inference_steps=10"]  # 로봇 노트북 CPU 에서도 1초 안에 뽑게
DEFAULTS = {"act": dict(steps=50000, batch=8), "diffusion": dict(steps=40000, batch=32)}


def steps_in(ckpt_dir):
    """checkpoints 폴더 안 숫자 폴더들 → [(걸음, 경로)] 작은 것부터. 'last' 바로가기와 복사 중(.tmp) 폴더는 뺌"""
    if not ckpt_dir.exists():
        return []
    out = []
    for p in ckpt_dir.iterdir():
        if p.is_dir() and not p.is_symlink() and re.fullmatch(r"\d+", p.name):
            out.append((int(p.name), p))
    return sorted(out)


def finished_steps(ckpt_dir):
    """다 쓴 체크포인트만: last(윈도우는 last.txt)가 가리키는 것까지 (없으면 가장 큰 것 하나는 쓰는 중일 수 있어 뺌)"""
    all_ = steps_in(ckpt_dir)
    last, last_txt = ckpt_dir / "last", ckpt_dir / "last.txt"
    target = None
    if last.is_symlink():
        target = int(Path(os.readlink(last)).name)
    elif last_txt.exists():
        target = int(last_txt.read_text().strip())
    if target is not None:
        return [(s, p) for s, p in all_ if s <= target]
    return all_[:-1]


# 윈도우는 관리자 권한 없이 심볼릭 링크를 못 만들어서 lerobot 이 체크포인트 저장 뒤 멈춤 (WinError 1314, 11/29 확인)
# → 윈도우에서는 last 바로가기 대신 checkpoints/last.txt 에 걸음 이름만 적게 바꿔서 lerobot-train 을 돌린다
WIN_LAUNCHER = r"""
import sys
from pathlib import Path
import lerobot.common.train_utils as tu
def _last(checkpoint_dir):
    p = Path(checkpoint_dir)
    (p.parent / "last.txt").write_text(p.name)
tu.update_last_checkpoint = _last
import lerobot.scripts.lerobot_train as lt
lt.update_last_checkpoint = _last
sys.argv = ["lerobot-train"] + sys.argv[1:]
lt.main()
"""


def common_args(cond, data, run_dir, steps, batch, save_every, device, workers, fp16):
    sub = CONDS[cond][1]
    args = [f"--dataset.repo_id=local/remi_1128_{sub}", f"--dataset.root={Path(data) / sub}", "--policy.push_to_hub=false"]
    if device:
        args.append(f"--policy.device={device}")
    args += [f"--batch_size={batch}", f"--steps={steps}", f"--save_freq={save_every}", "--log_freq=100",
             f"--num_workers={workers}", "--seed=1000", f"--output_dir={run_dir}", f"--job_name=remi_{cond}"]
    if fp16:
        args.append("--accelerator.mixed_precision=fp16")
    return args


def with_extra(cmd, extra):
    keys = {x.split("=", 1)[0] for x in extra if x.startswith("--")}
    return [c for c in cmd if c.split("=", 1)[0] not in keys] + list(extra)   # 붙인 옵션이 기본값을 대신함


def build_cmd(cond, data, run_dir, steps, batch, save_every, device, workers, fp16, extra):
    """처음부터"""
    policy = CONDS[cond][0]
    cmd = ["lerobot-train", f"--policy.type={policy}"] + (ACT_ARGS if policy == "act" else DIFF_ARGS)
    return with_extra(cmd + common_args(cond, data, run_dir, steps, batch, save_every, device, workers, fp16), extra)


def finetune_cmd(model_dir, cond, data, run_dir, steps, batch, save_every, device, workers, fp16, extra):
    """드라이브에 남은 모델에서 이어서 (정책 설정은 모델에 저장된 그대로)"""
    cmd = ["lerobot-train", f"--policy.path={model_dir}"]
    return with_extra(cmd + common_args(cond, data, run_dir, steps, batch, save_every, device, workers, fp16), extra)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cond", choices=sorted(CONDS))
    ap.add_argument("--data", required=True, help="dataset_to_lerobot.py --out 으로 만든 폴더 (train, train_fsr 가 들어 있는 곳)")
    ap.add_argument("--save", default=None, help="모델을 복사해 둘 곳 (Colab: 드라이브 폴더). 없으면 복사 안 함")
    ap.add_argument("--work", default="outputs/policy_train", help="학습 폴더 (이 컴퓨터 안)")
    ap.add_argument("--steps", type=int, default=None, help="전체 목표 걸음 (기본 ACT 50000 · Diffusion 40000)")
    ap.add_argument("--batch", type=int, default=None)
    ap.add_argument("--save-every", type=int, default=10000, help="이 걸음마다 저장·드라이브 복사")
    ap.add_argument("--device", default=None, help="cuda / cpu (기본 = lerobot 이 알아서)")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--fp16", action="store_true", help="T4 같은 GPU 에서 더 빠르게 (처음엔 끄고 시험)")
    ap.add_argument("--print", action="store_true", help="명령만 보기")
    ap.add_argument("--ema", action="store_true",
                    help="가중치 평균(EMA) 켜기 (11/29, 원래 Diffusion Policy 처럼). lerobot --ema.type=warmup "
                         "(inv_gamma 1 · power 0.75 · 최대 0.9999 = 원래 코드 기본값). 저장할 때 EMA 모델(pretrained_model_ema)만 복사")
    a, extra = ap.parse_known_args()                          # 모르는 옵션(--policy.xxx=… 등)은 lerobot-train 에 그대로 붙임
    if a.ema:
        extra = extra + ["--ema.type=warmup"]
    model_name = "pretrained_model_ema" if a.ema else "pretrained_model"   # --save 로 복사할 모델 폴더
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    policy = CONDS[a.cond][0]
    total = a.steps or DEFAULTS[policy]["steps"]
    batch = a.batch or DEFAULTS[policy]["batch"]
    extra = [x for x in extra if x != "--"]
    run_dir = Path(a.work) / a.cond
    base_file = Path(a.work) / f"{a.cond}_base.txt"           # 이번 학습이 몇 걸음째부터인지 (run_dir 안에 두면 lerobot 이 폴더가 있다고 멈춤)
    save_dir = Path(a.save) / a.cond / "checkpoints" if a.save else None
    args = (a.cond, a.data, run_dir)

    local = finished_steps(run_dir / "checkpoints")
    if local and base_file.exists():                          # 같은 세션: 그대로 이어서 (최적화 상태까지)
        base = int(base_file.read_text().strip())
        s, p = local[-1]
        cmd = ["lerobot-train", f"--config_path={p / 'pretrained_model' / 'train_config.json'}", "--resume=true"] + extra
        print(f"이 컴퓨터의 {base + s}걸음에서 그대로 이어서 학습")
    else:
        drive = steps_in(save_dir) if save_dir else []
        if run_dir.exists():                                  # 저장 전에 끊긴 폴더 (다시 만들어야 lerobot 이 시작함)
            shutil.rmtree(run_dir)
        if drive:
            base, p = drive[-1]
            if base >= total:
                print(f"드라이브에 이미 {base}걸음 모델이 있어요 (목표 {total}). 학습 끝 → 8번 칸(평가)으로")
                return
            cmd = finetune_cmd(p / model_name, *args, total - base, batch, a.save_every,
                               a.device, a.workers, a.fp16, extra)
            print(f"드라이브의 {base}걸음 모델에서 이어서 학습 (남은 {total - base}걸음)")
        else:
            base = 0
            cmd = build_cmd(*args, total, batch, a.save_every, a.device, a.workers, a.fp16, extra)
        if not a.print:
            base_file.parent.mkdir(parents=True, exist_ok=True)
            base_file.write_text(str(base))
    print(" ".join(cmd), flush=True)
    if a.print:
        return

    copied = set()                                            # 이번 실행에서 이미 올린 걸음

    def sync():
        """다 쓴 체크포인트의 모델 파일만 드라이브로 (드라이브에선 안 지움), 이 컴퓨터의 옛 체크포인트는 지움
        11/29: 공유 폴더(바로가기)에 쓰면 Colab 이 방금 만든 폴더를 못 봐서 dst.exists() 가 계속 False →
        1분마다 같은 이름 폴더를 새로 만들고 다시 복사함 (B 폴더 22개 사고). → 한 번 올린 건 기억해서 다시 안 올림"""
        done = finished_steps(run_dir / "checkpoints")
        for s, p in done:
            if save_dir and (base + s) not in copied:
                dst = save_dir / f"{base + s:06d}"
                if dst.exists():
                    copied.add(base + s)
                    continue
                if True:
                    try:
                        tmp = save_dir / f"{base + s:06d}.tmp"
                        if tmp.exists():                     # 지난번에 복사하다 끊긴 것 (드라이브는 덮어쓰기)
                            shutil.copytree(p / model_name, tmp / model_name, dirs_exist_ok=True)
                        else:
                            shutil.copytree(p / model_name, tmp / model_name)
                        tmp.rename(dst)
                        copied.add(base + s)
                        print(f"\n[드라이브 저장] {base + s}걸음 모델 → {dst}", flush=True)
                    except Exception as e:                   # 드라이브가 잠깐 안 될 때도 학습은 계속
                        print(f"\n[드라이브 저장 실패, 다음에 다시] {e}", flush=True)
                        return
        for s, p in done[:-1]:                               # 이 컴퓨터 디스크 (Diffusion 한 개 3GB) — 가장 최근 것만 남김
            shutil.rmtree(p, ignore_errors=True)

    stop = threading.Event()

    def loop():
        while not stop.wait(60):
            sync()

    if save_dir and "/remi_train/" in str(save_dir).replace("\\", "/"):
        print("⚠️ --save 가 공유 폴더(remi_train) 안이에요. 다른 사람 계정이면 같은 이름 폴더가 여러 개 생길 수 있어요 "
              "→ 자기 드라이브(/content/drive/MyDrive/remi_runs) 권장", flush=True)
    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)               # 폴더는 시작할 때 한 번만 만든다
    threading.Thread(target=loop, daemon=True).start()
    log = (Path(a.save) / a.cond / "train_log.txt") if a.save else None
    t0 = time.time()
    if os.name == "nt":
        run = [sys.executable, "-X", "utf8", "-c", WIN_LAUNCHER] + cmd[1:]
    else:
        here = str(Path(sys.executable).parent)               # 가상환경이면 lerobot-train 이 python 옆(bin)에 있음
        exe = shutil.which("lerobot-train", path=here + os.pathsep + os.environ.get("PATH", ""))
        if not exe:
            sys.exit("lerobot-train 을 못 찾아요 → pip install \"lerobot[dataset,training,diffusion]==0.7.0\"")
        run = [exe] + cmd[1:]
    with subprocess.Popen(run, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                          encoding="utf-8", errors="replace") as proc:
        buf, last_bar, last_write = [], 0.0, time.time()

        def write_log():
            # Colab 의 드라이브는 파일을 닫아야 올라감 (11/29: 열어 둔 채 쓰면 학습이 끝날 때까지 드라이브에 안 보임)
            # → 1분마다 열고 쓰고 닫는다
            nonlocal buf, last_write
            if log and buf:
                try:
                    with open(log, "a", encoding="utf-8") as f:
                        f.writelines(buf)
                    buf = []
                except Exception as e:                       # 드라이브가 잠깐 안 될 때도 학습은 계속
                    print(f"[로그 저장 실패, 다음에 다시] {e}", flush=True)
            last_write = time.time()

        for line in proc.stdout:
            if "Training:" in line and "|" in line:          # 진행 막대는 0.1초마다 한 줄 → 30초에 한 번만 (Colab 화면·로그가 수만 줄 되지 않게)
                if time.time() - last_bar < 30:
                    continue
                last_bar = time.time()
            print(line, end="", flush=True)
            buf.append(line)
            if time.time() - last_write > 60:
                write_log()
        write_log()
    stop.set()
    sync()                                                    # 마지막 체크포인트까지
    print(f"\n끝 (코드 {proc.returncode}, {(time.time() - t0) / 60:.1f}분)" + (f" · 모델 → {save_dir}" if save_dir else ""))
    sys.exit(proc.returncode)


if __name__ == "__main__":
    main()
