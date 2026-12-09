"""11/28 데이터셋 규칙을 한 곳에 (11/28)

누가 조종했나(logs/who_1128.txt), 뺄 잡기(logs/exclude_1128.txt), 학습/테스트 나누기를 여기서만 정한다.
변환기(dataset_to_lerobot.py), 오프라인 평가(policy_eval_offline.py), 발표 그림(make_final_figs.py)이 모두 이걸 불러서
같은 잡기를 같은 사람으로 센다.

who_1128.txt 한 줄:   demo_1128_173000  op1  1바퀴 ...      (세 번째 칸이 "연습"이면 파일 전체를 안 씀)
exclude_1128.txt 한 줄 (# 뒤는 설명):
  demo_1128_173000  68          이 잡기 하나
  demo_1128_185049  107-118:4   이 번호 사이의 큐브(4)만
  demo_1128_193524  obj=3       이 파일의 공(3) 전부
"""
import json
import re
from collections import OrderedDict, defaultdict
from pathlib import Path

import numpy as np

LOGS = Path(__file__).parent / "logs"
WHO_FILE = "who_1128.txt"
EXCLUDE_FILE = "exclude_1128.txt"
OBJECTS = {1: "cup", 2: "bottle", 3: "ball", 4: "cube", 5: "tumbler", 6: "baseball"}
OBJECTS_KO = {1: "컵", 2: "페트병", 3: "공", 4: "큐브", 5: "텀블러", 6: "야구공"}
TEST_PER_OBJECT = 20             # 물체마다 테스트로 떼어 둘 잡기 수
SEED = 1128                      # 테스트 고르기 시드 (바꾸면 테스트가 달라짐 → 네 조건 모두 같은 값으로)

# ── 힘센서 보정 (11/29 정리: 큰 지터는 185049 #107~118 뿐, 나머지 의심 3개는 다시 쥔 모양이라 그대로) ──
# 학습 데이터(dataset_to_lerobot, B·D)와 로봇 실행(policy_run)이 똑같이 쓰도록 여기 한 곳에만 둔다. 10 Hz 기준.
FSR_MEDIAN = 5                   # 중앙값 필터 길이(장). 로봇에서는 앞으로 올 값을 모르니 "지금까지 5장"의 중앙값
FSR_FLOOR = 50.0                 # 보정 뒤 이 값 이하는 0 (안 누름 0~4, 누르면 수백)
FSR_SWING_AMP = 40.0             # 한 장 사이 변화가 이만큼 넘으면 "크게 움직임"
FSR_SWING_WIN = 20               # 장 (= 2초)
FSR_SWING_MAX = 6                # 2초 안에 크게 움직인 방향이 이만큼 바뀌면 센서 오류
#   11/28 기록으로 정함: 지터 잡기 12개 중 8개 잡음 (못 잡은 4개는 거의 안 움직여 0~2번), 정상 454개 중 1개만 걸림


class FsrFilter:
    """힘센서 4개 보정: 지금까지 FSR_MEDIAN 장의 중앙값 → FSR_FLOOR 이하는 0. push(4개 값) → 보정한 4개"""

    def __init__(self, n=4):
        self.buf = []

    def push(self, raw):
        raw = np.nan_to_num(np.asarray(raw, dtype=np.float64), nan=0.0)
        self.buf.append(raw)
        self.buf = self.buf[-FSR_MEDIAN:]
        med = np.median(np.stack(self.buf), 0)
        return np.where(med <= FSR_FLOOR, 0.0, med)


def fsr_clean(seq):
    """잡기 하나의 힘센서 (N, 4) 10 Hz → 보정한 (N, 4). 로봇 실행 때와 같은 FsrFilter 를 순서대로 통과"""
    f = FsrFilter()
    return np.stack([f.push(r) for r in np.asarray(seq)]).astype(np.float32)


class FsrSwing:
    """센서 오류(빠르게 크게 오르내림) 찾기. push(보정 전 4개 값) → 오류인 손가락 번호 목록 (0 검지 · 1 중지 · 2 약지 · 3 엄지)"""

    def __init__(self, n=4):
        self.prev = None
        self.dirs = [[] for _ in range(n)]          # 손가락마다 최근 FSR_SWING_WIN 장의 큰 움직임 방향 (+1, −1, 0)

    def push(self, raw):
        raw = np.nan_to_num(np.asarray(raw, dtype=np.float64), nan=0.0)
        bad = []
        if self.prev is not None:
            for j, dx in enumerate(raw - self.prev):
                d = self.dirs[j]
                d.append(int(np.sign(dx)) if abs(dx) >= FSR_SWING_AMP else 0)
                del d[:-(FSR_SWING_WIN - 1)]
                big = [v for v in d if v]
                if sum(1 for a, b in zip(big, big[1:]) if a != b) >= FSR_SWING_MAX:
                    bad.append(j)
        self.prev = raw
        return bad


def read_who(path):
    """→ OrderedDict{파일 이름(demo_1128_173000): 사람}, 연습이라 뺀 파일 목록"""
    people, practice = OrderedDict(), []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if len(parts) < 2 or not re.fullmatch(r"demo_\d{4}_\d{6}", parts[0]):
            continue
        if len(parts) > 2 and parts[2].startswith("연습"):
            practice.append(parts[0])
            continue
        people[parts[0]] = parts[1]
    return people, practice


FSR_TAG = "[힘센서]"             # 이유가 이걸로 시작하는 줄 = 힘센서만 문제인 잡기 (11/29 엄지 빈손 값). A~D 모두 뺌 (11/29 확정).
                                 # skip_tags=(FSR_TAG,) 를 주면 이 잡기도 쓸 수 있지만 지금은 안 씀 (A+·C+ 는 안 하기로)


class Excludes:
    """exclude_1128.txt 를 읽어서 (파일, 잡기 번호, 물체) 가 빠지는지 알려 준다.
    skip_tags = 이 말로 시작하는 이유의 줄은 무시 (예: (FSR_TAG,) → 힘센서만 문제인 잡기도 씀)"""

    def __init__(self, path=None, skip_tags=()):
        self.rules = []                                    # (파일, 번호 처음, 번호 끝, 물체 또는 None, 이유)
        if path is None or not Path(path).exists():
            return
        for line in Path(path).read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(None, 2)
            if len(parts) < 2:
                continue
            stem, spec = parts[0], parts[1]
            reason = parts[2] if len(parts) > 2 else ""
            if any(reason.startswith(t) for t in skip_tags):
                continue
            m_obj = re.fullmatch(r"obj=(\d+)", spec)
            m_rng = re.fullmatch(r"(\d+)(?:-(\d+))?(?::(\d+))?", spec)
            if m_obj:
                self.rules.append((stem, None, None, int(m_obj.group(1)), reason))
            elif m_rng:
                a = int(m_rng.group(1))
                b = int(m_rng.group(2) or a)
                obj = int(m_rng.group(3)) if m_rng.group(3) else None
                self.rules.append((stem, a, b, obj, reason))
            else:
                raise ValueError(f"{path}: 이 줄을 못 읽어요 → {line}")

    def why(self, stem, ep, obj):
        """빠지면 이유(글), 아니면 None"""
        for s, a, b, o, reason in self.rules:
            if s != stem:
                continue
            if o is not None and o != obj:
                continue
            if a is None or a <= ep <= b:
                return reason or "제외 목록"
        return None


def grasps(logs=LOGS, who_path=None, exclude_path=None, include_failed=False, objects=None, skip_tags=()):
    """쓸 잡기 목록 → [dict(stem, ep, obj, name, person, success, start_t, end_t)], 뺀 것 {이유: 개수}

    기본은 성공(Y)만. include_failed 면 실패(N)도 (그래도 제외 목록은 뺌).
    skip_tags=(FSR_TAG,) 면 힘센서만 문제인 잡기도 넣음 (A+·C+ 의 train_all)."""
    logs = Path(logs)
    people, _ = read_who(who_path or logs / WHO_FILE)
    ex = Excludes(exclude_path or logs / EXCLUDE_FILE, skip_tags)
    out, skipped = [], defaultdict(int)
    for stem, person in people.items():
        meta_path = logs / f"{stem}.json"
        if not meta_path.exists():
            raise FileNotFoundError(f"{meta_path} 이 없어요 (기록 폴더 확인)")
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        for ep_s, info in sorted(meta["episodes"].items(), key=lambda kv: int(kv[0])):
            ep, obj = int(ep_s), int(info["object"])
            if objects and obj not in objects:
                skipped["다른 물체"] += 1
                continue
            if info.get("success") is None:
                skipped["표시 안 함(취소)"] += 1
                continue
            if info["success"] is False and not include_failed:
                skipped["실패"] += 1
                continue
            reason = ex.why(stem, ep, obj)
            if reason:
                skipped["제외 목록"] += 1
                continue
            out.append(dict(stem=stem, ep=ep, obj=obj, name=OBJECTS.get(obj, str(obj)), person=person,
                            success=bool(info["success"]), start_t=float(info["start_t"]),
                            end_t=float(info["end_t"])))
    return out, dict(skipped)


SPLIT_MODE = "proportional"     # 11/29: 사람마다 같은 수(equal)로 빼면 적게 잡은 사람은 학습에서 1/3이 빠짐 → 잡은 수에 비례


def split_test(items, per_object=TEST_PER_OBJECT, seed=SEED, mode=SPLIT_MODE):
    """물체마다 테스트 per_object 개를 뽑는다 → 각 item 에 item['split'] = 'train' / 'test'

    mode="proportional" (기본, 11/29): 사람마다 그 물체를 잡은 수에 비례해서 (가장 큰 나머지 순으로 반올림).
      예: 공 op1 73 · op2 22 · op3 22 → 12 · 4 · 4. 모든 사람이 같은 비율(약 17%)만 빠진다.
    mode="equal" (11/28 처음 방식): 사람마다 같은 수 (공 20 = 3명 → 7 · 7 · 6).
    한 사람 잡기가 몫보다 적으면 그 사람 것은 다 넣고 모자란 만큼 다른 사람에게서 더 뽑는다."""
    rng = np.random.default_rng(seed)
    person_order = list(OrderedDict.fromkeys(it["person"] for it in items))
    for it in items:
        it["split"] = "train"
    for obj in sorted({it["obj"] for it in items}):
        pool = {p: [it for it in items if it["obj"] == obj and it["person"] == p] for p in person_order}
        pool = {p: v for p, v in pool.items() if v}
        people = list(pool)
        total = sum(len(v) for v in pool.values())
        want = min(per_object, total)
        if mode == "proportional":
            exact = {p: want * len(pool[p]) / total for p in people}
            quota = {p: int(exact[p]) for p in people}
            for p in sorted(people, key=lambda p: exact[p] - quota[p], reverse=True)[: want - sum(quota.values())]:
                quota[p] += 1
        else:
            base, extra = divmod(want, len(people))
            lucky = set(np.array(people)[rng.permutation(len(people))[:extra]].tolist())
            quota = {p: base + (1 if p in lucky else 0) for p in people}
        short = 0
        for p in people:                                   # 몫보다 적은 사람
            if len(pool[p]) < quota[p]:
                short += quota[p] - len(pool[p])
                quota[p] = len(pool[p])
        while short:                                       # 모자란 몫은 남는 사람에게
            spare = [p for p in people if len(pool[p]) > quota[p]]
            p = spare[int(rng.integers(len(spare)))]
            quota[p] += 1
            short -= 1
        for p in people:
            for k in rng.choice(len(pool[p]), quota[p], replace=False):
                pool[p][int(k)]["split"] = "test"
    return items


def table(items, key="split"):
    """물체 × 사람 개수 표 (글)"""
    people = list(OrderedDict.fromkeys(it["person"] for it in items))
    lines = []
    for split in ("train", "test"):
        sel = [it for it in items if it.get(key, "train") == split]
        if not sel:
            continue
        lines.append(f"[{'학습' if split == 'train' else '테스트'} {len(sel)}]  " + "  ".join(f"{p:>4}" for p in people))
        for obj in sorted({it["obj"] for it in items}):
            row = [sum(1 for it in sel if it["obj"] == obj and it["person"] == p) for p in people]
            lines.append(f"  {OBJECTS_KO.get(obj, obj):<4}{sum(row):>4} = " + "  ".join(f"{n:>4}" for n in row))
    return "\n".join(lines)
