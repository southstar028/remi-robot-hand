"""시범 기록에서 Y/N(성공/실패) 표시가 빠진 잡기 채우기 (11/18) — 기록 파일을 보내기 전에 한 번

  python src/demo_fix_labels.py                    가장 최근 기록에서 빠진 잡기를 하나씩 물어봄 (y / n, 엔터 = 건너뛰기)
  python src/demo_fix_labels.py src/logs/demo_1118_173513.json      기록을 골라서
  python src/demo_fix_labels.py --set 7=y 15=n     물어보지 않고 바로 (잡기 번호=y/n). 이미 표시된 잡기도 고칠 수 있음

처음 고칠 때 원본을 demo_….json.bak 으로 남긴다. 고친 잡기에는 note 에 "사후 표시"가 붙는다.
"""
import argparse
import json
import shutil
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).parent
OBJECTS_KO = {1: "컵", 2: "페트병", 3: "공", 4: "큐브", 5: "텀블러", 6: "야구공"}   # demo_recorder.py 와 같게
YES, NO = ("y", "ㅛ", "yes", "성공"), ("n", "ㅜ", "no", "실패")


def show(eps):
    for k, e in eps.items():
        dur = (e["end_t"] - e["start_t"]) if e.get("end_t") is not None else None
        mark = {True: "성공", False: "실패", None: "표시 없음 ←"}[e["success"]]
        print(f"  잡기 {k:>3}  {OBJECTS_KO.get(e['object'], '?'):4s}  {'' if dur is None else f'{dur:4.1f}초'}  {mark}")


def main():
    ap = argparse.ArgumentParser(description="Y/N 빠진 잡기 채우기")
    ap.add_argument("json", nargs="?", help="demo_*.json (또는 .csv). 없으면 src/logs 의 가장 최근 기록")
    ap.add_argument("--set", nargs="+", default=None, help="예: 7=y 15=n")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass

    if args.json:
        path = Path(args.json).with_suffix(".json")
    else:
        found = sorted((HERE / "logs").glob("demo_*.json"), key=lambda p: p.stat().st_mtime)
        if not found:
            sys.exit("src/logs 에 demo_*.json 기록이 없어요")
        path = found[-1]
    if not path.exists():
        sys.exit(f"파일이 없어요: {path}")
    with open(path, encoding="utf-8") as f:
        meta = json.load(f)
    eps = meta["episodes"]
    print(f"{path.name} · 잡기 {len(eps)}번")
    show(eps)

    changes = {}
    if args.set:
        for item in args.set:
            k, _, v = item.partition("=")
            if k not in eps or v.lower() not in YES + NO:
                sys.exit(f"이해 못 했어요: {item} (예: 7=y)")
            changes[k] = v.lower() in YES
    else:
        missing = [k for k, e in eps.items() if e["success"] is None]
        if not missing:
            print("\n빠진 잡기가 없어요. 그대로 보내면 돼요")
            return
        print(f"\n표시 없는 잡기 {len(missing)}개 — 하나씩 물어볼게요")
        for k in missing:
            e = eps[k]
            while True:
                a = input(f"  잡기 {k} ({OBJECTS_KO.get(e['object'], '?')}) 성공했어요? y / n (모르면 엔터): ").strip().lower()
                if a == "":
                    break
                if a in YES + NO:
                    changes[k] = a in YES
                    break
    if not changes:
        print("바꾼 게 없어요")
        return

    bak = path.with_name(path.name + ".bak")
    if not bak.exists():
        shutil.copy2(path, bak)
    stamp = datetime.now().strftime("%m/%d %H:%M")
    for k, ok in changes.items():
        eps[k]["success"] = ok
        eps[k]["note"] = f"사후 표시 ({stamp}, demo_fix_labels.py)"
    with open(path, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    vals = [e["success"] for e in eps.values()]
    print(f"\n저장했어요 ({len(changes)}개 고침, 원본은 {bak.name}) → 성공 {vals.count(True)} · 실패 {vals.count(False)} · 표시 없음 {vals.count(None)}")


if __name__ == "__main__":
    main()
