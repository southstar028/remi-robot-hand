"""Fusion 360 등에서 바로 열 수 있게 최종 손 전체를 STEP 하나로 — 원래 엄지 부품은 빼고 새 엄지·받침·웜 기구를 넣음

  python sim/design/export_full_step.py

결과: C:\\capstone\\cad\\R_AHand_thumb_{VER}_all.step (레포 밖 — STEP 은 레포에 안 올림, 노션·Fusion 허브에 올림)
덩어리 4개(컴포넌트)로 나눔 — Fusion 에서 '돌아가는 쪽'에 회전 조인트를 걸기 쉽게:
  hand            제작사 손에서 원래 엄지 부품(thumb_interference.is_thumb) 뺀 것. 손바닥 판·손목 받침은 깎지 않은 원본
  thumb_rotating  엄지 부품 40개(3 mm 띄움) + 받침 2조각  ← 회전축 점 (28.08, 24.5, 29.2) mm, 방향 (−0.5, 0, 0.866), 0 ~ −90°
  thumb_fixed     축 핀 · 멈춤 핀 · 웜 서보 · 브래킷
  worm            웜 (받침 각도의 40배로 돎)
좌표: mm, 손 기준 (x = 손바닥 앞 · y = 검지 쪽 · z = 손가락 끝 쪽). 제작사 부품: Pollen Robotics AmazingHand (CC BY 4.0)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_interference as ti  # noqa: E402
from export_rot_group import LIFT, VER   # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = Path(rf"C:\capstone\cad\R_AHand_thumb_{VER}_all.step")


def clean(nm):
    return "".join(c if c.isalnum() or c in "-_." else "_" for c in nm)[:40]


def main():
    import cadquery as cq
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    parts = cad_step.read_parts()
    lift = cq.Vector(0, 0, LIFT)
    hand, rot = cq.Assembly(name="hand"), cq.Assembly(name="thumb_rotating")
    n_hand = n_thumb = 0
    for nm, s, b in parts:
        shp = cq.Shape.cast(s)
        if ti.is_thumb(nm, b):
            n_thumb += 1
            rot.add(shp.translate(lift), name=f"thumb_{n_thumb}_{clean(nm)}", color=cq.Color(0.85, 0.85, 0.85))
        else:
            n_hand += 1
            hand.add(shp, name=f"{n_hand}_{clean(nm)}", color=cq.Color(0.6, 0.6, 0.62))
    for i, s in enumerate(cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()):
        rot.add(s.translate(lift), name=f"base_{i + 1}", color=cq.Color(0.95, 0.55, 0.2))
    fixed = cq.Assembly(name="thumb_fixed")
    for i, s in enumerate(cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_fixed_noworm.step")).val().Solids()):
        fixed.add(s, name=f"fixed_{i + 1}", color=cq.Color(0.35, 0.55, 0.85))
    worm = cq.Assembly(name="worm")
    worm.add(cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_worm.step")).val(), name="worm_part",
             color=cq.Color(0.8, 0.7, 0.2))
    top = cq.Assembly(name=f"R_AHand_thumb_{VER}")
    for a in (hand, rot, fixed, worm):
        top.add(a)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    top.export(str(OUT))
    print(f"저장: {OUT} ({OUT.stat().st_size / 2**20:.1f} MB) · 손 부품 {n_hand}개 · 엄지 부품 {n_thumb}개 + 받침 · 고정 부품 · 웜")


if __name__ == "__main__":
    main()
