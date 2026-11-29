"""SolidWorks용: 돌아가는 덩어리(엄지 덩어리 + 받침 v2)를 3 mm 띄운 손 좌표로 STEP 하나에 → C:\\capstone\\cad\\thumb_rot_group_v2.step

  python sim/design/export_rot_group.py

제작사 STEP 부품을 그대로 옮긴 것이라 레포가 아니라 레포 밖(C:\\capstone\\cad)에 저장 (용량·라이선스).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cad_step                  # noqa: E402
import thumb_interference as ti  # noqa: E402

HERE = Path(__file__).resolve().parent
VER = "v2l"     # v2b: 겹침 고침 · v2c: 위 부싱 민짜 + 보강 고리 · v2d: 웜·웜휠 톱니, 웜 따로 · v2e: 부싱 없앰(허브가 핀에 바로) + 네모 브래킷, 프레임 안 깎음 · v2f: 허브-판 이음을 나팔 기둥 한 덩어리로 · v2g: + 판 위 둥근 패드 · v2h: 패드 작게(나팔 15) + 엄지 관절 자리를 위에서 판 계단 홈으로 · v2i: 웜 서보·브래킷 겉 블록 수평 · v2j: 웜 서보 옆으로 눕힘 · v2k: 브래킷이 웜휠 자리를 다 감쌈(옆면 구멍 없앰) · v2l: 웜 축(서보 ↔ 웜 연결) 추가. 이름을 바꿔야 SolidWorks가 새 파일을 읽음
OUT = Path(rf"C:\capstone\cad\thumb_rot_group_{VER}.step")
FIX_OUT = Path(rf"C:\capstone\cad\thumb_mech_{VER}_fixed.step")
WORM_OUT = Path(rf"C:\capstone\cad\thumb_worm_{VER}.step")
LIFT = 3.0


def main():
    import cadquery as cq
    parts = cad_step.read_parts()
    lift = cq.Vector(0, 0, LIFT)
    asm = cq.Assembly()
    n = 0
    for nm, s, b in parts:
        if ti.is_thumb(nm, b):
            n += 1
            asm.add(cq.Shape.cast(s).translate(lift), name=f"thumb_{n}_{nm.replace(' ', '_')[:30]}")
    for i, s in enumerate(cq.importers.importStep(str(HERE / "cad" / "thumb_mech_v2_moving.step")).val().Solids()):
        asm.add(s.translate(lift), name=f"base_v2_{i + 1}")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    asm.export(str(OUT))
    import shutil
    shutil.copyfile(HERE / "cad" / "thumb_mech_v2_fixed_noworm.step", FIX_OUT)
    shutil.copyfile(HERE / "cad" / "thumb_mech_v2_worm.step", WORM_OUT)
    print(f"저장: {OUT} (엄지 부품 {n}개 + 받침 v2) · {FIX_OUT} (웜 뺀 고정 부품) · {WORM_OUT}")


if __name__ == "__main__":
    main()
