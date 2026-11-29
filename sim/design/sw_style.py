"""SolidWorks 조립에서 엄지 받침 회전 구조 부품만 색깔을 바꾸고 브래킷을 반투명하게 — 한눈에 보이게 (GIF 녹화 전에)

  python sim/design/sw_style.py            색 입히기
  python sim/design/sw_style.py --undo     원래대로 (부품 색 지우기)

부품 (thumb_mech_v2.py · export_rot_group.py 이름 규칙):
  받침 2조각 (thumb_rot_group_*/base_v2_*)        주황
  웜 + 웜 축 (thumb_worm_*)                        노랑
  축 핀 (thumb_mech_*_fixed/fixed_1)               빨강
  웜 서보 SCS0009 외형 (fixed_3)                   남색
  멈춤 핀 (fixed_4)                                보라
  고정 브래킷 (fixed_5)                            하늘색 · 반투명 60% (웜·웜휠이 안에서 도는 게 보이게)
조립 파일은 저장하지 않음 — 저장은 사람이 화면 보고 직접
"""
import re
import sys
from pathlib import Path

import pythoncom
from win32com.client import VARIANT

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sw_build_final as sb  # noqa: E402

# (이름에 들어 있는 글자, 최상위 부품 이름 앞부분, (R, G, B), 투명도 0~1, 설명)
STYLE = [
    ("base_v2_", "thumb_rot_group_", (0.95, 0.50, 0.15), 0.0, "받침"),
    ("thumb_worm_", "thumb_worm_", (0.95, 0.80, 0.10), 0.0, "웜 + 웜 축"),
    ("fixed_1", "thumb_mech_", (0.85, 0.15, 0.15), 0.0, "축 핀"),
    ("fixed_3", "thumb_mech_", (0.15, 0.25, 0.60), 0.0, "웜 서보"),
    ("fixed_4", "thumb_mech_", (0.60, 0.25, 0.80), 0.0, "멈춤 핀"),
    ("fixed_5", "thumb_mech_", (0.45, 0.75, 1.00), 0.6, "고정 브래킷"),
]


def props(rgb, transparency):
    # [R, G, B, 주변광, 확산, 반사, 광택, 투명도, 발광]
    return VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, [*rgb, 0.6, 0.8, 0.3, 0.3, transparency, 0.0])


def main():
    import win32com.client as w
    sw = w.GetActiveObject("SldWorks.Application")
    asm = sw.GetOpenDocumentByName(str(sb.ASM))
    if asm is None:
        raise SystemExit(f"조립이 열려 있지 않음: {sb.ASM}")
    undo = "--undo" in sys.argv
    done = []
    for c in asm.GetComponents(False) or []:
        nm = sb.v(c.Name2)
        top, leaf = nm.split("/")[0], nm.split("/")[-1]
        for key, top_key, rgb, tr, label in STYLE:
            hit = re.match(key + r"(\D|$)", leaf) if key.startswith("fixed_") else key in leaf
            if hit and top.startswith(top_key) and sb.VER in top:
                if undo:
                    c.RemoveMaterialProperty2(2, VARIANT(pythoncom.VT_DISPATCH, None))
                else:
                    c.SetMaterialPropertyValues2(props(rgb, tr), 2, VARIANT(pythoncom.VT_DISPATCH, None))
                done.append(f"{label}: {nm}")
    sb.v(asm.GraphicsRedraw2)
    print(("색 지움" if undo else "색 입힘"), len(done), "개")
    for d in done:
        print("  ", d)


if __name__ == "__main__":
    main()
