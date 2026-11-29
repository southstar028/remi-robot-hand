"""깎은 손바닥 판·손목 받침(cad/*_cut_v1.step)을 SolidWorks 손 조립에 넣고, 원래 두 부품은 숨기기 — pywin32

  python sim/design/sw_insert_cut.py [조립 경로]       (기본 C:\\capstone\\R_AHand_URDF.SLDASM, 열려 있어야 함)
  python sim/design/sw_insert_cut.py --undo           원래 부품 다시 보이기 (넣은 깎은 부품은 SolidWorks에서 직접 삭제)

- 넣는 방식은 sw_insert_base.py 와 같음: STEP → 레포 밖 C:\\capstone\\cad\\*.SLDPRT → 바운딩 박스 중심에 놓아 손 원점과 맞춤
- 원래 부품은 숨기기만 함 (삭제 아님). 조립 파일은 저장하지 않음
- 주의: 깎은 모양은 엄지를 3 mm 띄운 상태 기준 — SolidWorks 조립 속 엄지는 원래 높이라 3 mm 어긋나 보임
"""
import sys
from pathlib import Path

import pythoncom
import win32com.client as w
from win32com.client import VARIANT

HERE = Path(__file__).resolve().parent
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
ASM = Path(ARGS[0]) if ARGS else Path(r"C:\capstone\R_AHand_URDF.SLDASM")
CUTS = {"R-Hand_Plate": HERE / "cad" / "R-Hand_Plate_cut_v1.step",
        "R-Wrist_Interface": HERE / "cad" / "R-Wrist_Interface_cut_v1.step"}
SW_DIR = Path(r"C:\capstone\cad")


def v(x):
    return x() if callable(x) else x


def ref_int():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def originals(asm):
    """조립 안(하위 조립 포함)의 원래 손바닥 판·손목 받침 부품"""
    out = []
    for c in asm.GetComponents(False) or []:
        nm = v(c.Name2)
        leaf = nm.split("/")[-1]
        if "_cut_v1" in leaf:
            continue
        for key in CUTS:
            if leaf.startswith(key):
                out.append(c)
    return out


def main():
    import cadquery as cq
    sw = w.GetActiveObject("SldWorks.Application")
    asm = sw.GetOpenDocumentByName(str(ASM))
    if asm is None:
        raise SystemExit(f"조립이 열려 있지 않음: {ASM}")
    title = v(asm.GetTitle)

    if "--undo" in sys.argv:
        for c in originals(asm):
            c.Visible = 1
            print("다시 보임:", v(c.Name2))
        v(asm.GraphicsRedraw2)
        return

    SW_DIR.mkdir(parents=True, exist_ok=True)
    saved = []
    for key, step in CUTS.items():
        out = SW_DIR / (step.stem + ".SLDPRT")
        if not (out.exists() and out.stat().st_mtime >= step.stat().st_mtime):
            part = sw.LoadFile4(str(step), "r", sw.GetImportFileData(str(step)), ref_int())
            if part is None or v(part.GetType) != 1:
                raise SystemExit(f"{step.name}: 부품으로 열리지 않음")
            e, wn = ref_int(), ref_int()
            if not part.Extension.SaveAs(str(out), 0, 1, VARIANT(pythoncom.VT_DISPATCH, None), e, wn):
                raise SystemExit(f"{out.name} 저장 실패 (오류 {e.value})")
        # AddComponent5 는 부품이 열려 있어야 함 → 조용히 열어 둠 (이미 열려 있으면 그대로)
        if sw.GetOpenDocumentByName(str(out)) is None:
            sw.OpenDoc6(str(out), 1, 1, "", ref_int(), ref_int())
        saved.append((key, step, out))
        print("부품:", out)

    asm = sw.ActivateDoc3(title, False, 0, ref_int())
    have = {v(c.Name2).split("-")[0] for c in asm.GetComponents(True) or []}
    for key, step, out in saved:
        if out.stem in have:
            print("이미 들어 있음:", out.stem)
            continue
        bb = cq.importers.importStep(str(step)).val().BoundingBox()
        comp = asm.AddComponent5(str(out), 0, "", False, "",
                                 (bb.xmin + bb.xmax) / 2000, (bb.ymin + bb.ymax) / 2000, (bb.zmin + bb.zmax) / 2000)
        if comp is None:
            raise SystemExit(f"{out.name}: 조립에 넣기 실패")
        # 곡면 부품은 SolidWorks 중심과 CadQuery 중심이 ~1 mm 달라서, 변환을 단위 행렬로 다시 맞춤
        mu = sw.GetMathUtility
        mu._FlagAsMethod("CreateTransform")
        comp.Transform2 = mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                     [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0, 0, 0, 0]))
        t = [round(x * 1000, 2) for x in comp.Transform2.ArrayData[9:12]]
        print("넣은 부품:", v(comp.Name2), "· 원점 어긋남(mm):", t)
    for c in originals(asm):
        c.Visible = 0
        print("숨김:", v(c.Name2))
    v(asm.EditRebuild3)
    v(asm.GraphicsRedraw2)


if __name__ == "__main__":
    main()
