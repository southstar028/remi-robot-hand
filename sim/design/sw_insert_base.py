"""켜져 있는 SolidWorks의 손 조립에 받침 조각들을 원점 기준(손 좌표 그대로)으로 넣기 — pywin32 (SolidWorks API)

  python sim/design/sw_insert_base.py [조립 경로]        (기본: C:\\capstone\\R_AHand_URDF.SLDASM — 이미 열려 있어야 함)

1) sim/design/cad/thumb_base_v1_part*.step 을 하나씩 SolidWorks 부품으로 가져와 레포 밖 C:\\capstone\\cad\\ 에 .SLDPRT 저장
   (조각이 여럿인 STEP은 SolidWorks가 조립으로 열어서, 조각마다 따로 만든 STEP을 씀)
2) 손 조립으로 돌아가 원점·회전 없이 넣음 → 제작사 손 STEP과 좌표가 같아서 제자리
3) 손 조립 파일은 저장하지 않음 — 마음에 들면 SolidWorks에서 직접 저장, 아니면 넣은 부품을 삭제
"""
import sys
from pathlib import Path

import pythoncom
import win32com.client as w
from win32com.client import VARIANT

HERE = Path(__file__).resolve().parent
ASM = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(r"C:\capstone\R_AHand_URDF.SLDASM")
PIECES = sorted((HERE / "cad").glob("thumb_base_v1_part*.step"))
SW_DIR = Path(r"C:\capstone\cad")


def v(x):
    return x() if callable(x) else x


def ref_int():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def main():
    sw = w.GetActiveObject("SldWorks.Application")
    asm = sw.GetOpenDocumentByName(str(ASM))
    if asm is None:
        raise SystemExit(f"조립이 열려 있지 않음: {ASM}")
    asm_title = v(asm.GetTitle)
    SW_DIR.mkdir(parents=True, exist_ok=True)

    saved = []
    for step in PIECES:
        out = SW_DIR / (step.stem + ".SLDPRT")
        if out.exists() and out.stat().st_mtime >= step.stat().st_mtime:   # 이미 만든 부품 파일은 그대로 씀
            saved.append(out)
            print("있는 부품 사용:", out)
            continue
        part = sw.LoadFile4(str(step), "r", sw.GetImportFileData(str(step)), ref_int())
        if part is None or v(part.GetType) != 1:
            raise SystemExit(f"{step.name}: 부품으로 열리지 않음")
        out = SW_DIR / (step.stem + ".SLDPRT")
        e, wn = ref_int(), ref_int()
        ok = part.Extension.SaveAs(str(out), 0, 1, VARIANT(pythoncom.VT_DISPATCH, None), e, wn)
        if not ok:
            raise SystemExit(f"{out.name} 저장 실패 (오류 {e.value})")
        saved.append(out)
        print("부품 저장:", out)

    import cadquery as cq
    asm = sw.ActivateDoc3(asm_title, False, 0, ref_int())
    # 같은 이름으로 이미 들어가 있는 조각은 빼고 다시 넣음
    for c in asm.GetComponents(True) or []:
        if v(c.Name2).split("-")[0] in {o.stem for o in saved}:
            asm.Extension.SelectByID2(f"{v(c.Name2)}@{asm_title}", "COMPONENT", 0, 0, 0, False, 0,
                                      VARIANT(pythoncom.VT_DISPATCH, None), 0)
            asm.EditDelete()
            print("뺌:", v(c.Name2))
    for step, out in zip(PIECES, saved):
        # AddComponent5 는 부품의 바운딩 박스 중심을 (x, y, z)에 놓음 → 중심 좌표(m)를 주면 원점이 손 원점과 맞음
        bb = cq.importers.importStep(str(step)).val().BoundingBox()
        cx, cy, cz = (bb.xmin + bb.xmax) / 2000, (bb.ymin + bb.ymax) / 2000, (bb.zmin + bb.zmax) / 2000
        comp = asm.AddComponent5(str(out), 0, "", False, "", cx, cy, cz)
        if comp is None:
            raise SystemExit(f"{out.name}: 조립에 넣기 실패")
        t = [round(x * 1000, 2) for x in comp.Transform2.ArrayData[9:12]]
        print("넣은 부품:", v(comp.Name2), "· 원점 어긋남(mm):", t)
    v(asm.EditRebuild3)
    for out in saved:                      # 따로 열린 부품 창은 닫기 (조립 안에서는 그대로 남음)
        sw.CloseDoc(out.name)


if __name__ == "__main__":
    main()
