"""SolidWorks 손 조립을 엄지 받침 회전 구조 v2(최종 형상)로 바꾸기 — pywin32

  python sim/design/sw_build_final.py            넣기 + 숨기기
  python sim/design/sw_build_final.py --undo     숨긴 것 다시 보이기 + 넣은 v2 부품 숨기기

넣는 것: 돌아가는 덩어리(엄지 덩어리 3 mm 띄움 + 받침 v2) C:\\capstone\\cad\\thumb_rot_group_v2.step (export_rot_group.py)
         고정 부품(브래킷·축 핀·부싱·멈춤 핀·웜·서보) sim/design/cad/thumb_mech_v2_fixed.step
숨기는 것: 원래 엄지 덩어리(손 STEP 안) · 받침 v1 두 조각 · 연습용 원판 '엄지 받침' · 깎은 손바닥 판·손목 받침(_cut_*)은 빼고 원래 두 부품을 다시 보이게 함 (11/25: 깎지 않기로)
조립 파일은 저장하지 않음.
"""
import sys
from pathlib import Path

import pythoncom
import win32com.client as w
from win32com.client import VARIANT

HERE = Path(__file__).resolve().parent
ASM = Path(r"C:\capstone\R_AHand_URDF.SLDASM")
sys.path.insert(0, str(HERE))
from export_rot_group import FIX_OUT as FIX, OUT as ROT, WORM_OUT as WORM, VER   # noqa: E402  (최신 판)
OLD = tuple(f"{p}_{v}{s}" for v in ("v2", "v2b", "v2c", "v2d", "v2e", "v2f", "v2g", "v2h", "v2i", "v2j", "v2k", "v2l") if v != VER
            for p in ("thumb_rot_group", "thumb_mech", "thumb_worm") for s in (".", "_", "-"))   # 예전 판 이름 — 조립에서 뺌
IDENT = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0, 0, 0, 0]


def v(x):
    return x() if callable(x) else x


def ref_int():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def set_xform(sw, comp, arr):
    mu = sw.GetMathUtility
    mu._FlagAsMethod("CreateTransform")
    comp.Transform2 = mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, list(map(float, arr))))


def is_thumb_box(box_m):
    """손 STEP 속 부품이 엄지 덩어리인지 (thumb_interference.is_thumb 과 같은 기준, mm)"""
    b = [x * 1000 for x in box_m]
    cx, cz = (b[0] + b[3]) / 2, (b[2] + b[5]) / 2
    return (cz < 47 and cx > -15) or (cx > 40 and cz < 100)


def insert(sw, asm, step, tag):
    """STEP을 불러와 조립에 원점 기준으로 넣음 (이미 있으면 그대로)"""
    for c in asm.GetComponents(True) or []:
        if v(c.Name2).startswith(tag):
            print("이미 들어 있음:", v(c.Name2))
            return c
    doc = sw.LoadFile4(str(step), "r", sw.GetImportFileData(str(step)), ref_int())
    # 조각 여러 개 STEP: 경로 없는 감싸는 조립을 돌려줌 → 실제 3D Interconnect 문서("<이름>.step", …\IC~~\…SLDASM)를 찾음
    path = None
    d = sw.GetFirstDocument
    while d is not None:
        if v(d.GetTitle) == step.name and v(d.GetPathName):
            path = v(d.GetPathName)
        d = d.GetNext
    if not path and doc is not None and v(doc.GetType) == 1:
        # 조각 하나 STEP: 부품으로 열림 → 레포 밖에 .SLDPRT 로 저장해서 씀 (sw_insert_base.py 와 같은 방식)
        out = Path(r"C:\capstone\cad") / (step.stem + ".SLDPRT")
        e, wn = ref_int(), ref_int()
        if not doc.Extension.SaveAs(str(out), 0, 1, VARIANT(pythoncom.VT_DISPATCH, None), e, wn):
            raise SystemExit(f"{out.name} 저장 실패 (오류 {e.value})")
        path = str(out)
    if not path:
        raise SystemExit(f"불러온 문서를 못 찾음: {step.name}")
    asm = sw.ActivateDoc3(v(asm.GetTitle), False, 0, ref_int())
    comp = asm.AddComponent5(path, 0, "", False, "", 0.0, 0.0, 0.0)
    if comp is None:
        raise SystemExit(f"조립에 넣기 실패: {path}")
    set_xform(sw, comp, IDENT)
    print("넣음:", v(comp.Name2))
    return comp


def in_frame(nm, leaf):
    """원래 손바닥 판·손목 받침 (깎은 판 말고)"""
    return nm.startswith("R_AHand_URDF.step") and "_cut_" not in leaf         and leaf.startswith(("R-Hand_Plate", "R-Wrist_Interface"))


def main():
    sw = w.GetActiveObject("SldWorks.Application")
    asm = sw.GetOpenDocumentByName(str(ASM))
    if asm is None:
        raise SystemExit(f"조립이 열려 있지 않음: {ASM}")
    undo = "--undo" in sys.argv
    hidden = 0
    for c in asm.GetComponents(False) or []:
        nm = v(c.Name2)
        leaf = nm.split("/")[-1]
        old_top = leaf.startswith("thumb_base_v1") or leaf.startswith("엄지 받침")
        in_hand = nm.startswith("R_AHand_URDF.step") and "/" in nm and "Wrist_Interface" not in leaf \
            and "Hand_Plate" not in leaf
        thumb = False
        if in_hand:
            box = c.GetBox(False, False)
            thumb = box is not None and is_thumb_box(box)
        if old_top or thumb:
            c.Visible = 1 if undo else 0
            hidden += 1
        # 11/25: 손바닥 판·손목 받침은 깎지 않음 → 원래 부품 다시 보이기
        if in_frame(nm, leaf):
            c.Visible = 1
        if undo and leaf.startswith(("thumb_rot_group_v2", "thumb_mech_v2", "thumb_worm_v2")):
            c.Visible = 0
    print(("다시 보임" if undo else "숨김"), hidden, "개")
    # 첫 시도에서 잘못 들어간 부품(Rotule_Lever.step-*) 빼기 — 확인 창 없이 API로
    for c in asm.GetComponents(True) or []:
        if v(c.Name2).startswith(("Rotule_Lever.step", "R-Hand_Plate_cut", "R-Wrist_Interface_cut"))                 or (not undo and v(c.Name2).startswith(OLD)):
            asm.Extension.SelectByID2(f"{v(c.Name2)}@{v(asm.GetTitle)}", "COMPONENT", 0, 0, 0, False, 0,
                                      VARIANT(pythoncom.VT_DISPATCH, None), 0)
            asm.Extension.DeleteSelection2(0)
            print("뺌:", v(c.Name2))
    if not undo:
        insert(sw, asm, ROT, ROT.stem)
        asm = sw.GetOpenDocumentByName(str(ASM))
        insert(sw, asm, FIX, FIX.stem)
        asm = sw.GetOpenDocumentByName(str(ASM))
        insert(sw, asm, WORM, WORM.stem)
    asm = sw.ActivateDoc3(v(sw.GetOpenDocumentByName(str(ASM)).GetTitle), False, 0, ref_int())
    v(asm.EditRebuild3)
    v(asm.GraphicsRedraw2)


if __name__ == "__main__":
    main()
