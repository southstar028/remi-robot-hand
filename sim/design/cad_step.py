"""제작사 손 조립 STEP 읽기 — 부품 이름·모양을 손 기준 좌표(mm, 시뮬과 같음)로

STEP 파일은 레포에 두지 않는다 (Onshape에서 받은 것, 용량·라이선스). 경로는 환경변수 REMI_HAND_STEP 또는 인자로.
좌표: x = 손바닥 앞 · y = 검지 쪽 · z = 손가락 끝 쪽 (sim/AH_Right/mjcf 와 같음 — 엄지 부싱 (28.08, 24.5, 16.2~26.2) 로 확인, 11/20)
"""
import os
from pathlib import Path

from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

DEFAULT_STEP = Path.home() / "Downloads" / "R_AHand_URDF.step"


def step_path(p=None):
    return Path(p or os.environ.get("REMI_HAND_STEP") or DEFAULT_STEP)


def read_parts(path=None):
    """→ [(이름, OCP TopoDS_Shape(손 기준 위치로 옮긴 것), (xmin, ymin, zmin, xmax, ymax, zmax))]"""
    path = step_path(path)
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    if int(r.ReadFile(str(path))) != 1:
        raise RuntimeError(f"STEP 읽기 실패: {path}")
    r.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(lab):
        n = TDataStd_Name()
        return n.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), n) else "?"

    out = []

    def walk(lab, loc, nm):
        if tool.IsAssembly_s(lab):
            comps = TDF_LabelSequence()
            tool.GetComponents_s(lab, comps)
            for i in range(1, comps.Length() + 1):
                c = comps.Value(i)
                ref = TDF_Label()
                tool.GetReferredShape_s(c, ref)
                walk(ref, loc.Multiplied(tool.GetLocation_s(c)), name(c))
        else:
            shp = tool.GetShape_s(lab).Moved(loc)
            b = Bnd_Box()
            BRepBndLib.Add_s(shp, b)
            if not b.IsVoid():
                out.append((nm.split(" / ")[0], shp, b.Get()))

    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), name(roots.Value(i)))
    return out


def thumb_parts(parts, zmax=40.0, xmin=-20.0):
    """엄지 받침 쪽 부품 (손바닥 아래쪽, 다른 손가락 서보·프레임보다 아래 z < 40 mm). 손목 받침·손바닥 판 제외"""
    keep = []
    for nm, shp, bb in parts:
        if "Wrist_Interface" in nm or "Hand_Plate" in nm or "Shell" in nm:
            continue
        if bb[5] <= zmax and bb[0] >= xmin:
            keep.append((nm, shp, bb))
    return keep
