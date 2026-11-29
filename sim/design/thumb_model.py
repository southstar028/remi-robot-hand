"""엄지 받침을 돌린(또는 회전 관절을 단) 모델 만들기 — 원본 robot.xml 은 읽기만 하고 새 xml 글자를 만든다

엄지 받침 = 손바닥(r_wrist_interface)에 바로 붙은 엄지 부품 전부
  - 엄지 서보 body 2개: custom_servo_horn_4 (모터1, ID 7) · rotule_ball_8 (모터2, ID 8) — 아래 링크·손끝까지 통째로
  - 손바닥에 붙은 엄지 쪽 부품 모양(서보 2개 몸통·프레임·부싱 — z < 35 mm 인 것)
  - 엄지 링크 고리를 닫는 손바닥 쪽 점(site closing_1 (4)_2, closing_1 (4)_2_z)
이것들을 새 body "thumb_base" 안으로 옮기고, thumb_base 를 고정점(PIVOT) 기준으로 돌린다.

  make_xml(angle)                   손가락 방향 축(z)으로 angle° 돌려 고정
  make_xml(0, axis=..., hinge=True) 회전 관절 thumb_base + 위치 제어 모터 thumb_base (범위 −90~0°)

PIVOT = 엄지 뿌리 점 (site closing_1 (4)_2) = README 회전축안의 고정점 (28.1, 24.5, 26.2) mm 와 같은 점.
좌표: 모델 원래 좌표 (x = 손바닥 앞 · y = 검지 쪽 · z = 손가락 끝 쪽).
"""
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MJCF = HERE.parent / "AH_Right" / "mjcf"
ROBOT_XML = MJCF / "robot.xml"

PIVOT_MM = (28.0778, 24.5, 26.2)              # 엄지 뿌리 점 (closing_1 (4)_2)
THUMB_BODIES = ("custom_servo_horn_4", "rotule_ball_8")
THUMB_SITES = ("closing_1 (4)_2", "closing_1 (4)_2_z")
THUMB_GEOM_MAX_Z = 0.035                      # 손바닥 부품 중 이 높이(m)보다 아래 = 엄지 받침 부품
AXIS_Z = (0.0, 0.0, 1.0)                      # 손가락 방향
TILT_AXIS = (-math.sin(math.radians(30)), 0.0, math.cos(math.radians(30)))   # z에서 손등 쪽(−x)으로 30°


def _vec(s):
    return np.array([float(v) for v in s.split()])


def _fmt(v):
    return " ".join(f"{x:.9g}" for x in v)


def axis_quat(axis, deg):
    """축·각도 → 쿼터니언 (w x y z)"""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    h = math.radians(deg) / 2
    return np.array([math.cos(h), *(math.sin(h) * a)])


def make_xml(angle_deg=0.0, axis=AXIS_Z, pivot_mm=PIVOT_MM, hinge=False, hinge_range=(-90.0, 0.0),
             for_render=False, lift_mm=0.0):
    """→ xml 글자. meshdir 는 원본 그대로("assets") — 열 때 원본 mjcf 폴더 기준으로 연다 (thumb_gap.load_model_from_string)
    lift_mm: 엄지 받침 전체(엄지 덩어리 + 회전 중심)를 손가락 쪽(+z)으로 올림 — 방식 A (받침 판 두께만큼 띄움)"""
    tree = ET.parse(ROBOT_XML)
    root = tree.getroot()
    palm = root.find(".//body[@name='r_wrist_interface']")
    pivot = np.array(pivot_mm) / 1000.0

    base = ET.Element("body", name="thumb_base", pos=_fmt(pivot + np.array([0, 0, lift_mm / 1000.0])),
                      quat=_fmt([1, 0, 0, 0] if hinge else axis_quat(axis, angle_deg)))
    ET.SubElement(base, "inertial", pos="0 0 0", mass="1e-09", fullinertia="1e-09 1e-09 1e-09 0 0 0")
    if hinge:
        a = np.asarray(axis, float)
        ET.SubElement(base, "joint", name="thumb_base", type="hinge", axis=_fmt(a / np.linalg.norm(a)),
                      range=_fmt(np.radians(hinge_range)))

    moved = 0
    for el in list(palm):
        take = False
        if el.tag == "body" and el.get("name") in THUMB_BODIES:
            take = True
        elif el.tag == "site" and el.get("name") in THUMB_SITES:
            take = True
        elif el.tag == "geom" and el.get("mesh") != "r_wrist_interface":
            take = _vec(el.get("pos", "0 0 0"))[2] < THUMB_GEOM_MAX_Z
        if take:
            palm.remove(el)
            el.set("pos", _fmt(_vec(el.get("pos", "0 0 0")) - pivot))   # thumb_base 기준 위치로
            base.append(el)
            moved += 1
    if moved < 2 + len(THUMB_SITES):
        raise RuntimeError("엄지 받침 부품을 다 못 찾음 — 모델 확인 필요")
    palm.append(base)

    if hinge:
        act = root.find("actuator")
        ET.SubElement(act, "position", {"class": "mjcf", "name": "thumb_base", "joint": "thumb_base",
                                         "inheritrange": "1"})
    if for_render:                            # 그림용: 밝은 배경·조명·큰 화면
        vis = ET.SubElement(root, "visual")
        ET.SubElement(vis, "headlight", diffuse="0.6 0.6 0.6", ambient="0.35 0.35 0.35", specular="0 0 0")
        ET.SubElement(vis, "global", offwidth="1200", offheight="1200")
        asset = root.find("asset")
        ET.SubElement(asset, "texture", type="skybox", builtin="flat", rgb1="1 1 1", rgb2="1 1 1",
                      width="32", height="192")
        world = root.find("worldbody")
        ET.SubElement(world, "light", pos="0.6 0 0.4", dir="-1 0 -0.3", directional="true",
                      diffuse="0.35 0.35 0.35", castshadow="false")
    return ET.tostring(root, encoding="unicode")


def load(angle_deg=0.0, **kw):
    """→ MjModel (원본 mjcf 폴더 기준으로 메시를 찾는다)"""
    import mujoco
    cwd = os.getcwd()
    try:
        os.chdir(MJCF)
        return mujoco.MjModel.from_xml_string(make_xml(angle_deg, **kw))
    finally:
        os.chdir(cwd)


def save(text, path):
    """viewer 로 볼 수 있게 저장 — meshdir 를 저장 위치에서 원본 assets 까지의 상대 경로로 바꾼다"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    rel = os.path.relpath(MJCF / "assets", path.parent).replace("\\", "/")
    text = text.replace('meshdir="assets"', f'meshdir="{rel}"', 1)
    path.write_text('<?xml version="1.0" ?>\n<!-- sim/design/thumb_model.py 가 만든 파일 (원본: sim/AH_Right/mjcf/robot.xml) -->\n'
                    + text, encoding="utf-8")
    return path
