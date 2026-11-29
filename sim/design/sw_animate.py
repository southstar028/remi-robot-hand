"""SolidWorks 안에서 엄지 받침 회전 보여 주기 — 돌아가는 덩어리(thumb_rot_group_v2)를 회전축으로 돌림 (pywin32)

  python sim/design/sw_animate.py --check          −40° 로 돌려 위치가 계산과 맞는지 확인 후 0° 로 되돌림
  python sim/design/sw_animate.py                  0 → −90 → 0° 천천히 (SolidWorks 창에서 보기)
  python sim/design/sw_animate.py --gif            + 화면을 찍어 results/thumb_rot_anim.gif 저장
  python sim/design/sw_animate.py --gif --zoom all   화면을 받침·엄지·웜 기구 전체에 맞추고 녹화 (thumb_rot_anim.gif)
  python sim/design/sw_animate.py --gif --zoom mech --out thumb_worm_anim.gif   웜 기구에 확대해서 녹화
  python sim/design/sw_animate.py --gif --zoom keep --out thumb_wheel_anim.gif  지금 SolidWorks 화면 각도 그대로 녹화
  python sim/design/sw_animate.py --gif --view 2 --rot -25,25 --zoom mech --out thumb_wheel_anim.gif  뒤에서 비스듬히 웜휠
  python sim/design/sw_animate.py --gif --view 2 --rot 0,35 --zoom mech --out thumb_worm_anim.gif     뒤에서 웜휠 크게
  python sim/design/sw_animate.py --gif --view 4 --rot "90,0;0,90;-90,0;30,0;0,-20" --zoom mech --out thumb_worm_anim.gif
                                                    손바닥 쪽 위에서 웜을 가로로 (x90·y90·x−90 = 화면 안에서 90° 눕히기)
  (--view 1~8 표준 시점 · --rot "x,y;x,y…" 화면 기준 차례로 회전 °)
  (색·브래킷 반투명은 먼저 python sim/design/sw_style.py)
  python sim/design/sw_animate.py --angle -40      그 각도로 두고 끝

회전축: 중심 (28.08, 24.5, 26.2 + 3) mm, 방향 (−0.5, 0, 0.866) · − 각도 = 손바닥 쪽 (시뮬·CadQuery 계산과 같은 방향)
조립 파일은 저장하지 않음. 끝나면 0° 로 돌려놓음 (--angle 제외)
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sw_build_final as sb      # noqa: E402
import thumb_base_cad as tb      # noqa: E402

HERE = Path(__file__).resolve().parent
LIFT = 3.0
PIV = (np.array(tb.PIVOT) + [0, 0, LIFT]) / 1000.0      # m
AX = np.array(tb.AXIS) / np.linalg.norm(tb.AXIS)


def rot_matrix(deg, axis=None):
    """축(기본 AX) 둘레 deg 회전 (오른손 법칙, 열벡터 p' = R p)"""
    t = math.radians(deg)
    x, y, z = AX if axis is None else np.asarray(axis) / np.linalg.norm(axis)
    c, s, C = math.cos(t), math.sin(t), 1 - math.cos(t)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def sw_array(deg, pivot=None, axis=None):
    """SolidWorks MathTransform 배열: 회전 9개(행 우선, 행벡터 규칙 p' = p·R + T 이므로 R의 전치) + 이동 3 + 배율 1 + 0 3개"""
    piv = PIV if pivot is None else pivot
    R = rot_matrix(deg, axis)
    T = piv - R @ piv
    return list(R.T.flatten()) + list(T) + [1.0, 0.0, 0.0, 0.0]


def worm_axis():
    """웜 축 (손 좌표, m): 가운데 · 방향"""
    import thumb_mech_v2 as mv
    s_end = mv.S_PLATE + mv.HUB_L
    d1 = mv.WORM_OD - 2 * mv.M
    wc = mv.on_axis(s_end - mv.WHEEL_T / 2, lifted=True) + (mv.M * mv.Z / 2 + d1 / 2) * mv.E1
    return wc / 1000.0, np.array(mv.E2), mv.WORM_DIR * mv.Z


def find_comp(asm, stem, need=True):
    for c in asm.GetComponents(True) or []:
        if sb.v(c.Name2).startswith(stem):
            return c
    if need:
        raise SystemExit(f"조립에 {stem} 가 없음 — 먼저 sw_build_final.py")
    return None


def find_rot(asm):
    return find_comp(asm, sb.ROT.stem)


_WORM = {}


def set_angle(sw, asm, comp, deg):
    sb.set_xform(sw, comp, sw_array(deg))
    if "comp" not in _WORM:                                   # 웜이 따로 들어 있으면 같이 돌림 (받침 θ → 웜 40θ)
        _WORM["comp"] = find_comp(asm, sb.WORM.stem, need=False)
        _WORM["axis"] = worm_axis()
    w = _WORM["comp"]
    if w is not None:
        wc, e2, k = _WORM["axis"]
        sb.set_xform(sw, w, sw_array(k * deg, pivot=wc, axis=e2))
    sb.v(asm.GraphicsRedraw2)


def zoom_to(sw, asm, what):
    """화면 맞추기: 'mech' = 웜 기구(고정 부품 + 웜) · 'all' = + 돌아가는 덩어리(엄지 전체)"""
    import pythoncom
    from win32com.client import VARIANT
    asm._FlagAsMethod("ViewZoomtofit2")
    asm.ViewZoomtofit2()
    asm.ClearSelection2(True)
    keys = ("thumb_mech_", "thumb_worm_") + (("thumb_rot_group_",) if what == "all" else ())
    n = 0
    for c in asm.GetComponents(True) or []:
        nm = sb.v(c.Name2)
        if sb.VER in nm and nm.startswith(keys):
            n += bool(c.Select4(n > 0, VARIANT(pythoncom.VT_DISPATCH, None), False))
    asm._FlagAsMethod("ViewZoomToSelection")
    asm.ViewZoomToSelection()
    asm.ClearSelection2(True)


def main():
    import win32com.client as w
    sw = w.GetActiveObject("SldWorks.Application")
    asm = sw.GetOpenDocumentByName(str(sb.ASM))
    sw.ActivateDoc3(sb.v(asm.GetTitle), False, 0, sb.ref_int())
    comp = find_rot(asm)

    if "--angle" in sys.argv:
        deg = float(sys.argv[sys.argv.index("--angle") + 1])
        set_angle(sw, asm, comp, deg)
        print(f"{deg:g}° 로 둠")
        return

    if "--check" in sys.argv:
        import cadquery as cq
        shp = cq.importers.importStep(str(sb.ROT)).val()
        # SolidWorks GetBox 는 돌린 뒤 원래 상자 모서리를 감싸서 부풀어 나옴 → 무게중심(질량 중심)으로 비교
        c0 = shp.Center()
        for deg in (0.0, -40.0):
            set_angle(sw, asm, comp, deg)
            arr = list(comp.Transform2.ArrayData)
            R = np.array(arr[:9]).reshape(3, 3)
            T = np.array(arr[9:12]) * 1000
            got = np.array([c0.x, c0.y, c0.z]) @ R + T                 # SolidWorks 규칙(행벡터)으로 옮긴 중심
            want = PIV * 1000 + rot_matrix(deg) @ (np.array([c0.x, c0.y, c0.z]) - PIV * 1000)
            other = PIV * 1000 + rot_matrix(-deg) @ (np.array([c0.x, c0.y, c0.z]) - PIV * 1000)
            print(f"{deg:g}°: SolidWorks 중심 {np.round(got, 1)} · 계산 {np.round(want, 1)} "
                  f"(차이 {np.linalg.norm(got - want):.2f} mm) · 반대 방향이면 {np.round(other, 1)}")
            b = [x * 1000 for x in comp.GetBox(False, False)]
            print(f"     GetBox 중심 {np.round([(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2], 1)}")
        set_angle(sw, asm, comp, 0.0)
        return

    if "--view" in sys.argv:   # SolidWorks 표준 시점: 1 앞 · 2 뒤 · 3 왼 · 4 오른 · 5 위 · 6 아래 · 7 등각 · 8 삼각
        asm._FlagAsMethod("ShowNamedView2")
        asm.ShowNamedView2("", int(sys.argv[sys.argv.index("--view") + 1]))
    if "--rot" in sys.argv:    # 시점을 화면 기준으로 더 돌림 "x,y" (°) — 예: --view 2 --rot -25,25
        mv = asm.ActiveView
        mv._FlagAsMethod("RotateAboutCenter")
        for pair in sys.argv[sys.argv.index("--rot") + 1].split(";"):     # 여러 번: "90,0;0,90;-90,0"
            rx, ry = (math.radians(float(t)) for t in pair.split(","))
            mv.RotateAboutCenter(rx, ry)
    if "--zoom" in sys.argv and sys.argv[sys.argv.index("--zoom") + 1] != "keep":   # keep = 지금 화면 그대로
        zoom_to(sw, asm, sys.argv[sys.argv.index("--zoom") + 1])
    gif = "--gif" in sys.argv
    frames = []
    seq = list(range(0, -91, -3)) + list(range(-87, 1, 3))
    tmp = Path(r"C:\capstone\cad\anim_frames")
    if gif:
        tmp.mkdir(parents=True, exist_ok=True)
    for i, deg in enumerate(seq):
        set_angle(sw, asm, comp, deg)
        if gif:
            f = tmp / f"f{i:03d}.bmp"
            asm.SaveBMP(str(f), 900, 700)
            frames.append(f)
        else:
            time.sleep(0.06)
    set_angle(sw, asm, comp, 0.0)
    if gif and frames:
        from PIL import Image
        # 모든 장면이 같은 색 목록(팔레트) 하나를 쓰게 — 장면마다 따로 만들면 비슷한 색(노랑·주황)이 번쩍임 (11/29)
        rgb = [Image.open(f).convert("RGB") for f in frames if f.exists()]
        step = max(1, len(rgb) // 8)
        sheet = Image.new("RGB", (rgb[0].width, rgb[0].height * len(rgb[::step])))
        for k, im in enumerate(rgb[::step]):
            sheet.paste(im, (0, k * rgb[0].height))
        pal = sheet.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
        imgs = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in rgb]
        out = HERE / "results" / (sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else "thumb_rot_anim.gif")
        imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=80, loop=0, optimize=False)
        print("저장:", out, f"({len(imgs)}장)")
    print("끝 — 0° 로 돌려놓음")


if __name__ == "__main__":
    main()
