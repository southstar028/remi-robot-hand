#!/usr/bin/env python3
"""Amazing Hand thumb-axis torque comparison. Python 3 standard library only."""
import argparse
from collections import Counter
import csv
from html import escape
import json
from math import cos, dist, isfinite, radians, sin
from pathlib import Path
import struct

KGFCM_TO_NM = 0.0980665
SCS0009_KGFCM = {4.8: (0.65, 1.89), 6.0: (0.75, 2.30)}


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(a, factor):
    return tuple(x * factor for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return (y*k - z*j, z*i - x*k, x*j - y*i)


def number(value):
    value = float(value)
    if not isfinite(value):
        raise ValueError("All numeric inputs must be finite.")
    return value


def vector(values):
    if len(values) != 3:
        raise ValueError("Expected an XYZ triple.")
    return tuple(map(number, values))


def stl_triangles(path):
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * count:
            for fields in struct.iter_unpack("<12fH", data[84:]):
                yield tuple(vector(fields[i:i+3]) for i in (3, 6, 9))
            return
    vertices = [
        vector(line.split()[1:]) for line in data.decode("ascii").splitlines()
        if line.split() and line.split()[0].lower() == "vertex"
    ]
    if len(vertices) % 3:
        raise ValueError(f"{path}: incomplete STL facet.")
    for i in range(0, len(vertices), 3):
        yield tuple(vertices[i:i+3])


def stl_centroid(path):
    """Volume centroid for a closed, consistently oriented solid mesh."""
    triangles = iter(stl_triangles(path))
    first = next(triangles, None)
    if first is None:
        raise ValueError(f"{path}: empty STL.")
    from itertools import chain

    origin = first[0]
    edges = Counter()
    volume6 = 0.0
    weighted = (0.0, 0.0, 0.0)
    for triangle in chain((first,), triangles):
        for start, end in zip(triangle, triangle[1:] + triangle[:1]):
            edges[start, end] += 1
        a, b, c = (sub(vertex, origin) for vertex in triangle)
        weight = dot(a, cross(b, c))
        volume6 += weight
        weighted = add(weighted, scale(add(add(a, b), c), weight / 4))
    if not volume6 or any(
        count != 1 or start == end or edges[end, start] != 1
        for (start, end), count in edges.items()
    ):
        raise ValueError(f"{path}: need closed, consistently wound STL or explicit com.")
    return add(origin, scale(weighted, 1 / volume6))


def rotate(v, axis, angle):
    return add(add(scale(v, cos(angle)), scale(cross(axis, v), sin(angle))),
               scale(axis, dot(axis, v) * (1 - cos(angle))))


def estimate(config, folder):
    units = {"mm": 0.001, "m": 1.0}[config["length_unit"]]
    pivot = vector(config["pivot"])
    axis = vector(config["axis"])
    norm = dist(axis, (0, 0, 0))
    if not norm:
        raise ValueError("Axis must be nonzero.")
    axis = scale(axis, 1 / norm)
    gravity = vector(config["gravity_m_s2"])
    loads = []
    for part in config["parts"]:
        mass = number(part["mass_kg"])
        if mass <= 0:
            raise ValueError("Each moving part must have positive mass.")
        com = (vector(part["com"]) if "com" in part
               else stl_centroid(folder / part["stl"]))
        loads.append((scale(sub(com, pivot), units), scale(gravity, mass)))
    for load in config.get("forces", []):
        loads.append((scale(sub(vector(load["point"]), pivot), units),
                      vector(load["force_N"])))
    if not loads:
        raise ValueError("Provide at least one moving part or external load.")
    for angle in map(number, config["angles_deg"]):
        torque = -sum(dot(axis, cross(rotate(arm, axis, radians(angle)), force))
                      for arm, force in loads)
        yield angle, torque


def simulation(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            yield number(row["angle_deg"]), number(row["axis_torque_Nm"])


def motor_limits(config):
    motor = config["motor"]
    if "rated_Nm" in motor or "stall_Nm" in motor:
        rated, stall = number(motor["rated_Nm"]), number(motor["stall_Nm"])
    else:
        if motor["model"] != "SCS0009":
            raise ValueError("Supply rated_Nm and stall_Nm for the actual motor.")
        voltage = number(motor["voltage_V"])
        if voltage not in SCS0009_KGFCM:
            raise ValueError("SCS0009 preset supports 4.8 V and 6 V. Supply measured limits otherwise.")
        rated, stall = (value * KGFCM_TO_NM for value in SCS0009_KGFCM[voltage])
    ratio = number(motor["external_ratio"])
    efficiency = number(motor["external_efficiency"])
    factor = number(motor["safety_factor"])
    if not (0 < rated <= stall and ratio > 0 and 0 < efficiency <= 1 and factor >= 1):
        raise ValueError("Check rated/stall torque, external ratio, efficiency and safety factor.")
    return rated * ratio * efficiency, stall * ratio * efficiency, factor


def chart(rows, rated, stall):
    width, height = 870, 370
    left, right, top, bottom = 76, 830, 30, 310
    amin, amax = rows[0][0], rows[-1][0]
    ymax = 1.1 * max(stall, max(row[3] for row in rows))
    x = lambda angle: left + (right - left) * (angle - amin) / (amax - amin) if amax != amin else (left + right) / 2
    y = lambda torque: bottom - (bottom - top) * torque / ymax
    elements = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="각도별 토크 그래프">']
    for i in range(6):
        value = ymax * i / 5
        pos = y(value)
        elements.append(f'<path d="M{left} {pos}H{right}" stroke="#dbe3ed"/>'
                        f'<text x="{left-10}" y="{pos+4}" text-anchor="end">{value:.3g}</text>')
    for i in range(6 if amax != amin else 1):
        angle = amin + (amax - amin) * i / 5
        elements.append(f'<text x="{x(angle)}" y="332" text-anchor="middle">{angle:g}</text>')
    for value, color in ((rated, "#087864"), (stall, "#ac4b15")):
        elements.append(f'<path d="M{left} {y(value)}H{right}" stroke="{color}" stroke-width="2" stroke-dasharray="8 5"/>')
    points = " ".join(f"{x(row[0]):.2f},{y(row[3]):.2f}" for row in rows)
    elements.append(f'<polyline points="{points}" fill="none" stroke="#2255bc" stroke-width="3"/>')
    for angle, _, _, design, _, _ in rows:
        elements.append(f'<circle cx="{x(angle)}" cy="{y(design)}" r="3" fill="#2255bc">'
                        f'<title>{angle:g}° / {design:.5g} N·m</title></circle>')
    elements.append('<text x="8" y="17">N·m</text><text x="450" y="361" text-anchor="middle">받침 각도 (°)</text></svg>')
    return "".join(elements)


def write_report(folder, rows, limits, source):
    rated, stall, factor = limits
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "torque.csv").open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["angle_deg", "signed_axis_Nm", "required_Nm", "design_Nm",
                         "rated_axis_Nm", "stall_axis_Nm", "rated_margin_Nm", "result"])
        for angle, signed, required, design, margin, status in rows:
            metrics = (angle, signed, required, design, rated, stall, margin)
            writer.writerow([*(f"{value:.10g}" for value in metrics), status])

    worst = max(rows, key=lambda row: row[3])
    summary = (f"{worst[0]:g}°에서 최대 요구 {worst[2]:.4g} N·m × 안전계수 {factor:g} "
               f"= {worst[3]:.4g} N·m · 환산 정격 {rated:.4g} N·m · {worst[5]}")
    body = "".join(
        f"<tr><td>{angle:g}</td><td>{signed:.5g}</td><td>{required:.5g}</td>"
        f"<td>{design:.5g}</td><td>{margin:.5g}</td><td>{status}</td></tr>"
        for angle, signed, required, design, margin, status in rows
    )
    (folder / "torque.html").write_text(f"""<!doctype html>
<html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>엄지 받침 토크 비교</title>
<style>
body{{font:16px system-ui,sans-serif;color:#18263a;margin:30px auto;max-width:900px;padding:0 16px}}
h1{{font-size:1.8rem}} .summary{{background:#edf3ff;padding:14px;border-radius:8px}}
svg{{width:100%;font:13px system-ui;fill:#34425b}} table{{width:100%;border-collapse:collapse}}
th,td{{padding:8px;text-align:right;border-bottom:1px solid #dbe3ed}} th{{background:#f1f5fa}}
</style>
<h1>엄지 받침 토크 비교</h1><p>{escape(source)}</p><p class="summary">{summary}</p>
<p><span style="color:#2255bc">● 설계 요구</span> · <span style="color:#087864">– 정격</span>
 · <span style="color:#ac4b15">– 스톨 상한</span></p>
{chart(rows, rated, stall)}
<p>설계 요구 = 요구 토크 절댓값 × 안전계수. 스톨은 정지 상태의 상한 참고값입니다.</p>
<table><thead><tr><th>각도 (°)</th><th>부호 포함 축 토크</th><th>요구</th><th>설계 요구</th>
<th>정격 여유</th><th>정격 비교</th></tr></thead><tbody>{body}</tbody></table>
<p>토크 단위는 N·m입니다.</p></html>
""", encoding="utf-8")
    print(summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--simulation-csv", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text(encoding="utf-8-sig"))
        limits = motor_limits(config)
        rated, _, factor = limits
        if args.simulation_csv:
            samples = simulation(args.simulation_csv)
            source = f"시뮬레이션 축 토크 CSV · {args.simulation_csv.name}"
        else:
            samples = estimate(config, args.config.parent)
            source = "준정적 계산 · 회전 부품의 중력 및 지정 외력"
        if config.get("example"):
            source = "예시용 가상 입력 · " + source
        rows = []
        for angle, signed in samples:
            required = abs(signed)
            design = required * factor
            margin = rated - design
            rows.append((angle, signed, required, design, margin,
                         "정격 이내" if margin >= 0 else "정격 초과"))
        rows.sort(key=lambda row: row[0])
        if not rows:
            raise ValueError("No torque samples.")
        write_report(args.out, rows, limits, source)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f"Input error: {exc}\n")


if __name__ == "__main__":
    main()
