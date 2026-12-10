# Thumb base redesign (CAD and simulation)

Work by the design team: **Seoyeon Lee** ([@ysy1213-ysy](https://github.com/ysy1213-ysy)), **Juhyeon Jeong** ([@juhyeon0527](https://github.com/juhyeon0527)) and **Seohyun Jung** ([@seohyun113](https://github.com/seohyun113)). The files in this folder are Seoyeon Lee's, except the two tools by Seohyun Jung listed below. This was done in CAD and simulation only; the real hand was not changed. This README is a summary I (Byeol Nam) wrote from the design team's notes and results; their own notes are in [`notes/`](notes/) (Korean).

<img src="results/thumb_sim_cad_view.png" alt="Simulated hand with the new thumb base at 0, -40 and -60 degrees">

*The new thumb base in the MuJoCo model at 0°, −40° and −60° (orange: thumb base, blue: worm drive).*

## The problem

In the AmazingHand the thumb is fixed to the palm, so it can only meet the index finger. In the MuJoCo model, the closest the thumb tip gets to the index, middle and ring fingertips is **6.1, 38.7 and 72.0 mm**. So the hand cannot pinch with the middle or ring finger.

## What the design team did

1. **Turning the thumb base to a fixed angle** (`thumb_rotate.py`). Rotating the whole thumb toward the palm brings the middle and ring fingers closer but moves the index finger away (at 45°: index 6.5, middle 7.2, ring 32.2 mm). No single fixed angle works for all three fingers.
2. **Adding a rotating joint** (`thumb_hinge.py`, `thumb_model.py`). One joint with a position motor under the thumb, range 0° to −90°, with the axis tilted 30° from the finger direction toward the back of the hand. The thumb tip meets the index finger at about −10°, the middle finger at about −40° and the ring finger at about −60°. This model has no collision shapes yet.
3. **CAD of the mechanism** (`thumb_mech_v2.py` and the other CAD scripts, CadQuery). A rotating thumb base (plate, flared post, hub and worm wheel) and fixed parts (bracket, axle pin, stop pin, worm and the worm servo, a Feetech SCS0009 like the rest of the hand), driven through a **1:40 worm gear**. The geometry is generated in code and went through versions v1 to v2l (Nov 20 to Nov 29). Checked every 5° from 0° to −90°: the new parts do not overlap each other apart from the worm meshing with the wheel. The rotating thumb would still overlap the original palm plate and wrist interface (up to about 2400 mm³ near −35°); cutting those parts was left out of the final design.
4. **CAD in the simulation** (`thumb_sim_cad.py`, `models/thumb_cad.xml`). The CAD parts go into the MuJoCo model with collision shapes (one convex hull per part), with the thumb raised 3 mm by the base plate. Fingertip gaps: index 0.6 mm at −10°, middle 0.2 mm at −35°, ring 0.4 mm at −60° and 0.2 mm at −75°. The model also gives the range of thumb bending allowed at each base angle before the thumb hits the worm drive or another finger's linkage (`results/thumb_sim_cad_flex.csv`).
5. **Motor torque** (`thumb_torque.py`). The rotating group weighs 59.4 g. With its weight and 5 N pushing on the thumb tip, the base axis needs up to 440 mN·m. An SCS0009 driving the base directly gives at most 185 mN·m at 4.8 V, so direct drive would need about 2.4 times the servo's maximum torque. Through the 1:40 worm the servo needs 24 to 52 mN·m for a friction coefficient of 0.1 to 0.3, which is 38% to 81% of its rated 64 mN·m. The base then turns at about 12°/s.
6. **Grasping in simulation** (`grasp_sim.py`). The four test objects (cup, plastic bottle, ball, cube) were tried on a grid of 168 positions in front of the hand (positions where the object would overlap the hand were skipped, leaving 66 to 118 per case), the fingers closed, and gravity was turned in six directions. The number of positions where the object stayed was similar at 0°, −40° and −60°, but with the base turned the thumb takes part in the grasp more often: for the ball, 12 of 20 held positions had the thumb touching at 0°, and 19 of 19 at −40°.

Limits: the fingertip points in the model sit about 3 mm inside the finger shells, friction values are assumed, and in the grasp simulation the hand is fixed and the object starts in the air. On the real hand the worm servo would need a different control mode: the SCS0009 position mode covers 0 to 300°, but turning the base by 90° takes 3600° at the worm. Connecting the new joint to the retargeting is described (in Korean) in [`retarget_handoff.md`](retarget_handoff.md).

## Files

| File | What it is |
|---|---|
| `thumb_gap.py`, `thumb_rotate.py`, `thumb_hinge.py`, `thumb_model.py` | Fingertip gaps for the original hand, fixed rotations and the rotating joint |
| `thumb_mech_v2.py`, `thumb_base_cad.py`, `thumb_worm_cad.py`, `thumb_worm_teeth.py`, `thumb_interference.py`, `thumb_clearance_cut.py`, `thumb_modify_parts.py`, `cad_step.py`, `export_*.py` | CAD generation and interference checks (STEP output is not in the repository) |
| `thumb_sim_cad.py`, `models/`, `cad/sim_mesh/` | The CAD parts in the MuJoCo model, collisions and thumb bending limits |
| `thumb_torque.py` | Motor torque for direct drive and for the worm gear |
| `grasp_sim.py` | Grasp simulation with the four objects |
| `sw_*.py` | SolidWorks automation (Windows, pywin32): insert the parts into the hand assembly, color them, animate the rotation. Like `export_*.py`, these read and write the folders set at the top of each script (for example `C:\capstone\cad`); change them for your machine |
| `thumb_*view*.py`, `thumb_design_view.py`, `thumb_lift_check.py` | Figures and small checks |
| `thumb_gap_baseline.py`, `results/baseline_*` | Seohyun Jung: an independent reproduction of the 6 / 39 / 72 mm baseline gaps with the kinematics of `src/fingertip_table.py` |
| `thumb_torque_compare.py`, `thumb_config.json`, `thumb_torque_compare.md` | Seohyun Jung: a general tool that compares the torque needed on a rotation axis with a servo's rating, from STL parts or a torque table (standard library only). The included config is an example input, not the final design |
| `notes/` | Design notes from Nov 17, Nov 25 and Nov 29 (Korean) |
| `results/` | Tables and figures from the scripts above |

## Try it

The scripts use the hand model in `../AH_Right` and never modify it. Besides the main `requirements.txt` they need `matplotlib` and `scipy`; the CAD scripts need [CadQuery](https://github.com/CadQuery/cadquery).

```bash
python -m mujoco.viewer --mjcf=sim/design/models/thumb_cad.xml   # move the thumb_base slider
python sim/design/thumb_gap.py                                   # baseline gaps of the original hand
python sim/design/thumb_sim_cad.py --only-i                      # CAD in the simulation, gaps at 0°
python sim/design/grasp_sim.py --view 공 -40                     # one grasp case (공 = ball)
python sim/design/thumb_gap_baseline.py                          # Seohyun Jung's baseline check
python sim/design/thumb_torque_compare.py sim/design/thumb_config.json --out sim/design/results/torque
```

The rotation axis direction and the 6 / 39 / 72 mm baseline came from the task set-up by Byeol Nam (Nov 13). Code comments and notes are in Korean.
