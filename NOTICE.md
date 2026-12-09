# Third-party notices

My code in this repository is MIT-licensed (`LICENSE`). The following parts come from, or depend on, other projects.

## AmazingHand (Pollen Robotics)

The robot hand is the [AmazingHand](https://github.com/pollen-robotics/AmazingHand) by Pollen Robotics. Our team assembled and set it up from their open design.

- **Mechanical design** (3D-printed parts and the meshes derived from them): [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), © Pollen Robotics.
- **Software and simulation model:** [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0), see `sim/LICENSE-AmazingHand`.
- `sim/AH_Right/mjcf/`: `robot.xml`, `scene.xml`, the other MJCF files and all meshes in `assets/` are copied unmodified from the AmazingHand repository. `remi_scene.xml` is my modified version of their `scene.xml` (IK target bodies removed, lighting and colors changed; noted at the top of the file).
- `src/retarget_pollen_ik.py` (method C) is new code that re-implements the calculation of their webcam hand-tracking demo so it can be compared with my methods on the same input.

## Libraries

| Library | Used for | License |
|---|---|---|
| [MediaPipe](https://github.com/google-ai-edge/mediapipe) Hand Landmarker | Hand tracking (model file downloaded separately) | Apache-2.0 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Simulated hand | Apache-2.0 |
| [mink](https://github.com/kevinzakka/mink) | IK step in method C | Apache-2.0 |
| [quadprog](https://github.com/quadprog/quadprog) | QP solver used by mink in method C (installed separately, not included here) | GPL-2.0-or-later |
| [LeRobot](https://github.com/huggingface/lerobot) | Dataset format, ACT and Diffusion Policy training | Apache-2.0 |
| [rustypot](https://github.com/pollen-robotics/rustypot) | Feetech servo bus | Apache-2.0 |

The One Euro filter in `src/teleop.py` follows Casiez, Roussel and Vogel, "1€ Filter: A Simple Speed-based Low-pass Filter for Noisy Input in Interactive Systems", CHI 2012.
