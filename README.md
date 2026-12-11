# REMI: teaching an open-source robot hand to copy your hand, then to grasp on its own

<table>
<tr>
<td width="40%"><img src="media/teleop.gif" alt="Webcam teleoperation of the robot hand"></td>
<td width="60%"><img src="media/autonomous_grasp.gif" alt="Learned policy grasping four handed-over objects"></td>
</tr>
<tr>
<td><b>Teleoperation.</b> One webcam watches my hand; the robot hand follows.</td>
<td><b>Autonomous grasp.</b> A person hands an object over; a learned policy (ACT with fingertip force sensors) closes the hand by itself.</td>
</tr>
</table>

**Capstone design project, Ewha Womans University, Fall 2026 (6-person team, I was the team lead and proposer).**
The robot hand is the open-source [AmazingHand](https://github.com/pollen-robotics/AmazingHand) by Pollen Robotics (4 fingers, 8 hobby servos), which our team assembled and set up. This repository contains the software I built for the project, together with my teammates' thumb base redesign in CAD and simulation ([`sim/design/`](sim/design/)) and a hybrid retargeting prototype (`src/retarget_hybrid.py`), shared with their permission. See [Team and credits](#team-and-credits). I led the system integration: from the first servo bring-up to running the learned policies on the real hand, I built the teleoperation (its pinch detection adapted from Heeun Jung's prototype), safety, data collection and imitation learning software in this repository.

**Why a low-cost setup.** The motivation is a care setting where staff could teach a robot hand simple motions on site, without programming or motion-capture equipment. The operator's input is one laptop webcam (the robot camera is a phone); the hand is an open-source kit of about KRW 270,000 (roughly USD 190); training ran on a cloud GPU rented by the hour (USD 2.70/h), and the policies run on the laptop CPU. When 3D-printed parts broke, they were reprinted and replaced within days. Whether care staff can actually use the system was not tested.

> **한국어 요약**: 돌봄 현장에서 비싼 장비나 프로그래밍 없이 로봇 손에 손동작을 가르치는 저비용 기반기술을 목표로 한 프로젝트입니다(돌봄 현장에서 직접 써 보는 시험은 하지 않았습니다). 웹캠 한 대로 사람 손을 인식해 로봇 손 관절 명령으로 바꾸고(리타게팅) 원격조작해 시범을 모은 뒤, 그 시범으로 모방학습(ACT, Diffusion Policy)을 해서 사람이 건네는 물건을 로봇 손이 혼자 쥐게 했습니다. 이화여대 융합캡스톤디자인Ⅱ(2026년 2학기) 6명 팀 프로젝트이고, 저는 팀장으로 부품과 예산, 첫 구동, 리타게팅, 안전장치, 실험, 모방학습까지 하드웨어부터 소프트웨어까지 이끌었습니다. 로봇 손은 오픈소스 AmazingHand(Pollen Robotics) 설계를 팀이 조립하고 세팅한 것입니다. 이 레포에는 제가 만든 코드와 함께, 팀원들의 동의를 받아 설계팀의 엄지 받침 회전 설계(`sim/design/`)와 팀원의 리타게팅 혼합안(`src/retarget_hybrid.py`)도 담았습니다. 누가 무엇을 했는지는 맨 아래 "Team and credits"에 있습니다.

## What it does

```
 webcam ──> MediaPipe ──> retargeting ──> safety layer ──> 8 servos         (teleoperation)
            21 hand       fingertip       speed limits,                     
            landmarks     positions       stall detection
                                 │
                                 └─ record at 10 Hz: robot camera + servo angles + fingertip force
                                          │
                                          v
                                 LeRobot dataset ──> ACT / Diffusion Policy ──> runs on a laptop CPU
                                                                                (autonomous grasp)
```

1. **Teleoperation.** A webcam tracks the operator's hand (MediaPipe, 21 landmarks). A retargeting step turns the human hand pose into 8 servo angles, a safety layer limits speed and detects stalled fingers, and the angles go to the servos over a serial bus.
2. **Demonstrations.** While teleoperating, the program records the image from a phone camera mounted next to the robot, the servo angles and the four fingertip force readings, 10 times per second. A key press marks each grasp attempt and whether it held.
3. **Imitation learning.** The demonstrations are converted to a [LeRobot](https://github.com/huggingface/lerobot) dataset and used to train ACT and Diffusion Policy, with and without the force sensors. The trained policy runs on the laptop CPU and grasps objects that a person hands to the robot.

## Results

The grasp and force numbers come from the final experiments on the real hand (Nov 28 and Nov 30, 2026). The retargeting numbers are computed in simulation from recorded hand motion.

| What | Result | Notes |
|---|---|---|
| Teleoperated grasps (demonstrations) | **454 / 512 held (88.7%)** | 4 operators, 4 objects (cup, plastic bottle, ball, cube). A grasp counts when the object stays in the hand 2 s after the person lets go. 525 grasps were logged; the 13 without a recorded outcome are not counted. The ball was hardest (117 / 164). Average successful demonstration: 6.6 s. |
| Autonomous grasps on the real robot | **237 / 243 counted trials held (97.5%)**<br>283 / 297 with every logged trial (95.3%) | ACT 79 / 81, ACT + force 40 / 40, Diffusion 77 / 81, Diffusion + force 41 / 41. All 6 failures were the ball. The force-input models had about half as many trials, so I do not judge the effect of the force sensors or rank the models. Which trials are counted: see below. |
| Fingertip force (demonstrations) | **Object classification: 48.2% from force vs 37.7% from servo angles** | Guessing which object is held from the 2 s holding window of the 454 successful demonstrations, tested on one held-out demonstrator at a time (nearest mean pattern; chance 25%, force and angles together 50.7%). On this data, force told the objects apart better than servo angles. For the ball, no fingertip sensor registered contact in 73% of the successful grasps. The sensors were placed where the bottle touches, so the ball was probably held on parts of the fingers without a sensor (not checked). Code and output in [`analysis/`](analysis/). |
| Pinch retargeting (simulation) | **Target gap 15 mm: B 16 mm, A and C 38 mm** | Robot thumb-to-index gap in the MuJoCo model while the human pinches (thumb and index tips within 25 mm, middle and ring fingers open), on two recordings of one person's hand (Nov 13, 169 s, 11 pinch frames). On the sample recording in this repository (Dec 1, 164 s, 131 pinch frames, newer version of B, see below) the same measure gives B 15.8 mm, A 105.8 mm and C 47.4 mm. |
| Webcam-to-robot latency | **0.30 s** (median of 8) | Measured from a 30 fps video, so about ±0.03 s. The target was 0.2 s; not met. |

What the autonomous result does and does not show: the hand has no arm, so "grasp" means closing on an object that a person holds out, then holding it alone. Success depends on how the object is handed over, especially for the ball (the ring finger has to close before the person lets go).

Which trials are counted: an evaluator recorded each trial with a Y/N key. 297 trials have a recorded outcome (2 more had no key press and were re-run), and 54 of them are left out of the 243. These exclusion rules were not fixed before the test; I decided them on the test day while going through the log. 25 had their object labels entered wrong and were re-run, and 22 were handed over by a helper from outside the team (in the counted set one person handed over every object). Another 3 (all held) came just before a finger part broke and were re-run after the repair. The last 4 are ball trials counted as badly handed over, because the ball was released before the ring finger closed (1 held, 3 dropped). Leaving these 4 out raises the success rate, so here is the count with them put back: 238 of 247 (96.4%), Diffusion Policy 78 of 85 (91.8%). With every logged trial counted, 283 of 297 held (95.3%).

## Concept: applying this system to care work

<a href="https://youtu.be/XPnBrJGtBZg"><img src="media/care_concept.gif" alt="Concept animation: a robot arm with this hand fixed at each bed and chair, handing over a cup, a ball and a pill bottle, each with a grip tailored to the person"></a>

Full 50-second version with captions: [YouTube](https://youtu.be/XPnBrJGtBZg)

This is a concept animation, not a test. The care-room setup was not built, and none of it was tested in a care setting, with care staff or with the people they care for. It sketches how the low-cost setup could support care work. Staff would repeatedly demonstrate each grip using a laptop webcam, the way demonstrations were collected for imitation learning in this project, and a policy would be trained on them. An arm fixed at each bed or chair could then hand over a cup, a ball or a pill bottle with a grip tailored to that person and hold it near their hand until they take it. Letting go when the person pulls was not implemented. The arm is drawn with AgileX PiPER link-length proportions (not affiliated with AgileX Robotics); the project itself used the hand alone, without an arm. The last part shows further tasks (wiping sweat and combing hair, setting a cup with a straw near the lips, applying lotion) that were not implemented and would need finer fingertip control, perception, safe contact control and testing with care staff.

## Retargeting: three ways to map a human hand to a robot hand

<img src="media/retargeting_abc.gif" alt="Same recording fed to retargeting methods A, B and C in MuJoCo">

The robot has four fingers, so they follow the human thumb, index, middle and ring fingers; the little finger is not followed (its base point is used only to find the palm orientation and to check that the palm is in view). Whether following the little finger instead of the ring finger would help wrapping grasps such as the ball was not tested.

The AmazingHand has different finger lengths and a differently placed thumb than a human hand, so copying the joint angles puts the robot fingertips somewhere other than the human fingertips. I compared three methods on the same recording, in a MuJoCo model of the hand so that the robot's safety limits do not hide the differences:

| | Method | Idea | File |
|---|---|---|---|
| A | Joint angles | Copy how far each human finger is bent (calibrated with an open-hand and a fist pose). | `src/retarget_angle.py` |
| **B** | **Fingertip positions** (used) | Scale the human fingertip positions to the robot's finger lengths, then pick the joint angles whose fingertip is closest, from a precomputed table. When the human pinches, solve thumb and index together for a 15 mm robot fingertip gap. | `src/teleop.py`, `src/fingertip_table.py` |
| C | Vendor IK | Pollen Robotics' official webcam demo (fingertip direction vectors and a mink IK step), re-implemented with the same numbers so it can run on the same input. | `src/retarget_pollen_ik.py` |

All three follow open hand, fist, finger spreading and rock-paper-scissors. They differ when the thumb and index finger should touch: B brings the robot fingertip gap close to the 15 mm target, while A and C leave it much wider (see Results). C also takes the longest to compute, and on the Nov 13 recordings 12% of its frames had a computed bend angle outside the joint range (−30° to 90°) before clipping. These are simulation measures: the simulated hand has no collision shapes, so fingers can overlap on screen, and I did not compare on the real hand whether the fingertips touch.

**Pinch mode in B.** A pinch amount rises from 0 to 1 as the human thumb and index tips come from half a palm length to a quarter of a palm length apart. Above 0.6 the pinch mode turns on, below 0.3 it turns off, and the switch is blended over 0.25 s. In pinch mode, thumb and index angles are chosen together so that the robot fingertip gap approaches 15 mm. The pinch detection and switching come from Heeun Jung's hybrid prototype (`src/retarget_hybrid.py`, see [Team and credits](#team-and-credits)).

**Two versions of B.** The Nov 13 numbers in Results come from the first version of B, which chooses only how far each finger bends. From Nov 20, B also chooses the sideways spread of the index, middle and ring fingers (±20°) from the same fingertip table, and the robot thumb follows the sideways angle of the human thumb. All demonstrations, the sample recording and the video above use this newer version (`--no-abd` turns it off).

To reproduce the comparison on the sample recording (the video has no webcam image, so the human panel shows the landmarks only):

```bash
python src/compare_retargeting.py data/sample/teleop_1201_003504.csv                          # table
python src/compare_video_sim.py data/sample/teleop_1201_003504.csv --start 0 --end 164 --en   # video
```

## Safety layer

Methods A and B go through the same output stage before the servos:

- a finger that leaves the camera view holds its last angle, and eases back over 0.5 s when it reappears;
- no servo moves faster than 400°/s;
- a finger held past 75° for a total of 8 s opens up to keep the servo from overheating.

The 3D-printed gimbal at the base of the thumb broke during testing, and later the index finger's gimbal broke on the same axis. So I added a guard for all four fingers on top of that (`src/finger_guard.py`, tested without a robot by `src/check_finger_guard.py`). It was on for all demonstrations:

- **Speed limits:** bending and opening at most 150°/s, sideways 60°/s, and 40°/s for the first 3 s after start-up and for 2 s after the hand reappears.
- **Stall detection:** if a servo lags its command by more than 6° and stops moving for 0.2 s, the command is capped a few degrees past where the finger actually is, so it stops pushing against an object or the palm.
- **Lead limit:** while bending, the command never runs more than 20° ahead of the measured angle.
- **Temperature:** the thumb servo temperature is logged and warns at 50 °C.

The defaults are deliberately slow and gentle: keeping the hand intact mattered more than speed. Method C is the exception: for the comparison it can be sent to the real hand exactly as computed (`teleop.py --with-c`), without any of these limits and without clipping to the joint range, so that the vendor method is seen unchanged. I ran C on the real hand this way for 74 s (Nov 13); in 24% of those frames its computed angles were outside the joint range.

> **Warning.** `--with-c` sends Method C's raw angles to the real hand with no speed limits, stall guard or joint-range clipping, and it can damage the hand. Use the simulation for routine comparisons.

## Thumb base redesign (design team)

The AmazingHand thumb is fixed to the palm, so it can only pinch with the index finger (in the model the thumb tip stays 38.7 mm from the middle fingertip and 72.0 mm from the ring fingertip). The design team added a rotating joint under the thumb, driven by a servo through a 1:40 worm gear, and evaluated it in CAD and simulation only. In the MuJoCo model with the CAD parts, turning the base to about −10°, −40° and −60° brings the thumb tip within 0.6 mm of the index, middle and ring fingertips (fingertip points in the model), and through the worm gear the same kind of servo as in the fingers needs 38% to 81% of its rated torque (for an assumed friction range). An overlap with the original palm plate remains near −35°, and the base was not built on the real hand. Details, figures and code in [`sim/design/`](sim/design/).

## Hardware

| Part | |
|---|---|
| Robot hand | AmazingHand (Pollen Robotics), right hand, 3D printed, 8 × Feetech SCS0009 servos (2 per finger) |
| Servo bus | Seeed Bus Servo Driver Board, driven through a XIAO ESP32-C3 running a USB-to-UART passthrough |
| Force sensors | 4 × FSR 400 on the fingertips, read by an Arduino Nano at about 50 Hz |
| Cameras | Laptop webcam for the operator's hand; an iPhone as the robot camera (Camo) |
| Compute | Laptop CPU for teleoperation and policy inference; a cloud GPU for training |

Bring-up notes, including what went wrong on the way (reversed servo IDs, a missing washer that meant reassembling the fingers), are in [`hardware/README.md`](hardware/README.md).

## Repository map

| Folder / file | What it is |
|---|---|
| `src/teleop.py` | The teleoperation program: webcam, retargeting (B by default, A and C switchable), safety layer, real robot and/or MuJoCo view, force sensors, recording |
| `src/retarget_angle.py`, `src/retarget_pollen_ik.py`, `src/fingertip_table.py` | Retargeting methods A and C, and the fingertip lookup table used by B |
| `src/finger_guard.py`, `src/check_finger_guard.py` | Safety layer and its robot-free test |
| `src/remi_sim.py` | MuJoCo model of the hand that accepts the same commands as the real servo bus |
| `src/compare_retargeting.py`, `src/compare_video_sim.py` | Compare A, B and C on one recording (table and side-by-side video) |
| `src/compare_replay_robot.py`, `src/compare_video_real.py` | Replay one recording through A, B and C on the real hand and film it |
| `src/demo_recorder.py`, `src/demo_fix_labels.py` | Demonstration recording (robot camera, servo angles, force) and label clean-up |
| `src/dataset_rules.py`, `src/dataset_to_lerobot.py` | Dataset rules (exclusions, train/test split, force-sensor filtering) and conversion to LeRobot format |
| `src/policy_train.py`, `src/policy_eval_offline.py`, `src/policy_run.py`, `src/policy_monitor_panel.py` | Training, offline evaluation, running a policy on the real hand, and an on-screen monitor |
| `src/retarget_hybrid.py` | Heeun Jung's hybrid retargeting prototype, simulation only: bending from joint angles, spreading and the thumb-index pinch from fingertip positions |
| `sim/design/` | The design team's thumb base redesign: CAD, simulation, motor torque and grasp simulation ([README](sim/design/README.md)) |
| `hardware/bringup/` | Servo bring-up tools (scan, set IDs, center, fine-tune offsets) and the XIAO firmware |
| `hardware/fsr/` | Force sensor firmware |
| `sim/AH_Right/` | AmazingHand MuJoCo model from Pollen Robotics (Apache-2.0) |
| `data/sample/` | One 164 s teleoperation recording of my hand (landmarks and angles only, no video) to try things without a webcam |
| `analysis/` | Fingertip force sensor analysis of the demonstrations and its output (`force_sensor_1128.json`). It needs the demonstration logs, which are not published |

Most code comments are in Korean. The dataset and trained models are not published.

## Try it without a robot

Everything below runs without the robot hand, using the keyboard, your webcam or the included sample recording. The demonstration dataset and trained policies are not published, so training and the robot experiments cannot be rerun from this repository alone. Python 3.12 is what I used.

```bash
pip install -r requirements.txt
curl -L -o src/hand_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task

python src/remi_sim.py                  # move the simulated hand with the keyboard
python src/teleop.py --sim              # your webcam drives the simulated hand
python src/compare_retargeting.py data/sample/teleop_1201_003504.csv           # A vs B vs C table
python src/compare_video_sim.py data/sample/teleop_1201_003504.csv --start 11 --end 21 --en   # A vs B vs C video
```

`teleop.py --robot` drives the real hand (servo port from the `REMI_PORT` environment variable). The policy scripts need `lerobot[dataset,training,diffusion]==0.7.0`, and `policy_run.py` also needs a GUI build of `opencv-python` (see the top of the file).

## Team and credits

I proposed the project, led the six-person team and built the software in this repository outside `sim/design/` and `src/retarget_hybrid.py`: hand tracking and retargeting, the teleoperation program, the safety layer, servo bring-up tools, force sensor firmware, the demonstration and dataset pipeline, training and evaluation, and running the policies on the hand. I also ran the bring-up and the robot experiments.

| Team member | Part in this repository and its experiments |
|---|---|
| Byeol Nam ([@southstar028](https://github.com/southstar028)) | Team lead and proposer. The software and experiments described in the paragraph above; demonstrations |
| Seoyeon Lee ([@ysy1213-ysy](https://github.com/ysy1213-ysy)) | Design team. Rotating thumb base: CAD, simulation, motor torque and grasp simulation (`sim/design/`). Named the hand REMI (Retargeting + Mimic) |
| Seohyun Jung ([@seohyun113](https://github.com/seohyun113)) | Design team. Baseline fingertip gap check and torque comparison tool (`sim/design/`); demonstrations |
| Juhyeon Jeong ([@juhyeon0527](https://github.com/juhyeon0527)) | Design team; demonstrations |
| Dakyoung Jeong ([@sudal13](https://github.com/sudal13)) | Demonstrations |
| Heeun Jung ([@gisele12206](https://github.com/gisele12206)) | Hybrid retargeting prototype (`src/retarget_hybrid.py`, first version Nov 13) |

- **Pinch detection:** the way `teleop.py` decides when the human is pinching (pinch amount, on/off thresholds, 0.25 s blending, One Euro filter) comes from Heeun Jung's hybrid prototype (first version Nov 13; I added its pinch detection to B the same day), which uses joint angles for bending, fingertip positions for spreading, and a pinch that fits the thumb and index fingertips to a target distance.
- **AmazingHand** by [Pollen Robotics](https://github.com/pollen-robotics/AmazingHand): mechanical design [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), software and MuJoCo model [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0). The MuJoCo model is used unmodified except for one scene file; the thumb base models in `sim/design/models/` are generated from it with the new joint and parts added. Method C re-implements their webcam demo.
- **Libraries:** MediaPipe, MuJoCo, mink, LeRobot (ACT, Diffusion Policy), rustypot. See [`NOTICE.md`](NOTICE.md).

## License

The code in this repository, mine and my teammates': MIT (see [`LICENSE`](LICENSE)). The `sim/AH_Right` model and the thumb base models generated from it (`sim/design/models/`) keep Pollen Robotics' licenses (Apache-2.0 for the model files, CC BY 4.0 for the meshes from the mechanical design); details in [`NOTICE.md`](NOTICE.md).
