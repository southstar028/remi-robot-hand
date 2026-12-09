"""웹캠 손 특징점 21개 + 검지 굽힘 각도 보기 (리타게팅 첫걸음, 11/6 회의용)

실행:  python hand_landmarks_demo.py        (카메라 0번, 외장 웹캠이면 python hand_landmarks_demo.py 1)
종료:  Q 또는 ESC
준비:  같은 폴더에 hand_landmarker.task (README.md의 다운로드 명령)
주의:  인터넷 예제의 mp.solutions.hands 코드는 새 MediaPipe에서 안 돌아감 → 이 파일처럼 Tasks API 사용
"""
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions, vision

MODEL = Path(__file__).resolve().parent / "hand_landmarker.task"
CONN = [(c.start, c.end) for c in vision.HandLandmarksConnections.HAND_CONNECTIONS]


def joint_angle(p, a, b, c):
    """b 관절에서 a-b-c가 이루는 굽힘 각도 (쭉 펴면 0°, 많이 굽힐수록 커짐)"""
    v1 = np.array([p[a].x - p[b].x, p[a].y - p[b].y, p[a].z - p[b].z])
    v2 = np.array([p[c].x - p[b].x, p[c].y - p[b].y, p[c].z - p[b].z])
    cos = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-9)
    return 180.0 - np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))


def draw(frame, hand):
    h, w = frame.shape[:2]
    pts = [(int(q.x * w), int(q.y * h)) for q in hand]
    for a, b in CONN:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2, cv2.LINE_AA)
    for i, (x, y) in enumerate(pts):
        cv2.circle(frame, (x, y), 5, (77, 122, 31), -1, cv2.LINE_AA)
        cv2.putText(frame, str(i), (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, str(i), (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


def process(frame, det, t_ms):
    """프레임 1장 → (그린 프레임, 검지 굽힘각 또는 None)"""
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    res = det.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(rgb)), t_ms)
    if not res.hand_landmarks:
        return frame, None
    hand = res.hand_landmarks[0]
    draw(frame, hand)
    bend = joint_angle(hand, 5, 6, 7) + joint_angle(hand, 6, 7, 8)   # 검지 가운데 마디 + 끝 마디
    return frame, bend


def main():
    if not MODEL.exists():
        sys.exit(f"모델 파일이 없어요: {MODEL}  → README.md의 다운로드 명령을 레포 루트에서 먼저 실행")
    idx = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(idx)
    if not cap.isOpened():
        sys.exit(f"카메라 {idx}번을 못 열었어요. 다른 번호로: python hand_landmarks_demo.py 1")
    opts = vision.HandLandmarkerOptions(base_options=BaseOptions(model_asset_path=str(MODEL)),
                                        running_mode=vision.RunningMode.VIDEO, num_hands=1)
    t0 = time.monotonic()
    with vision.HandLandmarker.create_from_options(opts) as det:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            frame = cv2.flip(frame, 1)   # 거울 모드
            frame, bend = process(frame, det, int((time.monotonic() - t0) * 1000))
            msg = "no hand" if bend is None else f"index bend: {bend:5.1f} deg"
            cv2.putText(frame, msg + "   (Q: quit)", (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(frame, msg + "   (Q: quit)", (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow("hand21 demo", frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
