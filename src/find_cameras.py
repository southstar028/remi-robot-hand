"""연결된 카메라 번호 찾기 (11/17, 11/18 고침) — 폰 웹캠 앱(Camo 등)을 켠 뒤 실행

  python src/find_cameras.py
0~5번 카메라를 하나씩 열어 해상도를 출력하고, 영상이 들어오는 카메라마다 사진 한 장을 src/logs/cam_<번호>.jpg 로 저장한다.
사진을 보고 로봇 손이 보이는 번호를 teleop.py --cam2 <번호> 로 쓴다 (노트북 웹캠은 보통 0번).
구글 미트·줌·카톡 영상통화가 카메라를 쓰고 있으면 안 열린다.

아이폰 + Camo (11/18 노트북에서 확인): USB 유선, Camo Studio 에서 '세로 화면' 모드(미팅 모드는 가운데만 잘림),
30fps → 1번 = 720x1280. 열 때는 demo_recorder.open_camera 가 MSMF 방식으로 연다 (DSHOW 는 까만 화면).
"""
import sys
from pathlib import Path

import cv2

from demo_recorder import open_camera

HERE = Path(__file__).parent


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    (HERE / "logs").mkdir(exist_ok=True)
    found = 0
    for i in range(6):
        cap, how, img = open_camera(i, 1280, 720)
        if cap is None:
            continue
        for _ in range(15):                     # 처음 몇 장은 어둡거나 흐림
            ok, frame = cap.read()
            if ok:
                img = frame
        cap.release()
        out = HERE / "logs" / f"cam_{i}.jpg"
        cv2.imwrite(str(out), img)
        print(f"{i}번: {img.shape[1]}x{img.shape[0]} ({how}) → {out}")
        found += 1
    if not found:
        print("영상이 들어오는 카메라가 없어요 — 폰 웹캠 앱·USB 연결, 다른 프로그램의 카메라 사용을 확인하세요")


if __name__ == "__main__":
    main()
