"""대상 색 강조: 고른 색만 컬러로 남기고 나머지는 흑백으로 바꾼다 (학습 변환·실행 모두 같은 함수).

왜: 색 입력(원-핫 4칸)만 붙인 v4_color 모델은 색 입력을 무시하고 장면을 외웠다
(색만 바꿔 넣어도 도착 지점이 1 cm 안쪽으로만 달라짐, docs/ISSUES.md #1).
영상에서 대상 블럭·상자만 색이 남아 있으면 "색이 있는 블럭을 색이 있는 상자에 넣기"만 배우면 된다.

numpy·cv2만 사용 (.venv·.venv_lerobot 양쪽에서 import).
"""
import cv2
import numpy as np

COLORS = ('red', 'yellow', 'blue', 'green')
# HSV(OpenCV: H 0–180). 상자는 블럭보다 옅고(채도 낮음), 강의장처럼 밝으면 더 옅어져서 채도 기준을 낮게 잡음.
# 바닥 카펫·로봇은 채도가 낮아(<40) 걸리지 않음. 파랑 상자는 하늘색(H≈90–100)이라 파랑 범위를 넓힘.
HUE = {'red': [(0, 10), (165, 180)], 'yellow': [(15, 38)], 'green': [(40, 85)], 'blue': [(88, 130)]}
SAT_MIN = {'red': 70, 'yellow': 55, 'green': 50, 'blue': 60}
VAL_MIN = 50
GROW_PX = 3          # 가장자리까지 색이 남게 마스크를 조금 키움


def mask(img, color):
    """RGB uint8 (H,W,3) → 대상 색 영역 uint8 마스크 (0/255)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    m = np.zeros(img.shape[:2], np.uint8)
    for lo, hi in HUE[color]:
        m |= cv2.inRange(hsv, (lo, SAT_MIN[color], VAL_MIN), (hi, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))      # 점 잡음 제거
    if GROW_PX:
        m = cv2.dilate(m, np.ones((2 * GROW_PX + 1, 2 * GROW_PX + 1), np.uint8))
    return m


def apply(img, color):
    """RGB uint8 이미지에서 color만 컬러로 남기고 나머지는 흑백. color가 None이면 그대로."""
    if color is None:
        return img
    gray = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), cv2.COLOR_GRAY2RGB)
    m = mask(img, color).astype(bool)
    out = gray
    out[m] = img[m]
    return out


def apply_seq(imgs, color):
    """(T,H,W,3) 영상 묶음에 apply."""
    return np.stack([apply(im, color) for im in imgs])
