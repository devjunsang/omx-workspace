"""Annotate saved real and simulated wrist frames using the production detector."""

import argparse
import json
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

from omx_assembly import wrist
from omx_simulation.block_layouts import BASE_SCENE
from omx_simulation.scene import read_config

FONT = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
FRAME_PAIRS = [(503, 566), (1571, 1635), (2773, 2836), (3944, 4007),
               (5117, 5180), (6300, 6363), (7664, 7727)]


def detected_overlay(image):
    feature = wrist.block_blob(image)
    copy = image.copy()
    if feature is not None:
        block, _, _ = wrist.segment(image)
        mask = cv2.morphologyEx(block.astype('uint8'), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        candidate = 1 + int(np.argmax(stats[1:, 4]))
        contours, _ = cv2.findContours((labels == candidate).astype('uint8'),
                                       cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(copy, contours, -1, (140, 255, 90), 2, cv2.LINE_AA)
        center = tuple(round(value) for value in feature[:2])
        cv2.drawMarker(copy, center, (0, 210, 255), cv2.MARKER_CROSS, 24, 3)
    return cv2.cvtColor(copy, cv2.COLOR_BGR2RGB), feature


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path, help='first real run, including videos/0_0/camera1.mp4')
    parser.add_argument('reference_dir', type=Path, help='saved simulated oracle images and results')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    config = read_config(BASE_SCENE)
    camera = cv2.VideoCapture(str(args.episode / 'videos/0_0/camera1.mp4'))
    observations = {}
    real = {}
    try:
        for idx in (i for pair in FRAME_PAIRS for i in pair):
            camera.set(cv2.CAP_PROP_POS_FRAMES, idx)
            ok, frame = camera.read()
            if not ok:
                raise ValueError(f'Could not read camera1 frame {idx}')
            real[idx] = wrist.undistort(frame, config, 'left')
            _, observations[idx] = detected_overlay(real[idx])
    finally:
        camera.release()

    result = json.loads((args.reference_dir / 'results.json').read_text())
    reference = np.median([row['feature'] for row in result['references']], axis=0)
    name = f'oracle_seed11_deeper{result["selected_depth_offset_mm"]:.0f}mm'
    sim_open = cv2.imread(str(args.reference_dir / f'{name}.png'))
    sim_lift = wrist.undistort(cv2.imread(str(args.reference_dir / f'{name}_lifted.png')), config, 'left')
    panels = [
        (real[503], '실물 · 닫기 직전', '첫 실물 실행 · camera1 프레임 503'),
        (sim_open, '시뮬 · 정답 파지 직전', '튜닝 시드 11 · 열린 그리퍼'),
        (real[566], '실물 · 닫기 1.8초 뒤', '첫 실물 실행 · camera1 프레임 566'),
        (sim_lift, '시뮬 · 들어 올린 뒤', '튜닝 시드 11 · 정답 좌표로 파지'),
    ]
    normal = FontProperties(fname=str(FONT))
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), facecolor='#f5f7f9')
    fig.subplots_adjust(top=.81, bottom=.11, wspace=.11, hspace=.34, left=.05, right=.95)
    fig.text(.05, .94, '왼손목 카메라의 U 블록 인식', size=25, color='#172334', fontproperties=normal)
    fig.text(.05, .895, '연두색은 검출 윤곽, 노란 십자는 OpenCV가 읽은 중심입니다.',
             size=13, color='#405369', fontproperties=normal)
    for ax, (frame, title, caption) in zip(axes.flat, panels):
        rendered, blob = detected_overlay(frame)
        ax.imshow(rendered)
        ax.axis('off')
        ax.set_title(title, loc='left', size=15, color='#172334', fontproperties=normal)
        value = ('검출 없음' if blob is None else
                 f'중심 ({blob[0]:.0f}, {blob[1]:.0f}) px · 면적 {blob[3]:,} px²')
        ax.text(0, -.045, caption + '   |   ' + value, transform=ax.transAxes,
                va='top', fontsize=9, color='#405369', fontproperties=normal)
    fig.text(.05, .055, (f'시뮬 제어 목표는 튜닝 영상 5개의 중앙값 ({reference[0]:.0f}, '
                         f'{reference[1]:.0f}) px입니다. 실물 영상은 기존 녹화의 사후 분석입니다.'),
             size=11, color='#405369', fontproperties=normal)
    fig.savefig(args.reference_dir / 'wrist-recognition-real-vs-twin.png', dpi=145)
    plt.close(fig)
    preclose = sum(observations[i] is not None for i, _ in FRAME_PAIRS)
    print(f'Real pre-close: {preclose}/{len(FRAME_PAIRS)} returned a valid block blob')


if __name__ == '__main__':
    main()
