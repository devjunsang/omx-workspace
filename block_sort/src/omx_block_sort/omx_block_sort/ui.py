"""카메라 상태 UI 공용 그리기 (sim_ui.py, teleop_leader.py).

화면 구성 (실제 장비와 같은 카메라 3개 + 패널 1칸):
  ┌ 상단 RGB ─────┬ 상단 깊이 ────┐
  ├ 손목 RGB ─────┼ 조작/캘리브 패널┤
  └ 상태 (관절·성공·키 안내) ─────┘
내부는 RGB로 그리고 cv2.imshow 직전에 BGR로 바꾼다. 한글은 Pillow + Noto CJK.
"""
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import scene as S

W, H = 400, 300
STATUS_H = 150
COLOR_RGB = {c: tuple(int(255 * v) for v in S.COLORS[c][:3]) for c in S.COLOR_NAMES}

_FONT_PATHS = [
    ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 1),   # index 1 = KR
    ('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 1),
]
_fonts = {}


def font(size, bold=False):
    key = (size, bold)
    if key not in _fonts:
        f = None
        for path, idx in (_FONT_PATHS[::-1] if bold else _FONT_PATHS):
            if os.path.exists(path):
                f = ImageFont.truetype(path, size, index=idx,
                                       layout_engine=ImageFont.Layout.BASIC)
                break
        _fonts[key] = f or ImageFont.load_default()
    return _fonts[key]


_mask_cache = {}


def _text_mask(s, size, bold, anchor):
    """글자 모양(L 마스크)을 캐시 — 매 프레임 같은 글자를 다시 래스터화하지 않음."""
    key = (s, size, bold, anchor)
    m = _mask_cache.get(key)
    if m is None:
        f = font(size, bold)
        l, t, r, b = f.getbbox(s, anchor=anchor)
        if r <= l or b <= t:
            m = (None, 0, 0)
        else:
            im = Image.new('L', (r - l, b - t), 0)
            ImageDraw.Draw(im).text((-l, -t), s, font=f, fill=255, anchor=anchor)
            m = (im, l, t)
        if len(_mask_cache) > 5000:
            _mask_cache.clear()
        _mask_cache[key] = m
    return m


class Canvas:
    """numpy RGB 이미지 위에 Pillow로 도형·한글 텍스트를 그린다."""

    def __init__(self, img):
        self.im = Image.fromarray(img)
        self.d = ImageDraw.Draw(self.im)

    def rect(self, x0, y0, x1, y1, fill=None, outline=None, width=1, radius=0):
        if radius:
            self.d.rounded_rectangle((x0, y0, x1, y1), radius, fill=fill, outline=outline, width=width)
        else:
            self.d.rectangle((x0, y0, x1, y1), fill=fill, outline=outline, width=width)

    def text(self, s, x, y, size=13, color=(30, 30, 30), bold=False, anchor='la'):
        mask, l, t = _text_mask(s, size, bold, anchor)
        if mask is not None:
            x0, y0 = int(x + l), int(y + t)
            self.im.paste(tuple(color), (x0, y0, x0 + mask.width, y0 + mask.height), mask)

    def array(self):
        return np.asarray(self.im).copy()


class Screen:
    """numpy 이미지에 cv2로 도형을 그리고, 한글 텍스트는 모아서 마지막에 Pillow로 한 번에."""

    def __init__(self, w, h, bg=(245, 245, 245)):
        self.img = np.full((h, w, 3), bg, np.uint8)
        self.texts = []
        self.buttons = []           # [(x0, y0, x1, y1, callback)]

    def text(self, s, x, y, size=13, color=(40, 40, 40), bold=False, anchor='la'):
        self.texts.append((s, x, y, size, color, bold, anchor))

    def rect(self, x0, y0, x1, y1, color, fill=True):
        cv2.rectangle(self.img, (int(x0), int(y0)), (int(x1), int(y1)), color, -1 if fill else 1)

    def button(self, x0, y0, x1, y1, label, cb, color=(225, 225, 225), fg=(40, 40, 40), enabled=True, size=13):
        if not enabled:
            color, fg = (235, 235, 235), (170, 170, 170)
        self.rect(x0, y0, x1, y1, color)
        self.rect(x0, y0, x1, y1, (190, 190, 190), fill=False)
        self.text(label, (x0 + x1) / 2, (y0 + y1) / 2, size, fg, anchor='mm')
        if enabled:
            self.buttons.append((x0, y0, x1, y1, cb))

    def paste(self, img, x, y):
        h, w = img.shape[:2]
        self.img[y:y + h, x:x + w] = img

    def finish(self):
        c = Canvas(self.img)
        for s, x, y, size, color, bold, anchor in self.texts:
            c.text(s, x, y, size, color, bold, anchor)
        return c.array()


def depth_to_color(d, near=None, far=None):
    """uint16 mm → RGB 컬러맵 (가까울수록 따뜻한 색, 0=검정). 기본 범위: 바닥 ~ 바닥-25cm."""
    floor_mm = S.TOP_CAM_POS[2] * 1000
    far = far or floor_mm + 5
    near = near or floor_mm - 250
    x = np.clip((far - d.astype(np.float32)) / (far - near), 0, 1)
    c = cv2.applyColorMap((x * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    c[d == 0] = 0
    return cv2.cvtColor(c, cv2.COLOR_BGR2RGB)


def _fit(img):
    return img if img.shape[:2] == (H, W) else cv2.resize(img, (W, H), interpolation=cv2.INTER_NEAREST)


def _label(img, title, sub=None):
    c = Canvas(img)
    c.rect(0, 0, W, 22, fill=(30, 30, 30))
    c.text(title, 6, 11, 13, (255, 255, 255), anchor='lm')
    if sub:
        c.text(sub, W - 6, 11, 12, (180, 220, 255), anchor='rm')
    return c.array()


def window_closed(name):
    """창 닫기 버튼으로 닫혔는지 (Qt 백엔드는 닫힌 창 조회 시 예외를 던짐)."""
    try:
        return cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


def camera_tiles(env, images=None, top_overlay=None):
    """상단 RGB, 상단 깊이, 손목 — images(env.observe()['images'])가 있으면 재사용."""
    images = images or {}
    top = _fit(images['top']) if 'top' in images else env.render('top', W, H)
    if top_overlay is not None:
        top = top_overlay(top.copy())
    depth_mm = _fit(images['top_depth']) if 'top_depth' in images else env.render_depth('top', W, H)
    wrist = _fit(images['wrist']) if 'wrist' in images else env.render('wrist', W, H)
    valid = depth_mm[depth_mm > 0]
    dsub = f'{valid.min()}–{valid.max()} mm' if valid.size else 'no data'
    return (_label(top, '상단 RGB (D435급)'),
            _label(depth_to_color(depth_mm), '상단 깊이', dsub),
            _label(wrist, '손목 카메라'))


def status_panel(env, header, action, hints, badge=None):
    """header: 첫 줄, badge: (text, RGB) 오른쪽 위 강조 (예: REC)."""
    c = Canvas(np.full((STATUS_H, 2 * W, 3), 245, np.uint8))
    q = env.data.qpos[env.state_qadr]
    c.text(header, 10, 8, 14)
    if badge:
        text, col = badge
        c.rect(2 * W - 150, 6, 2 * W - 8, 32, fill=col, radius=4)
        c.text(text, 2 * W - 79, 19, 15, (255, 255, 255), bold=True, anchor='mm')
    for i, n in enumerate(['j1', 'j2', 'j3', 'j4', 'j5', 'grip']):
        x = 10 + i * 130
        c.text(n, x, 40, 13, (90, 90, 90))
        c.text(f'{q[i]:+.2f}', x + 36, 40, 14)
        c.text(f'cmd {action[i]:+.2f}', x, 60, 12, (120, 120, 120))
        v = np.clip((q[i] + np.pi) / (2 * np.pi), 0, 1) if i < 5 else np.clip(q[i], 0, 1)
        c.rect(x, 80, x + 110, 87, fill=(210, 210, 210))
        c.rect(x, 80, x + int(110 * v), 87, fill=(230, 140, 90))
    c.text('상자에 넣은 블럭:', 10, 100, 13, (90, 90, 90))
    for i, (col, ok) in enumerate(zip(S.COLOR_NAMES, env.success_mask())):
        x = 140 + i * 150
        c.rect(x, 100, x + 18, 118, fill=COLOR_RGB[col])
        c.text(f'{col} {"OK" if ok else "-"}', x + 26, 100, 13,
               (20, 150, 40) if ok else (90, 90, 90), bold=bool(ok))
    c.text(hints, 10, 127, 12, (130, 130, 130))
    return c.array()


def compose(env, header, action, hints, panel, badge=None, images=None, top_overlay=None):
    """panel: 오른쪽 아래 칸 (W×H RGB). top_overlay: 상단 RGB에 덧그릴 함수. 반환값은 BGR."""
    top, depth, wrist = camera_tiles(env, images, top_overlay)
    grid = np.vstack([np.hstack([top, depth]), np.hstack([wrist, panel])])
    frame = np.vstack([grid, status_panel(env, header, action, hints, badge)])
    return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)


PANEL_ORIGIN = (W, H)   # 창 좌표에서 패널 칸의 왼쪽 위


def info_panel(lines, title='정보'):
    c = Canvas(np.full((H, W, 3), 250, np.uint8))
    c.rect(0, 0, W, 22, fill=(30, 30, 30))
    c.text(title, 6, 11, 13, (255, 255, 255), anchor='lm')
    for i, s in enumerate(lines):
        c.text(s, 12, 36 + 22 * i, 13)
    return c.array()
