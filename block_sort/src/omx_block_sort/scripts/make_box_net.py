#!/usr/bin/env python3
"""상자 전개도 PDF (실제 크기) — 인쇄해서 색칠·오려 붙이기용.

치수는 scene.py의 BIN_OUTER(가로=세로), BIN_HEIGHT(높이)를 쓴다 (기본 7 × 7 × 3 cm, 뚜껑 없음).

  python scripts/make_box_net.py            # → docs/box_net_A4_4boxes.pdf, docs/box_net_cross_2pages.pdf

1) box_net_A4_4boxes.pdf  A4 가로 1장에 상자 4개.
   상자마다 [뒷벽–바닥–앞벽] 한 조각 + 옆벽 2장 (십자 전개도 4개는 A4 1장에 안 들어감).
2) box_net_cross_2pages.pdf  십자 전개도(한 조각) + 풀칠 날개, A4 세로 2장(장당 2개).
실선 = 자르기, 점선 = 접기(안쪽으로). 반드시 '실제 크기(100%)'로 인쇄.
"""
import os
import sys

from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from fontTools.pens.recordingPen import RecordingPen
from fontTools.ttLib import TTFont
from reportlab.pdfgen import canvas

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import scene as S  # noqa: E402

# 한글: Noto Sans CJK KR 글자 윤곽선을 fontTools로 읽어 벡터 경로로 그린다
# (reportlab TTF 임베딩은 CJK 폰트에서 글자가 비는 문제가 있어 사용하지 않음)
_NOTO = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
_font = TTFont(_NOTO, fontNumber=1)          # 1 = KR
_gs = _font.getGlyphSet()
_cmap = _font.getBestCmap()
_upm = _font['head'].unitsPerEm
_glyph_cache = {}


def _glyph(ch):
    if ch not in _glyph_cache:
        name = _cmap.get(ord(ch), '.notdef')
        pen = RecordingPen()
        _gs[name].draw(pen)
        _glyph_cache[ch] = (pen.value, _gs[name].width)
    return _glyph_cache[ch]


def text_width(s, size):
    return sum(_glyph(ch)[1] for ch in s) * size / _upm


def draw_text(c, s, x, y, size, anchor='left'):
    """x, y는 pt, size는 pt. anchor: left | center | right (기준선 y)."""
    w = text_width(s, size)
    x -= {'left': 0, 'center': w / 2, 'right': w}[anchor]
    k = size / _upm
    p = c.beginPath()
    for ch in s:
        ops, adv = _glyph(ch)
        for op, args in ops:
            pts = [(x + px * k, y + py * k) for px, py in args]
            if op == 'moveTo':
                p.moveTo(*pts[0])
            elif op == 'lineTo':
                p.lineTo(*pts[0])
            elif op == 'curveTo':
                p.curveTo(*pts[0], *pts[1], *pts[2])
            elif op == 'qCurveTo':       # (CFF 폰트라 거의 없음) 2차 → 직선 근사
                for q in pts:
                    p.lineTo(*q)
            elif op in ('closePath', 'endPath'):
                p.close()
        x += adv * k
    c.drawPath(p, stroke=0, fill=1, fillMode=1)


KR = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}
L = S.BIN_OUTER * 1000      # 가로=세로 (mm)
Hh = S.BIN_HEIGHT * 1000    # 높이 (mm)
TAB = 8                     # 풀칠 날개 (mm)
GRAY = (0.55, 0.55, 0.55)


def face(c, x, y, w, h, text=None, sub=None):
    """면 하나: 안쪽 글자만 (선은 따로)."""
    if text:
        c.setFillColorRGB(*GRAY)
        draw_text(c, text, (x + w / 2) * mm, (y + h / 2 + (1.2 if sub else -1.2)) * mm, 7, 'center')
        if sub:
            draw_text(c, sub, (x + w / 2) * mm, (y + h / 2 - 3.2) * mm, 5.5, 'center')


def cut(c, pts, closed=True):
    c.setStrokeColorRGB(0, 0, 0)
    c.setLineWidth(0.6)
    c.setDash()
    p = c.beginPath()
    p.moveTo(pts[0][0] * mm, pts[0][1] * mm)
    for x, y in pts[1:]:
        p.lineTo(x * mm, y * mm)
    if closed:
        p.close()
    c.drawPath(p, stroke=1, fill=0)


def fold(c, x0, y0, x1, y1):
    c.setStrokeColorRGB(0.25, 0.25, 0.25)
    c.setLineWidth(0.4)
    c.setDash(2 * mm, 1.2 * mm)
    c.line(x0 * mm, y0 * mm, x1 * mm, y1 * mm)
    c.setDash()


def header(c, page_w, page_h, title, lines):
    c.setFillColorRGB(0, 0, 0)
    draw_text(c, title, 8 * mm, page_h * mm - 6.5 * mm, 8)
    c.setFillColorRGB(0.3, 0.3, 0.3)
    draw_text(c, '   '.join(lines), (page_w - 8) * mm, page_h * mm - 6.5 * mm, 6, 'right')


# ---------------------------------------------------------------- 1) A4 가로 1장
def sheet_4boxes(path):
    pw, ph = 297, 210
    c = canvas.Canvas(path, pagesize=landscape(A4))
    c.setTitle('블럭 정리 상자 전개도 (A4 1장, 4개)')
    g = 1.5
    col_h = Hh + L + Hh
    total_w = 4 * L + 3 * g
    total_h = col_h + 2 * (g + Hh)
    x0 = (pw - total_w) / 2
    y_top = (ph + total_h) / 2 - 2          # 위쪽에 제목 공간
    header(c, pw, ph, f'블럭 정리 상자 전개도 — {L / 10:g}×{L / 10:g}×{Hh / 10:g} cm, 4개',
           ['실제 크기(100%)로 인쇄', '실선 자르기 · 점선 접기', '옆벽은 테이프로 붙이기'])
    for i, col in enumerate(S.COLOR_NAMES):
        x = x0 + i * (L + g)
        name = KR[col]
        # 한 조각: 뒷벽(위) - 바닥 - 앞벽(아래)
        yb = y_top - col_h
        cut(c, [(x, yb), (x + L, yb), (x + L, y_top), (x, y_top)])
        fold(c, x, yb + Hh, x + L, yb + Hh)
        fold(c, x, yb + Hh + L, x + L, yb + Hh + L)
        face(c, x, yb + Hh + L, L, Hh, f'{name} · 뒷벽', f'{L:g}×{Hh:g} mm')
        face(c, x, yb + Hh, L, L, f'{name} 상자 · 바닥', f'{L:g}×{L:g} mm (자로 확인)')
        face(c, x, yb, L, Hh, f'{name} · 앞벽')
        # 옆벽 2장
        for k in range(2):
            ys = yb - g - Hh - k * (Hh + g)
            cut(c, [(x, ys), (x + L, ys), (x + L, ys + Hh), (x, ys + Hh)])
            face(c, x, ys, L, Hh, f'{name} · 옆벽 {k + 1}', f'{L:g}×{Hh:g} mm')
    c.showPage()
    c.save()


# ---------------------------------------------------------------- 2) 십자 전개도
def cross_net(c, cx, cy, name):
    """바닥 중심 (cx, cy). 앞/뒤벽은 위·아래, 옆벽은 좌·우. 옆벽 양 끝에 풀칠 날개."""
    x0, y0 = cx - L / 2, cy - L / 2
    x1, y1 = x0 + L, y0 + L
    t = TAB
    # 외곽선 (시계 반대 방향): 아래 앞벽 → 오른쪽 옆벽(+날개) → 위 뒷벽 → 왼쪽 옆벽(+날개)
    pts = [
        (x0, y0 - Hh), (x1, y0 - Hh), (x1, y0),
        (x1 + 1.5, y0 - t), (x1 + Hh - 1.5, y0 - t), (x1 + Hh, y0),        # 오른쪽 옆벽 아래 날개
        (x1 + Hh, y1),
        (x1 + Hh - 1.5, y1 + t), (x1 + 1.5, y1 + t), (x1, y1),             # 오른쪽 옆벽 위 날개
        (x1, y1 + Hh), (x0, y1 + Hh), (x0, y1),
        (x0 - 1.5, y1 + t), (x0 - Hh + 1.5, y1 + t), (x0 - Hh, y1),        # 왼쪽 옆벽 위 날개
        (x0 - Hh, y0),
        (x0 - Hh + 1.5, y0 - t), (x0 - 1.5, y0 - t), (x0, y0),             # 왼쪽 옆벽 아래 날개
    ]
    cut(c, pts)
    for a, b, d, e in [(x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1),
                       (x1, y0, x1 + Hh, y0), (x1, y1, x1 + Hh, y1),
                       (x0 - Hh, y0, x0, y0), (x0 - Hh, y1, x0, y1)]:
        fold(c, a, b, d, e)
    face(c, x0, y0, L, L, f'{name} 상자 · 바닥', f'{L:g}×{L:g} mm (자로 확인)')
    face(c, x0, y1, L, Hh, f'{name} · 뒷벽')
    face(c, x0, y0 - Hh, L, Hh, f'{name} · 앞벽')
    for xs in (x0 - Hh, x1):
        c.saveState()
        c.translate((xs + Hh / 2) * mm, cy * mm)
        c.rotate(90)
        c.setFillColorRGB(*GRAY)
        draw_text(c, f'{name} · 옆벽', 0, -1 * mm, 7, 'center')
        c.restoreState()
    c.setFillColorRGB(*GRAY)
    for (tx, ty) in [(x1 + Hh / 2, y0 - t / 2), (x1 + Hh / 2, y1 + t / 2),
                     (x0 - Hh / 2, y1 + t / 2), (x0 - Hh / 2, y0 - t / 2)]:
        draw_text(c, '풀', tx * mm, (ty - 0.8) * mm, 5, 'center')


def sheet_cross(path):
    pw, ph = 210, 297
    c = canvas.Canvas(path, pagesize=A4)
    c.setTitle('블럭 정리 상자 전개도 (십자형, 2장)')
    span = L + 2 * Hh
    for page in range(2):
        header(c, pw, ph, f'블럭 정리 상자 전개도 (십자형) {page + 1}/2 — {L / 10:g}×{L / 10:g}×{Hh / 10:g} cm',
               ['실제 크기(100%)', '실선 자르기 · 점선 접기', '"풀" 날개를 옆벽 안쪽에'])
        for k in range(2):
            col = S.COLOR_NAMES[page * 2 + k]
            cy = ph / 2 + (span / 2 + 6) * (1 if k == 0 else -1) - 3
            cross_net(c, pw / 2, cy, KR[col])
        c.showPage()
    c.save()


def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs')
    os.makedirs(out, exist_ok=True)
    a = os.path.abspath(os.path.join(out, 'box_net_A4_4boxes.pdf'))
    b = os.path.abspath(os.path.join(out, 'box_net_cross_2pages.pdf'))
    sheet_4boxes(a)
    sheet_cross(b)
    print(a)
    print(b)


if __name__ == '__main__':
    main()
