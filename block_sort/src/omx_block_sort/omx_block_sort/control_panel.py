"""조작 패널 (오른쪽 아래 칸): MoveIt처럼 로컬에서 로봇을 움직이는 버튼 + 리더 캘리브레이션.

탭
  조작        리더/수동 모드, 관절 ± (누르고 있으면 계속), 그리퍼 끝 X/Y/Z 이동, 홈·열기·닫기
  캘리브레이션 ① 영점 캡처 ② 그리퍼 놓음 ③ 그리퍼 당김 → 저장
  녹화        녹화 시작/저장/버리기/새 배치, 단위(블럭 4개/1개), 자동 저장, 카운트다운, 최근 에피소드
  커버리지    블럭 시작 위치 히트맵·회전 분포, 상단 화면 겹치기, 빈 곳 우선 배치
패널은 '목표 자세(target)'만 바꾸고, 실제 명령은 teleop 루프가 속도 제한을 걸어 따라간다.
"""
from dataclasses import dataclass

import numpy as np

from . import scene as S
from .calib import REF_POSE, LeaderCalib
from .ik import IK
from .coverage import YAW_BINS, cell_to_view, heat_color, world_to_view
from .ui import COLOR_RGB, H, W, Canvas  # noqa: F401

KR = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}

ACCENT = (230, 120, 40)
GRAY = (225, 225, 225)
DARK = (40, 40, 40)
JOINT_NAMES = ['j1 베이스', 'j2 어깨', 'j3 팔꿈치', 'j4 손목상하', 'j5 손목회전', '그리퍼']


@dataclass
class Button:
    name: str
    label: str
    x0: int
    y0: int
    x1: int
    y1: int
    hold: bool = False      # 누르고 있는 동안 계속 동작

    def hit(self, x, y):
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


class ControlPanel:
    def __init__(self, model, calib: LeaderCalib, calib_path, recorder=None):
        self.rec = recorder
        self.requests = []            # teleop 루프가 처리할 요청 (예: 'new_layout')
        self.cov = None               # Coverage (teleop이 설정)
        self.blocks_now = None        # 현재 블럭 [(color, x, y, yaw)] 를 돌려주는 함수
        self.cov_overlay = False      # 상단 화면에 히트맵 겹치기
        self.cov_priority = True      # 새 배치 시 빈 곳 우선
        self.cov_filter = None        # 히트맵 색 필터 (None = 전체)
        self.ik = IK(model)
        self.calib = calib
        self.calib_path = calib_path
        self.tab = 'control'
        self.mode = 'leader'          # leader | manual
        self.fine = False
        self.pressed = None
        self.target = None            # 수동 모드 목표 (6)
        self.msg = ''
        self._raw = None
        self.buttons = {'control': self._layout_control(), 'calib': self._layout_calib(),
                        'rec': self._layout_rec(), 'cov': self._layout_cov()}
        self.tabs = [Button('tab_control', '조작', 0, 0, 70, 26),
                     Button('tab_calib', '캘리브레이션', 70, 0, 180, 26),
                     Button('tab_rec', '녹화', 180, 0, 250, 26),
                     Button('tab_cov', '커버리지', 250, 0, 340, 26)]

    # ---------------- layout ----------------
    def _layout_control(self):
        b = [Button('mode_leader', '리더 모드', 6, 32, 96, 58),
             Button('mode_manual', '수동 모드', 100, 32, 190, 58),
             Button('speed', '속도: 빠름', 300, 32, 394, 58)]
        for i in range(6):
            y = 66 + i * 29
            b.append(Button(f'j{i}-', '−', 90, y, 116, y + 24, hold=True))
            b.append(Button(f'j{i}+', '+', 164, y, 190, y + 24, hold=True))
        cart = [('x+', 'X+ 앞'), ('x-', 'X− 뒤'), ('y+', 'Y+ 왼쪽'), ('y-', 'Y− 오른쪽'),
                ('z+', 'Z+ 위'), ('z-', 'Z− 아래')]
        for k, (n, lab) in enumerate(cart):
            r, c = divmod(k, 2)
            x = 204 + c * 96
            y = 84 + r * 30
            b.append(Button(f'c{n}', lab, x, y, x + 90, y + 25, hold=True))
        b += [Button('home', '홈', 204, 180, 264, 206),
              Button('open', '열기', 268, 180, 328, 206),
              Button('close', '닫기', 332, 180, 394, 206),
              Button('zero', '영점 자세', 204, 210, 298, 236),
              Button('stop', '정지', 302, 210, 394, 236)]
        return b

    def _layout_calib(self):
        return [Button('cap_zero', '① 영점 캡처', 6, 196, 130, 222),
                Button('cap_rel', '② 그리퍼 놓음', 134, 196, 262, 222),
                Button('cap_sq', '③ 그리퍼 당김', 266, 196, 394, 222),
                Button('cal_save', '저장', 6, 228, 130, 254),
                Button('cal_reset', '초기화', 134, 228, 262, 254),
                Button('cal_test', '리더로 확인', 266, 228, 394, 254)]

    def _layout_rec(self):
        return [Button('rec_toggle', '● 녹화 시작', 6, 48, 196, 84),
                Button('rec_discard', '버리기', 200, 48, 296, 84),
                Button('rec_new', '새 배치', 300, 48, 394, 84),
                Button('opt_mode', '단위', 6, 124, 196, 146),
                Button('opt_autosave', '자동 저장', 200, 124, 394, 146),
                Button('opt_cd', '카운트다운', 6, 150, 196, 172),
                Button('opt_auto', '저장 후 새 배치', 200, 150, 394, 172)]

    def _layout_cov(self):
        b = [Button('cov_overlay', '화면에 겹치기', 190, 222, 290, 246),
             Button('cov_priority', '빈 곳 우선', 294, 222, 394, 246)]
        for k, c in enumerate(S.COLOR_NAMES):
            b.append(Button(f'cov_f{k}', c, 190, 68 + k * 18, 394, 85))
        return b

    # ---------------- input ----------------
    def on_mouse(self, down, x, y, cmd):
        """창 좌표를 패널 좌표로 바꿔서 넘겨줄 것. down=True 누름 / False 뗌."""
        if not down:
            self.pressed = None
            return
        for t in self.tabs:
            if t.hit(x, y):
                self.tab = t.name[4:]
                self.msg = ('기준 자세로 이동 중 — 리더를 같은 자세로 맞추세요'
                            if self.tab == 'calib' else '')
                return
        for btn in self.buttons[self.tab]:
            if btn.hit(x, y):
                if btn.hold:
                    self._to_manual(cmd)
                    self.pressed = btn.name
                else:
                    self._click(btn.name, cmd)
                return

    def _to_manual(self, cmd):
        if self.mode != 'manual':
            self.mode = 'manual'
            self.target = np.array(cmd, dtype=float)

    def _click(self, name, cmd):
        if name == 'mode_leader':
            self.mode, self.msg = 'leader', '리더를 따라갑니다 (천천히 동기화)'
        elif name == 'mode_manual':
            self._to_manual(cmd)
        elif name == 'speed':
            self.fine = not self.fine
        elif name in ('home', 'zero', 'open', 'close', 'stop'):
            self._to_manual(cmd)
            if name == 'home':
                self.target = S.HOME_Q.copy()
            elif name == 'zero':
                self.target = REF_POSE.copy()
            elif name == 'open':
                self.target[5] = S.GRIPPER_OPEN
            elif name == 'close':
                self.target[5] = S.GRIPPER_CLOSED
            elif name == 'stop':
                self.target = np.array(cmd, dtype=float)
        elif name == 'cap_zero':
            if self._raw is None:
                self.msg = '리더 신호가 없습니다'
                return
            off = -self._raw[:5]
            self.calib.arm_offsets = [float(v) for v in off]
            big = np.abs(off) > 0.3
            self.msg = ('영점 저장됨 (아직 파일 저장 전)' if not big.any() else
                        f'주의: 보정값이 큼 (j{np.flatnonzero(big)[0] + 1}) — 자세 재확인')
        elif name in ('cap_rel', 'cap_sq'):
            if self._raw is None:
                self.msg = '리더 신호가 없습니다'
                return
            if name == 'cap_rel':
                self.calib.grip_released = float(self._raw[5])
                self.msg = '그리퍼 놓음 값 캡처'
            else:
                self.calib.grip_squeezed = float(self._raw[5])
                self.msg = '그리퍼 당김 값 캡처'
        elif name == 'cal_save':
            p = self.calib.save(self.calib_path)
            self.msg = f'저장: {p.replace(str(__import__("os").path.expanduser("~")), "~")}'
        elif name == 'cal_reset':
            self.calib.arm_offsets = [0.0] * 5
            self.calib.grip_released = self.calib.grip_squeezed = None
            self.msg = '보정값 초기화 (저장 전)'
        elif name == 'rec_toggle' and self.rec:
            if self.rec.state == 'idle':
                self.rec.start()
            else:
                self.requests.append('save')
        elif name == 'rec_discard' and self.rec:
            self.rec.discard()
        elif name == 'rec_new':
            self.requests.append('new_layout')
        elif name == 'opt_mode' and self.rec:
            if self.rec.state == 'idle':
                self.rec.mode = 'block' if self.rec.mode == 'full' else 'full'
            else:
                self.msg = '녹화 중에는 단위를 바꿀 수 없습니다'
        elif name == 'opt_autosave' and self.rec:
            self.rec.auto_save = not self.rec.auto_save
        elif name == 'cov_overlay':
            self.cov_overlay = not self.cov_overlay
        elif name == 'cov_priority':
            self.cov_priority = not self.cov_priority
        elif name.startswith('cov_f'):
            c = S.COLOR_NAMES[int(name[5])]
            self.cov_filter = None if self.cov_filter == c else c
        elif name == 'opt_cd' and self.rec:
            self.rec.use_countdown = not self.rec.use_countdown
        elif name == 'opt_auto' and self.rec:
            self.rec.auto_new_layout = not self.rec.auto_new_layout
        elif name == 'cal_test':
            self.tab, self.mode = 'control', 'leader'
            self.msg = '리더를 움직여 시뮬 팔이 같은 자세인지 확인'

    # ---------------- per tick ----------------
    def desired(self, cmd, leader_raw, connected):
        """이번 틱의 목표 자세(6) 또는 None(현재 유지)."""
        self._raw = None if leader_raw is None else np.asarray(leader_raw)
        if self.tab == 'calib':
            return REF_POSE.copy()
        if self.mode == 'leader':
            return self.calib.apply(leader_raw) if connected else None
        if self.target is None:
            self.target = np.array(cmd, dtype=float)
        if self.pressed:
            self._jog(self.pressed)
        return self.target.copy()

    def _jog(self, name):
        dt = 1.0 / S.CTRL_HZ
        if name[0] == 'j':
            i, sign = int(name[1]), (1 if name[2] == '+' else -1)
            v = (0.15 if self.fine else 0.6) * (0.5 if i == 5 else 1.0)
            self.target[i] += sign * v * dt
            self.target[5] = np.clip(self.target[5], 0.0, 1.0)
        elif name[0] == 'c':
            axis = 'xyz'.index(name[1])
            sign = 1 if name[2] == '+' else -1
            v = 0.01 if self.fine else 0.04          # m/s
            pos, R = self.ik.fk(self.target[:5])
            pos[axis] += sign * v * dt
            q, err = self.ik.solve(pos, R, self.target[:5], iters=30)
            if err < 2e-3:
                self.target[:5] = q
                self.msg = ''
            else:
                self.msg = '도달할 수 없는 위치'

    # ---------------- draw ----------------
    def _btn(self, c, b, active=False):
        pressed = self.pressed == b.name
        fill = ACCENT if (active or pressed) else GRAY
        c.rect(b.x0, b.y0, b.x1, b.y1, fill=fill, radius=4)
        c.text(b.label, (b.x0 + b.x1) // 2, (b.y0 + b.y1) // 2, 13,
               (255, 255, 255) if (active or pressed) else DARK, anchor='mm')

    def draw(self, cmd, connected):
        c = Canvas(np.full((H, W, 3), 250, np.uint8))
        c.rect(0, 0, W, 26, fill=(30, 30, 30))
        for t in self.tabs:
            on = t.name[4:] == self.tab
            if on:
                c.rect(t.x0, t.y0, t.x1, t.y1, fill=(250, 250, 250))
            c.text(t.label, (t.x0 + t.x1) // 2, 13, 13, DARK if on else (220, 220, 220),
                   bold=on, anchor='mm')
        c.text('리더 ●' if connected else '리더 ○', W - 8, 13, 12,
               (120, 220, 120) if connected else (200, 120, 120), anchor='rm')
        if self.tab == 'control':
            self._draw_control(c, cmd)
        elif self.tab == 'calib':
            self._draw_calib(c)
        elif self.tab == 'rec':
            self._draw_rec(c)
        else:
            self._draw_cov(c)
        msg = self.msg or (self.rec.msg if (self.rec and self.tab == 'rec') else '')
        if msg:
            c.text(msg, 8, H - 22, 12, (200, 80, 30))
        return c.array()

    def _draw_control(self, c, cmd):
        tgt = self.target if (self.mode == 'manual' and self.target is not None) else cmd
        for b in self.buttons['control']:
            active = (b.name == 'mode_leader' and self.mode == 'leader') or \
                     (b.name == 'mode_manual' and self.mode == 'manual')
            if b.name == 'speed':
                b.label = '속도: 정밀' if self.fine else '속도: 빠름'
            self._btn(c, b, active)
        for i, n in enumerate(JOINT_NAMES):
            y = 66 + i * 29
            c.text(n, 8, y + 12, 12, (70, 70, 70), anchor='lm')
            c.text(f'{tgt[i]:+.2f}', 140, y + 12, 13, anchor='mm')
        c.text('그리퍼 끝 이동 (직교)', 204, 66, 12, (90, 90, 90))
        pos, _ = self.ik.fk(np.asarray(tgt[:5]))
        c.text(f'끝점 x {pos[0] * 100:5.1f}  y {pos[1] * 100:5.1f}  z {pos[2] * 100:5.1f} cm',
               204, 246, 12, (90, 90, 90))

    def _draw_calib(self, c):
        cal = self.calib
        c.text('리더를 시뮬 팔과 같은 기준 자세(모든 관절 0)로 맞추세요', 8, 32, 12, (60, 60, 60))
        c.text('관절', 8, 52, 12, (120, 120, 120))
        c.text('리더 raw', 120, 52, 12, (120, 120, 120))
        c.text('보정값', 210, 52, 12, (120, 120, 120))
        c.text('보정 후', 300, 52, 12, (120, 120, 120))
        raw = self._raw
        out = cal.apply(raw) if raw is not None else None
        for i, n in enumerate(JOINT_NAMES):
            y = 70 + i * 20
            c.text(n, 8, y, 12)
            c.text('—' if raw is None else f'{raw[i]:+.3f}', 120, y, 12)
            if i < 5:
                off = cal.arm_offsets[i]
                c.text(f'{off:+.3f}', 210, y, 12, (200, 80, 30) if abs(off) > 0.3 else (30, 30, 30))
            else:
                g = ('—' if not cal.grip_done else f'{cal.grip_released:+.2f}→{cal.grip_squeezed:+.2f}')
                c.text(g, 210, y, 12)
            c.text('—' if out is None else f'{out[i]:+.3f}', 300, y, 12)
        for b in self.buttons['calib']:
            done = (b.name == 'cap_rel' and cal.grip_released is not None) or \
                   (b.name == 'cap_sq' and cal.grip_squeezed is not None) or \
                   (b.name == 'cap_zero' and any(abs(v) > 0 for v in cal.arm_offsets))
            self._btn(c, b, done)

    def _draw_rec(self, c):
        r = self.rec
        if r is None:
            c.text('녹화기 없음', 8, 40, 13)
            return
        tot = r.total_sec()
        c.text(f'데이터셋 {len(r.episodes)}개 · 총 {int(tot // 60)}분 {int(tot % 60):02d}초', 8, 29, 13, bold=True)
        c.text('…/' + '/'.join(r.out.rstrip('/').split('/')[-2:]), W - 8, 34, 10,
               (130, 130, 130), anchor='ra')
        for b in self.buttons['rec']:
            if b.name == 'rec_toggle':
                b.label = {'idle': '● 녹화 시작', 'countdown': '취소',
                           'recording': '■ 저장'}[r.state]
                if r.confirm_pending:
                    b.label = '■ 그래도 저장'

                fill = (220, 40, 40) if r.state != 'idle' else (60, 60, 60)
                c.rect(b.x0, b.y0, b.x1, b.y1, fill=fill, radius=5)
                c.text(b.label, (b.x0 + b.x1) // 2, (b.y0 + b.y1) // 2, 16, (255, 255, 255),
                       bold=True, anchor='mm')
                continue
            if b.name == 'opt_mode':
                b.label = f'단위: {"블럭 1개" if r.mode == "block" else "블럭 4개"}'
                self._btn(c, b, r.mode == 'block')
            elif b.name == 'opt_autosave':
                b.label = f'자동 저장(넣고 홈 복귀): {"켬" if r.auto_save else "끔"}'
                self._btn(c, b, r.auto_save)
            elif b.name == 'opt_cd':
                b.label = f'카운트다운 {r.countdown_sec}초: {"켬" if r.use_countdown else "끔"}'
                self._btn(c, b, r.use_countdown)
            elif b.name == 'opt_auto':
                b.label = f'저장 후 새 배치: {"켬" if r.auto_new_layout else "끔"}'
                self._btn(c, b, r.auto_new_layout)
            else:
                self._btn(c, b)
        tgt = r.meta.get('target_color') if r.state == 'recording' else None
        if r.state == 'recording':
            st = f'● 녹화 중  {r.n_frames / S.CTRL_HZ:5.1f}초 · {r.n_frames} 프레임'
            if r.mode == 'block' and tgt:
                st += f'  · 대상 {KR.get(tgt, tgt)}'
            col = (220, 40, 40)
        elif r.state == 'countdown':
            st, col = f'{r.countdown_left()}초 후 녹화 시작…', (220, 120, 0)
        else:
            st, col = '대기 — 녹화 시작을 누르거나 r 키', (90, 90, 90)
        c.text(st, 8, 88, 13, col, bold=r.state != 'idle')
        hint = ('저장: 영상 3개 + 관절 각도 6 + 리더 명령 6 (30 Hz)' if not r.auto_save else
                ('대상 블럭을 상자에 넣고 홈 자세로 돌아오면 자동 저장' if r.mode == 'block' else
                 '4개 모두 넣고 홈 자세로 돌아오면 자동 저장'))
        c.text(hint, 8, 106, 11, (110, 110, 110))
        c.text('최근 에피소드', 8, 178, 12, (90, 90, 90))
        for i, e in enumerate(r.episodes[-4:][::-1]):
            y = 194 + i * 18
            ok = e['ok'] == e['n'] and e['n'] > 0
            c.text(e['name'], 8, y, 12)
            c.text(f'{e["sec"]:5.1f}s', 118, y, 12)
            unit = KR.get(e.get('target'), '1개') if e.get('mode') == 'block' else '4개'
            c.text(unit, 172, y, 12, (90, 90, 90))
            c.text(f'성공 {e["ok"]}/{e["n"]}', 224, y, 12, (20, 150, 40) if ok else (200, 80, 30))
            c.text('리더' if e['source'] == 'leader_teleop' else ('전문가' if 'expert' in e['source'] else e['source']),
                   310, y, 12, (120, 120, 120))

    def _draw_cov(self, c):
        cov = self.cov
        if cov is None:
            c.text('커버리지 정보 없음', 8, 40, 13)
            return
        # 히트맵 (상단 카메라와 같은 방향: 위 = 로봇 앞, 오른쪽 = 로봇 오른쪽)
        ox, oy, size = 8, 46, 170
        filt = None if self.cov_filter is None else S.COLOR_NAMES.index(self.cov_filter)
        grid = cov.total() if filt is None else cov.counts[filt]
        vmax = max(1, int(grid[cov.valid].max()) if cov.valid.any() else 1)
        title = '블럭 시작 위치' + ('' if filt is None else f' · {KR[self.cov_filter]}')
        c.text(title, ox, 30, 12, (60, 60, 60), bold=True)
        for i in range(cov.nx):
            for j in range(cov.ny):
                u0, v0, u1, v1 = cell_to_view(cov, i, j, size, size, ox, oy)
                if not cov.valid[i, j]:
                    c.rect(u0, v0, u1 - 1, v1 - 1, fill=(232, 232, 232))
                    continue
                n = int(grid[i, j])
                c.rect(u0, v0, u1 - 1, v1 - 1, fill=heat_color(n, vmax))
                if n:
                    c.text(str(n), (u0 + u1) / 2, (v0 + v1) / 2, 9, (40, 40, 40), anchor='mm')
        c.rect(ox, oy, ox + size, oy + size, outline=(150, 150, 150))
        c.text('↑ 로봇 앞', ox + size, oy - 4, 9, (130, 130, 130), anchor='rb')
        if self.blocks_now:                     # 현재 배치
            for col, x, y, _ in self.blocks_now():
                if cov.cell(x, y):
                    u, v = world_to_view(cov, x, y, size, size, ox, oy)
                    c.d.ellipse((u - 4, v - 4, u + 4, v + 4), fill=COLOR_RGB[col], outline=(0, 0, 0))
        c.rect(ox, 226, ox + 10, 236, fill=heat_color(0, 1))
        c.text('비어 있음', ox + 14, 225, 10, (110, 110, 110))
        c.rect(ox + 70, 226, ox + 80, 236, fill=heat_color(vmax, vmax))
        c.text(f'많음({vmax})', ox + 84, 225, 10, (110, 110, 110))
        c.text('● 현재 배치', ox + 130, 225, 10, (110, 110, 110))
        # 오른쪽 통계
        e, v = cov.empty_cells()
        c.text(f'블럭 {cov.n_blocks}개 · 에피소드 {cov.n_episodes}개', 190, 30, 12, bold=True)
        c.text(f'빈 칸 {e}/{v}  (칸 {int(1000 * 0.015)}mm)', 190, 48, 12,
               (200, 80, 30) if e else (20, 150, 40))
        for k, col in enumerate(S.COLOR_NAMES):
            y = 68 + k * 18
            on = self.cov_filter == col
            if on:
                c.rect(188, y - 1, 394, y + 16, fill=(255, 236, 215), radius=3)
            c.rect(192, y + 2, 204, y + 14, fill=COLOR_RGB[col])
            n_col = int(cov.counts[k].sum())
            e_col = int(((cov.counts[k] == 0) & cov.valid).sum())
            c.text(f'{KR[col]} {n_col}개 · 빈 칸 {e_col}', 210, y + 1, 11, (40, 40, 40), bold=on)
        c.text('회전 분포 (0–90°)', 190, 146, 11, (90, 90, 90))
        yaw = cov.yaw.sum(0) if filt is None else cov.yaw[filt]
        ym = max(1, int(yaw.max()))
        bw = 204 / YAW_BINS
        for b in range(YAW_BINS):
            h = int(46 * yaw[b] / ym)
            x0 = 190 + b * bw
            c.rect(x0 + 2, 210 - h, x0 + bw - 3, 210, fill=(230, 140, 90) if yaw[b] else (240, 210, 200))
            c.text(f'{int(b * 90 / YAW_BINS)}', x0 + 2, 211, 8, (140, 140, 140))
        c.text('색 줄을 누르면 그 색만 보기', 8, 252, 10, (140, 140, 140))
        for b in self.buttons['cov']:
            if b.name == 'cov_overlay':
                b.label = f'화면 겹치기 {"켬" if self.cov_overlay else "끔"}'
                self._btn(c, b, self.cov_overlay)
            elif b.name == 'cov_priority':
                b.label = f'빈 곳 우선 {"켬" if self.cov_priority else "끔"}'
                self._btn(c, b, self.cov_priority)
