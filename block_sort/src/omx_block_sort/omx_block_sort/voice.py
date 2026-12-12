"""키 누르고 말하기 — 마이크 녹음 → 글자 (faster-whisper, CPU) → 콜백.

policy_run.py에서 `v`(또는 화면 버튼)를 누르면 녹음 시작, 말이 끝나고 조용해지면 자동으로 멈춤
(`v`를 다시 눌러도 멈춤). 알아들은 글자는 command.parse로 가서 "빨강 옮겨줘" → 대상 색·실행.

- 녹음: `arecord` (ALSA, 추가 설치 없음) 16 kHz 모노
- 인식: faster-whisper `small` int8 CPU (처음 한 번 인터넷에서 약 0.5 GB 내려받음, ~/.cache/huggingface)
  GPU는 학습이 쓰는 경우가 많아 CPU 기본. 한국어 고정
- 지어내기 막기: 힌트 문장(initial_prompt)을 주면 무음·잡음에서도 "실패." 같은 힌트 단어를 지어내서 쓰지 않음.
  말소리 검출(vad_filter, Silero) + 구간마다 no_speech_prob > NO_SPEECH_P 또는 avg_logprob < MIN_LOGPROB면 버림
- 끝 판정: 소리 크기(RMS)가 처음 0.3초 배경 소리의 3배(최소 MIN_RMS)를 넘으면 말 시작,
  그 뒤 SILENCE_SEC 동안 조용하면 끝. 말이 NO_SPEECH_SEC 안에 없으면 취소. 최대 MAX_SEC.
"""
import subprocess
import threading
import time

import numpy as np

RATE = 16000
BLOCK = 800                 # 50 ms
MIN_RMS = 300               # int16 기준 최소 말소리 크기
SILENCE_SEC = 0.8
NO_SPEECH_SEC = 4.0
MAX_SEC = 6.0
NO_SPEECH_P = 0.6
MIN_LOGPROB = -1.0


class Voice:
    """state: loading · ready · listening · thinking · error. on_text(text)는 인식 스레드에서 호출."""

    def __init__(self, on_text, model='small', device='cpu', mic='default'):
        self.on_text = on_text
        self.mic = mic
        self.state, self.msg, self.level = 'loading', '음성 인식 모델 불러오는 중', 0.0
        self.last_text = ''
        self._model = None
        self._stop = threading.Event()
        self._proc = None
        threading.Thread(target=self._load, args=(model, device), daemon=True).start()

    def _load(self, model, device):
        try:
            from faster_whisper import WhisperModel
            self._model = WhisperModel(model, device=device,
                                       compute_type='int8' if device == 'cpu' else 'float16')
            self.state, self.msg = 'ready', '말하기: v'
        except Exception as e:  # noqa: BLE001
            self.state, self.msg = 'error', f'음성 인식 불가: {e}'

    # ── 키 ──
    def toggle(self):
        if self.state == 'listening':
            self._stop.set()                    # 지금까지 녹음한 것으로 인식
        elif self.state == 'ready':
            self._stop.clear()
            self.state, self.msg = 'listening', '듣는 중… (말이 끝나면 자동으로 멈춤)'
            threading.Thread(target=self._listen, daemon=True).start()

    # ── 녹음 → 인식 ──
    def _listen(self):
        try:
            audio = self._record()
        except Exception as e:  # noqa: BLE001
            self.state, self.msg, self.level = 'ready', f'녹음 실패: {e}', 0.0
            return
        self.level = 0.0
        if audio is None:
            self.state, self.msg = 'ready', '말소리가 없어 취소 — 다시 v'
            return
        self.state, self.msg = 'thinking', '알아듣는 중…'
        try:
            t0 = time.time()
            segs, _ = self._model.transcribe(audio.astype(np.float32) / 32768.0, language='ko', beam_size=5,
                                             condition_on_previous_text=False, without_timestamps=True,
                                             vad_filter=True, vad_parameters={'min_silence_duration_ms': 300})
            text = ' '.join(s.text for s in segs
                            if s.no_speech_prob <= NO_SPEECH_P and s.avg_logprob >= MIN_LOGPROB).strip()
            dt = time.time() - t0
        except Exception as e:  # noqa: BLE001
            self.state, self.msg = 'ready', f'인식 실패: {e}'
            return
        self.last_text = text
        self.state, self.msg = 'ready', (f'들음: "{text}" ({dt:.1f}초) — 다시 말하기 v' if text
                                         else '알아듣지 못함 — 다시 v')
        if text:
            self.on_text(text)

    def _record(self):
        """말 하나를 녹음해 int16 배열로 (말이 없으면 None)."""
        self._proc = p = subprocess.Popen(
            ['arecord', '-q', '-D', self.mic, '-t', 'raw', '-f', 'S16_LE', '-r', str(RATE), '-c', '1'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        chunks, noise, started, quiet = [], [], None, 0.0
        t0 = time.time()
        try:
            while not self._stop.is_set():
                buf = p.stdout.read(BLOCK * 2)
                if not buf:
                    raise RuntimeError('마이크 신호 없음 (arecord -l 확인)')
                x = np.frombuffer(buf, np.int16)
                chunks.append(x)
                rms = float(np.sqrt(np.mean(x.astype(np.float32) ** 2)))
                el = time.time() - t0
                if el < 0.3:
                    noise.append(rms)
                    continue
                if el > 1.0 and not any(np.any(c) for c in chunks):
                    raise RuntimeError('마이크 소리 0 — 음소거 풀기 (README 말하기)')
                th = max(MIN_RMS, 3 * float(np.median(noise)))
                self.level = min(1.0, rms / (th * 3))
                if rms > th:
                    started = started or el
                    quiet = 0.0
                elif started:
                    quiet += BLOCK / RATE
                    if quiet >= SILENCE_SEC:
                        break
                if not started and el > NO_SPEECH_SEC:
                    return None
                if el > MAX_SEC:
                    break
        finally:
            p.terminate()
            p.wait(timeout=1)
            self._proc = None
        if started is None and not self._stop.is_set():
            return None
        return np.concatenate(chunks) if chunks else None

    def close(self):
        self._stop.set()
        if self._proc is not None:
            self._proc.terminate()
