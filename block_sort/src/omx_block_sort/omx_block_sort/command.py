"""말·글 지시 → 실행 명령 (policy_run.py "말로 실행").

학습한 모델은 그대로 두고, 사람이 한 말에서 대상 색과 동작만 뽑는다 (다시 학습 필요 없음).
  "빨간 블럭 상자에 넣어줘"        → color=red,   action=run
  "파랑"                            → color=blue,  action=None (색만 고름)
  "put the green block in the box"  → color=green, action=run
  "멈춰" / "stop"                   → action=stop
  "처음 자세" / "home"              → action=home
  "성공" / "실패"                   → action=success / fail (결과 기록)
색이 둘 이상이면 처음 나온 색을 쓴다. 알아듣지 못하면 color·action 모두 None.
ACT(_color) 모델은 color만 쓰고, SmolVLA는 같은 색으로 학습 문장 형식("Put the red block in the red box")을 만든다.
"""
import re

COLOR_WORDS = {
    'red': ('빨강', '빨간', '레드', '적색', 'red'),
    'yellow': ('노랑', '노란', '옐로', '황색', 'yellow'),
    'blue': ('파랑', '파란', '블루', '청색', 'blue'),
    'green': ('초록', '녹색', '그린', 'green'),
}
STOP_WORDS = ('멈춰', '멈춤', '정지', '그만', '스톱', '중지', 'stop', 'halt')
HOME_WORDS = ('시작 자세', '시작자세', '처음 자세', '처음자세', '원위치', '홈', 'home')
RUN_WORDS = ('옮겨', '넣어', '집어', '담아', '가져', '정리', '실행', '시작', '해줘', '해 줘',
             'put', 'pick', 'move', 'place', 'go', 'run', 'start')
SUCCESS_WORDS = ('성공', 'success')
FAIL_WORDS = ('실패', 'fail')


def _has(text, words):
    return any(w in text for w in words)


def parse(text):
    """→ {'color': 색 또는 None, 'action': 'run'|'stop'|'home'|'success'|'fail'|None, 'text': 원문}."""
    raw = (text or '').strip()
    t = raw.lower()
    out = {'color': None, 'action': None, 'text': raw}
    if not t:
        return out
    if _has(t, STOP_WORDS):                    # 정지가 가장 먼저 (다른 말과 섞여도)
        out['action'] = 'stop'
        return out
    first = None
    for color, words in COLOR_WORDS.items():
        for w in words:
            m = re.search(re.escape(w), t)
            if m and (first is None or m.start() < first[0]):
                first = (m.start(), color)
    if first:
        out['color'] = first[1]
    if _has(t, SUCCESS_WORDS):
        out['action'] = 'success'
    elif _has(t, FAIL_WORDS):
        out['action'] = 'fail'
    elif _has(t, HOME_WORDS) and not out['color']:
        out['action'] = 'home'
    elif out['color'] and _has(t, RUN_WORDS):
        out['action'] = 'run'
    return out


def instruction(color):
    """학습 데이터(to_lerobot.py)와 같은 문장."""
    return f'Put the {color} block in the {color} box'
