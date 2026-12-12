"""작업 폴더(WS) 위치 — datasets/, models/, rollouts/, config/ 가 여기 아래에 있음.

코드 위치에서 스스로 찾음: <WS>/src/omx_block_sort/omx_block_sort/paths.py → <WS>.
그래서 ~/omx_color_sort_ws 든 팀 저장소의 block_sort/ 든 받은 곳에서 그대로 동작.
다른 곳의 데이터를 쓰려면 환경 변수 OMX_BLOCK_SORT_WS 로 덮어씀.
"""
import os

WS = os.path.abspath(os.path.expanduser(
    os.environ.get('OMX_BLOCK_SORT_WS')
    or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..')))
