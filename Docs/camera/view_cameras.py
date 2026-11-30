"""Show both external USB cameras. q/ESC or closing the window quits. --test: no window, no saving."""
import os, sys, time, threading, cv2, numpy as np
# OMX_CAMERAS="name=/dev/v4l/by-id/...;name2=..." (see config.example.env)
CAMS = dict(x.split('=', 1) for x in os.environ.get('OMX_CAMERAS', '').split(';') if '=' in x)
if not CAMS: sys.exit('OMX_CAMERAS is not set (config.env)')
W, H = 640, 480
class Cam:
    def __init__(s, name, path):
        s.name, s.frame, s.n, s.t, s.fps, s.run = name, None, 0, 0.0, 0.0, True
        s.cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        s.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        for k, v in ((cv2.CAP_PROP_FRAME_WIDTH, W), (cv2.CAP_PROP_FRAME_HEIGHT, H), (cv2.CAP_PROP_FPS, 30)): s.cap.set(k, v)
        s.ok = s.cap.isOpened()
        s.th = threading.Thread(target=s.loop, daemon=True); s.th.start()
    def loop(s):
        k, t0 = 0, time.time()
        while s.ok and s.run:
            r, f = s.cap.read()
            if not r: time.sleep(.05); continue
            s.frame, s.t = f, time.time(); s.n += 1; k += 1
            if time.time() - t0 >= 1: s.fps, k, t0 = k / (time.time() - t0), 0, time.time()
    def info(s):
        c = int(s.cap.get(cv2.CAP_PROP_FOURCC)); cc = ''.join(chr(c >> 8 * i & 255) for i in range(4))
        return f'{s.name}: open={s.ok} {cc} {s.frame.shape if s.frame is not None else None} frames={s.n} fps={s.fps:.1f} ' + \
               (f'brightness={s.frame.mean():.0f} contrast={s.frame.std():.0f}' if s.frame is not None else '')
    def close(s):
        s.run = False; s.th.join(2); s.cap.release()
cams = [Cam(*c) for c in CAMS.items()]
try:
    if '--test' in sys.argv:
        time.sleep(6)
        for c in cams: print(c.info())
    else:
        win = 'OMX Cameras (q: quit)'; cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.resizeWindow(win, W * 2, H); t0 = time.time(); rep = False
        while True:
            tiles = []
            for c in cams:
                live = c.frame is not None and time.time() - c.t < 2
                im = cv2.resize(c.frame, (W, H)) if live else np.zeros((H, W, 3), np.uint8)
                txt = f'{c.name}  {c.fps:.0f} fps' if live else f'{c.name}  NO SIGNAL'
                cv2.putText(im, txt, (10, 30), 0, .8, (0, 0, 0), 4); cv2.putText(im, txt, (10, 30), 0, .8, (0, 255, 0) if live else (0, 0, 255), 2)
                tiles.append(im)
            cv2.imshow(win, np.hstack(tiles))
            if not rep and time.time() - t0 > 5: rep = True; print('WINDOW visible=', cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE), *[c.info() for c in cams], sep='\n', flush=True)
            if cv2.waitKey(15) & 255 in (ord('q'), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1: break
finally:
    for c in cams: c.close()
    if '--test' not in sys.argv: cv2.destroyAllWindows()
