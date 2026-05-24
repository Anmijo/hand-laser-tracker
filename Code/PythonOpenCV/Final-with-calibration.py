"""
Laser hand-tracker. Boots with baked-in corner calibration.
Press 'r' to redo calibration from scratch.
"""
import cv2
import mediapipe as mp
import numpy as np
import serial
import time

# ============ CONFIG ============
SERIAL_PORT = "COM7"
BAUD        = 115200

PAN_MIN, PAN_MAX   = 0, 180
TILT_MIN, TILT_MAX = 65, 180

# Default corner calibration (your saved values).
# Each entry: (pan, tilt) when palm is at that corner of the active region.
DEFAULT_CORNERS = {
    "TL": (48, 110),
    "TR": (130, 120),
    "BR": (124, 88),
    "BL": (52,  82),
}
# How far in from the frame edges the calibration corners sit (0..0.5).
# 0.10 = palm was held with its center ~10% inset from each edge.
CORNER_INSET = 0.10

MIRROR_FRAME = True
EMA_ALPHA    = 0.35
SEND_HZ      = 25
DEADZONE_DEG = 1
NUDGE_STEP   = 1
# ================================

def clamp(v, lo, hi): return max(lo, min(hi, v))

def build_default_homography(frame_w, frame_h):
    """Map the four inset corners of the frame to the saved (pan, tilt) angles."""
    ix = CORNER_INSET * frame_w
    iy = CORNER_INSET * frame_h
    src = np.array([
        [ix,            iy           ],   # TL
        [frame_w - ix,  iy           ],   # TR
        [frame_w - ix,  frame_h - iy ],   # BR
        [ix,            frame_h - iy ],   # BL
    ], dtype=np.float32)
    dst = np.array([
        DEFAULT_CORNERS["TL"],
        DEFAULT_CORNERS["TR"],
        DEFAULT_CORNERS["BR"],
        DEFAULT_CORNERS["BL"],
    ], dtype=np.float32)
    return cv2.getPerspectiveTransform(src, dst), src

def main():
    global MIRROR_FRAME

    try:
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=1)
        time.sleep(2)
        ser.reset_input_buffer()
        print(f"[serial] connected: {SERIAL_PORT}")
    except Exception as e:
        print(f"[serial] failed ({e}) - camera-only")
        ser = None

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[camera] cannot open"); return

    mp_hands = mp.solutions.hands
    mp_draw  = mp.solutions.drawing_utils

    # State
    mode    = "track"          # boot straight into track mode
    samples = []
    H       = None
    default_corner_pts = None   # for HUD overlay

    cur_pan, cur_tilt = 90, 120
    s_pan, s_tilt = 90.0, 120.0
    last_sent_pan = last_sent_tilt = -999
    last_send = 0.0
    send_interval = 1.0 / SEND_HZ

    def send_angles(p, t, force=False):
        nonlocal last_sent_pan, last_sent_tilt, last_send
        p = clamp(int(round(p)), PAN_MIN, PAN_MAX)
        t = clamp(int(round(t)), TILT_MIN, TILT_MAX)
        now = time.time()
        ready = (now - last_send) >= send_interval or force
        moved = abs(p - last_sent_pan) >= DEADZONE_DEG or abs(t - last_sent_tilt) >= DEADZONE_DEG
        if ser and ready and (moved or force):
            try:
                ser.write(f"m{p},{t}\n".encode())
                last_sent_pan, last_sent_tilt, last_send = p, t, now
            except Exception as e:
                print(f"[serial] {e}")
        return p, t

    def fit_homography_from_samples():
        if len(samples) < 4: return None
        src = np.array([[s[0], s[1]] for s in samples], dtype=np.float32)
        dst = np.array([[s[2], s[3]] for s in samples], dtype=np.float32)
        if len(samples) == 4:
            return cv2.getPerspectiveTransform(src, dst)
        Hm, _ = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
        return Hm

    with mp_hands.Hands(max_num_hands=1, model_complexity=0,
                        min_detection_confidence=0.6,
                        min_tracking_confidence=0.5) as hands:

        send_angles(cur_pan, cur_tilt, force=True)

        while True:
            ok, frame = cap.read()
            if not ok: break
            if MIRROR_FRAME:
                frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]

            # Build the default homography once we know the frame size
            if H is None and mode == "track":
                H, default_corner_pts = build_default_homography(w, h)
                print(f"[calib] using baked-in corners on {w}x{h} frame, inset={CORNER_INSET}")

            res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            palm = None
            if res.multi_hand_landmarks:
                lm = res.multi_hand_landmarks[0]
                ids = [0, 5, 9, 13, 17]
                px = sum(lm.landmark[i].x for i in ids) / len(ids)
                py = sum(lm.landmark[i].y for i in ids) / len(ids)
                cx, cy = int(px * w), int(py * h)
                palm = (cx, cy)
                mp_draw.draw_landmarks(frame, lm, mp_hands.HAND_CONNECTIONS)
                cv2.circle(frame, (cx, cy), 9, (0, 255, 0), -1)

            if mode == "track" and palm is not None and H is not None:
                pt = np.array([[[palm[0], palm[1]]]], dtype=np.float32)
                mapped = cv2.perspectiveTransform(pt, H)[0][0]
                pan_t, tilt_t = float(mapped[0]), float(mapped[1])
                s_pan  = EMA_ALPHA * pan_t  + (1 - EMA_ALPHA) * s_pan
                s_tilt = EMA_ALPHA * tilt_t + (1 - EMA_ALPHA) * s_tilt
                send_angles(s_pan, s_tilt)

            # Visual overlays
            if mode == "track" and default_corner_pts is not None:
                pts = default_corner_pts.astype(int)
                cv2.polylines(frame, [pts.reshape(-1, 1, 2)], True, (0, 180, 255), 1)
                for label, p in zip(["TL", "TR", "BR", "BL"], pts):
                    cv2.putText(frame, label, tuple(p),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 180, 255), 1)
            for sx, sy, _, _ in samples:
                cv2.drawMarker(frame, (int(sx), int(sy)),
                               (255, 0, 255), cv2.MARKER_CROSS, 14, 2)

            # HUD
            if mode == "calib":
                line1 = f"[CALIB] pan={cur_pan} tilt={cur_tilt} samples={len(samples)}"
                tip   = "h/l pan-/+ | k/j tilt+/- | s save | f finish (>=4) | x cancel | q quit"
            else:
                line1 = f"[TRACK] pan={int(s_pan)} tilt={int(s_tilt)} ({'hand' if palm else 'no hand'})"
                tip   = "r recalibrate | m mirror | q quit"
            cv2.putText(frame, line1, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(frame, tip,   (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

            cv2.imshow("laser tracker", frame)
            k = cv2.waitKey(1) & 0xFF
            if k == 0xFF: continue
            if k == ord('q'): break
            if k == ord('m'): MIRROR_FRAME = not MIRROR_FRAME; continue

            if mode == "track":
                if k == ord('r'):
                    mode = "calib"; samples.clear(); H = None
                    cur_pan, cur_tilt = 90, 120
                    send_angles(cur_pan, cur_tilt, force=True)
                    print("[track] -> CALIB")
            else:  # calib
                if   k == ord('h'): cur_pan  = clamp(cur_pan  - NUDGE_STEP, PAN_MIN,  PAN_MAX);  send_angles(cur_pan, cur_tilt, force=True)
                elif k == ord('l'): cur_pan  = clamp(cur_pan  + NUDGE_STEP, PAN_MIN,  PAN_MAX);  send_angles(cur_pan, cur_tilt, force=True)
                elif k == ord('k'): cur_tilt = clamp(cur_tilt + NUDGE_STEP, TILT_MIN, TILT_MAX); send_angles(cur_pan, cur_tilt, force=True)
                elif k == ord('j'): cur_tilt = clamp(cur_tilt - NUDGE_STEP, TILT_MIN, TILT_MAX); send_angles(cur_pan, cur_tilt, force=True)
                elif k == ord('s'):
                    if palm is not None:
                        samples.append((palm[0], palm[1], cur_pan, cur_tilt))
                        print(f"[calib] sample {len(samples)}: px=({palm[0]},{palm[1]}) -> ang=({cur_pan},{cur_tilt})")
                    else:
                        print("[calib] no hand visible")
                elif k == ord('f'):
                    if len(samples) >= 4:
                        Hnew = fit_homography_from_samples()
                        if Hnew is not None:
                            H = Hnew; mode = "track"
                            s_pan, s_tilt = float(cur_pan), float(cur_tilt)
                            print(f"[calib] new homography from {len(samples)} samples")
                            print("[calib] copy these into DEFAULT_CORNERS to bake in:")
                            for sx, sy, p, t in samples:
                                print(f"  px=({sx},{sy})  ang=({p},{t})")
                        else:
                            print("[calib] fit failed - spread samples more")
                    else:
                        print(f"[calib] need >=4 samples, have {len(samples)}")
                elif k == ord('x'):
                    samples.clear()
                    H, default_corner_pts = build_default_homography(w, h)
                    mode = "track"
                    print("[calib] cancelled, restored defaults")

    cap.release()
    cv2.destroyAllWindows()
    if ser:
        try: ser.write(b"c\n"); time.sleep(0.1)
        finally: ser.close()

if __name__ == "__main__":
    main()