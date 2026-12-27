#!/usr/bin/env bash
set -u

USER_NAME="${1:-$(id -un)}"
MODEL="/etc/howdy/models/${USER_NAME}.dat"
DURATION=${2:-6}

sudo -v || { echo 'sudo auth failed'; exit 1; }
if [ ! -f "$MODEL" ]; then
  echo "ERROR: model not found: $MODEL"
  exit 1
fi

sudo -n python3 - "$USER_NAME" "$MODEL" "$DURATION" <<'PY'
import sys, time, json, configparser
sys.path.insert(0, '/usr/lib/howdy')
import cv2
import numpy as np
import dlib
from recorders.video_capture import VideoCapture
import paths_factory

user, model_path, duration_s = sys.argv[1], sys.argv[2], float(sys.argv[3])

config = configparser.ConfigParser()
config.read('/etc/howdy/config.ini')
dark_threshold = config.getfloat('video', 'dark_threshold', fallback=95.0)
certainty_threshold = config.getfloat('video', 'certainty', fallback=3.5) / 10.0
max_height = config.getfloat('video', 'max_height', fallback=320.0)

models = json.load(open(model_path))
encodings = []
for m in models:
    encodings += m.get('data', [])
encodings = np.asarray(encodings, dtype=float)
print(f'user={user} models={len(models)} encodings={encodings.shape[0]}')
print(f'config: dark_threshold={dark_threshold} certainty_threshold(raw)={certainty_threshold:.3f} ({certainty_threshold*10:.1f} on Howdy scale) max_height={max_height}')

print('loading dlib models...', flush=True)
detector = dlib.get_frontal_face_detector()
predictor = dlib.shape_predictor(paths_factory.shape_predictor_5_face_landmarks_path())
encoder = dlib.face_recognition_model_v1(paths_factory.dlib_face_recognition_resnet_model_v1_path())

print('opening camera via Howdy VideoCapture...', flush=True)
vc = VideoCapture(config)
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

frames = 0
black_frames = 0
dark_frames = 0
scanned_frames = 0
face_frames = 0
face_count = 0
best_dist = 10.0
best_frame = -1
match_frame = -1
match_frames = []
start = time.monotonic()
try:
    while time.monotonic() - start < duration_s:
        frame_start = time.monotonic()
        frame, gsframe = vc.read_frame()
        frames += 1
        gs = clahe.apply(gsframe)
        hist = cv2.calcHist([gs], [0], None, [8], [0, 256]).ravel()
        hist_total = float(hist.sum())
        if hist_total == 0.0:
            black_frames += 1
            continue
        darkness = float(hist[0] / hist_total * 100.0)
        if darkness >= 100.0:
            black_frames += 1
            continue
        if darkness > dark_threshold:
            dark_frames += 1
            continue
        scanned_frames += 1

        h = frame.shape[0]
        scaling_factor = (max_height / h) if h else 1.0
        if scaling_factor != 1.0:
            frame = cv2.resize(frame, None, fx=scaling_factor, fy=scaling_factor, interpolation=cv2.INTER_AREA)
            gs = cv2.resize(gs, None, fx=scaling_factor, fy=scaling_factor, interpolation=cv2.INTER_AREA)

        faces = detector(gs, 1)
        if len(faces):
            face_frames += 1
            for loc in faces:
                face_count += 1
                shape = predictor(frame, loc)
                enc = np.asarray(encoder.compute_face_descriptor(frame, shape, 1), dtype=float)
                dists = np.linalg.norm(encodings - enc, axis=1)
                d = float(dists.min())
                frame_end = time.monotonic()
                if d < certainty_threshold:
                    match_frames.append(frames)
                    if match_frame < 0:
                        match_frame = frames
                if d < best_dist:
                    best_dist = d
                    best_frame = frames
                print(f'frame {frames:3d}: faces={len(faces)} dark={darkness:.2f}% dist={d:.4f} certainty={d*10:.3f} dt={(frame_end-frame_start)*1000:.0f}ms', flush=True)
finally:
    try:
        vc.release()
    except Exception:
        pass

print('=== summary ===')
print(f'frames={frames} black={black_frames} dark>{dark_threshold}={dark_frames} scanned={scanned_frames} face_frames={face_frames} faces={face_count}')
print(f'elapsed={time.monotonic()-start:.2f}s avg_ms_per_frame={(time.monotonic()-start)*1000/max(frames,1):.1f}')
if face_count:
    print(f'best_dist={best_dist:.4f} best_certainty={best_dist*10:.3f} best_frame={best_frame}')
    print(f'match_at_threshold={len(match_frames) > 0} first_match_frame={match_frame} matched_frames={len(match_frames)} frames={match_frames}')
else:
    print('no face detected in scanned frames')
PY
