#!/usr/bin/env python3
"""
BioBuzz HSV auto-calibrator — computes optimal ball color ranges, no sliders.

Instead of dragging trackbars you either:

  * click the ball a few times (live camera / video), or
  * point it at frames plus a seed range (Black Box session, image folder,
    video), and it refines the seed over two masking passes.

It then computes robust percentile bounds on the sampled pixels, handles red's
hue wrap at 0/180 automatically (emitting the two ColorRanges globals.kt
needs), validates coverage, and prints paste-ready Kotlin.

Usage:
    python3 hsv_auto_calibrate.py --camera 0 --target Pollen --clicks 6
    python3 hsv_auto_calibrate.py match.mp4 --target "Nectar Blue"
    python3 hsv_auto_calibrate.py ../blackbox/teleop_1234 --target Pollen
    python3 hsv_auto_calibrate.py frames_dir --target "Nectar Red" \\
        --seed "0 100 100 12 255 255" --preview out/
    python3 hsv_auto_calibrate.py --camera 0 --target Pollen \\
        --click 320 240 --click 300 260     # scripted, no GUI

Controls (interactive mode): click the ball, n = next frame, s = skip frame,
q / ESC = finish and compute.
"""

import argparse
import json
import os
import sys

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit("This tool needs OpenCV + NumPy. Run:  pip install -r tools/requirements.txt")

BAR_NAMES = ("H min", "H max", "S min", "S max", "V min", "V max")

# Seed ranges + Kotlin val names, mirrored from TeamCode/.../globals.kt
# (OpenCV hue 0-180, identical scale to the robot's ColorRange).
TARGETS = {
    "Pollen": dict(lo=(14, 100, 100), hi=(35, 255, 255),
                   kt="POLLEN_HSV_RANGE", kt_wrap=None),
    "Nectar Blue": dict(lo=(100, 100, 100), hi=(140, 255, 255),
                        kt="NECTAR_BLUE_HSV_RANGE", kt_wrap=None),
    "Nectar Red": dict(lo=(0, 100, 100), hi=(12, 255, 255),
                       kt="NECTAR_RED_HSV_RANGE",
                       kt_wrap="NECTAR_RED_WRAP_HSV_RANGE",
                       kt_is_low=True,
                       seed2=dict(lo=(168, 100, 100), hi=(180, 255, 255))),
    "Nectar Red Wrap": dict(lo=(168, 100, 100), hi=(180, 255, 255),
                            kt="NECTAR_RED_WRAP_HSV_RANGE",
                            kt_wrap="NECTAR_RED_HSV_RANGE",
                            kt_is_low=False,
                            seed2=dict(lo=(0, 100, 100), hi=(12, 255, 255))),
    "Flower Green": dict(lo=(45, 50, 50), hi=(80, 255, 255),
                         kt="FLOWER_GREEN_HSV_RANGE", kt_wrap=None),
    "Robot Dark": dict(lo=(0, 0, 0), hi=(180, 120, 90),
                       kt="ROBOT_DARK_HSV_RANGE", kt_wrap=None),
}


# --------------------------------------------------------------------------- #
# input sources -> list of BGR frames
# --------------------------------------------------------------------------- #
def _thin(items, n):
    if len(items) <= n:
        return items
    step = len(items) / float(n)
    return [items[int(i * step)] for i in range(n)]


def _session_events(session_dir):
    """Frame names recorded at each confirmed ball_collected event."""
    events = []
    try:
        with open(os.path.join(session_dir, "state.jsonl")) as f:
            for line in f:
                try:
                    rec = json.loads(line)
                except ValueError:
                    continue
                if rec.get("event") == "ball_collected":
                    fr = rec.get("front_frame") or rec.get("frame")
                    if isinstance(fr, str):
                        events.append(fr)
    except OSError:
        pass
    return events


def load_frames(path, max_frames, use_events=True):
    if os.path.isdir(path) and os.path.isfile(os.path.join(path, "state.jsonl")):
        frames_dir = os.path.join(path, "frames", "FRONT")
        if not os.path.isdir(frames_dir):
            sys.exit("no frames/FRONT in session: {}".format(path))
        names = sorted(os.listdir(frames_dir))
        events = _session_events(path) if use_events else []
        if events:
            picked = []
            for fr in events:
                match = [n for n in names if n >= fr]
                if match and match[0] not in picked:
                    picked.append(match[0])
            if picked:
                names = picked
                print("* {} ball_collected event frame(s) found".format(len(picked)))
        names = _thin(names, max_frames)
        frames = []
        for n in names:
            img = cv2.imread(os.path.join(frames_dir, n))
            if img is not None:
                frames.append(img)
        return frames
    if os.path.isdir(path):
        names = sorted(
            n for n in os.listdir(path)
            if n.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")))
        if not names:
            sys.exit("no images in {}".format(path))
        frames = []
        for n in _thin(names, max_frames):
            img = cv2.imread(os.path.join(path, n))
            if img is not None:
                frames.append(img)
        return frames
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        sys.exit("cannot open {}".format(path))
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 10**9
    step = max(1, total // max_frames)
    frames, i = [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if i % step == 0:
            frames.append(frame)
        i += 1
    cap.release()
    return frames


# --------------------------------------------------------------------------- #
# sampling
# --------------------------------------------------------------------------- #
def _sample_disk(hsv, x, y, r=24):
    patch = hsv[max(0, y - r):y + r, max(0, x - r):x + r].reshape(-1, 3)
    return patch


def collect_click_samples(frames, clicks_wanted, click_points=None):
    """Interactive (or scripted --click) disk samples on the ball."""
    if click_points:
        pts = [tuple(map(int, c)) for c in click_points][:clicks_wanted]
        hsv = cv2.cvtColor(frames[0], cv2.COLOR_BGR2HSV)
        samples = [_sample_disk(hsv, x, y) for x, y in pts]
        samples = [s for s in samples if len(s)]
        if not samples:
            sys.exit("scripted --click points produced no pixels")
        print("* collected {} px from {} scripted click(s)".format(
            sum(len(s) for s in samples), len(pts)))
        return np.vstack(samples), [frames[0]]

    win = "hsv_auto_calibrate  (click ball, n=next, s=skip, q=done)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    state = {"pts": [], "samples": [], "done": False, "frame": None}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(state["samples"]) < clicks_wanted:
            state["pts"].append((x, y))
            state["samples"].append(_sample_disk(state["hsv"], x, y))

    cv2.setMouseCallback(win, on_mouse)

    used, idx = [], 0
    while idx < len(frames) and not state["done"] and \
            len(state["samples"]) < clicks_wanted:
        state["pts"] = []
        state["frame"] = frames[idx]
        state["hsv"] = cv2.cvtColor(frames[idx], cv2.COLOR_BGR2HSV)
        before = len(state["samples"])
        while True:
            disp = state["frame"].copy()
            for p in state["pts"]:
                cv2.circle(disp, p, 24, (0, 255, 255), 2)
            cv2.putText(disp, "clicks: {}/{}   n=next s=skip q=done".format(
                len(state["samples"]), clicks_wanted), (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow(win, disp)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                state["done"] = True
                break
            if key == ord("n"):
                break
            if key == ord("s"):
                del state["samples"][before:]
                state["pts"] = []
                break
            if not _window_visible(win):
                state["done"] = True
                break
        if len(state["samples"]) > before:
            used.append(state["frame"])
        idx += 1

    cv2.destroyWindow(win)
    samples = [s for s in state["samples"] if len(s)]
    if not samples:
        sys.exit("no samples collected")
    return np.vstack(samples), used


def collect_seed_samples(frames, seeds, min_area):
    """Auto: mask with seed range(s), keep big blobs, return their HSV pixels.

    `seeds` is a list of (lo, hi) pairs — red needs two because hue wraps.
    """
    samples, per_frame = [], []
    seed_pairs = [(np.array(lo, np.uint8), np.array(hi, np.uint8)) for lo, hi in seeds]
    kernel = np.ones((5, 5), np.uint8)
    for frame in frames:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in seed_pairs:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                        cv2.CHAIN_APPROX_SIMPLE)
        big = [c for c in contours if cv2.contourArea(c) >= min_area]
        if not big:
            per_frame.append(None)
            continue
        blob = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(blob, big, -1, 255, -1)
        px = hsv[blob > 0]
        samples.append(px)
        per_frame.append((frame, blob))
    if not samples:
        sys.exit("seed range found no blobs >= {} px in any frame — "
                 "check --seed / --target".format(min_area))
    return np.vstack(samples), per_frame


# --------------------------------------------------------------------------- #
# bound computation
# --------------------------------------------------------------------------- #
def _window_visible(name):
    try:
        return cv2.getWindowProperty(name, 4) >= 0  # WND_PROP_VISIBLE
    except cv2.error:
        return True


def circular_hue_bounds(hues, mass=0.96, margin=2.0):
    """Shortest hue arc (0-180) covering `mass` of samples; handles red wrap.

    Returns a list of (lo, hi) ranges. Two ranges means the arc crosses 0/180
    and the caller needs both ColorRanges, exactly like globals.kt's red pair.
    """
    h = np.sort(np.asarray(hues, float) % 180.0)
    n = len(h)
    if n == 0:
        return [(0.0, 180.0)]
    k = max(1, int(np.ceil(n * mass)))
    dbl = np.concatenate([h, h + 180.0])
    best, j = None, 0
    for i in range(n):
        if j < i + k - 1:
            j = i + k - 1
        while j + 1 < i + n and dbl[j + 1] - dbl[i] <= 180.0:
            j += 1
        span = dbl[j] - dbl[i]
        if best is None or span < best[0]:
            best = (span, dbl[i], dbl[j])
    if best is None:
        return [(0.0, 180.0)]
    lo = best[1] - margin
    hi = best[2] + margin
    if lo >= 0.0 and hi <= 180.0:
        return [(round(lo, 1), round(hi, 1))]
    if lo < 0.0 and hi > 180.0:
        return [(0.0, 180.0)]
    if lo < 0.0:                      # arc touches 0 -> split like globals.kt
        return [(round(lo + 180.0, 1), 180.0), (0.0, round(hi, 1))]
    return [(round(lo, 1), 180.0), (0.0, round(hi - 180.0, 1))]


def sv_bounds(vals, lo_pct=2.0, hi_pct=98.0, floor=0.0, ceil=255.0,
              min_span=0.0):
    lo = max(floor, float(np.percentile(vals, lo_pct)))
    hi = min(ceil, float(np.percentile(vals, hi_pct)))
    if hi - lo < min_span:            # never emit a degenerate range
        mid = (lo + hi) / 2.0
        lo = max(floor, mid - min_span / 2.0)
        hi = min(ceil, mid + min_span / 2.0)
    return lo, hi


def compute_ranges(samples, hue_margin, s_floor, min_span):
    arcs = circular_hue_bounds(samples[:, 0], margin=hue_margin)
    s_lo, s_hi = sv_bounds(samples[:, 1], floor=s_floor, min_span=min_span)
    v_lo, v_hi = sv_bounds(samples[:, 2], min_span=min_span)
    return [
        (int(round(a)), int(round(s_lo)), int(round(v_lo)),
         int(round(b)), int(round(s_hi)), int(round(v_hi)))
        for a, b in arcs
    ]


def refine_seed(samples, pct=10.0):
    """Tighten the seed from sampled pixels so pass 2 masks only true ball pixels.

    Returns a list of (lo, hi) pairs — two when the hue samples straddle 0/180.
    """
    arcs = circular_hue_bounds(samples[:, 0], mass=0.98, margin=0.0)
    s_lo = max(0.0, float(np.percentile(samples[:, 1], pct)) - 10)
    s_hi = min(255.0, float(np.percentile(samples[:, 1], 100 - pct)) + 10)
    v_lo = max(0.0, float(np.percentile(samples[:, 2], pct)) - 10)
    v_hi = min(255.0, float(np.percentile(samples[:, 2], 100 - pct)) + 10)
    return [([int(a), int(s_lo), int(v_lo)], [int(b), int(s_hi), int(v_hi)])
            for a, b in arcs]


# --------------------------------------------------------------------------- #
# validation + output
# --------------------------------------------------------------------------- #
def coverage_of_samples(samples, ranges):
    h, s, v = samples[:, 0], samples[:, 1], samples[:, 2]
    ok = np.zeros(len(samples), bool)
    for r in ranges:
        ok |= ((h >= r[0]) & (h <= r[3]) & (s >= r[1]) & (s <= r[4])
               & (v >= r[2]) & (v <= r[5]))
    return 100.0 * ok.mean()


def frame_area_lit(frames, ranges, limit=10):
    areas = []
    for frame in frames[:limit]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        full = np.zeros(hsv.shape[:2], np.uint8)
        for r in ranges:
            full = cv2.bitwise_or(full, cv2.inRange(
                hsv, np.array(r[:3], np.uint8), np.array(r[3:], np.uint8)))
        areas.append(100.0 * float((full > 0).mean()))
    return float(np.mean(areas)) if areas else 0.0


def names_for(tgt, ranges):
    """Kotlin val names aligned with `ranges`: low-hue side vs wrap side."""
    if len(ranges) == 1:
        return [tgt["kt"]]
    low_name = tgt["kt"] if tgt.get("kt_is_low", True) else tgt["kt_wrap"]
    high_name = tgt["kt_wrap"] if tgt.get("kt_is_low", True) else tgt["kt"]
    if low_name is None or high_name is None:
        return [tgt["kt"]] * len(ranges)
    # ranges may come in either order — identify by hue position
    return [low_name if r[0] < 90 else high_name for r in ranges]


def kotlin_snippet(names, ranges):
    out = ["// auto-calibrated — paste into globals.kt"]
    for name, r in zip(names, ranges):
        out.append(
            "val {} = ColorRange(\n"
            "    ColorSpace.HSV,\n"
            "    Scalar({}, {}, {}),\n"
            "    Scalar({}, {}, {})\n"
            ")".format(name, float(r[0]), float(r[1]), float(r[2]),
                       float(r[3]), float(r[4]), float(r[5])))
    return "\n".join(out)


def save_preset(path, names, ranges):
    data = {}
    if os.path.exists(path):
        try:
            with open(path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            print("! could not read existing preset file, starting fresh")
    for name, r in zip(names, ranges):
        data[name] = {n: int(v) for n, v in
                      zip(BAR_NAMES, [r[0], r[3], r[1], r[4], r[2], r[5]])}
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    print('* saved preset "{}" to {}'.format(names[0], path))


def save_previews(frames, ranges, out_dir, limit=10):
    os.makedirs(out_dir, exist_ok=True)
    for i, frame in enumerate(frames[:limit]):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        full = np.zeros(hsv.shape[:2], np.uint8)
        for r in ranges:
            full = cv2.bitwise_or(full, cv2.inRange(
                hsv, np.array(r[:3], np.uint8), np.array(r[3:], np.uint8)))
        out = frame.copy()
        green = np.array([0, 255, 0], np.float32)
        sel = out[full > 0].astype(np.float32)
        out[full > 0] = (sel * 0.35 + green * 0.65).astype(np.uint8)
        cv2.imwrite(os.path.join(out_dir, "preview_{:02d}.png".format(i)), out)
    print("* previews written to {}".format(out_dir))


# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--camera", type=int, help="live webcam index (interactive)")
    src.add_argument("source", nargs="?",
                     help="video file, image folder, or Black Box session dir")
    ap.add_argument("--target", required=True, choices=sorted(TARGETS),
                    help="ball color to calibrate")
    ap.add_argument("--seed", help="override seed range(s): 6 numbers "
                    "'H_LO S_LO V_LO H_HI S_HI V_HI', or 12 for a wrap pair")
    ap.add_argument("--max-frames", type=int, default=40,
                    help="max frames to sample from a file/session (default 40)")
    ap.add_argument("--min-area", type=int, default=150,
                    help="smallest blob (px) counted as a ball (default 150)")
    ap.add_argument("--hue-margin", type=float, default=2.0,
                    help="degrees added around the hue arc (default 2)")
    ap.add_argument("--s-floor", type=float, default=40.0,
                    help="minimum saturation bound (default 40)")
    ap.add_argument("--min-span", type=float, default=40.0,
                    help="minimum S/V range width; guards against flat "
                    "single-color samples (default 40, 0 disables)")
    ap.add_argument("--clicks", type=int, default=6,
                    help="ball clicks to collect in interactive mode (default 6)")
    ap.add_argument("--click", type=float, nargs=2, action="append", default=None,
                    metavar=("X", "Y"),
                    help="scripted click point on the first frame (repeatable, no GUI)")
    ap.add_argument("--preset", default="hsv_presets.json",
                    help="JSON preset file to save into (default hsv_presets.json)")
    ap.add_argument("--preview", metavar="DIR",
                    help="write annotated preview PNGs into DIR")
    ap.add_argument("--no-events", action="store_true",
                    help="ignore ball_collected events; sample frames evenly")
    args = ap.parse_args()

    tgt = TARGETS[args.target]
    if args.seed:
        vals = [float(x) for x in args.seed.replace(",", " ").split()]
        if len(vals) == 6:
            seeds = [(vals[:3], vals[3:6])]
        elif len(vals) == 12:
            seeds = [(vals[:3], vals[3:6]), (vals[6:9], vals[9:12])]
        else:
            sys.exit("--seed needs 6 numbers (or 12 for a red wrap pair)")
    else:
        seeds = [(list(tgt["lo"]), list(tgt["hi"]))]
        if tgt.get("seed2"):
            seeds.append((list(tgt["seed2"]["lo"]), list(tgt["seed2"]["hi"])))

    def fmt(seeds_):
        return " | ".join(" ".join(str(int(x)) for x in list(lo) + list(hi))
                          for lo, hi in seeds_)

    if args.camera is not None:
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            sys.exit("cannot open camera {}".format(args.camera))
        frames = []
        for _ in range(max(args.clicks * 4, 20)):
            ok, frame = cap.read()
            if not ok:
                break
            frames.append(frame)
        cap.release()
        if not frames:
            sys.exit("camera produced no frames")
    else:
        frames = load_frames(args.source, args.max_frames,
                             use_events=not args.no_events)
        if not frames:
            sys.exit("no frames loaded from {}".format(args.source))
        print("* loaded {} frame(s)".format(len(frames)))

    if args.camera is not None or args.click is not None:
        samples, used_frames = collect_click_samples(
            frames, args.clicks, click_points=args.click)
        print("* collected {} px from {} frame(s)".format(len(samples),
                                                         len(used_frames)))
    else:
        samples, per_frame = collect_seed_samples(frames, seeds, args.min_area)
        used_frames = [f for (f, _) in per_frame if f is not None]
        print("* pass 1: {} px in {} frame(s) with seed {}".format(
            len(samples), len(used_frames), fmt(seeds)))
        seeds = refine_seed(samples)
        samples2, per_frame = collect_seed_samples(frames, seeds, args.min_area)
        if len(samples2) >= 0.25 * len(samples):
            samples = samples2
            used_frames = [f for (f, _) in per_frame if f is not None]
            print("* pass 2: {} px with refined seed {}".format(
                len(samples), fmt(seeds)))

    ranges = compute_ranges(samples, args.hue_margin, args.s_floor,
                            args.min_span)
    cov = coverage_of_samples(samples, ranges)
    fp = frame_area_lit(used_frames, ranges)

    print("\n================ OPTIMAL HSV ================")
    for i, r in enumerate(ranges):
        side = "  (wrap pair)" if len(ranges) > 1 and i == 1 else ""
        print("  H {:3.0f}-{:<3.0f}  S {:3.0f}-{:<3.0f}  V {:3.0f}-{:<3.0f}{}".format(
            r[0], r[3], r[1], r[4], r[2], r[5], side))
    print("  sampled: H {:.0f}-{:.0f}  S {:.0f}-{:.0f}  V {:.0f}-{:.0f}".format(
        samples[:, 0].min(), samples[:, 0].max(),
        samples[:, 1].min(), samples[:, 1].max(),
        samples[:, 2].min(), samples[:, 2].max()))
    print("  coverage of ball pixels: {:.1f}%   frame area lit: {:.1f}%".format(cov, fp))
    if cov < 95.0:
        print("  ! coverage < 95% — re-run with more clicks/frames or a looser --seed")
    print("\n---------- paste into globals.kt ----------")
    names = names_for(tgt, ranges)
    print(kotlin_snippet(names, ranges))

    save_preset(args.preset, names, ranges)
    if args.preview:
        save_previews(used_frames, ranges, args.preview)


if __name__ == "__main__":
    main()
