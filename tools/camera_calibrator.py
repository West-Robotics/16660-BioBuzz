#!/usr/bin/env python3
"""
BioBuzz Camera Calibrator — desktop GUI for tuning vision on macOS.

A browser-based app (runs in Safari/Chrome/Edge) with:

  * Live camera preview with ball bounding boxes + per-blob confidence
  * Toggle between balls (Pollen, Nectar Blue/Red, Flower Green, Robot Dark)
  * Sliders: HSV min/max, brightness, contrast, saturation, white balance
  * "Auto-tune" — snap sliders to the optimal HSV for the largest blob in frame
  * Export — paste-ready Kotlin ColorRange for globals.kt

Prerequisites (already installed on this machine):
    opencv-python, numpy

Usage:
    python3 camera_calibrator.py          # camera index 0
    python3 camera_calibrator.py --camera 1
    python3 camera_calibrator.py --camera 0 --list-cameras

Then open http://localhost:8765 in your browser.
"""

import argparse
import json
import threading
import cv2
import numpy as np
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

# --------------------------------------------------------------------------- #
# Ball presets — defaults mirror TeamCode/.../globals.kt so values paste 1:1.
# OpenCV hue scale 0-180 matches the robot's Kotlin ColorRange exactly.
# --------------------------------------------------------------------------- #
BALLS = {
    "Pollen": {
        "lo": [14, 100, 100],
        "hi": [35, 255, 255],
        "note": "orange game piece",
    },
    "Nectar Blue": {
        "lo": [100, 100, 100],
        "hi": [140, 255, 255],
        "note": "blue game piece",
    },
    "Nectar Red": {
        "lo": [0, 100, 100],
        "hi": [12, 255, 255],
        "note": "red game piece (low hue)",
    },
    "Nectar Red (wrap)": {
        "lo": [168, 100, 100],
        "hi": [180, 255, 255],
        "note": "red game piece (high hue, wraps at 180)",
    },
    "Flower Green": {
        "lo": [45, 50, 50],
        "hi": [80, 255, 255],
        "note": "green flower",
    },
    "Robot Dark": {
        "lo": [0, 0, 0],
        "hi": [180, 120, 90],
        "note": "opposing robot (dark blobs)",
    },
}

# Default image adjustments (applied to every frame before thresholding).
DEFAULT_IMAGE = {
    "brightness": 0,      # -100..100  (beta in convertScaleAbs)
    "contrast": 100,      # 0..300     (alpha = value/100)
    "saturation": 100,    # 0..300     (scale of HSV S channel)
    "wb_auto": True,      # gray-world white balance
    "wb_tint": 0,         # -100..100  blue <-> yellow
}

MIN_BLOB_AREA = 150.0  # px^2, noise floor

# --------------------------------------------------------------------------- #
# Shared state (guard with STATE_LOCK).
# --------------------------------------------------------------------------- #
STATE_LOCK = threading.Lock()
state = {
    "ball": "Pollen",
    "balls": {name: {"lo": list(info["lo"]), "hi": list(info["hi"])}
              for name, info in BALLS.items()},
    "image": dict(DEFAULT_IMAGE),
}

latest_frame = None   # latest annotated JPEG bytes
FRAME_LOCK = threading.Lock()
camera = None
camera_index = 0


def list_available_cameras(max_index=5):
    """Probe camera indices and return the ones that open."""
    found = []
    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            found.append(i)
            cap.release()
    return found


def adjust_image(frame, img):
    """Apply brightness/contrast/saturation/white-balance to a BGR frame."""
    # Brightness + contrast in one pass.
    alpha = img["contrast"] / 100.0
    beta = img["brightness"]
    if alpha != 1.0 or beta != 0:
        frame = cv2.convertScaleAbs(frame, alpha=alpha, beta=beta)

    # White balance (gray-world) before saturation so it's not distorted.
    if img["wb_auto"]:
        b, g, r = cv2.split(frame.astype(np.float32))
        scale = np.mean([b.mean(), g.mean(), r.mean()]) + 1e-6
        gains = np.array([scale / (b.mean() + 1e-6),
                          scale / (g.mean() + 1e-6),
                          scale / (r.mean() + 1e-6)])
        # tint: shift blue vs yellow (scale B up/down, R opposite)
        tint = img["wb_tint"] / 100.0
        gains[0] *= (1.0 + tint)   # B
        gains[2] *= (1.0 - tint)   # R
        frame = cv2.merge([np.clip(b * gains[0], 0, 255),
                           np.clip(g * gains[1], 0, 255),
                           np.clip(r * gains[2], 0, 255)]).astype(np.uint8)

    # Saturation: scale the S channel in HSV.
    if img["saturation"] != 100:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[:, :, 1] = np.clip(hsv[:, :, 1] * (img["saturation"] / 100.0), 0, 255)
        frame = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)

    return frame


def confidence_for(contour, mask, box):
    """
    Confidence 0-100 for a detected blob.
    Combines solidity (area / bbox area) with how completely the bbox is filled
    by the mask — real balls are round and solidly within their range.
    """
    x, y, w, h = box
    bbox_area = max(w * h, 1)
    area = cv2.contourArea(contour)
    if area < 1:
        return 0
    solidity = area / bbox_area
    bx1, by1, bx2, by2 = box
    roi_mask = mask[by1:by2, bx1:bx2]
    fill = (roi_mask > 0).mean() if roi_mask.size else 0
    conf = 0.6 * solidity + 0.4 * fill
    return int(round(conf * 100))


def process_frame(frame, ball):
    """Threshold + detect blobs; return annotated frame and per-blob info."""
    with STATE_LOCK:
        img = dict(state["image"])
        lo = np.array(state["balls"][ball]["lo"], np.uint8)
        hi = np.array(state["balls"][ball]["hi"], np.uint8)

    frame = adjust_image(frame, img)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c) >= MIN_BLOB_AREA]
    contours = sorted(contours, key=cv2.contourArea, reverse=True)

    blobs = []
    for i, c in enumerate(contours[:8]):
        x, y, w, h = cv2.boundingRect(c)
        conf = confidence_for(c, mask, (x, y, w, h))
        blobs.append({"box": [x, y, w, h], "conf": conf, "area": int(cv2.contourArea(c))})

        color = (0, 255, 0) if i == 0 else (0, 200, 255)
        cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
        cv2.putText(frame, f"{ball} {conf}%", (x, max(y - 8, 18)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    # HUD
    cv2.putText(frame, f"Ball: {ball}", (12, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.putText(frame, f"HSV [{int(lo[0])}-{int(hi[0])}, {int(lo[1])}-{int(hi[1])}, "
                f"{int(lo[2])}-{int(hi[2])}]",
                (12, frame.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1)
    return frame, blobs


def capture_loop(cam_idx):
    global camera, latest_frame
    camera = cv2.VideoCapture(cam_idx)
    if not camera.isOpened():
        print(f"! cannot open camera index {cam_idx}")
        return
    print(f"* camera {cam_idx} open — preview at http://localhost:8765")
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                continue
            if frame.shape[1] > 1280:
                scale = 1280.0 / frame.shape[1]
                frame = cv2.resize(frame, (1280, int(frame.shape[0] * scale)))

            with STATE_LOCK:
                ball = state["ball"]

            annotated, _ = process_frame(frame, ball)
            ok2, jpg = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ok2:
                with FRAME_LOCK:
                    latest_frame = jpg.tobytes()
    finally:
        camera.release()
        camera = None


def autotune(ball):
    """Snap HSV sliders to the largest blob's colors in the current frame."""
    global latest_frame
    with FRAME_LOCK:
        jpg = latest_frame
    if jpg is None:
        return None
    nparr = np.frombuffer(jpg, np.uint8)
    frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
    if frame is None:
        return None

    with STATE_LOCK:
        img = dict(state["image"])
    frame = adjust_image(frame, img)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # Use a generous range first to find the blob, then tighten.
    lo = np.array([0, 40, 40], np.uint8)
    hi = np.array([180, 255, 255], np.uint8)
    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c) >= MIN_BLOB_AREA]
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(c)
    roi = hsv[y:y + h, x:x + w]
    roi = roi.reshape(-1, 3).astype(np.float32)

    # Use percentiles so a few outliers don't blow out the range.
    lo_p = np.percentile(roi, 5, axis=0).astype(int)
    hi_p = np.percentile(roi, 95, axis=0).astype(int)
    # Small margin + clamp to valid ranges.
    lo_p = np.clip(lo_p - 5, 0, 255)
    hi_p = np.clip(hi_p + 5, 0, 255)
    # Hue max must be >= hue min; keep at least a 5-wide band.
    if hi_p[0] - lo_p[0] < 5:
        hi_p[0] = min(180, lo_p[0] + 5)

    with STATE_LOCK:
        state["balls"][ball]["lo"] = [int(v) for v in lo_p]
        state["balls"][ball]["hi"] = [int(v) for v in hi_p]
        new_lo = list(state["balls"][ball]["lo"])
        new_hi = list(state["balls"][ball]["hi"])
    return {"lo": new_lo, "hi": new_hi, "box": [int(x), int(y), int(w), int(h)]}


def kotlin_snippet(name):
    with STATE_LOCK:
        b = state["balls"][state["ball"]]
        lo, hi = b["lo"], b["hi"]
    ball = state["ball"]
    return (
        f"// {ball} — tuned with camera_calibrator.py\n"
        f"val {name} = ColorRange(\n"
        f"    ColorSpace.HSV,\n"
        f"    Scalar({float(lo[0])}, {float(lo[1])}, {float(lo[2])}),\n"
        f"    Scalar({float(hi[0])}, {float(hi[1])}, {float(hi[2])})\n"
        f")"
    )


# --------------------------------------------------------------------------- #
# HTTP server
# --------------------------------------------------------------------------- #
HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>BioBuzz Camera Calibrator</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
         background: #0b0c10; color: #c5c6c7; }
  .shell { display: flex; height: 100vh; overflow: hidden; }
  .sidebar { width: 340px; background: #1a1b1e; border-right: 1px solid #2d2e32;
             overflow-y: auto; padding: 16px; flex-shrink: 0; }
  .main { flex: 1; background: #0b0c10; display: flex; flex-direction: column;
          overflow: hidden; position: relative; }
  h1 { font-size: 14px; text-transform: uppercase; letter-spacing: 1px;
       margin: 0 0 12px; color: #8892b0; }
  h2 { font-size: 13px; margin: 20px 0 8px; color: #66fcf1; border-bottom: 1px solid #2d2e32;
       padding-bottom: 4px; }
  .preview { flex: 1; background: #000; display: flex; align-items: center;
             justify-content: center; overflow: auto; position: relative; }
  .preview img { max-width: 100%; max-height: 100%; display: block; }
  .hud { position: absolute; bottom: 14px; left: 14px; right: 14px;
         display: flex; gap: 10px; font-size: 12px; color: #66fcf1;
         background: rgba(0,0,0,0.55); padding: 8px 12px; border-radius: 8px; pointer-events: none; }
  .hud b { color: #ffffff; }
  .status { position: absolute; top: 10px; left: 50%; transform: translateX(-50%);
            font-size: 12px; color: #8892b0; pointer-events: none; }
  .balls { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-bottom: 14px; }
  button.ball { background: #23242a; border: 1px solid #3a3b40; color: #c5c6c7;
                padding: 8px 10px; border-radius: 6px; text-align: left; cursor: pointer;
                font-size: 13px; }
  button.ball.active { border-color: #66fcf1; color: #66fcf1; background: #273038; }
  button.ball .note { font-size: 11px; color: #666; display: block; margin-top: 2px; }
  button.ball.active .note { color: #999; }
  .row { margin-bottom: 10px; }
  .row label { display: block; font-size: 12px; margin-bottom: 4px; color: #8892b0; }
  .row .val { float: right; color: #66fcf1; font-variant-numeric: tabular-nums; }
  input[type=range] { width: 100%; accent-color: #66fcf1; }
  .switch { display: flex; align-items: center; gap: 8px; }
  .switch input { accent-color: #66fcf1; width: auto; }
  .actions { display: flex; gap: 8px; margin-top: 18px; }
  button { flex: 1; background: #23242a; border: 1px solid #3a3b40; color: #c5c6c7;
           padding: 10px; border-radius: 6px; cursor: pointer; font-size: 13px; }
  button.primary { background: #123f6a; border-color: #1e6f9e; color: #ffffff; }
  button.primary:hover { background: #1e6f9e; }
  button:hover { border-color: #555; }
  button:active { transform: translateY(1px); }
  .export { margin-top: 14px; border: 1px solid #3a3b40; border-radius: 6px; background: #16171a; }
  .export pre { margin: 0; padding: 10px; font-size: 12px; color: #a6e3a9;
                white-space: pre-wrap; word-break: break-all; overflow-x: auto; }
  .export .copy { margin-top: 8px; width: 100%; }
  .muted { color: #666; font-size: 11px; }
  .no-cam { color: #666; font-size: 14px; }
</style>
</head>
<body>
<div class="shell">
  <div class="sidebar">
    <h1>Camera Calibrator</h1>
    <div class="status" id="status">connecting…</div>

    <h2>Ball</h2>
    <div class="balls" id="balls"></div>

    <h2>HSV Range (OpenCV 0&ndash;180 hue)</h2>
    <div class="row"><label>H min <span class="val" id="v-hmin">0</span></label><input type="range" id="s-hmin" min="0" max="180"></div>
    <div class="row"><label>H max <span class="val" id="v-hmax">0</span></label><input type="range" id="s-hmax" min="0" max="180"></div>
    <div class="row"><label>S min <span class="val" id="v-smin">0</span></label><input type="range" id="s-smin" min="0" max="255"></div>
    <div class="row"><label>S max <span class="val" id="v-smax">0</span></label><input type="range" id="s-smax" min="0" max="255"></div>
    <div class="row"><label>V min <span class="val" id="v-vmin">0</span></label><input type="range" id="s-vmin" min="0" max="255"></div>
    <div class="row"><label>V max <span class="val" id="v-vmax">0</span></label><input type="range" id="s-vmax" min="0" max="255"></div>

    <h2>Image</h2>
    <div class="row"><label>Brightness <span class="val" id="v-brightness">0</span></label><input type="range" id="s-brightness" min="-100" max="100"></div>
    <div class="row"><label>Contrast <span class="val" id="v-contrast">100</span></label><input type="range" id="s-contrast" min="0" max="300"></div>
    <div class="row"><label>Saturation <span class="val" id="v-saturation">100</span></label><input type="range" id="s-saturation" min="0" max="300"></div>
    <div class="row switch"><label style="margin:0">Auto white balance</label>
       <input type="checkbox" id="s-wb_auto" checked></div>
    <div class="row"><label>WB tint (blue&larr;yellow) <span class="val" id="v-wb_tint">0</span></label>
       <input type="range" id="s-wb_tint" min="-100" max="100"></div>

    <div class="actions">
      <button class="primary" id="btn-autotune">Auto-tune to ball</button>
      <button id="btn-reset">Reset image</button>
    </div>

    <div class="export" id="export">
      <div style="font-size:12px;color:#8892b0;margin-bottom:6px">Paste into <code>globals.kt</code>:</div>
      <pre id="export-code">—</pre>
      <button class="copy" id="btn-copy">Copy Kotlin snippet</button>
    </div>
    <p class="muted" style="margin-top:14px">Confidence = roundness &times; how fully the box is filled by the target color. Green box = strongest match.</p>
  </div>

  <div class="main">
    <div class="status" id="cam-status">—</div>
    <div class="preview">
      <img id="preview" src="" alt="camera preview">
      <div class="no-cam" id="no-cam" style="display:none">No camera feed</div>
    </div>
  </div>
</div>

<script>
const el = id => document.getElementById(id);
const sliders = ["hmin","hmax","smin","smax","vmin","vmax","brightness","contrast","saturation","wb_tint"];
let updating = false;

// Build ball buttons
fetch("/api/state").then(r => r.json()).then(s => {
  const container = el("balls");
  Object.keys(s.balls).forEach(name => {
    const btn = document.createElement("button");
    btn.className = "ball" + (name === s.ball ? " active" : "");
    btn.innerHTML = `<strong>${name}</strong><span class="note">${s.balls[name].note ? s.balls[name].note : ""}</span>`;
    btn.onclick = () => selectBall(name);
    container.appendChild(btn);
  });
  setSliders(s);
  el("status").textContent = "connected";
});

function setSliders(s) {
  updating = true;
  const b = s.balls[s.ball];
  el("s-hmin").value = b.lo[0]; el("v-hmin").textContent = b.lo[0];
  el("s-hmax").value = b.hi[0]; el("v-hmax").textContent = b.hi[0];
  el("s-smin").value = b.lo[1]; el("v-smin").textContent = b.lo[1];
  el("s-smax").value = b.hi[1]; el("v-smax").textContent = b.hi[1];
  el("s-vmin").value = b.lo[2]; el("v-vmin").textContent = b.lo[2];
  el("s-vmax").value = b.hi[2]; el("v-vmax").textContent = b.hi[2];
  el("s-brightness").value = s.image.brightness; el("v-brightness").textContent = s.image.brightness;
  el("s-contrast").value = s.image.contrast; el("v-contrast").textContent = s.image.contrast;
  el("s-saturation").value = s.image.saturation; el("v-saturation").textContent = s.image.saturation;
  el("s-wb_auto").checked = s.image.wb_auto;
  el("s-wb_tint").value = s.image.wb_tint; el("v-wb_tint").textContent = s.image.wb_tint;
  updateBallsUI(s.ball);
  updating = false;
  postState();
}

function selectBall(name) {
  fetch("/api/ball/" + encodeURIComponent(name))
    .then(r => r.json()).then(setSliders);
}

function updateBallsUI(active) {
  document.querySelectorAll(".ball").forEach(btn => {
    const name = btn.querySelector("strong").textContent;
    btn.className = "ball" + (name === active ? " active" : "");
  });
}

function postState() {
  if (updating) return;
  const body = {
    ball: el("balls").querySelector(".ball.active")?.querySelector("strong")?.textContent || "Pollen",
    lo: [+el("s-hmin").value, +el("s-smin").value, +el("s-vmin").value],
    hi: [+el("s-hmax").value, +el("s-smax").value, +el("s-vmax").value],
    image: {
      brightness: +el("s-brightness").value,
      contrast: +el("s-contrast").value,
      saturation: +el("s-saturation").value,
      wb_auto: el("s-wb_auto").checked,
      wb_tint: +el("s-wb_tint").value,
    }
  };
  fetch("/api/state", {
    method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)
  }).then(r => r.json()).then(setSliders).catch(() => {});
}

sliders.forEach(k => {
  el("s-" + k).oninput = e => {
    el("v-" + k).textContent = e.target.value;
    clearTimeout(window._t);
    window._t = setTimeout(postState, 80);
  };
});
el("s-wb_auto").onchange = postState;

el("btn-autotune").onclick = () => {
  const btn = el("btn-autotune");
  btn.textContent = "tuning…";
  fetch("/api/autotune", {method: "POST"})
    .then(r => r.json()).then(d => {
      if (d.error) { alert("Auto-tune: " + d.error); btn.textContent = "Auto-tune to ball"; return; }
      fetch("/api/ball/" + encodeURIComponent(document.querySelector(".ball.active strong").textContent))
        .then(r => r.json()).then(setSliders);
      btn.textContent = "Auto-tune to ball";
    }).catch(() => { btn.textContent = "Auto-tune to ball"; });
};

el("btn-reset").onclick = () => {
  el("s-brightness").value = 0; el("v-brightness").textContent = 0;
  el("s-contrast").value = 100; el("v-contrast").textContent = 100;
  el("s-saturation").value = 100; el("v-saturation").textContent = 100;
  el("s-wb_auto").checked = true;
  el("s-wb_tint").value = 0; el("v-wb_tint").textContent = 0;
  postState();
};

el("btn-copy").onclick = async () => {
  const code = el("export-code").textContent;
  await navigator.clipboard.writeText(code);
  const btn = el("btn-copy");
  const old = btn.textContent;
  btn.textContent = "Copied!";
  setTimeout(() => btn.textContent = old, 1200);
};

// Preview + export polling
let previewSrc = "/mjpeg?" + Date.now();
el("preview").src = previewSrc;
el("preview").onerror = () => { el("no-cam").style.display = "block"; };
setInterval(async () => {
  try {
    const r = await fetch("/api/export", {cache: "no-cache"});
    const txt = await r.text();
    el("export-code").textContent = txt;
  } catch (e) {}
}, 1500);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # keep the console quiet

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(HTML.encode())
        elif self.path == "/mjpeg":
            self.serve_mjpeg()
        elif self.path == "/api/state":
            self.send_json({"ball": state["ball"], "balls": state["balls"],
                            "image": state["image"]})
        elif self.path.startswith("/api/ball/"):
            name = self.path.rsplit("/", 1)[-1]
            from urllib.parse import unquote
            name = unquote(name)
            with STATE_LOCK:
                if name not in state["balls"]:
                    self.send_json({"error": f"unknown ball {name}"}, 404)
                    return
                state["ball"] = name
                b = state["balls"][name]
                self.send_json({"ball": name, "lo": list(b["lo"]), "hi": list(b["hi"]),
                                "image": dict(state["image"])})
        elif self.path == "/api/export":
            snippet = kotlin_snippet("MY_BALL_HSV_RANGE")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.end_headers()
            self.wfile.write(snippet.encode())
        else:
            self.send_json({"error": "not found"}, 404)

    def do_POST(self):
        if self.path == "/api/state":
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw)
            except (ValueError, json.JSONDecodeError):
                self.send_json({"error": "bad json"}, 400)
                return
            with STATE_LOCK:
                if "ball" in data and data["ball"] in state["balls"]:
                    state["ball"] = data["ball"]
                if "lo" in data and "hi" in data:
                    state["balls"][state["ball"]]["lo"] = [int(v) for v in data["lo"]]
                    state["balls"][state["ball"]]["hi"] = [int(v) for v in data["hi"]]
                if "image" in data:
                    state["image"].update(data["image"])
            self.send_json({"ball": state["ball"], "balls": state["balls"],
                            "image": state["image"]})
        elif self.path == "/api/autotune":
            with STATE_LOCK:
                ball = state["ball"]
            result = autotune(ball)
            if result is None:
                self.send_json({"error": "no ball blob found in frame"}, 400)
            else:
                self.send_json(result)
        else:
            self.send_json({"error": "not found"}, 404)

    def send_json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def serve_mjpeg(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with FRAME_LOCK:
                    jpg = latest_frame
                if jpg is not None:
                    self.wfile.write(b"--frame\r\n")
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                self.connection.settimeout(0.5)
                import time
                time.sleep(1 / 30)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    ap.add_argument("--port", type=int, default=8765, help="HTTP port (default 8765)")
    ap.add_argument("--list-cameras", action="store_true", help="probe camera indices and exit")
    args = ap.parse_args()

    if args.list_cameras:
        print("Available cameras:", list_available_cameras())
        return

    global camera_index
    camera_index = args.camera

    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        avail = list_available_cameras()
        print(f"! cannot open camera index {camera_index}")
        print(f"  cameras that opened: {avail if avail else '(none)'}")
        print("  run with --list-cameras to probe")
        return
    cap.release()

    t = threading.Thread(target=capture_loop, args=(camera_index,), daemon=True)
    t.start()

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print(f"* BioBuzz Camera Calibrator running at http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n* shutting down")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
