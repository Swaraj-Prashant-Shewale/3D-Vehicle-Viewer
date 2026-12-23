"""2D object detection on the camera image for the bridge (YOLOX through onnxruntime). No ROS imports.

YOLOX (Megvii, Apache-2.0, https://github.com/Megvii-BaseDetection/YOLOX) released ONNX files with the RAW head output,
so the grid / stride decode and the NMS are done here, following the repository's demo (demo/ONNXRuntime/
onnx_inference.py, yolox/utils/demo_utils.py, yolox/data/data_augment.py preproc). The code is written here, but nms() is the
same standard greedy algorithm as demo_utils.nms (credited in CREDITS.md).

    sensor_msgs/Image  ->  decode_image()  ->  BGR uint8 HxWx3
                       ->  YoloxOnnx.detect()  ->  [Det2D] in the pixels of that image

Model contract (release 0.1.1rc0 files, read from the session at load time):
    input  'images'  float32 [1, 3, S, S]   BGR, 0..255, no normalisation, letterboxed (pad 114, image at top-left)
    output 'output'  float32 [1, N, 85]     per anchor [cx, cy, w, h (raw), objectness, 80 class scores]
The image is run through a worker thread (DetectorWorker) so that a slow frame never blocks the ROS callbacks.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass

import numpy as np

from camera_fusion import Det2D

try:  # optional: faster, and the reference resize; without it a numpy bilinear resize is used
    import cv2
except Exception:  # pragma: no cover
    cv2 = None

COCO_CLASSES = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light", "fire hydrant",
    "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup", "fork",
    "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut",
    "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard",
    "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush")

# ---------------------------------------------------------------------------------------------- images

_ENC = {"bgr8": (3, False, False), "rgb8": (3, True, False), "bgra8": (4, False, True), "rgba8": (4, True, True), "mono8": (1, False, False)}


def decode_image(msg) -> np.ndarray:
    """sensor_msgs/Image -> BGR uint8 HxWx3 (no cv_bridge needed). Honours `step`, which the ZED wrapper may pad."""
    enc = str(msg.encoding).lower()
    if enc not in _ENC:
        raise ValueError(f"unsupported image encoding {msg.encoding!r} (need one of {sorted(_ENC)})")
    ch, swap, _ = _ENC[enc]
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    if h <= 0 or w <= 0 or step < w * ch:
        raise ValueError(f"bad image geometry {w}x{h} step {step} for {enc}")
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if buf.size < h * step:
        raise ValueError(f"image data too short: {buf.size} < {h * step}")
    img = buf[: h * step].reshape(h, step)[:, : w * ch].reshape(h, w, ch)
    if ch == 1:
        return np.ascontiguousarray(np.repeat(img, 3, axis=2))
    img = img[:, :, :3]
    return np.ascontiguousarray(img[:, :, ::-1] if swap else img)


def resize(img: np.ndarray, new_w: int, new_h: int) -> np.ndarray:
    if cv2 is not None:
        return cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    h, w = img.shape[:2]  # numpy bilinear (pixel centres), only used when OpenCV is missing
    ys, xs = (np.arange(new_h) + 0.5) * h / new_h - 0.5, (np.arange(new_w) + 0.5) * w / new_w - 0.5
    y0, x0 = np.clip(np.floor(ys).astype(int), 0, h - 1), np.clip(np.floor(xs).astype(int), 0, w - 1)
    y1, x1 = np.clip(y0 + 1, 0, h - 1), np.clip(x0 + 1, 0, w - 1)
    fy, fx = (ys - y0)[:, None, None], (xs - x0)[None, :, None]
    f = img.astype(np.float32)
    top = f[y0][:, x0] * (1 - fx) + f[y0][:, x1] * fx
    bot = f[y1][:, x0] * (1 - fx) + f[y1][:, x1] * fx
    return np.clip(top * (1 - fy) + bot * fy + 0.5, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------------------------------------- YOLOX


def preprocess(img_bgr: np.ndarray, size: int):
    """Letterbox to size x size (aspect kept, image at the top-left, pad 114) -> (CHW float32, ratio)."""
    h, w = img_bgr.shape[:2]
    r = min(size / h, size / w)
    nw, nh = max(1, int(w * r)), max(1, int(h * r))
    padded = np.full((size, size, 3), 114, dtype=np.uint8)
    padded[:nh, :nw] = resize(img_bgr, nw, nh)
    return np.ascontiguousarray(padded.transpose(2, 0, 1), dtype=np.float32), r


_GRID_CACHE: dict = {}


def _grid(size: int, strides=(8, 16, 32)):
    key = (size, strides)
    if key not in _GRID_CACHE:
        grids, st = [], []
        for s in strides:
            n = size // s
            xv, yv = np.meshgrid(np.arange(n), np.arange(n))
            grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
            st.append(np.full((n * n, 1), s))
        _GRID_CACHE[key] = (np.concatenate(grids, 0).astype(np.float32), np.concatenate(st, 0).astype(np.float32))
    return _GRID_CACHE[key]


def nms(boxes: np.ndarray, scores: np.ndarray, thr: float):
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1 + 1) * (y2 - y1 + 1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(int(i))
        rest = order[1:]
        xx1, yy1 = np.maximum(x1[i], x1[rest]), np.maximum(y1[i], y1[rest])
        xx2, yy2 = np.minimum(x2[i], x2[rest]), np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1 + 1) * np.maximum(0.0, yy2 - yy1 + 1)
        order = rest[inter / (areas[i] + areas[rest] - inter) <= thr]
    return keep


# car / bus / truck are one NMS group (a lorry that scores 0.57 as 'car' and 0.61 as 'truck' is one object, not two), and so
# are bicycle / motorcycle; a person is separate so that a rider survives next to the bike.
_NMS_GROUP = {2: 1, 5: 1, 7: 1, 1: 2, 3: 2, 0: 3}


def postprocess(raw: np.ndarray, size: int, ratio: float, score_thr=0.1, nms_thr=0.45, class_aware=True, max_det=100):
    """raw [1, N, 85] -> [(x1, y1, x2, y2, score, class_id)] in pixels of the ORIGINAL image.
    score = objectness * class probability, the best class per anchor. NMS is per kind of object by default (the
    repository's demo uses one class-agnostic NMS, which lets a rider's box suppress the bicycle's or the other way round)."""
    grid, stride = _grid(size)
    p = np.asarray(raw, dtype=np.float32).reshape(-1, raw.shape[-1])
    if p.shape[0] != grid.shape[0]:
        raise ValueError(f"model output has {p.shape[0]} anchors, expected {grid.shape[0]} for a {size}x{size} input")
    cxcy = (p[:, :2] + grid) * stride
    wh = np.exp(np.clip(p[:, 2:4], -20.0, 20.0)) * stride
    scores = p[:, 4:5] * p[:, 5:]
    cls = scores.argmax(1)
    best = scores[np.arange(len(cls)), cls]
    m = best > score_thr
    if not m.any():
        return []
    cxcy, wh, best, cls = cxcy[m], wh[m], best[m], cls[m]
    xyxy = np.concatenate([cxcy - wh / 2, cxcy + wh / 2], 1) / ratio
    finite = np.isfinite(xyxy).all(1) & np.isfinite(best)  # one broken anchor must not take the others down with it
    if not finite.all():
        xyxy, best, cls = xyxy[finite], best[finite], cls[finite]
        if len(best) == 0:
            return []
    if class_aware:
        group = np.array([_NMS_GROUP.get(int(c), 100 + int(c)) for c in cls])
        shift = group[:, None].astype(np.float32) * (max(xyxy.max(), 1.0) + 1e3)  # different groups never overlap
        keep = nms(xyxy + np.repeat(shift, 4, axis=1), best, nms_thr)
    else:
        keep = nms(xyxy, best, nms_thr)
    keep = sorted(keep, key=lambda k: -best[k])[:max_det]
    return [(*(float(v) for v in xyxy[k]), float(best[k]), int(cls[k])) for k in keep]


PROVIDERS = ("auto", "cpu", "cuda", "tensorrt")


def pick_providers(choice: str, available, trt_cache: str = ""):
    """onnxruntime provider list for 'auto' | 'cpu' | 'cuda' | 'tensorrt', with CPU as the last resort. 'auto' prefers CUDA
    (TensorRT would rebuild an engine on the first start, which takes minutes, so it must be asked for)."""
    choice = str(choice).lower()
    if choice not in PROVIDERS:
        raise ValueError(f"labels.provider must be one of {PROVIDERS}, got {choice!r}")
    out = []
    if choice == "tensorrt" and "TensorrtExecutionProvider" in available:
        opts = {"trt_fp16_enable": True}
        if trt_cache:
            opts.update(trt_engine_cache_enable=True, trt_engine_cache_path=trt_cache)
        out.append(("TensorrtExecutionProvider", opts))
    if choice in ("auto", "cuda", "tensorrt") and "CUDAExecutionProvider" in available:
        out.append("CUDAExecutionProvider")
    out.append("CPUExecutionProvider")
    return out


class YoloxOnnx:
    def __init__(self, model_path: str, provider: str = "auto", threads: int = 2, trt_cache: str = "", score_thr=0.25,
                 nms_thr=0.45, session=None):
        if session is None:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = max(1, int(threads))
            session = ort.InferenceSession(model_path, sess_options=so, providers=pick_providers(provider, ort.get_available_providers(), trt_cache))
        self.session = session
        inp, out = session.get_inputs()[0], session.get_outputs()[0]
        shape = list(inp.shape)
        if len(shape) != 4 or not isinstance(shape[2], int) or shape[2] != shape[3] or len(out.shape) != 3 or out.shape[-1] != 85:
            raise ValueError(f"not a YOLOX raw-output model: input {inp.shape}, output {out.shape} (expected [1,3,S,S] and [1,N,85])")
        self.size, self.input_name = int(shape[2]), inp.name
        self.score_thr, self.nms_thr = float(score_thr), float(nms_thr)
        self.providers = list(session.get_providers())
        self.ms = 0.0

    def warm_up(self):
        """One run on a blank image: builds a TensorRT engine / allocates GPU memory now, not on the first camera frame."""
        self.session.run(None, {self.input_name: np.zeros((1, 3, self.size, self.size), np.float32)})

    def detect(self, img_bgr: np.ndarray) -> list:
        t0 = time.perf_counter()
        chw, ratio = preprocess(img_bgr, self.size)
        raw = self.session.run(None, {self.input_name: chw[None]})[0]
        out = postprocess(raw, self.size, ratio, score_thr=self.score_thr, nms_thr=self.nms_thr)
        h, w = img_bgr.shape[:2]
        dets = []
        for x1, y1, x2, y2, s, c in out:
            box = (max(0.0, x1), max(0.0, y1), min(float(w), x2), min(float(h), y2))
            if box[2] - box[0] >= 2 and box[3] - box[1] >= 2:
                dets.append(Det2D(COCO_CLASSES[c], s, box))
        self.ms += 0.2 * ((time.perf_counter() - t0) * 1000 - self.ms)
        return dets


# ---------------------------------------------------------------------------------------------- worker thread


@dataclass
class DetResult:
    t_img: float  # time of the image on the bridge's clock
    dets: list
    ms: float
    width: int
    height: int


class DetectorWorker:
    """Runs the detector on the newest image in a background thread. `submit` replaces any frame that has not been taken
    yet (the detector never works through a backlog); `take` hands over the latest result once."""

    def __init__(self, detector=None, decode=decode_image, on_error=None, factory=None):
        """Give either a ready `detector`, or a `factory()` that builds it inside the thread (loading a model, and above all
        building a TensorRT engine, can take minutes and must not hold up the node's start)."""
        if (detector is None) == (factory is None):
            raise ValueError("give exactly one of detector / factory")
        self.detector, self.decode, self._on_error, self._factory = detector, decode, on_error or (lambda e: None), factory
        self._last_report = -1e9
        self.errors = 0
        self.ready = threading.Event()
        self.error: str | None = None
        self._cv = threading.Condition()
        self._frame = None
        self._result = None
        self._stop = False
        self.frames = self.dropped = 0
        self._thread = threading.Thread(target=self._run, name="camera-detector", daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        with self._cv:
            self._stop = True
            self._cv.notify_all()
        if self._thread.ident is not None:  # a worker that was never started has nothing to join
            self._thread.join(timeout=5.0)

    def submit(self, msg, t_img: float):
        with self._cv:
            if self._frame is not None:
                self.dropped += 1
            self._frame = (msg, t_img)
            self._cv.notify()

    def take(self):
        with self._cv:
            r, self._result = self._result, None
            return r

    def on_error(self, e, always=False):
        """Report a failure; a failure that repeats on every frame is passed on at most every 5 s."""
        self.errors += 1
        now = time.monotonic()
        if always or now - self._last_report >= 5.0:
            self._last_report = now
            self._on_error(e)

    def _run(self):
        if self._factory is not None:
            try:
                self.detector = self._factory()
                warm = getattr(self.detector, "warm_up", None)
                if warm:
                    warm()
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}"
                return
        self.ready.set()
        while True:
            with self._cv:
                while self._frame is None and not self._stop:
                    self._cv.wait(0.5)
                if self._stop:
                    return
                (msg, t_img), self._frame = self._frame, None
            try:
                img = self.decode(msg)
                t0 = time.perf_counter()
                dets = self.detector.detect(img)
                res = DetResult(t_img, dets, (time.perf_counter() - t0) * 1000, img.shape[1], img.shape[0])
                with self._cv:
                    self._result = res
                    self.frames += 1
            except Exception as e:  # a bad frame must not kill the thread
                try:
                    self.on_error(e)
                except Exception:
                    pass
