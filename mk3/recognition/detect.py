"""
Ready-made COCO detectors as ONNX files, without training: one interface for all of them.

    d = Detector("dfine_s", "<folder>/dfine_s/model.onnx");  d(picture)  ->  [(class, confidence, (u0, v0, u1, v1)), ...]

`picture` is the upright RGB picture of camera.py. Of its 1280 rows the network gets the upper 720 as a square: below them there is only ground nearer
than 0.5 m, and the square goes in almost at full size (720 -> 640), where the whole picture would be halved. Classes are the robot's, see CLASSES.
"""
import numpy as np

# robot's class -> COCO classes that count as it. An animal is an animal, a bag is a bag: what the robot does about them is the same.
CLASSES = dict(person=(0,), bicycle=(1, 3), car=(2, 5, 7), dog=(15, 16, 17, 18, 19, 21), suitcase=(24, 26, 28), ball=(32,), chair=(56, 57), bench=(13,), umbrella=(25,), plant=(58,))
OF = {k: c for c, L in CLASSES.items() for k in L}
SIZE = 640


def crops(w, h):
    """Squares (u0, v0, side) of a picture that go through the network."""
    if h >= w:
        return [(0, 0, w)]
    return [(0, 0, h), (w - h, 0, h)]                       # a wide picture (only the comparison camera on the mast)


def resize(im, w, h):
    import cv2
    return cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA if w < im.shape[1] else cv2.INTER_LINEAR)


def nms(B, s, k, t=0.6):
    """Indices kept, best first; only boxes of one class push each other out."""
    o, keep = np.argsort(-s), []
    while len(o):
        i, o = o[0], o[1:]
        keep.append(i)
        if len(o):
            x = np.clip(np.minimum(B[i, 2:], B[o, 2:]) - np.maximum(B[i, :2], B[o, :2]), 0, None).prod(1)
            a = lambda b: (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1])                    # noqa: E731
            o = o[~((x / (a(B[i]) + a(B[o]) - x + 1e-9) > t) & (k[o] == k[i]))]
    return keep


class Detector:
    def __init__(self, name, path, threads=1, providers=("CPUExecutionProvider",)):
        import onnxruntime as ort
        o = ort.SessionOptions()
        o.intra_op_num_threads, o.inter_op_num_threads = threads, 1
        self.name, self.s = name, ort.InferenceSession(path, o, providers=list(providers))

    def square(self, im):
        """All candidates of one square picture: classes (COCO), confidences, boxes in pixels of it."""
        n = im.shape[0]
        a = resize(im, SIZE, SIZE)
        if self.name.startswith("yolox"):
            y = self.s.run(None, {self.s.get_inputs()[0].name: a[..., ::-1].transpose(2, 0, 1)[None].astype(np.float32)})[0][0]
            g, st = [], []
            for q in (8, 16, 32):
                m = SIZE // q
                v, u = np.mgrid[:m, :m]
                g.append(np.stack([u, v], -1).reshape(-1, 2)), st.append(np.full(m * m, q))
            g, st = np.concatenate(g), np.concatenate(st)[:, None]
            c, wh = (y[:, :2] + g) * st, np.exp(np.minimum(y[:, 2:4], 8)) * st
            p = y[:, 4:5] * y[:, 5:]
            B = np.concatenate([c - wh / 2, c + wh / 2], 1)
        else:
            L, b = self.s.run(None, {self.s.get_inputs()[0].name: a.transpose(2, 0, 1)[None].astype(np.float32) / 255})[:2]
            p, b = 1 / (1 + np.exp(-L[0])), b[0] * SIZE
            B = np.concatenate([b[:, :2] - b[:, 2:] / 2, b[:, :2] + b[:, 2:] / 2], 1)
        return p, np.clip(B, 0, SIZE) * (n / SIZE)

    def __call__(self, im, low=0.05):
        h, w = im.shape[:2]
        K, S, B = [], [], []
        names = list(CLASSES)
        for u, v, n in crops(w, h):
            q = im[v:v + n, u:u + n]
            if q.shape[0] < n:
                q = np.pad(q, ((0, n - q.shape[0]), (0, 0), (0, 0)))
            p, b = self.square(np.ascontiguousarray(q))
            g = np.stack([p[:, list(CLASSES[c])].max(1) for c in names], 1)
            i, k = np.nonzero(g > low)
            K.append(k), S.append(g[i, k]), B.append(b[i] + [u, v, u, v])
        K, S, B = np.concatenate(K), np.concatenate(S), np.concatenate(B)
        return [(names[K[i]], float(S[i]), tuple(round(float(x), 1) for x in B[i])) for i in nms(B, S, K)] if len(K) else []
