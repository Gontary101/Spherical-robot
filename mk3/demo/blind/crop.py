"""Blind test: an ordinary camera view cut from a panoramic photograph <work>/dl/tm/<name>.jpg"""
import sys, numpy as np, cv2, os
B = sys.argv[1]
def view(n, yaw, pitch, fov, w=1280, h=720):
    im = cv2.imread(f"{B}/dl/tm/{n}.jpg"); H, W = im.shape[:2]
    s = 2; W2, H2 = w * s, h * s
    f = W2 / 2 / np.tan(np.radians(fov) / 2)
    x, y = np.meshgrid(np.arange(W2) - W2 / 2 + .5, np.arange(H2) - H2 / 2 + .5)
    d = np.stack([x, -y, np.full_like(x, f)], -1); d /= np.linalg.norm(d, axis=-1, keepdims=True)
    p = np.radians(pitch); c, sn = np.cos(p), np.sin(p)
    Y = d[..., 1] * c + d[..., 2] * sn; Z = -d[..., 1] * sn + d[..., 2] * c
    lon = np.arctan2(d[..., 0], Z) + np.radians(yaw); lat = np.arcsin(np.clip(Y, -1, 1))
    u = ((lon / (2 * np.pi) + .5) % 1) * W; v = (.5 - lat / np.pi) * H
    o = cv2.remap(im, u.astype(np.float32), v.astype(np.float32), cv2.INTER_CUBIC, borderMode=cv2.BORDER_WRAP)
    return cv2.resize(o, (w, h), interpolation=cv2.INTER_AREA)
if __name__ == "__main__":
    names = sorted(x[:-4] for x in os.listdir(B + "/dl/tm")); rows = []
    for n in names:
        im = cv2.imread(f"{B}/dl/tm/{n}.jpg"); print(n, im.shape)
        r = [cv2.resize(view(n, y, -6, 70, 640, 360), (440, 248)) for y in (0, 90, 180, 270)]
        r = np.hstack(r); cv2.putText(r, n, (8, 22), 0, .6, (0, 255, 255), 2); rows.append(r)
    cv2.imwrite(B + "/pick1.jpg", np.vstack(rows[:8])); cv2.imwrite(B + "/pick2.jpg", np.vstack(rows[8:]))
