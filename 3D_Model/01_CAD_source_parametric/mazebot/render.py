"""Software renderer (numpy + OpenCV, painter's algorithm on small triangles).
Renders exactly the delivered meshes; used for all report images."""
import numpy as np, cv2


def look_at(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])  # from target to eye
    fwd = -d
    up0 = np.array([0, 0, 1.0]) if abs(d[2]) < 0.99 else np.array([1.0, 0, 0])
    right = np.cross(fwd, up0); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.stack([right, up, -fwd])  # rows: camera x, y, z(towards eye)


VIEWS = {
    'front_3q': (35, 22), 'rear_3q': (215, 22), 'top': (0, 90), 'front': (0, 0), 'rear': (180, 0),
    'left': (90, 0), 'right': (270, 0), 'underside': (0, -90), 'front_3q_low': (40, 10),
}


def render(meshes, view='front_3q', size=(1600, 1100), ss=2, bg=(250, 250, 250), light=None,
           extent=None, center=None, title=None, edges=False, persp=False):
    """meshes: list of dicts {V, F, color(rgb 0..1) or C (per-face rgb), alpha(optional)}"""
    az, el = VIEWS[view] if isinstance(view, str) else view
    R = look_at(az, el)
    W, H = size[0] * ss, size[1] * ss
    allV = np.vstack([m['V'] for m in meshes])
    if center is None:
        center = (allV.min(0) + allV.max(0)) / 2
    P = (allV - center) @ R.T
    if extent is None:
        extent = max(np.ptp(P[:, 0]) / W, np.ptp(P[:, 1]) / H) * 1.08
    else:
        extent = extent / W
    if light is None:
        light = R.T @ np.array([-0.35, 0.55, 0.75])
        light /= np.linalg.norm(light)
    img = np.full((H, W, 3), bg, np.uint8)
    # collect all triangles with depth and color
    tris, depth, cols, alphas = [], [], [], []
    for m in meshes:
        V = (m['V'] - center) @ R.T
        F = m['F']
        if len(F) == 0:
            continue
        a = V[F]
        n = np.cross(m['V'][F[:, 1]] - m['V'][F[:, 0]], m['V'][F[:, 2]] - m['V'][F[:, 0]])
        nl = np.linalg.norm(n, axis=1); nl[nl == 0] = 1; n /= nl[:, None]
        # two-sided lighting
        ndl = n @ light
        view_dir = R[2]
        facing = n @ view_dir
        ndl = np.where(facing < 0, -ndl, ndl)
        shade = 0.38 + 0.62 * np.clip(ndl, 0, 1)
        # specular
        h = light + view_dir; h /= np.linalg.norm(h)
        spec = np.clip(np.where(facing < 0, -(n @ h), n @ h), 0, 1) ** 40 * m.get('spec', 0.25)
        if 'C' in m:
            base = np.asarray(m['C'], float)
        else:
            base = np.tile(np.asarray(m['color'], float), (len(F), 1))
        c = np.clip(base * shade[:, None] + spec[:, None], 0, 1)
        xy = np.stack([a[:, :, 0] / extent + W / 2, H / 2 - a[:, :, 1] / extent], -1)
        tris.append(xy); depth.append(a[:, :, 2].mean(1)); cols.append(c)
        alphas.append(np.full(len(F), m.get('alpha', 1.0)))
    tris = np.vstack(tris); depth = np.concatenate(depth); cols = np.vstack(cols); alphas = np.concatenate(alphas)
    order = np.argsort(depth)  # far (most negative z) first
    pts = np.round(tris * 4).astype(np.int32)  # 2 bits subpixel
    cols8 = (cols[:, ::-1] * 255).astype(np.uint8)  # BGR
    opaque = alphas >= 0.999
    # opaque pass
    for i in order:
        if opaque[i]:
            c = cols8[i]
            cv2.fillConvexPoly(img, pts[i], (int(c[0]), int(c[1]), int(c[2])), lineType=cv2.LINE_8, shift=2)
    # transparent pass: render into separate layer per alpha group, then blend (approximate x-ray)
    if (~opaque).any():
        layer = img.copy(); mask = np.zeros((H, W), np.uint8)
        a_val = alphas[~opaque].mean()
        for i in order:
            if not opaque[i]:
                c = cols8[i]
                cv2.fillConvexPoly(layer, pts[i], (int(c[0]), int(c[1]), int(c[2])), shift=2)
                cv2.fillConvexPoly(mask, pts[i], 255, shift=2)
        m3 = (mask[:, :, None] > 0)
        img = np.where(m3, (img * (1 - a_val) + layer * a_val).astype(np.uint8), img)
    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
    if title:
        cv2.putText(img, title, (18, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (40, 40, 40), 2, cv2.LINE_AA)
    return img[:, :, ::-1]  # RGB


def save(img, path):
    cv2.imwrite(path, img[:, :, ::-1])
