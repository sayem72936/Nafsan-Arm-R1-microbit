#!/usr/bin/env python3
"""NAFSAN DOG R1 - small numpy "photo" renderer (no GPU, no extra installs).

Orthographic camera, z-buffer, smooth normals with crease angles, a key light with soft shadows
(shadow map), a fill light, specular highlights per material, screen-space ambient occlusion and
supersampling. Used for the electronics kit picture and the animation.

Items are (triangles (n, 3, 3), colour (r, g, b) 0-255, material name). Use prepare() once per mesh
to get its smooth vertex normals; transform both with xf_item().
"""
import math

import numpy as np

MATERIALS = {            # (specular strength, shininess, diffuse)
    "matte": (0.04, 8.0, 1.0),
    "plastic": (0.22, 40.0, 1.0),
    "print": (0.10, 18.0, 1.0),          # 3D-printed PLA / PETG
    "pcb": (0.30, 60.0, 0.95),
    "metal": (0.85, 70.0, 0.55),
    "gold": (0.80, 60.0, 0.60),
    "glossy": (0.45, 90.0, 0.9),
    "skin": (0.06, 10.0, 1.0),
}


def tris_of(m):
    """manifold3d Manifold -> (n, 3, 3) float array."""
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(float)
    return v[np.asarray(mesh.tri_verts).astype(np.int64)]


def smooth_normals(tris, crease=38.0):
    """Per-corner normals: average of the neighbouring faces that are within `crease` degrees."""
    n = len(tris)
    fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    area = np.linalg.norm(fn, axis=1)
    fu = fn / np.maximum(area, 1e-12)[:, None]
    corners = tris.reshape(-1, 3)
    key = np.round(corners * 200.0).astype(np.int64)
    _, kid = np.unique(key, axis=0, return_inverse=True)
    kid = kid.ravel()
    face = np.repeat(np.arange(n), 3)
    order = np.argsort(kid, kind="stable")
    ks, fs = kid[order], face[order]
    acc = fn[fs].copy()                                  # area weighted
    thr = math.cos(math.radians(crease))
    m = len(ks)
    for k in range(1, 400):
        if k >= m:
            break
        same = ks[k:] == ks[:-k]
        if not same.any():
            break
        i = np.nonzero(same)[0]
        a, b = i, i + k
        ok = np.einsum("ij,ij->i", fu[fs[a]], fu[fs[b]]) > thr
        a, b = a[ok], b[ok]
        np.add.at(acc, a, fn[fs[b]])
        np.add.at(acc, b, fn[fs[a]])
    out = np.empty_like(acc)
    out[order] = acc
    out /= np.maximum(np.linalg.norm(out, axis=1), 1e-12)[:, None]
    return out.reshape(n, 3, 3)


def prepare(m_or_tris, colour, material="plastic", smooth=True, crease=38.0):
    tris = m_or_tris if isinstance(m_or_tris, np.ndarray) else tris_of(m_or_tris)
    if len(tris) == 0:
        return None
    if smooth:
        nrm = smooth_normals(tris, crease)
    else:
        fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        fn /= np.maximum(np.linalg.norm(fn, axis=1), 1e-12)[:, None]
        nrm = np.repeat(fn[:, None, :], 3, axis=1)
    return [tris, nrm, tuple(float(c) for c in colour), material]


def xf_item(it, T, offset=None):
    """Item transformed by T = (R, t), plus an optional world offset."""
    R, t = T
    R = np.asarray(R, float)
    tris = it[0] @ R.T + t
    if offset is not None:
        tris = tris + offset
    return [tris, it[1] @ R.T, it[2], it[3]]


# ---------------------------------------------------------------- rasterizer
def rasterize(S, Wp, Hp):
    """S: (n, 3, 3) screen-space triangles (x px, y px down, depth bigger = nearer).
    Returns zbuf (Hp, Wp) and triangle index (Hp, Wp), -1 where empty."""
    zbuf = np.full(Hp * Wp, -1e18)
    tid = np.full(Hp * Wp, -1, np.int64)
    if len(S) == 0:
        return zbuf.reshape(Hp, Wp), tid.reshape(Hp, Wp)
    x0, y0 = np.floor(S[..., 0].min(1)), np.floor(S[..., 1].min(1))
    x1, y1 = np.ceil(S[..., 0].max(1)), np.ceil(S[..., 1].max(1))
    vis = (x1 >= 0) & (y1 >= 0) & (x0 < Wp) & (y0 < Hp)
    idx_all = np.nonzero(vis)[0]
    bwx, bwy = x1 - x0, y1 - y0
    bw = np.maximum(bwx, bwy)
    edges = (2, 4, 8, 16, 32, 64)
    bx_ = np.searchsorted(edges, bwx[idx_all])          # bucket by width and height separately
    by_ = np.searchsorted(edges, bwy[idx_all])
    for ix_ in range(len(edges)):
        for iy_ in range(len(edges)):
            sel = idx_all[(bx_ == ix_) & (by_ == iy_)]
            if len(sel) == 0:
                continue
            gw, gh = edges[ix_] + 1, edges[iy_] + 1
            gx, gy = np.meshgrid(np.arange(gw), np.arange(gh))
            gx, gy = gx.ravel()[None], gy.ravel()[None]
            for ch in np.array_split(sel, len(sel) * gw * gh // 1_500_000 + 1):
                px = x0[ch, None] + gx + 0.5
                py = y0[ch, None] + gy + 0.5
                Sx, Sy, Sz = S[ch, :, 0], S[ch, :, 1], S[ch, :, 2]
                den = (Sy[:, 1] - Sy[:, 2]) * (Sx[:, 0] - Sx[:, 2]) + (Sx[:, 2] - Sx[:, 1]) * (Sy[:, 0] - Sy[:, 2])
                ok = np.abs(den) > 1e-12
                den = np.where(ok, den, 1.0)[:, None]
                dx2, dy2 = px - Sx[:, 2, None], py - Sy[:, 2, None]
                w0 = ((Sy[:, 1, None] - Sy[:, 2, None]) * dx2 + (Sx[:, 2, None] - Sx[:, 1, None]) * dy2) / den
                w1 = ((Sy[:, 2, None] - Sy[:, 0, None]) * dx2 + (Sx[:, 0, None] - Sx[:, 2, None]) * dy2) / den
                e = -1e-7
                inside = (w0 >= e) & (w1 >= e) & (w0 + w1 <= 1 - e) & ok[:, None] &                     (px >= 0) & (px < Wp) & (py >= 0) & (py < Hp)
                r_, c_ = np.nonzero(inside)
                if len(r_) == 0:
                    continue
                w0i, w1i = w0[r_, c_], w1[r_, c_]
                zz = Sz[r_, 2] + w0i * (Sz[r_, 0] - Sz[r_, 2]) + w1i * (Sz[r_, 1] - Sz[r_, 2])
                ti = ch[r_]
                pix = py[r_, c_].astype(np.int64) * Wp + px[r_, c_].astype(np.int64)
                o = np.lexsort((zz, pix))
                pix, zz, ti = pix[o], zz[o], ti[o]
                last = np.ones(len(pix), bool)
                last[:-1] = pix[1:] != pix[:-1]
                pix, zz, ti = pix[last], zz[last], ti[last]
                upd = zz > zbuf[pix]
                zbuf[pix[upd]] = zz[upd]
                tid[pix[upd]] = ti[upd]
    zb2, td2 = zbuf.reshape(Hp, Wp), tid.reshape(Hp, Wp)
    for i in idx_all[(bwx[idx_all] > 64) | (bwy[idx_all] > 64)]:   # big triangles one by one
        (ax, ay, az_), (bx, by, bz), (cx, cy, cz) = S[i]
        xa, xb = int(max(0, x0[i])), int(min(Wp - 1, x1[i]))
        ya, yb = int(max(0, y0[i])), int(min(Hp - 1, y1[i]))
        if xb < xa or yb < ya:
            continue
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        X, Y = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
        w0 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / den
        w1 = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / den
        w2 = 1 - w0 - w1
        inside = (w0 >= -1e-7) & (w1 >= -1e-7) & (w2 >= -1e-7)
        if not inside.any():
            continue
        z = w0 * az_ + w1 * bz + w2 * cz
        sub = zb2[ya:yb + 1, xa:xb + 1]
        upd = inside & (z > sub)
        sub[upd] = z[upd]
        td2[ya:yb + 1, xa:xb + 1][upd] = i
    return zb2, td2


def view_axes(az, el):
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])     # towards the camera
    r = np.cross([0, 0, 1.0], d)
    if np.linalg.norm(r) < 1e-9:
        r = np.array([1.0, 0, 0])
    r /= np.linalg.norm(r)
    u = np.cross(d, r)
    return r, u, d


def _blur(a, rad):
    """Separable box blur (3 passes ~ gaussian)."""
    if rad < 1:
        return a
    out = a.astype(float)
    for _ in range(3):
        for ax in (0, 1):
            c = np.cumsum(np.pad(out, [(rad + 1, rad) if k == ax else (0, 0) for k in range(2)], mode="edge"), axis=ax)
            n = out.shape[ax]
            hi = np.take(c, np.arange(2 * rad + 1, 2 * rad + 1 + n), axis=ax)
            lo = np.take(c, np.arange(0, n), axis=ax)
            out = (hi - lo) / (2 * rad + 1)
    return out


# ---------------------------------------------------------------- render
def render(items, az, el, scale, centre, W, H, ss=2, light=(-0.45, -0.55, 0.85), shadows=True,
           shadow_res=0.35, shadow_soft=1.6, ao=True, bg_top=(226, 233, 242), bg_bot=(246, 248, 251),
           edge=0.0, exposure=1.0, casters=None, floor=None, shadow_samples=13):
    """items: list of [tris, normals, colour, material]. scale = px per mm (output pixels).
    casters: optional list of items that cast shadows (default: all items).
    floor: optional dict(a=colour, b=colour, tile=mm, reach=mm) - an endless checkered floor at z = 0
    (computed per pixel, much faster than floor triangles); it fades into the background at `reach`.
    Returns an (H, W, 3) uint8 image (already downsampled)."""
    items = [it for it in items if it is not None and len(it[0])]
    Wp, Hp, sc = W * ss, H * ss, scale * ss
    tris = np.concatenate([it[0] for it in items])
    nrms = np.concatenate([it[1] for it in items])
    cols = np.concatenate([np.tile(np.array(it[2], float), (len(it[0]), 1)) for it in items])
    mats = np.concatenate([np.tile(np.array(MATERIALS[it[3]], float), (len(it[0]), 1)) for it in items])
    centre = np.asarray(centre, float)
    r, u, d = view_axes(az, el)
    fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    keep = fn @ d > 0                                   # cull back faces of closed meshes
    tris, nrms, cols, mats = tris[keep], nrms[keep], cols[keep], mats[keep]
    rel = tris - centre
    S = np.stack([rel @ r * sc + Wp / 2, Hp / 2 - rel @ u * sc, rel @ d], axis=-1)
    zb, td = rasterize(S, Wp, Hp)
    fade = None
    if floor is not None and d[2] > 1e-3:
        X = (np.arange(Wp) + 0.5 - Wp / 2) / sc
        Y = (Hp / 2 - (np.arange(Hp) + 0.5)) / sc
        bz = centre[2] + Y[:, None] * u[2] + X[None, :] * r[2]
        zf = -bz / d[2]
        fx = centre[0] + X[None, :] * r[0] + Y[:, None] * u[0] + zf * d[0]
        fy = centre[1] + X[None, :] * r[1] + Y[:, None] * u[1] + zf * d[1]
        rr = np.hypot(fx - centre[0], fy - centre[1])
        fvis = (zf > zb) & (rr < floor["reach"])
        zb = np.where(fvis, zf, zb)
        td = np.where(fvis, -2, td)
    hit = td >= 0
    ys, xs = np.nonzero(hit)
    ti = td[ys, xs]
    px, py = xs + 0.5, ys + 0.5
    T = S[ti]
    den = (T[:, 1, 1] - T[:, 2, 1]) * (T[:, 0, 0] - T[:, 2, 0]) + (T[:, 2, 0] - T[:, 1, 0]) * (T[:, 0, 1] - T[:, 2, 1])
    den = np.where(np.abs(den) < 1e-12, 1e-12, den)
    w0 = ((T[:, 1, 1] - T[:, 2, 1]) * (px - T[:, 2, 0]) + (T[:, 2, 0] - T[:, 1, 0]) * (py - T[:, 2, 1])) / den
    w1 = ((T[:, 2, 1] - T[:, 0, 1]) * (px - T[:, 2, 0]) + (T[:, 0, 0] - T[:, 2, 0]) * (py - T[:, 2, 1])) / den
    np.clip(w0, 0, 1, out=w0)
    np.clip(w1, 0, 1, out=w1)
    w2 = np.clip(1 - w0 - w1, 0, 1)
    N = nrms[ti]
    n = w0[:, None] * N[:, 0] + w1[:, None] * N[:, 1] + w2[:, None] * N[:, 2]
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    n[n @ d < 0] *= -1
    base = cols[ti]
    mat = mats[ti]
    if floor is not None and d[2] > 1e-3:              # append the floor pixels
        fys, fxs = np.nonzero(td == -2)
        gx, gy = fx[fys, fxs], fy[fys, fxs]
        chk = ((np.floor(gx / floor["tile"]) + np.floor(gy / floor["tile"])) % 2).astype(bool)
        fcol = np.where(chk[:, None], np.array(floor["a"], float), np.array(floor["b"], float))
        ys, xs = np.concatenate([ys, fys]), np.concatenate([xs, fxs])
        px, py = xs + 0.5, ys + 0.5
        n = np.concatenate([n, np.tile([0, 0, 1.0], (len(fys), 1))])
        base = np.concatenate([base, fcol])
        mat = np.concatenate([mat, np.tile(np.array(MATERIALS["matte"], float), (len(fys), 1))])
        fade = np.zeros(len(ys))
        frr = rr[fys, fxs]
        fade[-len(fys):] = np.clip((frr - 0.7 * floor["reach"]) / (0.3 * floor["reach"]), 0, 1)
    npx = len(ys)
    pw = centre + ((px - Wp / 2) / sc)[:, None] * r + ((Hp / 2 - py) / sc)[:, None] * u + zb[ys, xs][:, None] * d
    L = np.asarray(light, float)
    L /= np.linalg.norm(L)
    lit = np.ones(npx)
    if shadows:
        lr, lu, ld = view_axes(math.degrees(math.atan2(L[1], L[0])), math.degrees(math.asin(L[2])))
        cast = [it for it in (casters if casters is not None else items) if it is not None and len(it[0])]
        allt = np.concatenate([it[0] for it in cast]) - centre
        lsc = 1.0 / shadow_res
        LS = np.stack([allt @ lr, -(allt @ lu), allt @ ld], axis=-1)
        mn = LS[..., :2].reshape(-1, 2).min(0) - 2
        mx = LS[..., :2].reshape(-1, 2).max(0) + 2
        sw, sh = int((mx[0] - mn[0]) * lsc) + 1, int((mx[1] - mn[1]) * lsc) + 1
        lim = 4200
        if max(sw, sh) > lim:
            lsc *= lim / max(sw, sh)
            sw, sh = int((mx[0] - mn[0]) * lsc) + 1, int((mx[1] - mn[1]) * lsc) + 1
        LS2 = np.stack([(LS[..., 0] - mn[0]) * lsc, (LS[..., 1] - mn[1]) * lsc, LS[..., 2]], axis=-1)
        smap, _ = rasterize(LS2, sw, sh)
        q = pw - centre
        qx, qy = (q @ lr - mn[0]) * lsc, (-(q @ lu) - mn[1]) * lsc
        pad = shadow_soft * lsc + 2
        near = np.nonzero((qx > -pad) & (qy > -pad) & (qx < sw + pad) & (qy < sh + pad))[0]   # others are lit
        qx, qy, qz = qx[near], qy[near], q[near] @ ld
        bias = 0.35 + 0.6 * (1 - np.clip(n[near] @ L, 0, 1))
        acc = np.zeros(len(near))
        nring = max(1, (shadow_samples - 1) // 2)
        offs = [(0, 0)] + [(shadow_soft * math.cos(a) * rr_, shadow_soft * math.sin(a) * rr_)
                           for rr_ in (0.5, 1.0) for a in np.linspace(0, 2 * math.pi, nring + 1)[:-1] + rr_]
        offs = offs[:shadow_samples]
        for ox, oy in offs:
            fxx, fyy = qx + ox * lsc * 0.6, qy + oy * lsc * 0.6
            out = (fxx < 0) | (fyy < 0) | (fxx >= sw) | (fyy >= sh)
            ix = np.clip(fxx.astype(np.int64), 0, sw - 1)
            iy = np.clip(fyy.astype(np.int64), 0, sh - 1)
            acc += (qz >= smap[iy, ix] - bias) | out
        lit[near] = acc / len(offs)
    ndl = np.clip(n @ L, 0, 1)
    F = np.array([0.55, 0.35, 0.35])
    F /= np.linalg.norm(F)
    fill = np.clip(n @ F, 0, 1)
    hemi = 0.5 + 0.5 * n[:, 2]
    spec_k, shin, dif = mat[:, 0], mat[:, 1], mat[:, 2]
    hvec = L + d
    hvec /= np.linalg.norm(hvec)
    spec = spec_k * np.clip(n @ hvec, 0, 1) ** shin * lit
    rim = 0.10 * spec_k * np.clip(1 - n @ d, 0, 1) ** 3
    base_lin = (base / 255.0) ** 2.2
    occ = np.ones(npx)
    if ao:                                               # screen-space AO on a half-size depth buffer
        zh = np.where(td >= 0, zb, np.where(td == -2, zb, -1e9))[::2, ::2]
        hh, wh = zh.shape
        rad_mm = 4.0
        acc_h = np.zeros_like(zh)
        cnt = 0
        for k, ang in enumerate(np.linspace(0, 2 * math.pi, 5)[:-1]):
            for rr_ in (0.45, 1.0):
                ox = int(round(math.cos(ang + k) * rr_ * rad_mm * sc / 2))
                oy = int(round(math.sin(ang + k) * rr_ * rad_mm * sc / 2))
                sh_ = np.full_like(zh, -1e9)
                ya, yb_ = max(0, -oy), min(hh, hh - oy)
                xa, xb_ = max(0, -ox), min(wh, wh - ox)
                sh_[ya:yb_, xa:xb_] = zh[ya + oy:yb_ + oy, xa + ox:xb_ + ox]
                dz = sh_ - zh
                acc_h += np.clip(dz / (rad_mm * 1.2), 0, 1) * (dz < rad_mm * 3)
                cnt += 1
        occ = 1 - 0.75 * (acc_h / cnt)[np.minimum(ys // 2, hh - 1), np.minimum(xs // 2, wh - 1)]
    amb = (0.20 + 0.16 * hemi) * occ
    light_c = (amb + 0.85 * ndl * lit * dif + 0.18 * fill * dif * occ)[:, None] * base_lin
    col = light_c + (spec + rim)[:, None] * np.array([1.0, 0.98, 0.95])
    col = np.clip(col * exposure, 0, None)
    col = 1 - np.exp(-col * 1.6)                          # soft tone map
    col = col / (1 - math.exp(-1.6))
    col = np.clip(col, 0, 1) ** (1 / 2.2) * 255.0
    img = np.zeros((Hp, Wp, 3))
    grad = np.array(bg_top, float)[None, :] + (np.array(bg_bot, float) - np.array(bg_top, float))[None, :] * \
        np.linspace(0, 1, Hp)[:, None]
    img[:] = grad[:, None, :]
    if fade is not None:
        col = col * (1 - fade[:, None]) + grad[ys] * fade[:, None]
    img[ys, xs] = col
    if edge > 0:
        e = np.zeros((Hp, Wp), bool)
        for dy, dx in ((0, 1), (1, 0)):
            e |= np.abs(zb - np.roll(np.roll(zb, dy, 0), dx, 1)) > 3.0
        img[e] *= (1 - edge)
    img = img.reshape(H, ss, W, ss, 3).mean(axis=(1, 3))
    return np.clip(img, 0, 255).astype(np.uint8)


def project(points, az, el, scale, centre, W, H):
    """World points -> output pixel coordinates (same camera as render)."""
    r, u, d = view_axes(az, el)
    p = np.asarray(points, float) - np.asarray(centre, float)
    return np.stack([p @ r * scale + W / 2, H / 2 - p @ u * scale], axis=-1)
