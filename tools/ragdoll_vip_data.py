"""Fit and emit Crash VIP ragdoll rigs and pose banks (stock VIP + Hypov8/G-Man VIP)."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time

import numpy as np
from scipy.cluster.hierarchy import fcluster, linkage
from scipy.spatial.distance import squareform

DEFAULT_RAGDOLL_ROOT = Path(r"C:\Repos\kingpin-ragdoll")
DEFAULT_STOCK_VIP_PAK = Path(r"C:\Games\kingpin2\crash\pak1.pak")
DEFAULT_GMAN_VIP_PAKS = (
    Path(r"C:\Games\kingpin2\kpx_crash_gman.pak"),
    Path(r"C:\Repos\kpx\dist\KPX-test-win\kpx_crash_gman.pak"),
    Path(r"C:\Repos\kpx\dist\KPX\kpx_crash_gman.pak"),
    Path(r"C:\Games\kingpin2\kpx_crash_hypov8.pak"),
    Path(r"C:\Repos\kpx\dist\KPX-test-win\kpx_crash_hypov8.pak"),
)


def _default_gman_pak() -> Path:
    for cand in DEFAULT_GMAN_VIP_PAKS:
        if cand.is_file():
            try:
                with cand.open("rb") as f:
                    sig, doff, dlen = struct.unpack("<4sII", f.read(12))
                    if sig == b"PACK":
                        f.seek(doff)
                        for _ in range(dlen // 64):
                            nm = f.read(64)[:56].split(b"\x00", 1)[0].decode("latin1", errors="ignore")
                            if nm.lower() == "players/male_vip/body.mdx":
                                return cand
            except OSError:
                pass
    return DEFAULT_GMAN_VIP_PAKS[0]


DEFAULT_GMAN_VIP_PAK = _default_gman_pak()

CLIPS = (
    ("death1", 1, 231, 249),
    ("death2", 3, 250, 265),
    ("death3", 4, 266, 293),
    ("death4", 5, 294, 306),
    ("crouch", 2, 374, 385),
)

BODY_NAMES = (
    "pelvis", "chest", "head",
    "upper_arm_l", "forearm_l", "hand_l",
    "upper_arm_r", "forearm_r", "hand_r",
    "thigh_l", "shin_l", "foot_l",
    "thigh_r", "shin_r", "foot_r",
)

PARENTS = (
    None, "pelvis", "chest",
    "chest", "upper_arm_l", "forearm_l",
    "chest", "upper_arm_r", "forearm_r",
    "pelvis", "thigh_l", "shin_l",
    "pelvis", "thigh_r", "shin_r",
)

PROFILES = (
    None, "spine", "neck",
    "shoulder", "elbow", "wrist",
    "shoulder", "elbow", "wrist",
    "hip", "knee", "ankle",
    "hip", "knee", "ankle",
)

PRIMARY_AXES = (
    None, [0, 0, 1], [0, 0, 1],
    [0, 0, -1], [0, -1, 0], [0, 0, -1],
    [0, 0, -1], [0, -1, 0], [0, 0, -1],
    [0, 0, -1], [0, 1, 0], [0, 1, 0],
    [0, 0, -1], [0, 1, 0], [0, 1, 0],
)

TENSIONS = (
    0.0, 0.8, 0.7,
    0.55, 0.45, 0.3,
    0.55, 0.45, 0.3,
    0.7, 0.6, 0.4,
    0.7, 0.6, 0.4,
)

MASSES_KG = (
    13.0, 24.0, 5.0,
    2.5, 1.5, 0.6,
    2.5, 1.5, 0.6,
    7.5, 3.5, 1.2,
    7.5, 3.5, 1.2,
)

RADIUS_BOUNDS = (
    (6.0, 9.5), (6.5, 10.0), (4.2, 5.8),
    (3.2, 4.8), (2.6, 4.2), (2.2, 3.6),
    (3.2, 4.8), (2.6, 4.2), (2.2, 3.6),
    (4.2, 6.2), (3.5, 5.2), (3.2, 5.0),
    (4.2, 6.2), (3.5, 5.2), (3.2, 5.0),
)

PART_ORDER = ("body", "legs", "head")
PART_SLOTS = {"head": 0, "legs": 1, "body": 2}


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _fnv64(data: bytes) -> int:
    value = 14695981039346656037
    for b in data:
        value = ((value ^ b) * 1099511628211) & ((1 << 64) - 1)
    return value


def _read_pak_member(pak_path: Path, rel_path: str) -> bytes:
    data = pak_path.read_bytes()
    sig, doff, dlen = struct.unpack_from("<4sII", data, 0)
    if sig != b"PACK":
        raise RuntimeError(f"Not a Quake2/Kingpin PAK: {pak_path}")
    target = rel_path.replace("\\", "/").lower()
    for i in range(dlen // 64):
        name = data[doff + i * 64 : doff + i * 64 + 56].split(b"\0", 1)[0].decode("ascii", "ignore").lower()
        if name == target:
            off, sz = struct.unpack_from("<II", data, doff + i * 64 + 56)
            return data[off : off + sz]
    raise FileNotFoundError(f"{rel_path} not found in {pak_path}")


def _parse_mdx_any(raw: bytes, rel_path: str):
    h = struct.unpack_from("<23i", raw, 0)
    if h[0] != 0x58504449 or h[1] != 4:
        raise RuntimeError(f"Invalid MDX header: {rel_path}")
    fsize, vcount, cwords, fcount = h[4], h[6], h[8], h[9]
    fofs, cofs, mofs, ofs_end = h[15], h[16], h[17], h[22]
    is_hd = fsize == 40 + 7 * vcount
    if not is_hd and fsize != 40 + 4 * vcount:
        raise RuntimeError(f"Unsupported MDX frame stride {fsize} for {vcount} verts in {rel_path}")
    if ofs_end != len(raw):
        raise RuntimeError(f"MDX ofs_end ({ofs_end}) != file bytes ({len(raw)}) in {rel_path}")

    # Parse glcmds for faces & subobject membership
    tris = []
    face_objs = []
    v_objs = [0] * vcount
    p, end = cofs, cofs + cwords * 4
    while p + 4 <= end:
        cnt = struct.unpack_from("<i", raw, p)[0]
        p += 4
        if cnt == 0:
            break
        obj = struct.unpack_from("<i", raw, p)[0]
        p += 4
        fan = cnt < 0
        n = abs(cnt)
        idxs = []
        for _ in range(n):
            vi = struct.unpack_from("<i", raw, p + 8)[0]
            idxs.append(vi)
            v_objs[vi] |= 1 << obj
            p += 12
        for m in range(2, n):
            if fan:
                tris.append((idxs[0], idxs[m - 1], idxs[m]))
            else:
                if m % 2 == 0:
                    tris.append((idxs[m - 2], idxs[m - 1], idxs[m]))
                else:
                    tris.append((idxs[m - 1], idxs[m - 2], idxs[m]))
            face_objs.append(1 << obj)

    for i in range(vcount):
        if v_objs[i] == 0:
            vinfo = struct.unpack_from("<I", raw, mofs + i * 4)[0]
            v_objs[i] = (vinfo & 0xFF) if (vinfo & 0xFF) else 1

    verts = np.zeros((fcount, vcount, 3), dtype=np.float64)
    normals = np.zeros((fcount, vcount), dtype=np.uint8)
    for f in range(fcount):
        fp = fofs + f * fsize
        sc = struct.unpack_from("<3f", raw, fp)
        tr = struct.unpack_from("<3f", raw, fp + 12)
        u = np.frombuffer(raw, dtype=np.uint8, count=vcount * 4, offset=fp + 40).reshape(vcount, 4)
        normals[f] = u[:, 3]
        xyz = u[:, :3].astype(np.float64)
        if is_hd:
            fr = np.frombuffer(raw, dtype=np.int8, count=vcount * 3, offset=fp + 40 + vcount * 4).reshape(vcount, 3)
            xyz = np.clip(xyz + fr.astype(np.float64) / 256.0, 0.0, 255.0)
        verts[f] = xyz * np.array(sc) + np.array(tr)

    immutable = raw[fofs : fofs + fsize * fcount] + raw[cofs : cofs + 4 * cwords] + raw[mofs : mofs + 4 * vcount]
    return {
        "name": rel_path,
        "raw": raw,
        "header": h,
        "bytes": len(raw),
        "vcount": vcount,
        "fcount": fcount,
        "fsize": fsize,
        "fofs": fofs,
        "cofs": cofs,
        "cwords": cwords,
        "mofs": mofs,
        "is_hd": is_hd,
        "immutable_hash": _fnv64(immutable),
        "tris": tris,
        "face_objs": face_objs,
        "v_objs": v_objs,
        "verts": verts,
        "normals": normals,
    }


def _kabsch(P: np.ndarray, Q: np.ndarray):
    pc = P.mean(axis=0)
    qc = Q.mean(axis=0)
    P0 = P - pc
    Q0 = Q - qc
    U, _S, Vt = np.linalg.svd(P0.T @ Q0)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = qc - R @ pc
    return R, t


def _segment_vip_vertices(variant_key: str, parts: list):
    """Assign exact anatomical body weights [N, 15] via rigid-motion cluster discovery."""
    v_all = np.concatenate([m["verts"] for m in parts], axis=1)
    part_ids = np.concatenate([np.full(m["vcount"], i) for i, m in enumerate(parts)])
    N = v_all.shape[1]
    v0 = v_all[0]

    sample_frames = sorted(
        set(list(range(0, v_all.shape[0], 8)) + [0, 50, 100, 150, 200, 231, 233, 235, 252, 255, 269, 274, 297, 300, 340, 376, 379])
    )
    vs = v_all[sample_frames]
    d_min = np.full((N, N), np.inf)
    d_max = np.zeros((N, N))
    for f in range(len(sample_frames)):
        diff = vs[f, :, None, :] - vs[f, None, :, :]
        dist = np.sqrt(np.sum(diff * diff, axis=-1))
        d_min = np.minimum(d_min, dist)
        d_max = np.maximum(d_max, dist)
    d_range = d_max - d_min
    np.fill_diagonal(d_range, 0.0)
    Z = linkage(squareform(d_range, checks=False), method="complete")
    thresh = 1.5 if variant_key == "vip_stock" else 1.2
    lbls = fcluster(Z, t=thresh, criterion="distance")

    # Identify centerline Y from head vertices (z > max_z - 10)
    head_mask = v0[:, 2] > (v0[:, 2].max() - 10.0)
    center_y = float(v0[head_mask, 1].mean())
    center_x = float(v0[head_mask, 0].mean())

    # Classify each cluster anatomically by rest position & part membership
    # Part order is ('body'=0, 'legs'=1, 'head'=2)
    weights = np.zeros((N, 15), dtype=np.float64)
    hard_body = np.full(N, -1, dtype=np.int32)

    for c in np.unique(lbls):
        idxs = np.where(lbls == c)[0]
        pts = v0[idxs]
        avg = pts.mean(axis=0)
        zmin, zmax, zavg = float(pts[:, 2].min()), float(pts[:, 2].max()), float(avg[2])
        dy = float(avg[1]) - center_y
        dx = float(avg[0]) - center_x
        p_set = set(int(x) for x in part_ids[idxs])

        # Hypov8 radio backpack: legs.mdx (part_id == 1) sits entirely above z=20 behind the chest
        if variant_key == "vip_gman" and p_set == {1}:
            weights[idxs, 1] = 1.0
            hard_body[idxs] = 1
            continue

        # Head cluster (high Z, central Y)
        if zmin > 38.0 and abs(dy) < 4.0:
            weights[idxs, 2] = 1.0
            hard_body[idxs] = 2
            continue

        # Neck / upper chest / collar (contains head.mdx neck ring + upper torso)
        if zavg > 33.0 and abs(dy) < 5.0:
            for vi in idxs:
                if part_ids[vi] == 2:
                    # 6 neck seam vertices in head.mdx: smooth blend to avoid collar gap
                    weights[vi, 1] = 2.0 / 3.0
                    weights[vi, 2] = 1.0 / 3.0
                    hard_body[vi] = 1
                else:
                    weights[vi, 1] = 1.0
                    hard_body[vi] = 1
            continue

        # Clavicles (high Z, |dy| around 7..9, close to shoulders)
        if zavg > 30.5 and abs(dy) < 8.7:
            weights[idxs, 1] = 1.0
            hard_body[idxs] = 1
            continue

        # Feet (very low Z < -19)
        if zavg < -19.0:
            b = 11 if dy > 0 else 14
            weights[idxs, b] = 1.0
            hard_body[idxs] = b
            continue

        # Shins (low Z in [-19, -4])
        if zavg < -4.0:
            b = 10 if dy > 0 else 13
            weights[idxs, b] = 1.0
            hard_body[idxs] = b
            continue

        # Thighs vs Pelvis (zavg in [-4, 12], |dy| < 9)
        if zavg < 12.2 and abs(dy) < 9.0:
            if zmin < 2.0:
                b = 9 if dy > 0 else 12
                weights[idxs, b] = 1.0
                hard_body[idxs] = b
            else:
                weights[idxs, 0] = 1.0
                hard_body[idxs] = 0
            continue

        # Lower/mid/upper spine torso (central Y, zavg in [12, 33])
        if abs(dy) < 5.0 and zavg >= 12.2:
            if zavg < 22.0:
                weights[idxs, 0] = 0.35
                weights[idxs, 1] = 0.65
                hard_body[idxs] = 1
            else:
                weights[idxs, 1] = 1.0
                hard_body[idxs] = 1
            continue

        # Arms & hands (|dy| >= 5.0, zavg >= 8.0)
        is_left = dy > 0
        if is_left:
            # Left arm hangs down: upper arm zavg > 22, forearm zavg in [14.5, 22], hand zavg < 14.5
            if zavg > 22.0:
                b = 3
            elif zavg >= 14.5:
                b = 4
            else:
                b = 5
        else:
            # Right arm is bent forward holding weapon:
            # upper arm is back (dx < -1.5, zavg > 22.8), forearm is mid (dx in [-1.5, 6.5]), hand is forward (dx > 6.5)
            # On Stock VIP center_x=-6.5: upper arm x~-13.5..-9.9 (dx<-2.5), forearm x~-1.5 (dx~+5), hand x~+3.9 (dx~+10.4)
            # On Hypov8 VIP center_x=+3.7: upper arm x~-3.0 (dx~-6.7), forearm x~+7.8 (dx~+4.1), hand x~+12.1..14.0 (dx~+8.4..+10.3)
            if dx < -1.5:
                b = 6
            elif dx < 6.5:
                b = 7
            else:
                b = 8
        weights[idxs, b] = 1.0
        hard_body[idxs] = b

    if np.any(hard_body < 0):
        raise RuntimeError(f"{variant_key}: unassigned vertices: {np.where(hard_body < 0)[0].tolist()}")
    for b in range(15):
        if int((hard_body == b).sum()) < 3:
            raise RuntimeError(f"{variant_key}: body {BODY_NAMES[b]} has too few vertices ({int((hard_body == b).sum())})")

    return weights, hard_body, v_all, part_ids


def _estimate_vip_rig(variant_key: str, parts: list, weights: np.ndarray, hard_body: np.ndarray, v_all: np.ndarray,
                      base_fit: dict, passive_cfg: dict):
    """Solve exact anatomical joint anchors and capsule dimensions from the 386-frame motion."""
    v0 = v_all[0]
    sample_frames = sorted(
        set(list(range(0, v_all.shape[0], 4)) + [0, 50, 100, 150, 200, 231, 233, 235, 252, 255, 269, 274, 297, 300, 340, 376, 379])
    )
    # Fit rigid transform (R, t) for each body on each sample frame using its core vertices
    R_all = np.zeros((len(sample_frames), 15, 3, 3))
    t_all = np.zeros((len(sample_frames), 15, 3))
    body_pts0 = []
    for b in range(15):
        idxs = np.where(hard_body == b)[0]
        # For chest, exclude backpack (legs.mdx) when estimating rigid motion so spine/shoulders stay ultra-tight
        if b == 1 and variant_key == "vip_gman":
            body_end = parts[0]["vcount"]
            core = idxs[(idxs < body_end) & (v0[idxs, 2] > 26.0)]
            if len(core) >= 8:
                idxs = core
        body_pts0.append(v0[idxs])
        for fi, f in enumerate(sample_frames):
            R, t = _kabsch(v0[idxs], v_all[f, idxs])
            R_all[fi, b] = R
            t_all[fi, b] = t

    # Prior anchors from vertex bounds at frame 0 (anatomical fallbacks for regularization)
    name_to_idx = {n: i for i, n in enumerate(BODY_NAMES)}
    priors = {}
    for b in range(1, 15):
        p = name_to_idx[PARENTS[b]]
        bp, bc = body_pts0[p], body_pts0[b]
        # Closest point pair midpoint between parent and child vertices at frame 0
        diff = bp[:, None, :] - bc[None, :, :]
        d2 = np.sum(diff * diff, axis=-1)
        pi_min, ci_min = np.unravel_index(np.argmin(d2), d2.shape)
        priors[b] = 0.5 * (bp[pi_min] + bc[ci_min])

    # Override pelvis->chest prior slightly above pelvis top, and hip priors at top of thigh
    priors[1] = np.array([body_pts0[0][:, 0].mean(), body_pts0[0][:, 1].mean(), body_pts0[0][:, 2].max() + 2.0])
    priors[2] = np.array([body_pts0[2][:, 0].mean(), body_pts0[2][:, 1].mean(), body_pts0[2][:, 2].min() - 0.5])
    for b in (9, 12):
        priors[b] = np.array([body_pts0[b][:, 0].mean(), body_pts0[b][:, 1].mean(), body_pts0[0][:, 2].min() - 1.0])

    # Solve regularized linear least-squares hinge anchor: (R_p - R_c) a = t_c - t_p
    anchors = {}
    anchor_diag = {}
    for b in range(1, 15):
        p = name_to_idx[PARENTS[b]]
        A_rows = []
        y_rows = []
        for fi in range(len(sample_frames)):
            A_rows.append(R_all[fi, p] - R_all[fi, b])
            y_rows.append(t_all[fi, b] - t_all[fi, p])
        A = np.vstack(A_rows)
        y = np.concatenate(y_rows)
        reg = 0.5 * math.sqrt(len(sample_frames))
        A_reg = np.vstack([A, reg * np.eye(3)])
        y_reg = np.concatenate([y, reg * priors[b]])
        a_sol, *_ = np.linalg.lstsq(A_reg, y_reg, rcond=None)
        # Keep anchor within 8u of anatomical prior so ill-conditioned 1-DOF hinges (like elbow/knee along hinge axis) stay centered on the limb!
        delta = a_sol - priors[b]
        if np.linalg.norm(delta) > 6.0:
            a_sol = priors[b] + delta * (6.0 / np.linalg.norm(delta))
        res = np.linalg.norm((A @ a_sol - y).reshape(-1, 3), axis=1)
        anchors[b] = a_sol
        anchor_diag[BODY_NAMES[b]] = {
            "anchor": [round(float(x), 3) for x in a_sol],
            "closure_rms": round(float(np.sqrt(np.mean(res ** 2))), 3),
        }

    # Build closed-chain heads and tails for all 15 bodies
    pelvis_head = np.array([
        0.5 * (anchors[9][0] + anchors[12][0]),
        0.5 * (anchors[9][1] + anchors[12][1]),
        min(anchors[9][2], anchors[12][2]) - 1.0,
    ])
    pelvis_tail = anchors[1].copy()
    if pelvis_tail[2] - pelvis_head[2] < 4.5:
        pelvis_head[2] = pelvis_tail[2] - 5.5

    heads = [None] * 15
    tails = [None] * 15
    heads[0] = pelvis_head
    tails[0] = pelvis_tail

    heads[1] = anchors[1]
    tails[1] = anchors[2]

    heads[2] = anchors[2]
    tails[2] = np.array([body_pts0[2][:, 0].mean(), body_pts0[2][:, 1].mean(), body_pts0[2][:, 2].max() - 1.0])

    # Arms
    heads[3], tails[3] = anchors[3], anchors[4]
    heads[4], tails[4] = anchors[4], anchors[5]
    heads[5] = anchors[5]
    d5 = body_pts0[5].mean(axis=0) - anchors[5]
    d5_len = max(float(np.linalg.norm(d5)), 1.0)
    tails[5] = anchors[5] + d5 / d5_len * max(5.0, float(np.max(np.linalg.norm(body_pts0[5] - anchors[5], axis=1))) * 0.85)

    heads[6], tails[6] = anchors[6], anchors[7]
    heads[7], tails[7] = anchors[7], anchors[8]
    heads[8] = anchors[8]
    d8 = body_pts0[8].mean(axis=0) - anchors[8]
    d8_len = max(float(np.linalg.norm(d8)), 1.0)
    tails[8] = anchors[8] + d8 / d8_len * max(5.0, float(np.max(np.linalg.norm(body_pts0[8] - anchors[8], axis=1))) * 0.85)

    # Legs
    heads[9], tails[9] = anchors[9], anchors[10]
    heads[10], tails[10] = anchors[10], anchors[11]
    heads[11] = anchors[11]
    f11 = body_pts0[11]
    tails[11] = np.array([f11[:, 0].max() - 1.0, f11[:, 1].mean(), f11[:, 2].min() + 1.5])

    heads[12], tails[12] = anchors[12], anchors[13]
    heads[13], tails[13] = anchors[13], anchors[14]
    heads[14] = anchors[14]
    f14 = body_pts0[14]
    tails[14] = np.array([f14[:, 0].max() - 1.0, f14[:, 1].mean(), f14[:, 2].min() + 1.5])

    # Compute realistic capsule radii from perpendicular vertex distance to each bone segment
    bodies_list = []
    for i in range(15):
        h_pt = np.asarray(heads[i], dtype=np.float64)
        t_pt = np.asarray(tails[i], dtype=np.float64)
        seg = t_pt - h_pt
        seg_len = float(np.linalg.norm(seg))
        if seg_len < 2.0:
            raise RuntimeError(f"{variant_key}: degenerate bone {BODY_NAMES[i]} length {seg_len:.2f}")
        axis = seg / seg_len
        pts = body_pts0[i]
        proj = np.clip((pts - h_pt) @ axis, 0.0, seg_len)
        closest = h_pt + proj[:, None] * axis
        perp = np.linalg.norm(pts - closest, axis=1)
        r_est = float(np.quantile(perp, 0.80))
        r_lo, r_hi = RADIUS_BOUNDS[i]
        rad = max(r_lo, min(r_hi, r_est))
        entry = {
            "name": BODY_NAMES[i],
            "parent": PARENTS[i],
            "head": h_pt.tolist(),
            "tail": t_pt.tolist(),
            "radius": float(rad),
            "mass_kg": float(MASSES_KG[i]),
            "fit_min_weight": 0.7,
        }
        if PROFILES[i] is not None:
            entry["profile"] = PROFILES[i]
            entry["tension"] = float(TENSIONS[i])
            entry["primary_axis"] = list(PRIMARY_AXES[i])
        bodies_list.append(entry)

    rig = {
        "schema": 1,
        "name": f"crash_{variant_key}",
        "stock_scale_metres_per_unit": 0.0254,
        "rest_frame": 0,
        "parts": {p: {"asset": f"players/male_vip/{p}.mdx"} for p in PART_ORDER},
        "drive_defaults": copy.deepcopy(base_fit["rig"]["drive_defaults"]),
        "joint_profiles": copy.deepcopy(base_fit["rig"]["joint_profiles"]),
        "bodies": bodies_list,
    }
    return rig, anchor_diag


def _fit_one_vip(args):
    variant_key, pak_path_str, ragdoll_root_str, out_dir_str, force = args
    ragdoll_root = Path(ragdoll_root_str)
    pak_path = Path(pak_path_str)
    out_dir = Path(out_dir_str)
    sys.path.insert(0, str(ragdoll_root / "tools"))

    from ragdoll_calibrate_pose import ArticulatedFit
    from ragdoll_fit import basis, quaternion
    from ragdoll_humanoid_atlas import rigid_seed, score

    base_fit = json.loads((ragdoll_root / "analysis/ragdoll/runt-death1-fit-02.json").read_bytes())
    passive_cfg = json.loads((ragdoll_root / "src/ragdoll/rigs/thug-passive.json").read_bytes())
    settings = copy.deepcopy(base_fit["calibration"]["settings"])
    settings["maximum_evaluations"] = 150

    parts = []
    raws = []
    for p in PART_ORDER:
        rel = f"players/male_vip/{p}.mdx"
        raw = _read_pak_member(pak_path, rel)
        raws.append(raw)
        parts.append(_parse_mdx_any(raw, rel))

    weights, hard_body, v_all, part_ids = _segment_vip_vertices(variant_key, parts)
    rig, anchor_diag = _estimate_vip_rig(variant_key, parts, weights, hard_body, v_all, base_fit, passive_cfg)
    rest = v_all[0]
    frame_count = v_all.shape[0]
    input_digest = _sha256_bytes(b"".join(raws) + json.dumps(rig, sort_keys=True).encode("ascii"))

    cache_path = out_dir / f"{variant_key}-poses.jsonl"
    meta_path = out_dir / f"{variant_key}-poses.meta.json"
    if not force and cache_path.is_file() and meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if meta.get("input_sha256") == input_digest and meta.get("frames") == frame_count:
            rows = [json.loads(line) for line in cache_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            if len(rows) == frame_count and not any(not r["diagnostics"]["solver_converged"] for r in rows):
                return variant_key, rig, parts, weights, hard_body, rows, meta

    solver = ArticulatedFit(rig, rest, weights, settings)
    death_indices = []
    for _, _, first, last in CLIPS:
        death_indices.extend(range(first, last + 1))
    death_set = set(death_indices)
    order = death_indices + [i for i in range(frame_count) if i not in death_set]

    # Precompute rest pose bodies
    rest_bodies = []
    for i, b in enumerate(rig["bodies"]):
        c = 0.5 * (np.asarray(b["head"]) + np.asarray(b["tail"]))
        q = quaternion(basis(np.asarray(b["tail"]) - np.asarray(b["head"]))).tolist()
        rest_bodies.append({"position": c.tolist(), "quaternion": q, "relative_joint_target": None if i == 0 else [1.0, 0.0, 0.0, 0.0]})

    # Use hard-body weights for rigid_seed so every body has exact core vertices
    seed_weights = np.zeros_like(weights)
    for vi, b in enumerate(hard_body):
        seed_weights[vi, b] = 1.0

    started = time.monotonic()
    by_frame = {}
    prev_bodies = None
    for idx in order:
        posed = v_all[idx]
        seeds = []
        try:
            seeds.append(rigid_seed(rig, rest, posed, seed_weights))
        except ValueError:
            pass
        if prev_bodies is not None and (idx - 1) in by_frame:
            seeds.append(by_frame[idx - 1]["bodies"])
        if not seeds:
            seeds.append(rest_bodies)
        seed = min(seeds, key=lambda b: score(solver, posed, b))
        bodies, diagnostics = solver.fit(posed, seed)
        if not diagnostics["solver_converged"]:
            bodies, diagnostics = solver.fit(posed, bodies)
        if not diagnostics["solver_converged"]:
            # Try fresh rigid seed with more evaluations
            solver2 = ArticulatedFit(rig, rest, weights, dict(settings, maximum_evaluations=300))
            bodies, diagnostics = solver2.fit(posed, bodies)
        by_frame[idx] = {"frame": idx, "bodies": bodies, "diagnostics": diagnostics}
        prev_bodies = bodies

    rows = [by_frame[i] for i in range(frame_count)]
    unconverged = [r["frame"] for r in rows if not r["diagnostics"]["solver_converged"]]
    if unconverged:
        raise RuntimeError(f"{variant_key}: optimizer failed to converge on frames {unconverged}")

    mean_rms = float(np.mean([r["diagnostics"]["skin_rms_units"] for r in rows]))
    max_rms = float(max(r["diagnostics"]["skin_rms_units"] for r in rows))
    death_rms = {
        cname: round(float(np.sqrt(np.mean([rows[f]["diagnostics"]["skin_rms_units"] ** 2 for f in range(lo, hi + 1)]))), 3)
        for cname, _, lo, hi in CLIPS
    }
    death_max = {
        cname: round(float(max(rows[f]["diagnostics"]["skin_max_units"] for f in range(lo, hi + 1))), 3)
        for cname, _, lo, hi in CLIPS
    }

    tmp_cache = cache_path.with_suffix(".jsonl.tmp")
    with tmp_cache.open("w", encoding="utf-8", newline="\n") as f:
        for r in rows:
            f.write(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n")
    tmp_cache.replace(cache_path)

    meta = {
        "variant": variant_key,
        "pak": str(pak_path),
        "input_sha256": input_digest,
        "frames": frame_count,
        "vertices": int(v_all.shape[1]),
        "is_hd": bool(parts[0]["is_hd"]),
        "mean_skin_rms_units": round(mean_rms, 4),
        "maximum_skin_rms_units": round(max_rms, 4),
        "death_clip_rms_units": death_rms,
        "death_clip_max_vert_units": death_max,
        "anchor_diagnostics": anchor_diag,
        "elapsed_seconds": round(time.monotonic() - started, 2),
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    return variant_key, rig, parts, weights, hard_body, rows, meta


def _numbers(values):
    return "{" + ",".join(format(float(v), ".17g") for v in values) + "}"


def _normal_groups(parts):
    points = np.concatenate([m["verts"][0] for m in parts], axis=0)
    normals = np.concatenate([m["normals"][0] for m in parts], axis=0)
    groups = list(range(len(points)))

    def root(i):
        while groups[i] != i:
            groups[i] = groups[groups[i]]
            i = groups[i]
        return i

    for i, pt in enumerate(points):
        neighbors = (normals[:i] == normals[i]) & (np.linalg.norm(points[:i] - pt, axis=1) < 0.12)
        for other in np.flatnonzero(neighbors):
            groups[root(i)] = root(int(other))
    return [root(i) for i in range(len(points))]


def _emit_physics_rig_c(name: str, rig: dict, passive_cfg: dict, ragdoll_root: Path):
    sys.path.insert(0, str(ragdoll_root / "tools"))
    from ragdoll_fit import basis, quaternion

    scale = rig["stock_scale_metres_per_unit"]
    bodies = rig["bodies"]
    centers = [(np.asarray(b["head"]) + np.asarray(b["tail"])) * 0.5 for b in bodies]
    frames = [basis(np.asarray(b["tail"]) - np.asarray(b["head"])) for b in bodies]
    names = {b["name"]: i for i, b in enumerate(bodies)}
    defaults = rig["drive_defaults"]

    out = [f"static const rd_physics_rig {name}_rig={{15,{{"]
    for i, b in enumerate(bodies):
        parent = names[b["parent"]] if b["parent"] else -1
        anchor = np.asarray(b["head"])
        child_anchor = frames[i].T @ (anchor - centers[i]) * scale
        parent_anchor = frames[parent].T @ (anchor - centers[parent]) * scale if parent >= 0 else np.zeros(3)
        joint_frame = basis(b["primary_axis"])[:, [2, 0, 1]] if parent >= 0 else np.eye(3)
        pq = quaternion(frames[parent].T @ joint_frame) if parent >= 0 else np.array([1.0, 0.0, 0.0, 0.0])
        cq = quaternion(frames[i].T @ joint_frame) if parent >= 0 else np.array([1.0, 0.0, 0.0, 0.0])
        if parent >= 0:
            p = rig["joint_profiles"][b["profile"]]
            stop = passive_cfg["profiles"][b["profile"]]
            joint = "{" + ",".join([
                _numbers(p["stiffness"]),
                _numbers(p["damping"]),
                _numbers(p["motor_effort"]),
                *[format(math.radians(v), ".17g") for v in p["twist_degrees"]],
                *[format(math.radians(v), ".17g") for v in p["swing_y_degrees"]],
                *[format(math.radians(v), ".17g") for v in p["swing_z_degrees"]],
                format(stop["limit_stiffness"], ".17g"),
                "0",
                format(p["total_effort"], ".17g"),
                format(b["tension"], ".17g"),
                format(defaults["animation_influence"], ".17g"),
                format(defaults["relax_start_seconds"], ".17g"),
                format(defaults["relax_end_seconds"], ".17g"),
                format(defaults["relaxed_tension"], ".17g"),
            ]) + "}"
            damp_ratio = stop["damping_ratio"]
        else:
            joint = "{{0,0,0},{0,0,0},{0,0,0},0,0,0,0,0,0,0,0,0,0,0,0,0,0}"
            damp_ratio = 0.7
        radius = b["radius"] * scale
        shaft = max(0.0, float(np.linalg.norm(np.asarray(b["tail"]) - np.asarray(b["head"]))) - 2.0 * b["radius"]) * scale
        out.append("{" + ",".join([
            str(parent),
            format(b["mass_kg"], ".17g"),
            format(radius, ".17g"),
            format(shaft, ".17g"),
            _numbers(parent_anchor),
            _numbers(child_anchor),
            _numbers(pq),
            _numbers(cq),
            joint,
            format(damp_ratio, ".17g"),
        ]) + "},")
    out.append("}};")
    return out


def emit_vip_c_source(ragdoll_root: Path, out_dir: Path, fitted_list):
    passive_cfg = json.loads((ragdoll_root / "src/ragdoll/rigs/thug-passive.json").read_bytes())
    lines = [
        "/* Generated Crash VIP ragdoll rigs and pose banks (stock VIP + Hypov8/G-Man VIP). */",
        '#include "rd_runtime.h"',
        '#include "rd_variant_assets.h"',
        "#include <stddef.h>",
    ]

    for variant_key, rig, parts, weights, hard_body, rows, _meta in fitted_list:
        lines.extend(_emit_physics_rig_c(variant_key, rig, passive_cfg, ragdoll_root))

        total_verts = sum(m["vcount"] for m in parts)
        faces = []
        face_parts = []
        face_objects = []
        vertex_objects = []
        offset = 0
        part_rows = []
        for p_name, m in zip(PART_ORDER, parts):
            slot = PART_SLOTS[p_name]
            faces.extend([[v + offset for v in tri] for tri in m["tris"]])
            face_parts.extend([slot] * len(m["tris"]))
            face_objects.extend(m["face_objs"])
            vertex_objects.extend(m["v_objs"])
            part_rows.append((m["name"], slot, offset, m))
            offset += m["vcount"]

        groups = _normal_groups(parts)

        lines.append(f"static const rd_skin_pose {variant_key}_poses[{len(rows)}][15]={{")
        for r in rows:
            lines.append("{" + ",".join("{" + _numbers(p["position"]) + "," + _numbers(p["quaternion"]) + "}" for p in r["bodies"]) + "},")
        lines.append("};")

        inits = []
        for cname, cid, first, last in CLIPS:
            clip_rows = rows[first : last + 1]
            lines.append(f"static const double {variant_key}_{cname}_targets[{len(clip_rows)}][15][4]={{")
            for row in clip_rows:
                targets = [_numbers(pose["relative_joint_target"] or [1.0, 0.0, 0.0, 0.0]) for pose in row["bodies"]]
                lines.append("{" + ",".join(targets) + "},")
            lines.append("};")
            inits.append(f"{{{cid},{first},{last},{{{len(clip_rows)},15,.1,&{variant_key}_{cname}_targets[0][0][0]}},NULL,0,NULL}}")

        lines.append(f"static const rd_runtime_clip {variant_key}_clips[{len(CLIPS)}]={{" + ",".join(inits) + "};")
        lines.append(f"static const double {variant_key}_weights[{total_verts}][15]={{")
        for wrow in weights:
            lines.append(_numbers(wrow) + ",")
        lines.append("};")
        lines.append(f"static const uint32_t {variant_key}_faces[{len(faces)}][3]={{")
        for tri in faces:
            lines.append("{" + ",".join(map(str, tri)) + "},")
        lines.append("};")
        lines.append(f"static const uint32_t {variant_key}_normal_groups[{total_verts}]={{" + ",".join(map(str, groups)) + "};")
        lines.append(f"static const uint32_t {variant_key}_vertex_objects[{total_verts}]={{" + ",".join(map(str, vertex_objects)) + "};")
        lines.append(f"static const uint32_t {variant_key}_face_parts[{len(face_parts)}]={{" + ",".join(map(str, face_parts)) + "};")
        lines.append(f"static const uint32_t {variant_key}_face_objects[{len(face_objects)}]={{" + ",".join(map(str, face_objects)) + "};")

        # Subobject-0-only models: single head region (satisfies valid_asset), exact per-body slot mapping.
        # On Hypov8/G-Man VIP, hands (bodies 5 & 8) live inside slot 0 (head.mdx), signaling rd_mp_tracker
        # not to hide head.mdx on client-side headshots (which would make his hands vanish).
        lines.append(f"static const rd_runtime_region {variant_key}_regions[1]={{{{0,1,UINT32_C(1)<<2}}}};")
        if variant_key == "vip_gman":
            dmg_slots = (2, 2, 0, 2, 2, 0, 2, 2, 0, 2, 2, 2, 2, 2, 2)
        else:
            dmg_slots = (1, 2, 0, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1)
        lines.append(
            f"static const rd_runtime_damage_region {variant_key}_damage_regions[15]={{"
            + ",".join(f"{{{s},0}}" for s in dmg_slots)
            + "};"
        )

        lines.append(f"static const rd_runtime_asset {variant_key}_asset_data={{")
        lines.append(
            f"{format(rig['stock_scale_metres_per_unit'], '.17g')},{total_verts},15,{len(rows)},{len(faces)},"
            f"&{variant_key}_rig,&{variant_key}_poses[0][0],&{variant_key}_weights[0][0],"
            f"&{variant_key}_faces[0][0],{variant_key}_normal_groups,{{"
        )
        for pname, slot, voff, m in part_rows:
            lines.append(
                "{" + ",".join([
                    json.dumps(pname),
                    str(slot),
                    str(voff),
                    str(m["vcount"]),
                    str(m["bytes"]),
                    str(m["fsize"]),
                    str(m["fofs"]),
                    str(m["cofs"]),
                    str(m["cwords"]),
                    str(m["mofs"]),
                    f"UINT64_C({m['immutable_hash']})",
                ]) + "},"
            )
        lines.append(
            f"}},{len(CLIPS)},{variant_key}_clips,1,{variant_key}_regions,"
            f"{variant_key}_vertex_objects,{variant_key}_face_parts,{variant_key}_face_objects,"
            f"NULL,0,{variant_key}_damage_regions}};"
        )
        lines.append(f"const rd_runtime_asset *rd_{variant_key}_runtime_asset(void){{return &{variant_key}_asset_data;}}")

    out_c = out_dir / "vip_runtime_data.c"
    tmp_c = out_c.with_suffix(".c.tmp")
    tmp_c.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    tmp_c.replace(out_c)
    return out_c


def render_qa_images(qa_dir: Path, ragdoll_root: Path, fitted_list):
    from PIL import Image, ImageDraw

    sys.path.insert(0, str(ragdoll_root / "tools"))
    from ragdoll_fit import basis
    from ragdoll_preview import rotation

    qa_dir.mkdir(parents=True, exist_ok=True)
    palette = [
        (255, 220, 80), (100, 170, 255), (255, 90, 90),
        (120, 255, 140), (60, 210, 190), (200, 255, 110),
        (255, 160, 80), (255, 110, 190), (255, 210, 180),
        (150, 130, 255), (190, 100, 255), (235, 160, 255),
        (90, 210, 255), (80, 140, 220), (170, 230, 255),
    ]

    for variant_key, rig, parts, weights, hard_body, rows, _meta in fitted_list:
        v_all = np.concatenate([m["verts"] for m in parts], axis=1)
        rest = v_all[0]
        centers = np.array([(np.asarray(b["head"]) + np.asarray(b["tail"])) * 0.5 for b in rig["bodies"]])
        bases = np.array([basis(np.asarray(b["tail"]) - np.asarray(b["head"])) for b in rig["bodies"]])
        local = rest[:, None, :] - centers

        tris = []
        voff = 0
        for m in parts:
            for a, b, c in m["tris"]:
                tris.append((a + voff, b + voff, c + voff))
            voff += m["vcount"]

        def skin_frame(fidx):
            bodies = rows[fidx]["bodies"]
            rots = np.array([rotation(b["quaternion"]) for b in bodies]) @ bases.transpose(0, 2, 1)
            pos = np.array([b["position"] for b in bodies])
            moved = np.einsum("bij,nbj->nbi", rots, local) + pos
            return np.einsum("nb,nbi->ni", weights, moved), pos

        # Render 6 frames: rest(0), death1 mid, death2 mid, death3 mid, death4 mid, crouch mid
        test_frames = [0, 233, 252, 269, 297, 378] if variant_key == "vip_gman" else [0, 231, 233, 235, 375, 377]
        cw, ch = 220, 240
        img = Image.new("RGB", (cw * len(test_frames), ch * 2 + 24), (18, 18, 22))
        dr = ImageDraw.Draw(img)
        dr.text((8, 4), f"{variant_key}: TOP=bone-colored skinned fit + joints (YELLOW) | BOTTOM=overlay (GREEN=original, RED=skinned)", fill=(240, 230, 150))

        for ci, fidx in enumerate(test_frames):
            orig = v_all[fidx]
            skin, jpos = skin_frame(fidx)
            rms = float(np.sqrt(np.mean(np.sum((skin - orig) ** 2, axis=1))))
            cx, cz = float(orig[:, 0].mean()), float(orig[:, 2].mean())
            yaw = math.radians(25.0 if fidx != 0 else 70.0)
            ca, sa = math.cos(yaw), math.sin(yaw)
            sc = 2.4 if fidx == 0 else 2.1

            def proj(pt, ox, oy):
                u = (pt[0] - cx) * ca + pt[1] * sa
                return (ox + cw * 0.5 + u * sc, oy + ch * 0.52 - (pt[2] - cz) * sc)

            # Top row: skinned colored by bone + skeleton sticks
            ox, oy = ci * cw, 24
            dr.rectangle([ox, oy, ox + cw - 1, oy + ch - 1], outline=(55, 55, 65))
            for a, b, c in tris:
                col = palette[int(hard_body[a])]
                pts = [proj(skin[a], ox, oy), proj(skin[b], ox, oy), proj(skin[c], ox, oy)]
                dr.line([pts[0], pts[1], pts[2], pts[0]], fill=col, width=1)
            for bi in range(1, 15):
                pidx = BODY_NAMES.index(PARENTS[bi])
                p0 = proj(jpos[pidx], ox, oy)
                p1 = proj(jpos[bi], ox, oy)
                dr.line([p0, p1], fill=(255, 255, 0), width=2)
            dr.text((ox + 5, oy + 4), f"f={fidx} rms={rms:.2f}u", fill=(255, 255, 255))

            # Bottom row: overlay original (green) vs skinned (red)
            oy2 = 24 + ch
            dr.rectangle([ox, oy2, ox + cw - 1, oy2 + ch - 1], outline=(55, 55, 65))
            for a, b, c in tris:
                p_o = [proj(orig[a], ox, oy2), proj(orig[b], ox, oy2), proj(orig[c], ox, oy2)]
                dr.line([p_o[0], p_o[1], p_o[2], p_o[0]], fill=(60, 210, 90), width=1)
            for a, b, c in tris:
                p_s = [proj(skin[a], ox, oy2), proj(skin[b], ox, oy2), proj(skin[c], ox, oy2)]
                dr.line([p_s[0], p_s[1], p_s[2], p_s[0]], fill=(255, 75, 75), width=1)

        out_png = qa_dir / f"{variant_key}_fit_qa.png"
        img.save(out_png)
        print("Saved QA image:", out_png)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ragdoll-root", type=Path, default=DEFAULT_RAGDOLL_ROOT)
    p.add_argument("--stock-pak", type=Path, default=DEFAULT_STOCK_VIP_PAK)
    p.add_argument("--gman-pak", type=Path, default=DEFAULT_GMAN_VIP_PAK)
    p.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parents[1] / "build-opt/ragdoll-data")
    p.add_argument("--qa-dir", type=Path, default=None)
    p.add_argument("--force", action="store_true")
    args = p.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    jobs = [
        ("vip_stock", str(args.stock_pak.resolve()), str(args.ragdoll_root.resolve()), str(args.out_dir.resolve()), args.force),
        ("vip_gman", str(args.gman_pak.resolve()), str(args.ragdoll_root.resolve()), str(args.out_dir.resolve()), args.force),
    ]
    with ProcessPoolExecutor(max_workers=2) as pool:
        fitted = list(pool.map(_fit_one_vip, jobs))
    out_c = emit_vip_c_source(args.ragdoll_root.resolve(), args.out_dir.resolve(), fitted)
    if args.qa_dir is not None:
        render_qa_images(args.qa_dir, args.ragdoll_root.resolve(), fitted)
    summary = {k: meta for k, _rig, _parts, _w, _hb, _rows, meta in fitted}
    summary["output_c"] = str(out_c)
    summary["output_bytes"] = out_c.stat().st_size
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
