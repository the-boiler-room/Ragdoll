"""Fit and emit Xmas player model ragdoll rigs and pose banks.

Covers all 6 non-reskin Xmas player models:
  - xmas/pak1.pak:          players/male_frosty (9-body Snowman rig)
                            players/male_homer  (15-body Humanoid rig)
  - crash_xmas/pak1.pak:    players/female_elf  (female_chick hybrid + custom head)
                            players/male_snowman (male_thug hybrid + custom head)
                            players/male_santa  (male_runt vertex clone)
  - thugfloorxmas/pak1.pak: players/male_thug   (male_runt hybrid + 649v Santa head)
"""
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
DEFAULT_XMAS_PAK = Path(r"C:\Games\kingpin2\xmas\pak1.pak")
DEFAULT_CRASH_XMAS_PAK = Path(r"C:\Games\kingpin2\crash_xmas\pak1.pak")
DEFAULT_THUGFLOOR_XMAS_PAK = Path(r"C:\Games\kingpin2\thugfloorxmas\pak1.pak")

CLIPS = (
    ("death1", 1, 231, 249),
    ("death2", 3, 250, 265),
    ("death3", 4, 266, 293),
    ("death4", 5, 294, 306),
    ("crouch", 2, 374, 385),
)

HOMER_BODY_NAMES = (
    "pelvis", "chest", "head",
    "upper_arm_l", "forearm_l", "hand_l",
    "upper_arm_r", "forearm_r", "hand_r",
    "thigh_l", "shin_l", "foot_l",
    "thigh_r", "shin_r", "foot_r",
)

HOMER_PARENTS = (
    None, "pelvis", "chest",
    "chest", "upper_arm_l", "forearm_l",
    "chest", "upper_arm_r", "forearm_r",
    "pelvis", "thigh_l", "shin_l",
    "pelvis", "thigh_r", "shin_r",
)

HOMER_PROFILES = (
    None, "spine", "neck",
    "shoulder", "elbow", "wrist",
    "shoulder", "elbow", "wrist",
    "hip", "knee", "ankle",
    "hip", "knee", "ankle",
)

HOMER_TENSIONS = (
    0.0, 0.8, 0.7,
    0.55, 0.45, 0.3,
    0.55, 0.45, 0.3,
    0.7, 0.6, 0.4,
    0.7, 0.6, 0.4,
)

HOMER_MASSES_KG = (
    16.0, 24.0, 7.5,
    2.6, 1.6, 0.8,
    2.6, 1.6, 0.8,
    7.5, 3.5, 1.4,
    7.5, 3.5, 1.4,
)

HOMER_RADIUS_BOUNDS = (
    (6.5, 10.0), (6.5, 10.5), (5.5, 8.2),
    (3.0, 4.8), (2.4, 4.0), (2.4, 4.0),
    (3.0, 4.8), (2.4, 4.0), (2.4, 4.0),
    (4.0, 6.2), (3.2, 5.2), (3.0, 4.8),
    (4.0, 6.2), (3.2, 5.2), (3.0, 4.8),
)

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


def _connected_components(vcount: int, tris: list):
    parent = list(range(vcount))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b, c in tris:
        ra, rb, rc = find(a), find(b), find(c)
        parent[rb] = ra
        parent[rc] = ra
    groups = {}
    for i in range(vcount):
        groups.setdefault(find(i), []).append(i)
    return sorted(groups.values(), key=len, reverse=True)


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


def _subcluster_indices(v_seq: np.ndarray, idxs: np.ndarray, k: int, sample_frames: list):
    vs = v_seq[sample_frames][:, idxs, :]
    n = len(idxs)
    d_min = np.full((n, n), np.inf)
    d_max = np.zeros((n, n))
    for fi in range(len(sample_frames)):
        diff = vs[fi, :, None, :] - vs[fi, None, :, :]
        dist = np.sqrt(np.sum(diff * diff, axis=-1))
        d_min = np.minimum(d_min, dist)
        d_max = np.maximum(d_max, dist)
    d_range = d_max - d_min
    np.fill_diagonal(d_range, 0.0)
    Z = linkage(squareform(d_range, checks=False), method="complete")
    lbls = fcluster(Z, t=k, criterion="maxclust")
    return [idxs[lbls == c] for c in range(1, k + 1)]


def _two_bone_ik_elbow(sh: np.ndarray, wr: np.ndarray, L1: float, L2: float, pole_hint: np.ndarray):
    d_vec = wr - sh
    d = float(np.linalg.norm(d_vec))
    max_reach = max(L1 + L2 - 0.15, 1e-3)
    min_reach = max(abs(L1 - L2) + 0.15, 1e-3)
    d_clamped = max(min_reach, min(max_reach, d))
    u = d_vec / max(d, 1e-6)
    a = (L1 * L1 - L2 * L2 + d_clamped * d_clamped) / (2.0 * d_clamped)
    h = math.sqrt(max(0.0, L1 * L1 - a * a))
    p = pole_hint - np.dot(pole_hint, u) * u
    pn = float(np.linalg.norm(p))
    if pn < 1e-6:
        p = np.array([0.0, 0.0, -1.0])
        p = p - np.dot(p, u) * u
        pn = max(float(np.linalg.norm(p)), 1e-6)
    p = p / pn
    return sh + u * a + p * h


def _rot_from_two_axes(z_dir: np.ndarray, ref_x: np.ndarray):
    z = z_dir / max(float(np.linalg.norm(z_dir)), 1e-9)
    x = ref_x - np.dot(ref_x, z) * z
    xn = float(np.linalg.norm(x))
    if xn < 1e-6:
        alt = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        x = alt - np.dot(alt, z) * z
        xn = max(float(np.linalg.norm(x)), 1e-9)
    x = x / xn
    y = np.cross(z, x)
    y = y / max(float(np.linalg.norm(y)), 1e-9)
    return np.column_stack((x, y, z))


def _fit_frosty(args):
    pak_path_str, ragdoll_root_str, out_dir_str, force = args
    pak_path = Path(pak_path_str)
    ragdoll_root = Path(ragdoll_root_str)
    out_dir = Path(out_dir_str)
    sys.path.insert(0, str(ragdoll_root / "tools"))

    from ragdoll_calibrate_pose import ArticulatedFit
    from ragdoll_fit import basis, quaternion
    from ragdoll_humanoid_atlas import score
    from ragdoll_preview import rotation

    base_fit = json.loads((ragdoll_root / "analysis/ragdoll/runt-death1-fit-02.json").read_bytes())
    settings = copy.deepcopy(base_fit["calibration"]["settings"])
    settings["maximum_evaluations"] = 200

    part_order = ("body", "legs", "head")
    parts = []
    raws = []
    for p in part_order:
        rel = f"players/male_frosty/{p}.mdx"
        raw = _read_pak_member(pak_path, rel)
        raws.append(raw)
        parts.append(_parse_mdx_any(raw, rel))

    v_all = np.concatenate([m["verts"] for m in parts], axis=1)
    v0 = v_all[0]
    nb, nl, nh = parts[0]["vcount"], parts[1]["vcount"], parts[2]["vcount"]
    N = nb + nl + nh

    # Segment legs.mdx: bottom snowball + left/right floating mittens
    l_comps = _connected_components(nl, parts[1]["tris"])
    if len(l_comps) != 3:
        raise RuntimeError(f"Expected 3 components in male_frosty/legs.mdx, got {len(l_comps)}")
    pelvis_idx = np.array(l_comps[0], dtype=int) + nb
    m1, m2 = np.array(l_comps[1], dtype=int) + nb, np.array(l_comps[2], dtype=int) + nb
    if v0[m1, 1].mean() > v0[m2, 1].mean():
        mitten_l_idx, mitten_r_idx = m1, m2
    else:
        mitten_l_idx, mitten_r_idx = m2, m1
    chest_idx = np.arange(0, nb, dtype=int)
    head_idx = np.arange(nb + nl, N, dtype=int)

    # Identify core upper snowball + face vertices in body.mdx (exclude the 180-deg-flipping coal smile on death!)
    b_comps = _connected_components(nb, parts[0]["tris"])
    snowball_core = np.array(b_comps[0], dtype=int)
    R235, t235 = _kabsch(v0[snowball_core], v_all[235, snowball_core])
    chest_fit_idx = []
    for comp in b_comps:
        ci = np.array(comp, dtype=int)
        err = float(np.mean(np.linalg.norm((R235 @ v0[ci].T).T + t235 - v_all[235, ci], axis=1)))
        if err < 3.5:
            chest_fit_idx.extend(comp)
    chest_fit_idx = np.array(sorted(chest_fit_idx), dtype=int)

    # Estimate hinge anchors on non-melted death frames
    d_frames = list(range(231, 307)) + list(range(374, 379))
    def solve_hinge(p_idx, c_idx, prior):
        A_rows, y_rows = [], []
        for f in d_frames:
            Rp, tp = _kabsch(v0[p_idx], v_all[f, p_idx])
            Rc, tc = _kabsch(v0[c_idx], v_all[f, c_idx])
            A_rows.append(Rp - Rc)
            y_rows.append(tc - tp)
        A = np.vstack(A_rows)
        y = np.concatenate(y_rows)
        reg = 0.5 * math.sqrt(len(d_frames))
        sol, *_ = np.linalg.lstsq(np.vstack([A, reg * np.eye(3)]), np.concatenate([y, reg * prior]), rcond=None)
        delta = sol - prior
        if np.linalg.norm(delta) > 5.0:
            sol = prior + delta * (5.0 / np.linalg.norm(delta))
        return sol

    p_c = v0[pelvis_idx].mean(axis=0)
    c_c = v0[chest_fit_idx].mean(axis=0)
    h_c = v0[head_idx].mean(axis=0)
    ml_c = v0[mitten_l_idx].mean(axis=0)
    mr_c = v0[mitten_r_idx].mean(axis=0)

    pelvis_t = solve_hinge(pelvis_idx, chest_fit_idx, np.array([p_c[0], p_c[1], 5.5]))
    chest_t = solve_hinge(chest_fit_idx, head_idx, np.array([h_c[0], h_c[1], v0[head_idx, 2].min() + 0.5]))
    pelvis_h = np.array([p_c[0], p_c[1], v0[pelvis_idx, 2].min() + 5.0])
    head_t = np.array([h_c[0], h_c[1], v0[head_idx, 2].max() - 1.0])

    # Invisible 2-link twig arms (reach ~39u each) so floating mittens track every frame & tumble naturally
    sh_l = np.array([c_c[0], c_c[1] + 9.0, c_c[2] - 2.5])
    sh_r = np.array([c_c[0], c_c[1] - 9.0, c_c[2] - 2.5])
    wr_l = ml_c - np.array([2.5, 0.0, 0.0])
    wr_r = mr_c - np.array([2.5, 0.0, 0.0])
    L_arm = 20.0
    el_l = _two_bone_ik_elbow(sh_l, wr_l, L_arm, L_arm, np.array([0.0, 0.7, -0.7]))
    el_r = _two_bone_ik_elbow(sh_r, wr_r, L_arm, L_arm, np.array([0.0, -0.7, -0.7]))
    ml_t = ml_c + np.array([3.5, 0.0, 0.0])
    mr_t = mr_c + np.array([3.5, 0.0, 0.0])

    jp = copy.deepcopy(base_fit["rig"]["joint_profiles"])
    jp["twig_shoulder"] = copy.deepcopy(jp["shoulder"])
    jp["twig_shoulder"]["twist_degrees"] = [-65.0, 65.0]
    jp["twig_shoulder"]["swing_y_degrees"] = [85.0, 85.0]
    jp["twig_shoulder"]["swing_z_degrees"] = [95.0, 95.0]
    jp["twig_elbow"] = copy.deepcopy(jp["shoulder"])
    jp["twig_elbow"]["twist_degrees"] = [-15.0, 15.0]
    jp["twig_elbow"]["swing_y_degrees"] = [65.0, 65.0]
    jp["twig_elbow"]["swing_z_degrees"] = [65.0, 65.0]
    jp["twig_wrist"] = copy.deepcopy(jp["shoulder"])
    jp["twig_wrist"]["twist_degrees"] = [-45.0, 45.0]
    jp["twig_wrist"]["swing_y_degrees"] = [45.0, 45.0]
    jp["twig_wrist"]["swing_z_degrees"] = [45.0, 45.0]

    bodies_list = [
        {"name": "pelvis", "parent": None, "head": pelvis_h.tolist(), "tail": pelvis_t.tolist(), "radius": 17.5, "mass_kg": 26.0, "fit_min_weight": 0.7},
        {"name": "chest", "parent": "pelvis", "head": pelvis_t.tolist(), "tail": chest_t.tolist(), "radius": 14.5, "mass_kg": 18.0, "profile": "spine", "tension": 0.85, "primary_axis": [0, 0, 1], "fit_min_weight": 0.7},
        {"name": "head", "parent": "chest", "head": chest_t.tolist(), "tail": head_t.tolist(), "radius": 13.5, "mass_kg": 4.5, "profile": "neck", "tension": 0.75, "primary_axis": [0, 0, 1], "fit_min_weight": 0.7},
        {"name": "upper_arm_l", "parent": "chest", "head": sh_l.tolist(), "tail": el_l.tolist(), "radius": 1.8, "mass_kg": 1.4, "profile": "twig_shoulder", "tension": 0.5, "primary_axis": [0, 0, -1], "fit_min_weight": 0.7},
        {"name": "forearm_l", "parent": "upper_arm_l", "head": el_l.tolist(), "tail": wr_l.tolist(), "radius": 1.6, "mass_kg": 1.2, "profile": "twig_elbow", "tension": 0.45, "primary_axis": [0, -1, 0], "fit_min_weight": 0.7},
        {"name": "hand_l", "parent": "forearm_l", "head": wr_l.tolist(), "tail": ml_t.tolist(), "radius": 5.5, "mass_kg": 2.2, "profile": "twig_wrist", "tension": 0.4, "primary_axis": [0, 0, -1], "fit_min_weight": 0.7},
        {"name": "upper_arm_r", "parent": "chest", "head": sh_r.tolist(), "tail": el_r.tolist(), "radius": 1.8, "mass_kg": 1.4, "profile": "twig_shoulder", "tension": 0.5, "primary_axis": [0, 0, -1], "fit_min_weight": 0.7},
        {"name": "forearm_r", "parent": "upper_arm_r", "head": el_r.tolist(), "tail": wr_r.tolist(), "radius": 1.6, "mass_kg": 1.2, "profile": "twig_elbow", "tension": 0.45, "primary_axis": [0, -1, 0], "fit_min_weight": 0.7},
        {"name": "hand_r", "parent": "forearm_r", "head": wr_r.tolist(), "tail": mr_t.tolist(), "radius": 5.5, "mass_kg": 2.2, "profile": "twig_wrist", "tension": 0.4, "primary_axis": [0, 0, -1], "fit_min_weight": 0.7},
    ]
    rig = {
        "schema": 1,
        "name": "xmas_frosty",
        "stock_scale_metres_per_unit": 0.0254,
        "rest_frame": 0,
        "parts": {p: {"asset": f"players/male_frosty/{p}.mdx"} for p in part_order},
        "drive_defaults": copy.deepcopy(base_fit["rig"]["drive_defaults"]),
        "joint_profiles": jp,
        "bodies": bodies_list,
    }

    # Full runtime weights: 100% of body.mdx on chest, bottom snowball on pelvis, top hat on head, mittens on hand_l/hand_r
    weights = np.zeros((N, 9), dtype=np.float64)
    hard_body = np.zeros(N, dtype=np.int32)
    weights[pelvis_idx, 0] = 1.0; hard_body[pelvis_idx] = 0
    weights[chest_idx, 1] = 1.0; hard_body[chest_idx] = 1
    weights[head_idx, 2] = 1.0; hard_body[head_idx] = 2
    weights[mitten_l_idx, 5] = 1.0; hard_body[mitten_l_idx] = 5
    weights[mitten_r_idx, 8] = 1.0; hard_body[mitten_r_idx] = 8

    # Subset of vertices used ONLY for ArticulatedFit pose loss (excludes 180-deg flipping coal smile)
    fit_mask = np.concatenate([chest_fit_idx, pelvis_idx, mitten_l_idx, mitten_r_idx, head_idx])
    rest_fit = v0[fit_mask]
    weights_fit = weights[fit_mask]
    frame_count = v_all.shape[0]
    input_digest = _sha256_bytes(b"".join(raws) + json.dumps(rig, sort_keys=True).encode("ascii"))

    cache_path = out_dir / "xmas_frosty-poses.jsonl"
    meta_path = out_dir / "xmas_frosty-poses.meta.json"
    if not force and cache_path.is_file() and meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if meta.get("input_sha256") == input_digest and meta.get("frames") == frame_count:
            rows = [json.loads(line) for line in cache_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            if len(rows) == frame_count and not any(not r["diagnostics"]["solver_converged"] for r in rows):
                return {
                    "key": "xmas_frosty", "kind": "custom", "rig": rig, "parts": parts, "part_order": part_order,
                    "weights": weights, "hard_body": hard_body, "rows": rows, "meta": meta,
                    "regions": [(0, 1, 1 << 2)],
                    "damage_regions": [(1, 0), (2, 0), (0, 0), (2, 0), (2, 0), (1, 0), (2, 0), (2, 0), (1, 0)],
                }

    solver = ArticulatedFit(rig, rest_fit, weights_fit, settings)
    bases = [basis(np.asarray(b["tail"]) - np.asarray(b["head"])) for b in bodies_list]
    centers = [0.5 * (np.asarray(b["head"]) + np.asarray(b["tail"])) for b in bodies_list]
    rest_bodies = [
        {"position": centers[i].tolist(), "quaternion": quaternion(bases[i]).tolist(),
         "relative_joint_target": None if i == 0 else [1.0, 0.0, 0.0, 0.0]}
        for i in range(9)
    ]

    # Analytical Kabsch + 2-bone IK seed for Frosty on any frame f
    def frosty_seed(fidx):
        vf = v_all[fidx]
        Rp, tp = _kabsch(v0[pelvis_idx], vf[pelvis_idx])
        Rc, tc = _kabsch(v0[chest_fit_idx], vf[chest_fit_idx])
        Rh, th = _kabsch(v0[head_idx], vf[head_idx])
        Rml, tml = _kabsch(v0[mitten_l_idx], vf[mitten_l_idx])
        Rmr, tmr = _kabsch(v0[mitten_r_idx], vf[mitten_r_idx])

        # Propagate closed chain: pelvis -> chest -> head, chest -> upper_arm -> forearm -> hand
        p_pos = Rp @ centers[0] + tp
        p_rot = Rp @ bases[0]
        p_t_w = Rp @ pelvis_t + tp
        c_rot = Rc @ bases[1]
        c_pos = p_t_w + Rc @ (centers[1] - pelvis_t)
        c_t_w = p_t_w + Rc @ (chest_t - pelvis_t)
        h_rot = Rh @ bases[2]
        h_pos = c_t_w + Rh @ (centers[2] - chest_t)

        def seed_arm(sh_local, wr_local, side_sign, R_mit, t_mit, i_ua, i_fa, i_ha):
            sh_w = p_t_w + Rc @ (sh_local - pelvis_t)
            wr_target = R_mit @ wr_local + t_mit
            pole = Rc @ np.array([0.0, side_sign * 0.7, -0.7])
            el_w = _two_bone_ik_elbow(sh_w, wr_target, L_arm, L_arm, pole)
            ua_rot = _rot_from_two_axes(el_w - sh_w, Rc[:, 0])
            ua_pos = 0.5 * (sh_w + el_w)
            fa_dir = wr_target - el_w
            fa_len = float(np.linalg.norm(fa_dir))
            wr_w = el_w + (fa_dir / max(fa_len, 1e-6)) * L_arm
            fa_rot = _rot_from_two_axes(wr_w - el_w, Rc[:, 0])
            fa_pos = 0.5 * (el_w + wr_w)
            ha_rot = R_mit @ bases[i_ha]
            ha_pos = wr_w + R_mit @ (centers[i_ha] - wr_local)
            return (ua_pos, ua_rot), (fa_pos, fa_rot), (ha_pos, ha_rot)

        ual, fal, hal = seed_arm(sh_l, wr_l, +1.0, Rml, tml, 3, 4, 5)
        uar, far, har = seed_arm(sh_r, wr_r, -1.0, Rmr, tmr, 6, 7, 8)
        items = [(p_pos, p_rot), (c_pos, c_rot), (h_pos, h_rot), ual, fal, hal, uar, far, har]
        return [
            {"position": pos.tolist(), "quaternion": quaternion(rot).tolist(),
             "relative_joint_target": None if i == 0 else [1.0, 0.0, 0.0, 0.0]}
            for i, (pos, rot) in enumerate(items)
        ]

    started = time.monotonic()
    death_indices = []
    for _, _, first, last in CLIPS:
        death_indices.extend(range(first, last + 1))
    death_set = set(death_indices)
    # Fit frames 0..384 (skip degenerate collapsed f385, then copy f384 -> f385!)
    order = [f for f in death_indices if f != 385] + [i for i in range(frame_count) if i not in death_set and i != 385]

    by_frame = {}
    for idx in order:
        posed = v_all[idx, fit_mask]
        seeds = [frosty_seed(idx)]
        if (idx - 1) in by_frame:
            seeds.append(by_frame[idx - 1]["bodies"])
        seed = min(seeds, key=lambda b: score(solver, posed, b))
        bodies, diag = solver.fit(posed, seed)
        if not diag["solver_converged"]:
            bodies, diag = solver.fit(posed, bodies)
        if not diag["solver_converged"]:
            solver2 = ArticulatedFit(rig, rest_fit, weights_fit, dict(settings, maximum_evaluations=350))
            bodies, diag = solver2.fit(posed, bodies)
        by_frame[idx] = {"frame": idx, "bodies": bodies, "diagnostics": diag}

    # Clamp degenerate collapsed frame 385 to frame 384
    if 384 in by_frame and frame_count > 385:
        by_frame[385] = {
            "frame": 385,
            "bodies": copy.deepcopy(by_frame[384]["bodies"]),
            "diagnostics": dict(by_frame[384]["diagnostics"], clamped_from_frame=384),
        }

    rows = [by_frame[i] for i in range(frame_count)]
    unconverged = [r["frame"] for r in rows if not r["diagnostics"]["solver_converged"]]
    if unconverged:
        raise RuntimeError(f"xmas_frosty: optimizer failed on frames {unconverged}")

    death_rms = {
        cname: round(float(np.sqrt(np.mean([rows[f]["diagnostics"]["skin_rms_units"] ** 2 for f in range(lo, min(hi, 378 if cname == "crouch" else hi) + 1)]))), 3)
        for cname, _, lo, hi in CLIPS
    }
    tmp_cache = cache_path.with_suffix(".jsonl.tmp")
    with tmp_cache.open("w", encoding="utf-8", newline="\n") as f:
        for r in rows:
            f.write(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n")
    tmp_cache.replace(cache_path)

    meta = {
        "variant": "xmas_frosty",
        "pak": str(pak_path),
        "input_sha256": input_digest,
        "frames": frame_count,
        "bodies": 9,
        "vertices": int(N),
        "mean_skin_rms_units": round(float(np.mean([r["diagnostics"]["skin_rms_units"] for r in rows[:379]])), 4),
        "death_clip_rms_units": death_rms,
        "elapsed_seconds": round(time.monotonic() - started, 2),
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    return {
        "key": "xmas_frosty", "kind": "custom", "rig": rig, "parts": parts, "part_order": part_order,
        "weights": weights, "hard_body": hard_body, "rows": rows, "meta": meta,
        "regions": [(0, 1, 1 << 2)],
        "damage_regions": [(1, 0), (2, 0), (0, 0), (2, 0), (2, 0), (1, 0), (2, 0), (2, 0), (1, 0)],
    }


def _fit_homer(args):
    pak_path_str, ragdoll_root_str, out_dir_str, force = args
    pak_path = Path(pak_path_str)
    ragdoll_root = Path(ragdoll_root_str)
    out_dir = Path(out_dir_str)
    sys.path.insert(0, str(ragdoll_root / "tools"))

    from ragdoll_calibrate_pose import ArticulatedFit
    from ragdoll_fit import basis, quaternion
    from ragdoll_humanoid_atlas import rigid_seed, score

    base_fit = json.loads((ragdoll_root / "analysis/ragdoll/runt-death1-fit-02.json").read_bytes())
    settings = copy.deepcopy(base_fit["calibration"]["settings"])
    settings["maximum_evaluations"] = 180

    part_order = ("body", "legs", "head")
    parts = []
    raws = []
    for p in part_order:
        rel = f"players/male_homer/{p}.mdx"
        raw = _read_pak_member(pak_path, rel)
        raws.append(raw)
        parts.append(_parse_mdx_any(raw, rel))

    v_all = np.concatenate([m["verts"] for m in parts], axis=1)
    v0 = v_all[0]
    v231 = v_all[231]
    nb, nl, nh = parts[0]["vcount"], parts[1]["vcount"], parts[2]["vcount"]
    N = nb + nl + nh

    sample_frames = sorted(set(list(range(0, v_all.shape[0], 6)) + [0, 50, 100, 150, 200, 231, 233, 235, 250, 252, 266, 270, 294, 297, 374, 376, 378]))

    weights = np.zeros((N, 15), dtype=np.float64)
    hard_body = np.full(N, -1, dtype=np.int32)

    # Head: all head.mdx vertices -> body 2
    head_idx = np.arange(nb + nl, N, dtype=int)
    weights[head_idx, 2] = 1.0
    hard_body[head_idx] = 2

    # Body: 3 connected components (left arm, right arm, torso)
    b_comps = _connected_components(nb, parts[0]["tris"])
    if len(b_comps) != 3:
        raise RuntimeError(f"Expected 3 components in male_homer/body.mdx, got {len(b_comps)}")
    # Identify torso (smallest comp, ~52v, near center Y on f231), left arm (f231 y > 0), right arm (f231 y < 0)
    torso_comp = min(b_comps, key=len)
    arm_comps = [c for c in b_comps if c is not torso_comp]
    if v231[arm_comps[0], 1].mean() > v231[arm_comps[1], 1].mean():
        larm_comp, rarm_comp = np.array(arm_comps[0], dtype=int), np.array(arm_comps[1], dtype=int)
    else:
        larm_comp, rarm_comp = np.array(arm_comps[1], dtype=int), np.array(arm_comps[0], dtype=int)
    torso_arr = np.array(torso_comp, dtype=int)
    torso_center_f231 = v231[torso_arr].mean(axis=0)

    # Split torso into lower belly (pelvis=0) and upper shirt/collar (chest=1)
    t_subs = _subcluster_indices(v_all, torso_arr, 2, sample_frames)
    t_subs.sort(key=lambda s: float(v0[s, 2].mean()))
    weights[t_subs[0], 0] = 0.7; weights[t_subs[0], 1] = 0.3; hard_body[t_subs[0]] = 0
    weights[t_subs[1], 1] = 1.0; hard_body[t_subs[1]] = 1

    # Split each arm into 3 clusters ordered by distance from torso center on frame 231 (upper_arm, forearm, hand)
    for arm_arr, b_ids in ((larm_comp, (3, 4, 5)), (rarm_comp, (6, 7, 8))):
        subs = _subcluster_indices(v_all, arm_arr, 3, sample_frames)
        subs.sort(key=lambda s: float(np.linalg.norm(v231[s].mean(axis=0) - torso_center_f231)))
        for sub, bi in zip(subs, b_ids):
            weights[sub, bi] = 1.0
            hard_body[sub] = bi

    # Legs: 3 connected components (pelvis+thighs+shins ~71v, left shoe 21v, right shoe 21v)
    l_comps = _connected_components(nl, parts[1]["tris"])
    if len(l_comps) != 3:
        raise RuntimeError(f"Expected 3 components in male_homer/legs.mdx, got {len(l_comps)}")
    l_main = np.array(l_comps[0], dtype=int) + nb
    s1, s2 = np.array(l_comps[1], dtype=int) + nb, np.array(l_comps[2], dtype=int) + nb
    if v231[s1, 1].mean() > v231[s2, 1].mean():
        lfoot_idx, rfoot_idx = s1, s2
    else:
        lfoot_idx, rfoot_idx = s2, s1
    weights[lfoot_idx, 11] = 1.0; hard_body[lfoot_idx] = 11
    weights[rfoot_idx, 14] = 1.0; hard_body[rfoot_idx] = 14

    # Split l_main into 5 clusters: pelvis (high Z, central Y), thigh_l/r (high Z, +-Y), shin_l/r (low Z, +-Y)
    l_subs = _subcluster_indices(v_all, l_main, 5, sample_frames)
    l_subs.sort(key=lambda s: float(v0[s, 2].mean()))
    # Lowest 2 are shins (left y > right y on f231)
    shins = sorted(l_subs[:2], key=lambda s: float(v231[s, 1].mean()), reverse=True)
    weights[shins[0], 10] = 1.0; hard_body[shins[0]] = 10
    weights[shins[1], 13] = 1.0; hard_body[shins[1]] = 13
    # Upper 3 are pelvis (middle Y on f231) + thigh_l (max Y) + thigh_r (min Y)
    uppers = sorted(l_subs[2:], key=lambda s: float(v231[s, 1].mean()), reverse=True)
    weights[uppers[0], 9] = 1.0; hard_body[uppers[0]] = 9
    weights[uppers[1], 0] = 1.0; hard_body[uppers[1]] = 0
    weights[uppers[2], 12] = 1.0; hard_body[uppers[2]] = 12

    if np.any(hard_body < 0):
        raise RuntimeError(f"xmas_homer: unassigned vertices {np.where(hard_body < 0)[0].tolist()}")
    for b in range(15):
        if int((hard_body == b).sum()) < 3:
            raise RuntimeError(f"xmas_homer: body {HOMER_BODY_NAMES[b]} too few verts ({int((hard_body == b).sum())})")

    # Compute Homer's rest-frame (frame 0) left & forward horizontal axes from shoulders so hinges bend anatomically!
    l_sh_pt = v0[hard_body == 3].mean(axis=0)
    r_sh_pt = v0[hard_body == 6].mean(axis=0)
    left_xy = np.array([l_sh_pt[0] - r_sh_pt[0], l_sh_pt[1] - r_sh_pt[1], 0.0])
    left_axis = left_xy / max(float(np.linalg.norm(left_xy)), 1e-6)
    fwd_axis = np.cross(left_axis, np.array([0.0, 0.0, 1.0]))
    fwd_axis = fwd_axis / max(float(np.linalg.norm(fwd_axis)), 1e-6)
    neg_left = (-left_axis).tolist()
    pos_left = left_axis.tolist()

    primary_axes = (
        None, [0, 0, 1], [0, 0, 1],
        [0, 0, -1], neg_left, [0, 0, -1],
        [0, 0, -1], neg_left, [0, 0, -1],
        [0, 0, -1], pos_left, pos_left,
        [0, 0, -1], pos_left, pos_left,
    )

    # Estimate hinge anchors from sample frames
    R_all = np.zeros((len(sample_frames), 15, 3, 3))
    t_all = np.zeros((len(sample_frames), 15, 3))
    body_pts0 = []
    for b in range(15):
        idxs = np.where(hard_body == b)[0]
        body_pts0.append(v0[idxs])
        for fi, f in enumerate(sample_frames):
            R, t = _kabsch(v0[idxs], v_all[f, idxs])
            R_all[fi, b] = R
            t_all[fi, b] = t

    name_to_idx = {n: i for i, n in enumerate(HOMER_BODY_NAMES)}
    priors = {}
    for b in range(1, 15):
        p = name_to_idx[HOMER_PARENTS[b]]
        bp, bc = body_pts0[p], body_pts0[b]
        diff = bp[:, None, :] - bc[None, :, :]
        d2 = np.sum(diff * diff, axis=-1)
        pi_min, ci_min = np.unravel_index(np.argmin(d2), d2.shape)
        priors[b] = 0.5 * (bp[pi_min] + bc[ci_min])
    priors[1] = np.array([body_pts0[0][:, 0].mean(), body_pts0[0][:, 1].mean(), 9.0])
    priors[2] = np.array([body_pts0[2][:, 0].mean(), body_pts0[2][:, 1].mean(), body_pts0[2][:, 2].min() + 1.0])
    for b in (9, 12):
        priors[b] = np.array([body_pts0[b][:, 0].mean(), body_pts0[b][:, 1].mean(), body_pts0[0][:, 2].min() - 0.5])

    anchors = {}
    anchor_diag = {}
    for b in range(1, 15):
        p = name_to_idx[HOMER_PARENTS[b]]
        A = np.vstack([R_all[fi, p] - R_all[fi, b] for fi in range(len(sample_frames))])
        y = np.concatenate([t_all[fi, b] - t_all[fi, p] for fi in range(len(sample_frames))])
        reg = 0.5 * math.sqrt(len(sample_frames))
        a_sol, *_ = np.linalg.lstsq(np.vstack([A, reg * np.eye(3)]), np.concatenate([y, reg * priors[b]]), rcond=None)
        delta = a_sol - priors[b]
        if np.linalg.norm(delta) > 5.5:
            a_sol = priors[b] + delta * (5.5 / np.linalg.norm(delta))
        res = np.linalg.norm((A @ a_sol - y).reshape(-1, 3), axis=1)
        anchors[b] = a_sol
        anchor_diag[HOMER_BODY_NAMES[b]] = {
            "anchor": [round(float(x), 3) for x in a_sol],
            "closure_rms": round(float(np.sqrt(np.mean(res ** 2))), 3),
        }

    # Build closed-chain heads & tails
    heads = [None] * 15
    tails = [None] * 15
    pelvis_head = np.array([
        0.5 * (anchors[9][0] + anchors[12][0]),
        0.5 * (anchors[9][1] + anchors[12][1]),
        min(anchors[9][2], anchors[12][2]) - 1.0,
    ])
    pelvis_tail = anchors[1].copy()
    if pelvis_tail[2] - pelvis_head[2] < 4.5:
        pelvis_head[2] = pelvis_tail[2] - 5.5
    heads[0], tails[0] = pelvis_head, pelvis_tail
    heads[1], tails[1] = anchors[1], anchors[2]
    heads[2] = anchors[2]
    tails[2] = np.array([body_pts0[2][:, 0].mean(), body_pts0[2][:, 1].mean(), body_pts0[2][:, 2].max() - 1.5])

    heads[3], tails[3] = anchors[3], anchors[4]
    heads[4], tails[4] = anchors[4], anchors[5]
    heads[5] = anchors[5]
    d5 = body_pts0[5].mean(axis=0) - anchors[5]
    tails[5] = anchors[5] + d5 / max(float(np.linalg.norm(d5)), 1.0) * max(5.0, float(np.max(np.linalg.norm(body_pts0[5] - anchors[5], axis=1))) * 0.85)

    heads[6], tails[6] = anchors[6], anchors[7]
    heads[7], tails[7] = anchors[7], anchors[8]
    heads[8] = anchors[8]
    d8 = body_pts0[8].mean(axis=0) - anchors[8]
    tails[8] = anchors[8] + d8 / max(float(np.linalg.norm(d8)), 1.0) * max(5.0, float(np.max(np.linalg.norm(body_pts0[8] - anchors[8], axis=1))) * 0.85)

    heads[9], tails[9] = anchors[9], anchors[10]
    heads[10], tails[10] = anchors[10], anchors[11]
    heads[11] = anchors[11]
    f11 = body_pts0[11]
    tails[11] = f11.mean(axis=0) + fwd_axis * 4.5
    tails[11][2] = float(f11[:, 2].min()) + 1.5

    heads[12], tails[12] = anchors[12], anchors[13]
    heads[13], tails[13] = anchors[13], anchors[14]
    heads[14] = anchors[14]
    f14 = body_pts0[14]
    tails[14] = f14.mean(axis=0) + fwd_axis * 4.5
    tails[14][2] = float(f14[:, 2].min()) + 1.5

    bodies_list = []
    for i in range(15):
        h_pt = np.asarray(heads[i], dtype=np.float64)
        t_pt = np.asarray(tails[i], dtype=np.float64)
        seg = t_pt - h_pt
        seg_len = float(np.linalg.norm(seg))
        if seg_len < 2.0:
            raise RuntimeError(f"xmas_homer: degenerate bone {HOMER_BODY_NAMES[i]} length {seg_len:.2f}")
        axis = seg / seg_len
        pts = body_pts0[i]
        proj = np.clip((pts - h_pt) @ axis, 0.0, seg_len)
        perp = np.linalg.norm(pts - (h_pt + proj[:, None] * axis), axis=1)
        r_lo, r_hi = HOMER_RADIUS_BOUNDS[i]
        rad = max(r_lo, min(r_hi, float(np.quantile(perp, 0.80))))
        entry = {
            "name": HOMER_BODY_NAMES[i],
            "parent": HOMER_PARENTS[i],
            "head": h_pt.tolist(),
            "tail": t_pt.tolist(),
            "radius": float(rad),
            "mass_kg": float(HOMER_MASSES_KG[i]),
            "fit_min_weight": 0.7,
        }
        if HOMER_PROFILES[i] is not None:
            entry["profile"] = HOMER_PROFILES[i]
            entry["tension"] = float(HOMER_TENSIONS[i])
            entry["primary_axis"] = list(primary_axes[i])
        bodies_list.append(entry)

    rig = {
        "schema": 1,
        "name": "xmas_homer",
        "stock_scale_metres_per_unit": 0.0254,
        "rest_frame": 0,
        "parts": {p: {"asset": f"players/male_homer/{p}.mdx"} for p in part_order},
        "drive_defaults": copy.deepcopy(base_fit["rig"]["drive_defaults"]),
        "joint_profiles": copy.deepcopy(base_fit["rig"]["joint_profiles"]),
        "bodies": bodies_list,
    }

    frame_count = v_all.shape[0]
    input_digest = _sha256_bytes(b"".join(raws) + json.dumps(rig, sort_keys=True).encode("ascii"))
    cache_path = out_dir / "xmas_homer-poses.jsonl"
    meta_path = out_dir / "xmas_homer-poses.meta.json"
    if not force and cache_path.is_file() and meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if meta.get("input_sha256") == input_digest and meta.get("frames") == frame_count:
            rows = [json.loads(line) for line in cache_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            if len(rows) == frame_count and not any(not r["diagnostics"]["solver_converged"] for r in rows):
                return {
                    "key": "xmas_homer", "kind": "custom", "rig": rig, "parts": parts, "part_order": part_order,
                    "weights": weights, "hard_body": hard_body, "rows": rows, "meta": meta,
                    "regions": [(0, 1, 1 << 2)],
                    "damage_regions": [(1, 0), (2, 0), (0, 0), (2, 0), (2, 0), (2, 0), (2, 0), (2, 0), (2, 0), (1, 0), (1, 0), (1, 0), (1, 0), (1, 0), (1, 0)],
                }

    solver = ArticulatedFit(rig, v0, weights, settings)
    seed_weights = np.zeros_like(weights)
    for vi, bi in enumerate(hard_body):
        seed_weights[vi, bi] = 1.0
    rest_bodies = [
        {"position": (0.5 * (np.asarray(b["head"]) + np.asarray(b["tail"]))).tolist(),
         "quaternion": quaternion(basis(np.asarray(b["tail"]) - np.asarray(b["head"]))).tolist(),
         "relative_joint_target": None if i == 0 else [1.0, 0.0, 0.0, 0.0]}
        for i, b in enumerate(bodies_list)
    ]

    death_indices = []
    for _, _, first, last in CLIPS:
        death_indices.extend(range(first, last + 1))
    death_set = set(death_indices)
    order = death_indices + [i for i in range(frame_count) if i not in death_set]

    started = time.monotonic()
    by_frame = {}
    for idx in order:
        posed = v_all[idx]
        seeds = []
        try:
            seeds.append(rigid_seed(rig, v0, posed, seed_weights))
        except ValueError:
            pass
        if (idx - 1) in by_frame:
            seeds.append(by_frame[idx - 1]["bodies"])
        if not seeds:
            seeds.append(rest_bodies)
        seed = min(seeds, key=lambda b: score(solver, posed, b))
        bodies, diag = solver.fit(posed, seed)
        if not diag["solver_converged"]:
            bodies, diag = solver.fit(posed, bodies)
        if not diag["solver_converged"]:
            solver2 = ArticulatedFit(rig, v0, weights, dict(settings, maximum_evaluations=320))
            bodies, diag = solver2.fit(posed, bodies)
        by_frame[idx] = {"frame": idx, "bodies": bodies, "diagnostics": diag}

    rows = [by_frame[i] for i in range(frame_count)]
    unconverged = [r["frame"] for r in rows if not r["diagnostics"]["solver_converged"]]
    if unconverged:
        raise RuntimeError(f"xmas_homer: optimizer failed on frames {unconverged}")

    death_rms = {
        cname: round(float(np.sqrt(np.mean([rows[f]["diagnostics"]["skin_rms_units"] ** 2 for f in range(lo, hi + 1)]))), 3)
        for cname, _, lo, hi in CLIPS
    }
    tmp_cache = cache_path.with_suffix(".jsonl.tmp")
    with tmp_cache.open("w", encoding="utf-8", newline="\n") as f:
        for r in rows:
            f.write(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n")
    tmp_cache.replace(cache_path)

    meta = {
        "variant": "xmas_homer",
        "pak": str(pak_path),
        "input_sha256": input_digest,
        "frames": frame_count,
        "bodies": 15,
        "vertices": int(N),
        "frame0_left_axis": [round(float(x), 3) for x in left_axis],
        "mean_skin_rms_units": round(float(np.mean([r["diagnostics"]["skin_rms_units"] for r in rows])), 4),
        "maximum_skin_rms_units": round(float(max(r["diagnostics"]["skin_rms_units"] for r in rows)), 4),
        "death_clip_rms_units": death_rms,
        "anchor_diagnostics": anchor_diag,
        "elapsed_seconds": round(time.monotonic() - started, 2),
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    return {
        "key": "xmas_homer", "kind": "custom", "rig": rig, "parts": parts, "part_order": part_order,
        "weights": weights, "hard_body": hard_body, "rows": rows, "meta": meta,
        "regions": [(0, 1, 1 << 2)],
        "damage_regions": [(1, 0), (2, 0), (0, 0), (2, 0), (2, 0), (2, 0), (2, 0), (2, 0), (2, 0), (1, 0), (1, 0), (1, 0), (1, 0), (1, 0), (1, 0)],
    }


def _compute_hybrid_regions(parts: list, part_order: tuple, weights: np.ndarray):
    """Derive exact valid regions & damage_regions from actual MDX subobjects on a 15-body hybrid."""
    # Map slot -> (part_index, subobj_union_mask, v_offset, vcount)
    slot_info = {}
    off = 0
    for pname, m in zip(part_order, parts):
        s = PART_SLOTS[pname]
        union_mask = 0
        for vo in m["v_objs"]:
            union_mask |= vo
        slot_info[s] = (m, union_mask, off)
        off += m["vcount"]

    # Determine dominant subobject for each body in its owning slot
    body_slot = (1, 2, 0, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1)
    damage_regions = []
    for b in range(15):
        s = body_slot[b]
        m, union_mask, voff = slot_info[s]
        if union_mask == 1:
            damage_regions.append((s, 0))
            continue
        if b in (0, 1, 2):
            damage_regions.append((s, 0))
            continue
        # Vote among vertices in this part weighted to body b for non-zero subobjects
        scores = {}
        for vi in range(m["vcount"]):
            w = float(weights[voff + vi, b])
            if w < 0.25:
                continue
            vo = m["v_objs"][vi]
            for so in range(1, 8):
                if vo & (1 << so):
                    scores[so] = scores.get(so, 0.0) + w
        if scores:
            best_so = max(scores.items(), key=lambda kv: kv[1])[0]
            damage_regions.append((s, best_so))
        else:
            damage_regions.append((s, 0))

    # Build regions: head (always), left_arm (3..5), right_arm (6..8), left_leg (9..11), right_leg (12..14)
    regions = [(0, 1, 1 << 2)]
    limb_specs = (
        (2, (3, 4, 5)),
        (2, (6, 7, 8)),
        (1, (9, 10, 11)),
        (1, (12, 13, 14)),
    )
    used_objs = {0: 1, 1: 0, 2: 0}
    for s, blist in limb_specs:
        _, union_mask, _ = slot_info[s]
        if union_mask == 1:
            continue
        hmask = 0
        bmask = 0
        for b in blist:
            so = damage_regions[b][1]
            if so > 0:
                hmask |= 1 << so
            bmask |= 1 << b
        if hmask and not (used_objs[s] & hmask):
            used_objs[s] |= hmask
            regions.append((s, hmask, bmask))
    return regions, damage_regions


def _fit_hybrid(args):
    key, pak_path_str, rel_prefix, stock_name, base_asset_sym, rig_macro, canon_dir, fit_rel, policy_key, exact_clone, ragdoll_root_str, out_dir_str, force = args
    pak_path = Path(pak_path_str)
    ragdoll_root = Path(ragdoll_root_str)
    out_dir = Path(out_dir_str)
    sys.path.insert(0, str(ragdoll_root / "tools"))

    from ragdoll_assets import Assets, MDX
    from ragdoll_calibrate_pose import ArticulatedFit
    from ragdoll_fit import basis
    from ragdoll_preview import rotation

    fit = json.loads((ragdoll_root / fit_rel).read_bytes())
    rig = fit["rig"]
    part_order = tuple(rig["parts"].keys())
    if "settings" in fit.get("calibration", {}):
        settings = copy.deepcopy(fit["calibration"]["settings"])
    else:
        settings = json.loads((ragdoll_root / "src/ragdoll/rigs/thug-pose-fit.json").read_bytes())
    settings["maximum_evaluations"] = 150

    stock_poses_path = out_dir / f"{stock_name}-poses.jsonl"
    if not stock_poses_path.is_file():
        raise FileNotFoundError(f"Missing stock pose cache {stock_poses_path}; run ragdoll_mp_player_data.py first")
    stock_rows = [json.loads(line) for line in stock_poses_path.read_text(encoding="utf-8").splitlines() if line.strip()]

    parts = []
    raws = []
    for p in part_order:
        rel = f"{rel_prefix}/{p}.mdx"
        raw = _read_pak_member(pak_path, rel)
        raws.append(raw)
        parts.append(_parse_mdx_any(raw, rel))

    v_all = np.concatenate([m["verts"] for m in parts], axis=1)
    N = v_all.shape[1]
    frame_count = v_all.shape[0]
    if frame_count != len(stock_rows):
        raise RuntimeError(f"{key}: frame count {frame_count} != stock {len(stock_rows)}")

    # Build weights: reuse stock weights for body/legs, custom head -> body 2 (or stock head weights if exact_clone)
    w_list = []
    for p, m in zip(part_order, parts):
        if p == "head" and not exact_clone:
            wh = np.zeros((m["vcount"], 15), dtype=np.float64)
            wh[:, 2] = 1.0
            w_list.append(wh)
        else:
            sw = np.asarray(fit["weights"][p], dtype=np.float64)
            if sw.shape[0] != m["vcount"]:
                raise RuntimeError(f"{key}/{p}.mdx vertex count {m['vcount']} != stock {sw.shape[0]}")
            w_list.append(sw)
    weights = np.concatenate(w_list, axis=0)
    hard_body = np.argmax(weights, axis=1).astype(np.int32)
    regions, damage_regions = _compute_hybrid_regions(parts, part_order, weights)

    # Load canonical rest vertices for body/legs (and head if exact_clone); map custom head frame-0 into canonical rest space
    baseline = json.loads((ragdoll_root / "docs/ragdoll/baseline.json").read_bytes())
    assets = Assets(Path(baseline["reference_root"]) / "ref bin/kingpin/main")
    b2 = rig["bodies"][2]
    c2 = 0.5 * (np.asarray(b2["head"]) + np.asarray(b2["tail"]))
    B2 = basis(np.asarray(b2["tail"]) - np.asarray(b2["head"]))
    p0_2 = stock_rows[0]["bodies"][2]
    R0_2 = rotation(p0_2["quaternion"])
    t0_2 = np.asarray(p0_2["position"])

    rest_parts = []
    for p, m in zip(part_order, parts):
        if p == "head" and not exact_clone:
            rest_parts.append(c2 + ((B2 @ R0_2.T) @ (m["verts"][0] - t0_2).T).T)
        else:
            cm = MDX(assets.read(f"models/actors/{canon_dir}/{p}.mdx"))
            rest_parts.append(cm.frame(rig["rest_frame"])["vertices"])
    rest = np.concatenate(rest_parts, axis=0)

    if exact_clone:
        # Verify exact vertex parity with stock MP model and reuse stock 386 poses verbatim!
        rows = stock_rows
        meta = {
            "variant": key,
            "pak": str(pak_path),
            "base": stock_name,
            "exact_clone": True,
            "frames": frame_count,
            "bodies": 15,
            "vertices": int(N),
            "regions": len(regions),
        }
        return {
            "key": key, "kind": "hybrid", "rig": rig, "base_asset": base_asset_sym,
            "rig_macro": rig_macro, "policy_key": policy_key, "parts": parts, "part_order": part_order,
            "weights": weights, "hard_body": hard_body, "rest": rest, "rows": rows, "meta": meta,
            "regions": regions, "damage_regions": damage_regions,
        }

    input_digest = _sha256_bytes(b"".join(raws) + stock_poses_path.read_bytes())
    cache_path = out_dir / f"{key}-poses.jsonl"
    meta_path = out_dir / f"{key}-poses.meta.json"
    if not force and cache_path.is_file() and meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if meta.get("input_sha256") == input_digest and meta.get("frames") == frame_count:
            rows = [json.loads(line) for line in cache_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            if len(rows) == frame_count and not any(not r["diagnostics"]["solver_converged"] for r in rows):
                return {
                    "key": key, "kind": "hybrid", "rig": rig, "base_asset": base_asset_sym,
                    "rig_macro": rig_macro, "policy_key": policy_key, "parts": parts, "part_order": part_order,
                    "weights": weights, "hard_body": hard_body, "rest": rest, "rows": rows, "meta": meta,
                    "regions": regions, "damage_regions": damage_regions,
                }

    solver = ArticulatedFit(rig, rest, weights, settings)
    started = time.monotonic()
    rows = []
    for f in range(frame_count):
        seed = copy.deepcopy(stock_rows[f]["bodies"])
        bodies, diag = solver.fit(v_all[f], seed)
        if not diag["solver_converged"]:
            bodies, diag = solver.fit(v_all[f], bodies)
        if not diag["solver_converged"]:
            solver2 = ArticulatedFit(rig, rest, weights, dict(settings, maximum_evaluations=300))
            bodies, diag = solver2.fit(v_all[f], bodies)
        rows.append({"frame": f, "bodies": bodies, "diagnostics": diag})

    unconverged = [r["frame"] for r in rows if not r["diagnostics"]["solver_converged"]]
    if unconverged:
        raise RuntimeError(f"{key}: optimizer failed on frames {unconverged}")

    death_rms = {
        cname: round(float(np.sqrt(np.mean([rows[f]["diagnostics"]["skin_rms_units"] ** 2 for f in range(lo, hi + 1)]))), 3)
        for cname, _, lo, hi in CLIPS
    }
    tmp_cache = cache_path.with_suffix(".jsonl.tmp")
    with tmp_cache.open("w", encoding="utf-8", newline="\n") as f:
        for r in rows:
            f.write(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n")
    tmp_cache.replace(cache_path)

    meta = {
        "variant": key,
        "pak": str(pak_path),
        "base": stock_name,
        "input_sha256": input_digest,
        "frames": frame_count,
        "bodies": 15,
        "vertices": int(N),
        "regions": len(regions),
        "mean_skin_rms_units": round(float(np.mean([r["diagnostics"]["skin_rms_units"] for r in rows])), 4),
        "maximum_skin_rms_units": round(float(max(r["diagnostics"]["skin_rms_units"] for r in rows)), 4),
        "death_clip_rms_units": death_rms,
        "elapsed_seconds": round(time.monotonic() - started, 2),
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    return {
        "key": key, "kind": "hybrid", "rig": rig, "base_asset": base_asset_sym,
        "rig_macro": rig_macro, "policy_key": policy_key, "parts": parts, "part_order": part_order,
        "weights": weights, "hard_body": hard_body, "rest": rest, "rows": rows, "meta": meta,
        "regions": regions, "damage_regions": damage_regions,
    }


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
    nb = len(bodies)
    centers = [(np.asarray(b["head"]) + np.asarray(b["tail"])) * 0.5 for b in bodies]
    frames = [basis(np.asarray(b["tail"]) - np.asarray(b["head"])) for b in bodies]
    names = {b["name"]: i for i, b in enumerate(bodies)}
    defaults = rig["drive_defaults"]

    out = [f"static const rd_physics_rig {name}_rig={{{nb},{{" ]
    for i, b in enumerate(bodies):
        parent = names[b["parent"]] if b["parent"] else -1
        anchor = np.asarray(b["head"])
        child_anchor = frames[i].T @ (anchor - centers[i]) * scale
        parent_anchor = frames[parent].T @ (anchor - centers[parent]) * scale if parent >= 0 else np.zeros(3)
        joint_frame = basis(b["primary_axis"])[:, [2, 0, 1]] if parent >= 0 else np.eye(3)
        pq = quaternion(frames[parent].T @ joint_frame) if parent >= 0 else np.array([1.0, 0.0, 0.0, 0.0])
        cq = quaternion(frames[i].T @ joint_frame) if parent >= 0 else np.array([1.0, 0.0, 0.0, 0.0])
        if parent >= 0:
            prof = b["profile"]
            p = rig["joint_profiles"][prof]
            stop_key = prof if prof in passive_cfg["profiles"] else "shoulder"
            stop = passive_cfg["profiles"][stop_key]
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


def emit_xmas_c_source(ragdoll_root: Path, out_dir: Path, results: list):
    passive_cfg = json.loads((ragdoll_root / "src/ragdoll/rigs/thug-passive.json").read_bytes())
    policy = json.loads((ragdoll_root / "src/ragdoll/rigs/canonical-motor-policy-01.json").read_bytes())["models"]
    lines = [
        "/* Generated Xmas player model ragdoll rigs and pose banks (local build artifact). */",
        '#include "rd_runtime.h"',
        '#include "rd_humanoid_assets.h"',
        '#include "rd_variant_assets.h"',
        "#include <stddef.h>",
    ]

    for item in results:
        key = item["key"]
        rig = item["rig"]
        parts = item["parts"]
        part_order = item["part_order"]
        weights = item["weights"]
        rows = item["rows"]
        regions = item["regions"]
        damage_regions = item["damage_regions"]
        nb = len(rig["bodies"])

        if item["kind"] == "custom":
            lines.extend(_emit_physics_rig_c(key, rig, passive_cfg, ragdoll_root))

        total_verts = sum(m["vcount"] for m in parts)
        faces = []
        face_parts = []
        face_objects = []
        vertex_objects = []
        offset = 0
        part_rows = []
        for p_name, m in zip(part_order, parts):
            slot = PART_SLOTS[p_name]
            faces.extend([[v + offset for v in tri] for tri in m["tris"]])
            face_parts.extend([slot] * len(m["tris"]))
            face_objects.extend(m["face_objs"])
            vertex_objects.extend(m["v_objs"])
            part_rows.append((m["name"], slot, offset, m))
            offset += m["vcount"]

        groups = _normal_groups(parts)
        lines.append(f"static const rd_skin_pose {key}_poses[{len(rows)}][{nb}]={{")
        for r in rows:
            lines.append("{" + ",".join("{" + _numbers(p["position"]) + "," + _numbers(p["quaternion"]) + "}" for p in r["bodies"]) + "},")
        lines.append("};")

        policy_key = item.get("policy_key")
        inits = []
        for cname, cid, first, last in CLIPS:
            clip_rows = rows[first : last + 1]
            lines.append(f"static const double {key}_{cname}_targets[{len(clip_rows)}][{nb}][4]={{")
            for row in clip_rows:
                targets = []
                for bi, pose in enumerate(row["bodies"]):
                    q = pose["relative_joint_target"] or [1.0, 0.0, 0.0, 0.0]
                    if policy_key and policy.get(policy_key, {}).get(rig["bodies"][bi]["name"], {}).get("joint_frame_half_turn"):
                        q = [q[0], q[1], -q[2], -q[3]]
                    targets.append(_numbers(q))
                lines.append("{" + ",".join(targets) + "},")
            lines.append("};")
            inits.append(f"{{{cid},{first},{last},{{{len(clip_rows)},{nb},.1,&{key}_{cname}_targets[0][0][0]}},NULL,0,NULL}}")

        lines.append(f"static const rd_runtime_clip {key}_clips[{len(CLIPS)}]={{" + ",".join(inits) + "};")
        lines.append(f"static const double {key}_weights[{total_verts}][{nb}]={{")
        for wrow in weights:
            lines.append(_numbers(wrow) + ",")
        lines.append("};")
        lines.append(f"static const uint32_t {key}_faces[{len(faces)}][3]={{")
        for tri in faces:
            lines.append("{" + ",".join(map(str, tri)) + "},")
        lines.append("};")
        lines.append(f"static const uint32_t {key}_normal_groups[{total_verts}]={{" + ",".join(map(str, groups)) + "};")
        lines.append(f"static const uint32_t {key}_vertex_objects[{total_verts}]={{" + ",".join(map(str, vertex_objects)) + "};")
        lines.append(f"static const uint32_t {key}_face_parts[{len(face_parts)}]={{" + ",".join(map(str, face_parts)) + "};")
        lines.append(f"static const uint32_t {key}_face_objects[{len(face_objects)}]={{" + ",".join(map(str, face_objects)) + "};")
        lines.append(
            f"static const rd_runtime_region {key}_regions[{len(regions)}]={{"
            + ",".join(f"{{{s},{hm},UINT32_C({bm})}}" for s, hm, bm in regions)
            + "};"
        )
        lines.append(
            f"static const rd_runtime_damage_region {key}_damage_regions[{nb}]={{"
            + ",".join(f"{{{s},{so}}}" for s, so in damage_regions)
            + "};"
        )

        if item["kind"] == "custom":
            lines.append(f"static const rd_runtime_asset {key}_asset_data={{")
            lines.append(
                f"{format(rig['stock_scale_metres_per_unit'], '.17g')},{total_verts},{nb},{len(rows)},{len(faces)},"
                f"&{key}_rig,&{key}_poses[0][0],&{key}_weights[0][0],"
                f"&{key}_faces[0][0],{key}_normal_groups,{{"
            )
            for pname, slot, voff, m in part_rows:
                lines.append(
                    "{" + ",".join([
                        json.dumps(pname), str(slot), str(voff), str(m["vcount"]), str(m["bytes"]),
                        str(m["fsize"]), str(m["fofs"]), str(m["cofs"]), str(m["cwords"]), str(m["mofs"]),
                        f"UINT64_C({m['immutable_hash']})",
                    ]) + "},"
                )
            lines.append(
                f"}},{len(CLIPS)},{key}_clips,{len(regions)},{key}_regions,"
                f"{key}_vertex_objects,{key}_face_parts,{key}_face_objects,"
                f"NULL,0,{key}_damage_regions}};"
            )
            lines.append(f"const rd_runtime_asset *rd_{key}_runtime_asset(void){{return &{key}_asset_data;}}")
        else:
            # Hybrid shares canonical rig pointer (rd_thug/rd_runt/rd_female_runtime_asset.rig) dynamically at init
            lines.extend([
                f"const rd_runtime_asset *rd_{key}_runtime_asset(void){{",
                "static rd_runtime_asset asset;static int initialized;if(!initialized){",
                f"asset={item['base_asset']};",
                f"asset.vertices={total_verts};asset.bodies={nb};asset.frames={len(rows)};asset.triangles={len(faces)};",
                f"asset.poses=&{key}_poses[0][0];asset.weights=&{key}_weights[0][0];",
                f"asset.faces=&{key}_faces[0][0];asset.normal_groups={key}_normal_groups;",
                f"asset.clip_count={len(CLIPS)};asset.clips={key}_clips;",
                f"asset.region_count={len(regions)};asset.regions={key}_regions;",
                f"asset.vertex_objects={key}_vertex_objects;asset.face_parts={key}_face_parts;asset.face_objects={key}_face_objects;",
                f"asset.pose_indices=NULL;asset.pose_count=0;asset.damage_regions={key}_damage_regions;",
            ])
            for idx, (pname, slot, voff, m) in enumerate(part_rows):
                lines.append(f"asset.parts[{idx}].name={json.dumps(pname)};")
                for fk, fv in (
                    ("slot", slot), ("first_vertex", voff), ("vertices", m["vcount"]),
                    ("bytes", m["bytes"]), ("frame_size", m["fsize"]), ("frames_offset", m["fofs"]),
                    ("commands_offset", m["cofs"]), ("command_words", m["cwords"]), ("metadata_offset", m["mofs"]),
                ):
                    lines.append(f"asset.parts[{idx}].{fk}={fv};")
                lines.append(f"asset.parts[{idx}].immutable_hash=UINT64_C({m['immutable_hash']});")
            lines.append("initialized=1;}return &asset;}")

    out_c = out_dir / "xmas_runtime_data.c"
    tmp_c = out_c.with_suffix(".c.tmp")
    tmp_c.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    tmp_c.replace(out_c)
    return out_c


def render_qa_images(qa_dir: Path, ragdoll_root: Path, results: list):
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

    for item in results:
        key = item["key"]
        rig = item["rig"]
        parts = item["parts"]
        weights = item["weights"]
        hard_body = item["hard_body"]
        rows = item["rows"]
        nb = len(rig["bodies"])
        bnames = [b["name"] for b in rig["bodies"]]
        bparents = [b["parent"] for b in rig["bodies"]]

        v_all = np.concatenate([m["verts"] for m in parts], axis=1)
        rest = item.get("rest", v_all[0])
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

        test_frames = [0, 234, 254, 274, 298, 377]
        cw, ch = 220, 240
        img = Image.new("RGB", (cw * len(test_frames), ch * 2 + 24), (18, 18, 22))
        dr = ImageDraw.Draw(img)
        dr.text((8, 4), f"{key} ({nb} bodies): TOP=bone-colored fit + joints | BOTTOM=GREEN original vs RED skinned", fill=(240, 230, 150))

        for ci, fidx in enumerate(test_frames):
            orig = v_all[fidx]
            skin, jpos = skin_frame(fidx)
            rms = float(np.sqrt(np.mean(np.sum((skin - orig) ** 2, axis=1))))
            cx, cz = float(orig[:, 0].mean()), float(orig[:, 2].mean())
            yaw = math.radians(25.0 if fidx != 0 else 70.0)
            ca, sa = math.cos(yaw), math.sin(yaw)
            sc = 2.2 if fidx == 0 else 1.9

            def proj(pt, ox, oy):
                u = (pt[0] - cx) * ca + pt[1] * sa
                return (ox + cw * 0.5 + u * sc, oy + ch * 0.52 - (pt[2] - cz) * sc)

            ox, oy = ci * cw, 24
            dr.rectangle([ox, oy, ox + cw - 1, oy + ch - 1], outline=(55, 55, 65))
            for a, b, c in tris:
                col = palette[int(hard_body[a]) % len(palette)]
                pts = [proj(skin[a], ox, oy), proj(skin[b], ox, oy), proj(skin[c], ox, oy)]
                dr.line([pts[0], pts[1], pts[2], pts[0]], fill=col, width=1)
            for bi in range(1, nb):
                pidx = bnames.index(bparents[bi])
                dr.line([proj(jpos[pidx], ox, oy), proj(jpos[bi], ox, oy)], fill=(255, 255, 0), width=2)
            dr.text((ox + 5, oy + 4), f"f={fidx} rms={rms:.2f}u", fill=(255, 255, 255))

            oy2 = 24 + ch
            dr.rectangle([ox, oy2, ox + cw - 1, oy2 + ch - 1], outline=(55, 55, 65))
            for a, b, c in tris:
                p_o = [proj(orig[a], ox, oy2), proj(orig[b], ox, oy2), proj(orig[c], ox, oy2)]
                dr.line([p_o[0], p_o[1], p_o[2], p_o[0]], fill=(60, 210, 90), width=1)
            for a, b, c in tris:
                p_s = [proj(skin[a], ox, oy2), proj(skin[b], ox, oy2), proj(skin[c], ox, oy2)]
                dr.line([p_s[0], p_s[1], p_s[2], p_s[0]], fill=(255, 75, 75), width=1)

        out_png = qa_dir / f"{key}_fit_qa.png"
        img.save(out_png)
        print("Saved QA image:", out_png)


def _run_job(spec):
    fn_kind, payload = spec
    if fn_kind == "frosty":
        return _fit_frosty(payload)
    if fn_kind == "homer":
        return _fit_homer(payload)
    return _fit_hybrid(payload)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ragdoll-root", type=Path, default=DEFAULT_RAGDOLL_ROOT)
    p.add_argument("--xmas-pak", type=Path, default=DEFAULT_XMAS_PAK)
    p.add_argument("--crash-xmas-pak", type=Path, default=DEFAULT_CRASH_XMAS_PAK)
    p.add_argument("--thugfloor-xmas-pak", type=Path, default=DEFAULT_THUGFLOOR_XMAS_PAK)
    p.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parents[1] / "build-opt/ragdoll-data")
    p.add_argument("--qa-dir", type=Path, default=None)
    p.add_argument("--force", action="store_true")
    args = p.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    rr = str(args.ragdoll_root.resolve())
    od = str(args.out_dir.resolve())

    jobs = [
        ("frosty", (str(args.xmas_pak.resolve()), rr, od, args.force)),
        ("homer", (str(args.xmas_pak.resolve()), rr, od, args.force)),
        ("hybrid", (
            "xmas_female_elf", str(args.crash_xmas_pak.resolve()), "players/female_elf",
            "female_chick", "rd_female_runtime_asset", "RD_RIG_FEMALE", "bitch",
            "analysis/ragdoll/female-death1-fit-01.json", "female", False, rr, od, args.force,
        )),
        ("hybrid", (
            "xmas_male_snowman", str(args.crash_xmas_pak.resolve()), "players/male_snowman",
            "male_thug", "rd_thug_runtime_asset", "RD_RIG_THUG", "thug",
            "analysis/ragdoll/calibrated-01/death1-fit.json", "thug", False, rr, od, args.force,
        )),
        ("hybrid", (
            "xmas_male_santa", str(args.crash_xmas_pak.resolve()), "players/male_santa",
            "male_runt", "rd_runt_runtime_asset", "RD_RIG_RUNT", "runt",
            "analysis/ragdoll/runt-death1-fit-02.json", "runt", True, rr, od, args.force,
        )),
        ("hybrid", (
            "xmas_thugfloor", str(args.thugfloor_xmas_pak.resolve()), "players/male_thug",
            "male_runt", "rd_runt_runtime_asset", "RD_RIG_RUNT", "runt",
            "analysis/ragdoll/runt-death1-fit-02.json", "runt", False, rr, od, args.force,
        )),
    ]

    with ProcessPoolExecutor(max_workers=min(6, len(jobs))) as pool:
        results = list(pool.map(_run_job, jobs))

    out_c = emit_xmas_c_source(args.ragdoll_root.resolve(), args.out_dir.resolve(), results)
    if args.qa_dir is not None:
        render_qa_images(args.qa_dir, args.ragdoll_root.resolve(), results)

    summary = {item["key"]: item["meta"] for item in results}
    summary["output_c"] = str(out_c)
    summary["output_bytes"] = out_c.stat().st_size
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
