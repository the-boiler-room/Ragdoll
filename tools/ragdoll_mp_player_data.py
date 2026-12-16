"""Fit and emit MP player model ragdoll pose banks for male_thug, male_runt, and female_chick."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

DEFAULT_RAGDOLL_ROOT = Path(r"C:\Repos\kingpin-ragdoll")
DEFAULT_GAME_MAIN = Path(r"C:\Games\kingpin\main")

CLIPS = (
    ("death1", 1, 231, 249),
    ("death2", 3, 250, 265),
    ("death3", 4, 266, 293),
    ("death4", 5, 294, 306),
    ("crouch", 2, 374, 385),
)

MODELS = {
    "male_thug": {
        "canonical": "thug",
        "rig_macro": "RD_RIG_THUG",
        "base_asset": "rd_thug_runtime_asset",
        "fit": "analysis/ragdoll/calibrated-01/death1-fit.json",
        "atlas": "analysis/ragdoll/calibrated-01/atlas.json",
        "settings": "src/ragdoll/rigs/thug-pose-fit.json",
    },
    "male_runt": {
        "canonical": "runt",
        "rig_macro": "RD_RIG_RUNT",
        "base_asset": "rd_runt_runtime_asset",
        "fit": "analysis/ragdoll/runt-death1-fit-02.json",
        "atlas": "analysis/ragdoll/runt-atlas-01/atlas.json",
        "settings": None,
    },
    "female_chick": {
        "canonical": "bitch",
        "rig_macro": "RD_RIG_FEMALE",
        "base_asset": "rd_female_runtime_asset",
        "fit": "analysis/ragdoll/female-death1-fit-01.json",
        "atlas": "analysis/ragdoll/female-atlas-01/atlas.json",
        "settings": None,
    },
}


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _load_asset_bytes(game_main: Path, ragdoll_root: Path, rel_path: str) -> bytes:
    loose = game_main / rel_path
    if loose.is_file():
        return loose.read_bytes()
    sys.path.insert(0, str(ragdoll_root / "tools"))
    from ragdoll_assets import Assets
    baseline = json.loads((ragdoll_root / "docs/ragdoll/baseline.json").read_bytes())
    assets = Assets(Path(baseline["reference_root"]) / "ref bin/kingpin/main")
    return assets.read(rel_path)


def _decode_mdx_sequence(models):
    positions = []
    normals = []
    for mesh in models:
        dtype = np.dtype([("transform", "<f4", (6,)), ("name", "S16"), ("v", "u1", (mesh.vertex_count, 4))])
        if dtype.itemsize != mesh.header[4]:
            raise RuntimeError("Unexpected MDX frame stride")
        rows = np.frombuffer(mesh.data, dtype=dtype, count=mesh.frame_count, offset=mesh.header[15])
        posed = rows["v"][..., :3].astype(float) * rows["transform"][:, None, :3] + rows["transform"][:, None, 3:]
        positions.append(posed)
        normals.append(rows["v"][..., 3])
    return np.concatenate(positions, axis=1), np.concatenate(normals, axis=1)


def _fit_one_model(args):
    name, spec, ragdoll_root_str, game_main_str, out_dir_str, force = args
    ragdoll_root = Path(ragdoll_root_str)
    game_main = Path(game_main_str)
    out_dir = Path(out_dir_str)
    sys.path.insert(0, str(ragdoll_root / "tools"))

    from ragdoll_assets import MDX
    from ragdoll_calibrate_pose import ArticulatedFit
    from ragdoll_fit import quaternion
    from ragdoll_humanoid_atlas import rigid_seed, score
    from ragdoll_preview import rotation
    from ragdoll_variant_pose_fit import nearest_rigid

    fit = json.loads((ragdoll_root / spec["fit"]).read_bytes())
    atlas = json.loads((ragdoll_root / spec["atlas"]).read_bytes())
    if spec["settings"] is not None:
        settings = json.loads((ragdoll_root / spec["settings"]).read_bytes())
    else:
        settings = copy.deepcopy(fit["calibration"]["settings"])
    settings["maximum_evaluations"] = 150
    rig = fit["rig"]
    part_names = list(rig["parts"].keys())

    canon_models = [
        MDX(_load_asset_bytes(game_main, ragdoll_root, f"models/actors/{spec['canonical']}/{part}.mdx"))
        for part in part_names
    ]
    player_models = []
    player_raws = []
    for part in part_names:
        raw = _load_asset_bytes(game_main, ragdoll_root, f"players/{name}/{part}.mdx")
        player_raws.append(raw)
        player_models.append(MDX(raw))

    for cm, pm, part in zip(canon_models, player_models, part_names):
        if cm.primitives != pm.primitives or cm.metadata != pm.metadata or cm.vertex_count != pm.vertex_count:
            raise RuntimeError(f"{name}/{part}.mdx differs structurally from canonical {spec['canonical']}")

    c_pos, _ = _decode_mdx_sequence(canon_models)
    v_pos, _ = _decode_mdx_sequence(player_models)
    frame_count = len(v_pos)
    input_digest = _sha256_bytes(b"".join(player_raws))

    cache_path = out_dir / f"{name}-poses.jsonl"
    meta_path = out_dir / f"{name}-poses.meta.json"
    if not force and cache_path.is_file() and meta_path.is_file():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        if meta.get("input_sha256") == input_digest and meta.get("frames") == frame_count:
            rows = [json.loads(line) for line in cache_path.read_text(encoding="utf-8").splitlines() if line.strip()]
            if len(rows) == frame_count and not any(not r["diagnostics"]["solver_converged"] for r in rows):
                return name, spec, rows, meta

    weights = np.concatenate([fit["weights"][p] for p in part_names])
    death_indices = []
    for _, _, first, last in CLIPS:
        death_indices.extend(range(first, last + 1))
    death_set = set(death_indices)
    order = death_indices + [i for i in range(frame_count) if i not in death_set]

    references = nearest_rigid(c_pos, v_pos[order])
    solver = ArticulatedFit(rig, c_pos[rig["rest_frame"]], weights, settings)
    started = time.monotonic()

    by_frame = {}
    prev_bodies = None
    for idx, reference in zip(order, references):
        aligned = copy.deepcopy(atlas["frames"][reference["base_frame"]]["bodies"])
        r = np.asarray(reference["rotation"])
        t = np.asarray(reference["translation"])
        for body in aligned:
            body["position"] = (r @ body["position"] + t).tolist()
            body["quaternion"] = quaternion(r @ rotation(body["quaternion"])).tolist()
        seeds = [aligned]
        try:
            seeds.append(rigid_seed(rig, c_pos[rig["rest_frame"]], v_pos[idx], weights))
        except ValueError:
            pass
        if prev_bodies is not None and (idx - 1) in by_frame:
            seeds.append(by_frame[idx - 1]["bodies"])
        seed = min(seeds, key=lambda b: score(solver, v_pos[idx], b))
        bodies, diagnostics = solver.fit(v_pos[idx], seed)
        if not diagnostics["solver_converged"]:
            bodies, diagnostics = solver.fit(v_pos[idx], bodies)
        row = {
            "frame": idx,
            "bodies": bodies,
            "diagnostics": diagnostics,
        }
        by_frame[idx] = row
        prev_bodies = bodies

    rows = [by_frame[i] for i in range(frame_count)]
    unconverged = [r["frame"] for r in rows if not r["diagnostics"]["solver_converged"]]
    if unconverged:
        raise RuntimeError(f"{name}: optimizer failed to converge on frames {unconverged}")

    mean_rms = float(np.mean([r["diagnostics"]["skin_rms_units"] for r in rows]))
    max_rms = float(max(r["diagnostics"]["skin_rms_units"] for r in rows))
    if max_rms > 5.0:
        raise RuntimeError(f"{name}: excessive skin RMS {max_rms:.3f} > 5.0")

    tmp_cache = cache_path.with_suffix(".jsonl.tmp")
    with tmp_cache.open("w", encoding="utf-8", newline="\n") as f:
        for r in rows:
            f.write(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n")
    tmp_cache.replace(cache_path)

    meta = {
        "model": name,
        "canonical": spec["canonical"],
        "input_sha256": input_digest,
        "frames": frame_count,
        "vertices": int(v_pos.shape[1]),
        "mean_skin_rms_units": round(mean_rms, 4),
        "maximum_skin_rms_units": round(max_rms, 4),
        "elapsed_seconds": round(time.monotonic() - started, 2),
    }
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8", newline="\n")
    return name, spec, rows, meta


def _numbers(values):
    return "{" + ",".join(format(float(v), ".17g") for v in values) + "}"


def _normal_groups(models):
    rest = [model.frame(0) for model in models]
    points = np.concatenate([row["vertices"] for row in rest])
    normals = np.concatenate([row["normal_indices"] for row in rest])
    groups = list(range(len(points)))

    def root(i):
        while groups[i] != i:
            groups[i] = groups[groups[i]]
            i = groups[i]
        return i

    for i, point in enumerate(points):
        neighbors = (normals[:i] == normals[i]) & (np.linalg.norm(points[:i] - point, axis=1) < 0.12)
        for other in np.flatnonzero(neighbors):
            groups[root(i)] = root(int(other))
    return [root(i) for i in range(len(points))]


def emit_c_source(ragdoll_root: Path, game_main: Path, out_dir: Path, fitted):
    sys.path.insert(0, str(ragdoll_root / "tools"))
    from ragdoll_assets import MDX
    from ragdoll_runtime_data import fnv

    policy = json.loads((ragdoll_root / "src/ragdoll/rigs/canonical-motor-policy-01.json").read_bytes())["models"]
    lines = [
        "/* Generated MP player model pose banks for joyeuse-ragdoll. */",
        '#include "rd_runtime.h"',
        '#include "rd_humanoid_assets.h"',
        '#include "rd_variant_assets.h"',
        "#include <stddef.h>",
    ]

    for name, spec, rows, _meta in fitted:
        fit = json.loads((ragdoll_root / spec["fit"]).read_bytes())
        rig = fit["rig"]
        part_names = list(rig["parts"].keys())
        canon_policy_key = "female" if spec["canonical"] == "bitch" else spec["canonical"]
        player_models = [
            MDX(_load_asset_bytes(game_main, ragdoll_root, f"players/{name}/{part}.mdx"))
            for part in part_names
        ]
        groups = _normal_groups(player_models)

        lines.append(f"static const rd_skin_pose {name}_poses[{len(rows)}][15]={{")
        for r in rows:
            lines.append("{" + ",".join("{" + _numbers(p["position"]) + "," + _numbers(p["quaternion"]) + "}" for p in r["bodies"]) + "},")
        lines.append("};")

        inits = []
        for cname, cid, first, last in CLIPS:
            clip_rows = rows[first : last + 1]
            lines.append(f"static const double {name}_{cname}_targets[{len(clip_rows)}][15][4]={{")
            for row in clip_rows:
                targets = []
                for bi, pose in enumerate(row["bodies"]):
                    q = pose["relative_joint_target"] or [1, 0, 0, 0]
                    if policy.get(canon_policy_key, {}).get(rig["bodies"][bi]["name"], {}).get("joint_frame_half_turn"):
                        q = [q[0], q[1], -q[2], -q[3]]
                    targets.append(_numbers(q))
                lines.append("{" + ",".join(targets) + "},")
            lines.append("};")
            inits.append(f"{{{cid},{first},{last},{{{len(clip_rows)},15,.1,&{name}_{cname}_targets[0][0][0]}},NULL,0,NULL}}")

        lines.append(f"static const rd_runtime_clip {name}_clips[{len(CLIPS)}]={{" + ",".join(inits) + "};")
        lines.append(f"static const uint32_t {name}_normal_groups[]={{" + ",".join(map(str, groups)) + "};")
        rest_verts = np.concatenate([m.frame(0)["vertices"] for m in player_models], axis=0)
        lines.append(f"static const float {name}_rest_vertices[{len(rest_verts)}][3]={{")
        for rv in rest_verts:
            lines.append("{" + ",".join(format(float(c), ".9g") + "f" for c in rv) + "},")
        lines.append("};")
        lines.extend([
            f"static const rd_runtime_asset *{name}_asset(void){{",
            "static rd_runtime_asset asset;static int initialized;if(!initialized){",
            f"asset={spec['base_asset']};",
            f"asset.frames={len(rows)};asset.poses=&{name}_poses[0][0];",
            f"asset.pose_indices=NULL;asset.pose_count=0;asset.clip_count={len(CLIPS)};asset.clips={name}_clips;",
            f"asset.normal_groups={name}_normal_groups;",
        ])
        offset = 0
        for idx, (part, model) in enumerate(zip(part_names, player_models)):
            asset_path = f"players/{name}/{part}.mdx"
            raw = model.data
            h = model.header
            immutable = raw[h[15] : h[15] + h[4] * h[9]] + raw[h[16] : h[16] + 4 * h[8]] + raw[h[17] : h[17] + 4 * h[6]]
            slot = {"body": 2, "head": 0, "legs": 1}[part]
            fields = (
                ("slot", slot),
                ("first_vertex", offset),
                ("vertices", model.vertex_count),
                ("bytes", len(raw)),
                ("frame_size", h[4]),
                ("frames_offset", h[15]),
                ("commands_offset", h[16]),
                ("command_words", h[8]),
                ("metadata_offset", h[17]),
            )
            lines.append(f"asset.parts[{idx}].name={json.dumps(asset_path)};")
            for k, v in fields:
                lines.append(f"asset.parts[{idx}].{k}={v};")
            lines.append(f"asset.parts[{idx}].immutable_hash=UINT64_C({fnv(immutable)});")
            offset += model.vertex_count
        lines.append("initialized=1;}return &asset;}")

    lines.append("const rd_model_variant *rd_mp_player_variant_bank(uint32_t *count){")
    lines.append(f"static rd_model_variant bank[{len(fitted)}];")
    for idx, (name, spec, _, _) in enumerate(fitted):
        lines.append(f"bank[{idx}].rig={spec['rig_macro']};bank[{idx}].asset={name}_asset();")
    lines.append(f"if(count)*count={len(fitted)};return bank;}}")
    lines.append("const float (*rd_mp_player_rest_vertices(const rd_runtime_asset *asset))[3]{")
    for name, _spec, _, _ in fitted:
        lines.append(f"if(asset=={name}_asset())return {name}_rest_vertices;")
    lines.append("return NULL;}")

    out_c = out_dir / "mp_player_runtime_data.c"
    tmp_c = out_c.with_suffix(".c.tmp")
    tmp_c.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
    tmp_c.replace(out_c)
    return out_c


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--ragdoll-root", type=Path, default=DEFAULT_RAGDOLL_ROOT)
    p.add_argument("--game-main", type=Path, default=DEFAULT_GAME_MAIN)
    p.add_argument("--out-dir", type=Path, default=Path(__file__).resolve().parents[1] / "build-opt/ragdoll-data")
    p.add_argument("--force", action="store_true")
    args = p.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    jobs = [
        (name, spec, str(args.ragdoll_root.resolve()), str(args.game_main.resolve()), str(args.out_dir.resolve()), args.force)
        for name, spec in MODELS.items()
    ]
    with ProcessPoolExecutor(max_workers=len(jobs)) as pool:
        fitted = list(pool.map(_fit_one_model, jobs))
    out_c = emit_c_source(args.ragdoll_root.resolve(), args.game_main.resolve(), args.out_dir.resolve(), fitted)
    summary = {name: meta for name, _spec, _rows, meta in fitted}
    summary["output_c"] = str(out_c)
    summary["output_bytes"] = out_c.stat().st_size
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
