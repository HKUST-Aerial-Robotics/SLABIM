#!/usr/bin/env python3
"""Headless SLABIM check: one session against the BIM and the paper's statistics.

1. Layout and counts: scans / images / submaps of the session vs. paper Table II and Table III.
2. Ground truth: every submap is moved to the BIM frame with pose_submap_to_bim.txt and compared
   with points sampled from the BIM meshes of its storey (walls, floors, columns, doors):
   fraction of submap points within 0.10 m / 0.20 m of the BIM and median distance. A perturbed
   pose (1 m, 5 deg) is scored as a control, and a local point-to-plane ICP started at the GT pose
   must barely move it (GT is a local optimum of the submap-to-BIM alignment).
3. Optional (SLABIM_GLOBAL_REG=1): a stand-in global LiDAR-to-BIM registration (Open3D FPFH +
   RANSAC + ICP), NOT the paper's PHT / 3D-BBS, scored against the ground truth.

Env: SLABIM_ROOT (/data), SLABIM_SESSION (4F_Region3), SLABIM_OUT (output dir, default: tempfile),
     SLABIM_MAX_SUBMAPS (0 = all), SLABIM_GLOBAL_REG (0).
Prints one "[demo] RESULT: PASS|FAIL" line at the end.
"""
import json
import os
import sys
import tempfile
import time

import numpy as np
import open3d as o3d

# Paper (arXiv 2502.16856) Table II (scans, images) and Table III ("Number" of submaps)
PAPER = {
    "1F_Region1": (22471, 537, 132), "1F_Region2": (15667, 374, 111), "1F_Region3": (10051, 240, 76),
    "3F_Region1": (24006, 576, 50), "3F_Region2": (14704, 347, 36), "3F_Region3": (14503, 347, 42),
    "4F_Region1": (17640, 419, 111), "4F_Region2": (12935, 312, 69), "4F_Region3": (5023, 121, 27),
    "5F_Region1": (14058, 336, 62), "5F_Region2": (6965, 164, 19), "5F_Region3": (6820, 163, 39),
}
VOXEL = 0.10          # submap down-sampling for the GT check
BIM_SPACING = 0.05    # BIM mesh sampling: one point per BIM_SPACING^2 m^2
# PASS per submap: median point-to-BIM distance < MEDIAN_REQ, GT beats the 1 m / 5 deg perturbed pose,
# and a local point-to-plane ICP started at the GT pose moves it by < ICP_T m and < ICP_R deg.
MEDIAN_REQ, ICP_T, ICP_R = 0.10, 0.10, 1.0


def log(msg):
    print(msg, flush=True)


def count_lines(path):
    with open(path) as f:
        return sum(1 for line in f if line.strip())


PLY_TYPES = {"char": "i1", "uchar": "u1", "short": "i2", "ushort": "u2", "int": "i4", "uint": "u4",
             "float": "f4", "double": "f8"}


def read_bim_ply(path):
    """Read a binary little-endian PLY with polygon faces (the BIM export from Rhino 7).

    Open3D refuses walls.ply ("A polygon in the mesh could not be decomposed into triangles"),
    so vertices and faces are parsed here and polygons are fan-triangulated.
    """
    with open(path, "rb") as f:
        data = f.read()
    end = data.index(b"end_header") + len(b"end_header")
    end = data.index(b"\n", end) + 1
    header = data[:end].decode("ascii", "replace").splitlines()
    if "binary_little_endian" not in header[1]:
        raise ValueError("unsupported PLY format: " + header[1])
    elements, cur = [], None
    for line in header:
        tok = line.split()
        if tok and tok[0] == "element":
            cur = [tok[1], int(tok[2]), []]
            elements.append(cur)
        elif tok and tok[0] == "property" and cur is not None:
            cur[2].append(tok[1:])
    off = end
    verts = tris = None
    for name, count, props in elements:
        if name == "vertex":
            dt = np.dtype([(p[1], "<" + PLY_TYPES[p[0]]) for p in props])
            arr = np.frombuffer(data, dt, count, off)
            off += dt.itemsize * count
            verts = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(np.float64)
        elif name == "face":
            _, ctype, itype, _ = props[0]
            csize, isize = np.dtype(PLY_TYPES[ctype]).itemsize, np.dtype(PLY_TYPES[itype]).itemsize
            out = []
            for _ in range(count):
                n = int.from_bytes(data[off:off + csize], "little")
                idx = np.frombuffer(data, "<" + PLY_TYPES[itype], n, off + csize)
                off += csize + n * isize
                out.extend((idx[0], idx[k], idx[k + 1]) for k in range(1, n - 1))
            tris = np.asarray(out, dtype=np.int32)
        else:
            break  # trailing "material" element is not needed
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(tris))


def load_bim(bim_dir):
    pts = []
    for part in ("walls", "floors", "columns", "doors"):
        path = os.path.join(bim_dir, part + ".ply")
        if not os.path.exists(path):
            continue
        mesh = read_bim_ply(path)
        n = max(1000, int(mesh.get_surface_area() / BIM_SPACING ** 2))
        pc = mesh.sample_points_uniformly(number_of_points=n)
        log(f"[demo] BIM {part}: {len(mesh.triangles)} triangles, area {mesh.get_surface_area():.0f} m2, {n} pts")
        pts.append(np.asarray(pc.points))
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.vstack(pts)))
    return cloud


def perturb(T, dist=1.0, yaw_deg=5.0):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    D = np.eye(4)
    D[:2, :2] = [[c, -s], [s, c]]
    D[:3, 3] = [dist / np.sqrt(2), dist / np.sqrt(2), 0.0]
    return D @ T


def inlier_stats(cloud, bim_tree_cloud, T):
    moved = o3d.geometry.PointCloud(cloud).transform(T)
    d = np.asarray(moved.compute_point_cloud_distance(bim_tree_cloud))
    return float(np.mean(d < 0.10)), float(np.mean(d < 0.20)), float(np.median(d))


def icp_from_gt(cloud, bim, T):
    """Refine the GT pose against the BIM (cropped around the submap); return the correction."""
    reg = o3d.pipelines.registration
    src = cloud.voxel_down_sample(0.2)
    box = o3d.geometry.PointCloud(src).transform(T).get_axis_aligned_bounding_box()
    box = o3d.geometry.AxisAlignedBoundingBox(box.min_bound - 2.0, box.max_bound + 2.0)
    tgt = bim.crop(box).voxel_down_sample(0.1)
    tgt.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
    res = reg.registration_icp(src, tgt, 0.3, T, reg.TransformationEstimationPointToPlane(),
                               reg.ICPConvergenceCriteria(max_iteration=50))
    return pose_error(res.transformation, T)


def pose_error(T_est, T_gt):
    dT = np.linalg.inv(T_gt) @ T_est
    te = float(np.linalg.norm(dT[:3, 3]))
    re = float(np.degrees(np.arccos(np.clip((np.trace(dT[:3, :3]) - 1) / 2, -1, 1))))
    return te, re


def fpfh(pc, voxel):
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
    return o3d.pipelines.registration.compute_fpfh_feature(
        pc, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=100))


def global_reg(src, bim, bim_feat, voxel):
    src_feat = fpfh(src, voxel)
    reg = o3d.pipelines.registration
    res = reg.registration_ransac_based_on_feature_matching(
        src, bim, src_feat, bim_feat, True, voxel * 1.5,
        reg.TransformationEstimationPointToPoint(False), 3,
        [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9), reg.CorrespondenceCheckerBasedOnDistance(voxel * 1.5)],
        reg.RANSACConvergenceCriteria(200000, 0.999))
    icp = reg.registration_icp(src, bim, voxel, res.transformation, reg.TransformationEstimationPointToPlane())
    return icp.transformation


def main():
    root = os.environ.get("SLABIM_ROOT", "/data")
    session = os.environ.get("SLABIM_SESSION", "4F_Region3")
    max_sub = int(os.environ.get("SLABIM_MAX_SUBMAPS", "0"))
    do_global = os.environ.get("SLABIM_GLOBAL_REG", "0") == "1"
    out_dir = os.environ.get("SLABIM_OUT") or tempfile.mkdtemp(prefix="slabim_")
    os.makedirs(out_dir, exist_ok=True)
    sdir = os.path.join(root, "sensor_data", session)
    storey = session.split("_")[0]
    bim_dir = os.path.join(root, "BIM", storey, "mesh")
    ok = True
    t0 = time.time()

    # 1. layout and counts
    need = ["points/pose_frame_to_bim.txt", "points/timestamps.txt", "images/timestamps.txt",
            "map/pose_map_to_bim.txt", "submap/pose_submap_to_bim.txt", "submap/data"]
    missing = [p for p in need if not os.path.exists(os.path.join(sdir, p))]
    if missing or not os.path.isdir(bim_dir):
        log(f"[demo] missing in {sdir}: {missing}, BIM dir {bim_dir} exists={os.path.isdir(bim_dir)}")
        log("[demo] RESULT: FAIL")
        return 1
    n_scan = count_lines(os.path.join(sdir, "points/timestamps.txt"))
    n_pose = count_lines(os.path.join(sdir, "points/pose_frame_to_bim.txt"))
    n_img = count_lines(os.path.join(sdir, "images/timestamps.txt"))
    pcd_dir = os.path.join(sdir, "points/data")
    n_pcd = len(os.listdir(pcd_dir)) if os.path.isdir(pcd_dir) else -1
    subs = sorted(f for f in os.listdir(os.path.join(sdir, "submap/data")) if f.endswith(".pcd"))
    exp = PAPER.get(session, (None, None, None))
    log(f"[demo] session {session}: scans(timestamps)={n_scan} frame-poses={n_pose} scan-pcds={n_pcd} "
        f"images={n_img} submaps={len(subs)}")
    log(f"[demo] paper Table II/III for {session}: scans={exp[0]} images={exp[1]} submaps(Number)={exp[2]}")
    counts_ok = (n_pose == n_scan and exp[2] in (None, len(subs)))
    log(f"[demo] counts vs paper: scans {'=' if n_scan == exp[0] else '!='} paper ({n_scan - (exp[0] or 0):+d}), "
        f"images {'=' if n_img == exp[1] else '!='} paper, submaps {'=' if len(subs) == exp[2] else '!='} paper")
    ok &= counts_ok

    T_sub = np.loadtxt(os.path.join(sdir, "submap/pose_submap_to_bim.txt")).reshape(4, 4)
    T_map = np.loadtxt(os.path.join(sdir, "map/pose_map_to_bim.txt")).reshape(4, 4)
    frames = np.loadtxt(os.path.join(sdir, "points/pose_frame_to_bim.txt"))
    distinct = len(np.unique(np.round(frames[:, 1:], 6), axis=0))
    log(f"[demo] pose_submap_to_bim == pose_map_to_bim: {np.allclose(T_sub, T_map)}; "
        f"distinct frame poses: {distinct} of {len(frames)} (1 = scans stored in the map frame)")

    # 2. ground truth vs BIM
    bim = load_bim(bim_dir)
    log(f"[demo] BIM {storey}: {len(bim.points)} sampled points ({time.time() - t0:.0f} s)")
    if max_sub > 0:
        subs = subs[:max_sub]
    rows = []
    bim_ds = feat = None
    if do_global:
        gvox = 0.5
        bim_ds = bim.voxel_down_sample(gvox)
        feat = fpfh(bim_ds, gvox)
    for name in subs:
        pc = o3d.io.read_point_cloud(os.path.join(sdir, "submap/data", name)).voxel_down_sample(VOXEL)
        i10, i20, med = inlier_stats(pc, bim, T_sub)
        p10, p20, pmed = inlier_stats(pc, bim, perturb(T_sub))
        row = dict(submap=name, points=len(pc.points), gt_in10=i10, gt_in20=i20, gt_median=med,
                   pert_in10=p10, pert_in20=p20, pert_median=pmed)
        ct, cr = icp_from_gt(pc, bim, T_sub)
        row.update(icp_dt=ct, icp_dr=cr,
                   ok=bool(med < MEDIAN_REQ and p20 < i20 and ct < ICP_T and cr < ICP_R))
        msg = (f"[demo] {name}: {len(pc.points):7d} pts  GT in<0.1m {i10:5.1%} in<0.2m {i20:5.1%} "
               f"median {med:.3f} m | perturbed(1m,5deg) in<0.2m {p20:5.1%} | ICP from GT moves "
               f"{ct:.3f} m {cr:.2f} deg | {'ok' if row['ok'] else 'BAD'}")
        if do_global:
            src = pc.voxel_down_sample(gvox)
            T_est = global_reg(src, bim_ds, feat, gvox)
            te, re = pose_error(T_est, T_sub)
            row.update(reg_te=te, reg_re=re, reg_ok=bool(te < 2.0 and re < 5.0))
            msg += f" | FPFH+RANSAC te {te:.2f} m re {re:.1f} deg"
        log(msg)
        rows.append(row)
    n_ok = sum(r["ok"] for r in rows)
    keys = ("gt_in10", "gt_in20", "gt_median", "pert_in20", "icp_dt", "icp_dr")
    mean = {k: float(np.mean([r[k] for r in rows])) for k in keys}
    log(f"[demo] GT summary over {len(rows)} submaps: mean in<0.1m {mean['gt_in10']:.1%}, in<0.2m "
        f"{mean['gt_in20']:.1%}, median dist {mean['gt_median']:.3f} m; min in<0.2m "
        f"{min(r['gt_in20'] for r in rows):.1%}; perturbed mean in<0.2m {mean['pert_in20']:.1%}; "
        f"mean ICP correction {mean['icp_dt']:.3f} m {mean['icp_dr']:.2f} deg (max {max(r['icp_dt'] for r in rows):.3f} m)")
    log(f"[demo] submaps consistent with the BIM: {n_ok}/{len(rows)}")
    if do_global:
        rec = np.mean([r["reg_ok"] for r in rows])
        log(f"[demo] stand-in FPFH+RANSAC global registration recall (te<2 m, re<5 deg): {rec:.1%} "
            f"(paper Table III, {session}: PHT / 3D-BBS, not comparable)")
    ok &= n_ok == len(rows)
    with open(os.path.join(out_dir, f"{session}_check.json"), "w") as f:
        json.dump(dict(session=session, scans=n_scan, images=n_img, submaps=len(subs), rows=rows), f, indent=1)
    log(f"[demo] per-submap results: {os.path.join(out_dir, session + '_check.json')} ({time.time() - t0:.0f} s)")
    log(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
