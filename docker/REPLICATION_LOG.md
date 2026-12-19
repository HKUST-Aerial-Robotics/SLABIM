---
venue: ICRA
year: 2025
repo: HKUST-Aerial-Robotics__SLABIM
url: https://github.com/HKUST-Aerial-Robotics/SLABIM
commit: d4cfc0b
paper: "SLABIM: A SLAM-BIM Coupled Dataset in HKUST Main Building"
languages: Python (placeholder scripts only)
ros: none (rosbags in the dataset are not used)
upstream_docker: none
replication_files: Dockerfile, docker/fetch_sample.sh, docker/slabim_demo.py
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: downloaded from the Hugging Face mirror BobH62/SLABIM (no login), BIM.zip 96 MB + calibration files + session 4F_Region3.zip 5.9 GB (3.4 GB kept without rosbags and images)
demo: "4F_Region3: counts vs paper Tables II/III, then all 27 submaps moved to the BIM frame with the GT pose and scored against points sampled from the 4F BIM meshes (inlier fraction, median distance, perturbed-pose control, ICP-from-GT correction)"
run_command: docker build -t osrr/hkust-aerial-robotics__slabim:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/hkust-aerial-robotics__slabim:demo
result: partial
result_detail: "4F_Region3 (5.9 GB, HF mirror): 5023 scans, 121 images, 27 submaps = paper Tables II/III; GT submap-to-BIM: median dist 0.053 m, 69.5% pts within 0.2 m (perturbed 1 m/5 deg: 35.5%), ICP from GT moves 0.052 m/0.20 deg mean; 25/27 pass the strict 0.10 m ICP check (2 move 0.146 m) so demo prints FAIL; repo eval scripts are empty stubs, PHT/3D-BBS (Table III) not run"
fixes: README SharePoint links dead, used public Hugging Face mirror; Open3D cannot read BIM walls.ply (polygon faces), own PLY reader with fan triangulation; repo tutorial/eval.py files are empty stubs, wrote own GT/BIM consistency check
image_size: 2.09 GB
build_minutes: 11
work_minutes: 85
date: "2026-12-19"
---

## Summary

SLABIM is a dataset paper: 12 handheld LiDAR/camera/IMU sessions in the HKUST main building coupled with the
building's BIM and ground-truth poses to the BIM frame. The repository itself holds only a README (download
links), a registration config and placeholder "tutorial" scripts whose evaluation classes are empty
(`RegEval.evaluate(): pass`, `class TrackEval: pass`, `class SemanticEval: pass`). The README SharePoint links are
dead ("Sorry, you cannot access this document"), but the authors' public Hugging Face mirror
(`BobH62/SLABIM`, linked by the authors in issue #2, no login, not gated) has everything. I downloaded the BIM
and the smallest session, 4F_Region3 (5.9 GB), and built a CPU-only Open3D image whose demo checks the session
against the paper and the BIM. Counts match the paper exactly (5023 scans, 121 images, 27 submaps), and the
ground-truth pose puts the submaps on the BIM with a median point-to-BIM distance of 5.3 cm. The paper's
registration baselines (Pose Hough Transform, 3D-BBS; Table III) are not in this repository (PHT lives in
LiDAR2BIM-Registration, which is written for the older LiBIM-UST layout) and were not run, so the result is
`partial`.

## Repository

- `README.md`: dataset description and tree, SharePoint download links (all three dead).
- `tutorial/misc/config.py`: EasyDict YAML loader + logger; `tutorial/{registration,pose_tracking,semantic_mapping}/eval.py`: empty stubs.
- `config/5F/5f_region_01.yaml`: parameters of the LiDAR-to-BIM registration method (separate repo).
- No build system, no tests, no Docker files. Commit d4cfc0b.

## Steps

1. Read the README and the scripts: the "tools" are stubs, so there is no upstream evaluation to run.
2. Data: `curl` on the three SharePoint folder links returns HTTP 200 with an error page, "Sorry, you cannot access
   this document. Please contact the person who shared it with you." Issues #7, #13, #14 report the same. Issue #2
   (author reply) and #13 point to https://huggingface.co/datasets/BobH62/SLABIM (gated: false). Session zips are
   5.9 to 40.6 GB; 4F_Region3 is the smallest (5.9 GB). Listed the remote zip via HTTP range requests first, then
   downloaded `BIM.zip` (96 MB), `calibration_files/*`, `sensor_data/4F_Region3.zip` (5.9 GB). Unzipped without
   rosbags and image data (3.4 GB kept).
3. Data format: `pose_submap_to_bim.txt` and `pose_map_to_bim.txt` are one identical 4x4 matrix; every line of
   `pose_frame_to_bim.txt` (`t x y z qx qy qz qw`) holds that same pose. The mirror's sensor data was uploaded on
   2025-02-26, before the change the authors describe in issue #4 (2025-03-21): in this older version the scans are
   stored in the map frame, not the ego frame. The updated data with per-frame poses was linked only on SharePoint, which is now dead.
4. `Dockerfile`: `python:3.10-slim-bookworm`, Open3D 0.18.0, numpy<2, scipy, easydict, pyyaml; non-root user;
   `OMP_NUM_THREADS=3`. Build about 11 min (slow Debian mirror for libgl1/mesa). Every container ran with
   `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void` (the host GPU was down; nothing here needs it). No compilation,
   so no parallel make jobs.
5. First demo run: `Read PLY failed: A polygon in the mesh could not be decomposed into triangles` for
   `BIM/4F/mesh/walls.ply` (Rhino 7 export with polygon faces), so the walls were missing and only 32% of
   points were within 0.2 m. Added a small binary-PLY reader with fan triangulation in `slabim_demo.py`. Walls
   then load (755,676 triangles), and the median distance drops from 0.68 m to 0.058 m.
6. A fixed inlier-fraction threshold does not work: furniture, ceilings and clutter are not in the BIM, so about
   30% of points are always far from it. I changed the per-submap check, before the full run, to: median distance < 0.10 m, GT
   better than a 1 m / 5 deg perturbed pose, and a local point-to-plane ICP started at GT (BIM cropped to the submap
   +2 m, 0.1 m voxels) moves the pose by < 0.10 m and < 1 deg.
7. Full run on all 27 submaps (21.6 min on 3 CPUs): 25/27 pass, and submaps 000018/000019 fail the ICP criterion
   (0.146 m, 0.42 deg). I left the threshold unchanged, so the demo prints `RESULT: FAIL`.
8. Optional `SLABIM_GLOBAL_REG=1`: Open3D FPFH + RANSAC + ICP of each submap against the whole 4F BIM. This is a
   naive stand-in, not the paper's PHT or 3D-BBS. Ran it on 5 submaps: 0/5 within 2 m / 5 deg (see Result).

## Result

```
[demo] session 4F_Region3: scans(timestamps)=5023 frame-poses=5023 scan-pcds=5023 images=121 submaps=27
[demo] paper Table II/III for 4F_Region3: scans=5023 images=121 submaps(Number)=27
[demo] counts vs paper: scans = paper (+0), images = paper, submaps = paper
[demo] pose_submap_to_bim == pose_map_to_bim: True; distinct frame poses: 1 of 5023 (1 = scans stored in the map frame)
[demo] BIM walls: 755676 triangles, area 90767 m2, 36306651 pts
...
[demo] BIM 4F: 61286535 sampled points (8 s)
[demo] 000000.pcd:   93385 pts  GT in<0.1m 61.7% in<0.2m 66.9% median 0.058 m | perturbed(1m,5deg) in<0.2m 32.5% | ICP from GT moves 0.036 m 0.17 deg | ok
...
[demo] 000018.pcd:   86754 pts  GT in<0.1m 66.0% in<0.2m 70.4% median 0.047 m | perturbed(1m,5deg) in<0.2m 33.8% | ICP from GT moves 0.144 m 0.42 deg | BAD
[demo] 000019.pcd:   85196 pts  GT in<0.1m 66.8% in<0.2m 70.6% median 0.046 m | perturbed(1m,5deg) in<0.2m 33.5% | ICP from GT moves 0.146 m 0.42 deg | BAD
...
[demo] 000026.pcd:   60327 pts  GT in<0.1m 76.3% in<0.2m 80.3% median 0.040 m | perturbed(1m,5deg) in<0.2m 29.7% | ICP from GT moves 0.032 m 0.12 deg | ok
[demo] GT summary over 27 submaps: mean in<0.1m 64.4%, in<0.2m 69.5%, median dist 0.053 m; min in<0.2m 64.5%; perturbed mean in<0.2m 35.5%; mean ICP correction 0.052 m 0.20 deg (max 0.146 m)
[demo] submaps consistent with the BIM: 25/27
[demo] RESULT: FAIL
```

Comparison with the paper:
- Table II (4F-Region3: 5023 scans, 121 images) and the Table III "Number" column (27) match the data exactly.
- Table III reports 100.0% recall for both PHT (517.1 ms) and 3D-BBS (2523.4 ms) on 4F_Region3. Neither method is
  in this repository, so it was not reproduced. The naive FPFH+RANSAC+ICP stand-in got 0/5
  on submaps 000000-000004 (translation errors 93-166 m against the whole-floor BIM), so it is useless as a
  substitute. It is reported only and is not part of the PASS criterion: that 5-submap run printed `RESULT: PASS`
  because its 5 GT checks passed.
- Pose tracking (no numbers in the paper) and semantic mapping (Table IV, FM-Fusion with a GPU and foundation
  models) were not attempted.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__SLABIM.git
cd HKUST-Aerial-Robotics__SLABIM
docker build -t osrr/hkust-aerial-robotics__slabim:demo .
mkdir -p <data>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data osrr/hkust-aerial-robotics__slabim:demo \
    bash /slabim/docker/fetch_sample.sh /data 4F_Region3          # 5.9 GB download
docker run --rm --cpus=3 -v <data>:/data:ro osrr/hkust-aerial-robotics__slabim:demo   # ~22 min on 3 CPUs
# options: -e SLABIM_MAX_SUBMAPS=2 (quick), -e SLABIM_GLOBAL_REG=1 (FPFH+RANSAC stand-in),
#          -e SLABIM_OUT=/out -v <out>:/out (per-submap JSON)
```

## Limitations / notes

- The repo's evaluation code (`tutorial/*/eval.py`) is empty, so the demo is my own consistency check of the
  dataset, not upstream code.
- The Hugging Face sensor data dates from 2025-02-26: per-frame poses are all identical (scans in the map frame),
  which issue #4 (2025-03-21) says was later changed. The newer version was only on SharePoint, which is now dead.
- The 0.10 m ICP threshold was fixed before the full run and was not relaxed afterwards. Submaps 18/19 move 0.146 m
  under ICP against the as-designed BIM. This may be real as-built vs. BIM deviation or ICP sliding in a corridor;
  I did not investigate further.
- The paper gives no success thresholds for registration recall; the stand-in uses te < 2 m and re < 5 deg.
- Only one of 12 sessions (the smallest) was tested; the others are 6.5 to 40.6 GB each.
- CPU only (host GPU unavailable); nothing in this replication needs a GPU.

## Reviewer note (2026-12-19)
Verified against the run log kept by the replicator: the summary line (27 submaps, mean in<0.2 m 69.5%, median 0.053 m, perturbed 35.5%, mean ICP correction 0.052 m / 0.20 deg, max 0.146 m), the 25/27 consistency line and the final `[demo] RESULT: FAIL`. Upstream `tutorial/{registration,pose_tracking,semantic_mapping}/eval.py` are 198/25/28-byte stubs. Partial stands: the dataset was fetched from the authors' public Hugging Face mirror (SharePoint links dead) and checked against the BIM with the agent's own consistency test. None of the paper's Table III/IV methods (PHT, 3D-BBS, FM-Fusion) was run, because they are not in this repo. The default demo ends in FAIL under the pre-set 0.10 m ICP criterion (submaps 18/19 move 0.146 m); the criterion was fixed before the full run, and this is reported as is.
