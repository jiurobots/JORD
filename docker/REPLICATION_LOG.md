---
venue: ICRA
year: 2025
repo: jiurobots__JORD
url: https://github.com/jiurobots/JORD
commit: 996ac7f
paper: "JORD: A Benchmark Dataset for Off-Road LiDAR Place Recognition and SLAM"
languages: C++ (ROS 1 catkin, PCL, OpenCV, Eigen), Python (evaluation scripts)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/evaluate_pr.py, docker/fetch_boreas_subset.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: substitute for JORD (Baidu Netdisk, login needed): 725 keyframes of Boreas boreas-2020-11-26-13-58 from the public S3 bucket, 3.7 GB fetched, 247 MB kept as 16-ring PCDs + Applanix GT"
demo: "jm_lcd runs 9 place-recognition descriptors (SC, ISC, M2DP, Iris, CSSC, NDD, ESF, BoW3D, NDTMC) over a JORD-layout sequence; the authors' PRLine.py gives max F1 against a 4 m loop ground truth"
run_command: "docker build -t osrr/jiurobots__jord:demo . && docker run --rm --cpus=3 -u $(id -u):$(id -g) -v <data>:/data osrr/jiurobots__jord:demo python3 /opt/jord/docker/fetch_boreas_subset.py /data && docker run --rm --cpus=3 -v <data>:/data:ro osrr/jiurobots__jord:demo"
result: partial
result_detail: "JORD data not downloadable (Baidu Netdisk login) and paper not openly available, so no paper numbers compared; on a 725-frame Boreas substitute (131 revisit queries) all 9 descriptors ran, max F1 SC 0.905, ISC 0.953, Iris 0.981, CSSC 0.895, NDD 0.922, NDTMC 0.811, ESF 0.274, M2DP 0.054, BoW3D 0.000 (1 loop reported); [demo] RESULT: PASS (SC >= 0.5) in 2 runs, identical except ESF (0.274 / 0.288, random sampling)"
fixes: "snapshots.ros.org 403 -> packages.ros.org with current ros.key; hard-coded input/output folders (/mnt/1t/dataset/JORD/jord_pcd, /home/jlurobot/.../results, /home/liaolizhou/.../data) mapped by symlinks in the image; only Place_Recognition_Frame built (LiDAR_SLAM is zip archives); substitute data in JORD layout made by docker/fetch_boreas_subset.py; BoW3D score (matched keypoints, larger is better) negated before PRLine's distance sweep"
image_size: 4.0 GB
build_minutes: 2
work_minutes: 90
date: "2026-12-21"
---

## Summary

Partial. JORD is a dataset paper: an off-road VLP-16 / IMU / GNSS dataset plus a benchmark
of LiDAR place-recognition descriptors and LiDAR SLAM systems on it. The repository holds the
place-recognition benchmark code (`Place_Recognition_Frame`, executable `jm_lcd`, nine
handcrafted descriptors and the authors' PR/F1 scripts) and zip archives of third-party SLAM
systems. The dataset is only on Baidu Netdisk, which needs a logged-in account to download,
and the paper is not on arXiv or any open page I could find, so neither the paper's data
nor its numbers were available.

What was shown: the benchmark code builds in ROS Noetic (CPU only) and runs every descriptor
end to end on a freely downloadable substitute sequence in exactly the JORD on-disk layout
(725 keyframes from the public Boreas dataset, reduced to 16 rings like a VLP-16, loop ground
truth made with the authors' 4 m rule). Scored with the authors' `PRLine.py`, Scan Context
reaches max F1 0.905 and the [demo] PASS criterion (SC max F1 >= 0.5, fixed before the run) is
met. The numbers are not comparable with the paper: different data (urban driving, not
off-road), and the paper's tables could not be read.

## Repository

- `Place_Recognition_Frame/`: catkin package `JM_LCD`. `src/jm_lcd.cpp` parses
  `-d KITTI|JORD -s <seq> -n <descriptor>` and calls `LCDManager::JORD_<desc>` in
  `src/lcd_manager.cpp`, which reads `/mnt/1t/dataset/JORD/jord_pcd/<seq>/*.pcd` in numeric
  order and writes `frame best_match score` to
  `/home/jlurobot/catkin_ws/src/JM_LCD/results/<DESC>_JORD_<seq>.txt` (all paths hard-coded).
  Descriptors in `include/`: SC, ISC, SC_I, M2DP, Iris, CSSC, NDD, ESF, BoW3D/LinK3D, NDTMC.
- `Place_Recognition_Frame/scripts/JORD_getLoopGT.cpp`: loop ground truth, every frame within
  4 m in x-y (`dis <= 16.0` on squared distance). `scripts/PRLine.py`: `read_gt` keeps only
  matches more than 50 frames earlier; `calculate_PR` sweeps 1000 thresholds over the score
  column and prints the max F1.
- `LiDAR_SLAM/`: zips of LeGO-LOAM, LIO-SAM, FAST_LIO, loam_velodyne, Light-LOAM and the JORD
  player `pkg2.1`. Not built here (third-party baselines; they need JORD recordings).
- No Dockerfile, no tests, no bundled data. README dataset link: Baidu Netdisk with an
  extraction code.

## Steps

1. Read README and sources. Searched for the paper (title, "JORD" + off-road LiDAR): not on
   arXiv or any open page; only the IEEE DOI. No paper numbers available.
2. Data: `curl` on the Baidu link lands on the "请输入提取码" (enter extraction code) page;
   downloading from Baidu Netdisk needs a logged-in account, which the rules forbid. KITTI
   (the other dataset `jm_lcd` supports) needs registration.
3. Chose a free substitute with ground truth and revisits: Boreas (public S3 bucket, no
   account). Sequence `boreas-2020-11-26-13-58` (9984 scans, 7.9 km, Applanix poses). With
   keyframes every 3 m there are 2275 frames, 11 GB; the revisits are concentrated in the
   first ~115 keyframes and the last ~400, so keyframes [0,300) + [1850,2275) were kept
   (725 frames). The 128-ring Alpha Prime scans were reduced to the 16 rings closest to the
   VLP-16 elevations (kept ring elevations -16.0, -13.6, -10.4, -9.2, -7.2, -5.0, -3.0, -1.0,
   1.0, 3.0, 5.0, 7.0, 8.4, 9.7, 11.8, 15.0 deg) and cropped to 100 m, written as binary PCD
   (x y z intensity). Loop GT made with the authors' rule (4 m x-y). 131 frames have a true
   revisit more than 50 frames earlier.
4. Pass criterion, written into `docker/run_demo.sh` before the first run: every descriptor
   writes one result line per frame, and Scan Context reaches max F1 >= 0.5 (PRLine.py).
5. Dockerfile: `ros:noetic-perception-focal`; its snapshots.ros.org apt source answers 403,
   replaced with packages.ros.org and the current ros.key. Added
   `libboost-program-options-dev libopencv-dev python3-matplotlib`. `catkin_make -j3` built
   `jm_lcd` first time (47 warnings, no errors). The first build
   failed only at my own `chmod docker/*.sh` because the script did not exist yet.
   Hard-coded paths are mapped with symlinks in the image (`/mnt/1t/dataset/JORD/jord_pcd ->
   /data/jord_pcd`, `.../JM_LCD/results -> /results`, NDTMC's debug folder
   `/home/liaolizhou/Myproject_copy/data` created world-writable). Runs as non-root `jord`.
6. Fetch: first attempt with 8 download threads ran at ~1.2 MB/s; restarted (resumable) with
   24 threads inside the container (script bind-mounted; the image was rebuilt afterwards so it
   contains the same version), 725/725 scans in ~18 min.
7. Demo run 1: all 9 descriptors ran to completion; Iris took 789 s (brute force
   over all previous frames), the rest 2-66 s. Evaluation by `docker/evaluate_pr.py`, which
   imports the authors' `PRLine.py` and uses its `read_gt`, `read_result` and `calculate_PR`.
   BoW3D writes the number of matched keypoints (larger is better) where the others write a
   distance; its scores are negated before the sweep. BoW3D reported a loop for 1 of 725
   frames (671 -> 53, false), so its F1 is 0.
8. Demo run 2: same PASS; only ESF differs (see Result).

Container limits: every container ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`;
`catkin_make -j3`.

## Result

Run 1 (demo output):

```
[demo] sequence 01: 725 point clouds, ground truth /data/jord_gt/lcd_gt_01.txt
[demo] SC: exit 0, 725/725 result lines, 2 s
[demo] ISC: exit 0, 725/725 result lines, 53 s
[demo] M2DP: exit 0, 725/725 result lines, 31 s
[demo] Iris: exit 0, 725/725 result lines, 789 s
[demo] CSSC: exit 0, 725/725 result lines, 2 s
[demo] NDD: exit 0, 725/725 result lines, 8 s
[demo] ESF: exit 0, 725/725 result lines, 7 s
[demo] BoW3D: exit 0, 725/725 result lines, 28 s
[demo] NDTMC: exit 0, 725/725 result lines, 66 s
[eval] SC     frames=725 revisit_queries=131 maxF1=0.905 recall@100%P=0.748
[eval] ISC    frames=725 revisit_queries=131 maxF1=0.953 recall@100%P=0.664
[eval] M2DP   frames=725 revisit_queries=131 maxF1=0.054 recall@100%P=0.008
[eval] Iris   frames=725 revisit_queries=131 maxF1=0.981 recall@100%P=0.634
[eval] CSSC   frames=725 revisit_queries=131 maxF1=0.895 recall@100%P=0.809
[eval] NDD    frames=725 revisit_queries=131 maxF1=0.922 recall@100%P=0.824
[eval] ESF    frames=725 revisit_queries=131 maxF1=0.274 recall@100%P=0.008
[eval] BoW3D  frames=725 revisit_queries=131 maxF1=0.000 recall@100%P=0.000
[eval] NDTMC  frames=725 revisit_queries=131 maxF1=0.811 recall@100%P=0.221
[demo] SC max F1 = 0.905 (threshold 0.5)
[demo] RESULT: PASS
```

Run 2: same timings within 1 s and the same [eval] lines and PASS, except ESF
maxF1=0.288 (run 1: 0.274). All result files are byte-identical between runs except
`ESF_JORD_01.txt` (checked with `cmp`); PCL's ESF descriptor samples point triplets at random.

| Descriptor | max F1, Boreas substitute (ours) | Paper (JORD) |
| --- | --- | --- |
| SC | 0.905 | not available |
| ISC | 0.953 | not available |
| Iris | 0.981 | not available |
| CSSC | 0.895 | not available |
| NDD | 0.922 | not available |
| NDTMC | 0.811 | not available |
| ESF | 0.274 (run 2: 0.288) | not available |
| M2DP | 0.054 | not available |
| BoW3D | 0.000 | not available |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jiurobots__JORD.git
cd jiurobots__JORD
docker build --progress=plain -t osrr/jiurobots__jord:demo .
mkdir -p <data>
# about 3.7 GB downloaded from the public Boreas S3 bucket, 247 MB kept
docker run --rm --cpus=3 -u $(id -u):$(id -g) -v <data>:/data \
    osrr/jiurobots__jord:demo python3 /opt/jord/docker/fetch_boreas_subset.py /data
# all descriptors (about 17 min on 3 CPUs, Iris takes 13 of them)
docker run --rm --cpus=3 -v <data>:/data:ro --name osrr_jord osrr/jiurobots__jord:demo
# a subset
docker run --rm --cpus=3 -e DESCRIPTORS="SC ISC CSSC" -v <data>:/data:ro osrr/jiurobots__jord:demo
```

On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`. With
the real JORD data, put `jord_pcd/<seq>/*.pcd` and `jord_gt/lcd_gt_<seq>.txt` (from
`scripts/JORD_getLoopGT.cpp`) in `<data>` and pass `-e SEQ=<seq>`.

## Limitations / notes

- Not the paper's data: Boreas is urban/suburban driving with a 128-ring sensor reduced to
  16 rings, not off-road VLP-16 data. The paper's claim (descriptors degrade in off-road
  scenes) is not tested.
- No paper numbers were compared: the paper is not openly available, so the table above has
  no paper column values. Is the paper's metric also max F1 from `PRLine.py`? Assumed from the
  repo's scripts, not confirmed.
- The substitute subset is two segments of one drive (keyframes [0,300) and [1850,2275)), so
  frame 300 follows frame 299 with a jump; this does not affect the 50-frame exclusion.
- All 131 revisits in this subset are in the opposite driving direction (heading difference
  > 90 deg at the nearest true match, computed from the Applanix headings). M2DP, ESF and BoW3D score low here. Is
  that due to reverse revisits, to the 16-ring point density (BoW3D/LinK3D was designed for
  64-beam KITTI scans), or to both? Not investigated.
- `jm_lcd` sequences are restricted to 01-05 for JORD (`src/jm_lcd.cpp`), so the substitute is
  stored as sequence 01. NDTMC runs the "Force" (brute-force) variant, as in the source.
- The LiDAR SLAM part (LeGO-LOAM, LIO-SAM, FAST_LIO, loam_velodyne, Light-LOAM, pkg2 player)
  was not built or run: it consists of third-party archives and needs JORD recordings.
- Evidence (build, fetch and run logs, and the result files of both runs) was kept on the
  replication host; it is not part of this repository.

## Reviewer note (2026-12-21)

Checked: the run 1 log prints the nine `[eval]` lines (725 frames, 131 revisit queries; max F1 SC 0.905, ISC 0.953, M2DP 0.054, Iris 0.981, CSSC 0.895, NDD 0.922, ESF 0.274, BoW3D 0.000, NDTMC 0.811) and `RESULT: PASS`; the run 2 log gives ESF 0.288 and `RESULT: PASS`.

The result stays `partial`: the JORD data is behind a Baidu Netdisk login and no paper numbers were compared; the run uses substitute Boreas data reduced to 16 rings, and the pass criterion (SC max F1 ≥ 0.5, all descriptors complete) is the agent's own. The SLAM half of the repo was not built. The BoW3D, M2DP and ESF results were not investigated and say nothing about those methods on JORD.
