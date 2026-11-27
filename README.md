# ORB-SLAM3 + KLT: hybrid stereo tracking

This is a fork of [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) (V1.0) in which most frames are tracked with
**KLT optical flow instead of ORB features**. ORB features are extracted only when a frame becomes a keyframe. All
other frames follow the map points of the previous frame with pyramidal Lucas-Kanade and reuse ORB-SLAM3's own pose
optimization. Local mapping, loop closing, map merging and the Atlas are unchanged.

The goal is to cut the per-frame tracking cost (ORB extraction and descriptor matching take most of ORB-SLAM3's
~25–35 ms per stereo frame) while keeping the accuracy of the full system. The work targets **rectified stereo**
(pinhole) cameras, which is the only evaluated mode. Monocular keeps a KLT path from an earlier version of this fork
that was not evaluated; RGB-D, inertial and fisheye stereo (two-camera) modes run the vanilla tracker.

## How it differs from vanilla ORB-SLAM3

Vanilla ORB-SLAM3 runs the same pipeline on every frame:

```
every frame:  ORB extraction (L+R) → stereo matching → motion model / ref. KF matching → local map tracking → keyframe?
```

The hybrid splits frames into two kinds:

```
keyframe:     ORB extraction (L+R) → stereo matching → local map tracking → new keyframe → Local Mapping
KLT frame:    KLT of the last frame's map points (L→L, then L→R for depth) → pose optimization
              [Design C only: + align local map points by patch alignment]
              → too few points left?  → this frame extracts ORB and becomes a keyframe
```

Main parts of the implementation:

- **`KLTTracker`** (`include/KLTTracker.h`, `src/KLTTracker.cc`, new): pyramidal LK on the left image with a
  forward-backward check, a left→right KLT for stereo depth, optional global brightness compensation, and the
  start point predicted by the constant-velocity model.
- **`Frame`**: a constructor that builds a frame from KLT tracks (keypoints, depth and map point links, no
  descriptors), marked by `mbIsKLTFrame`.
- **`Tracking`**: decides per frame between a KLT frame and an ORB frame, applies the keyframe rule below, and
  re-processes a KLT frame with ORB when it has too few inliers (so a weak KLT frame never ends tracking on its own).
  With `KLT.LocalMapAlignment: 1` it also runs the SVO-style alignment of local map points (Design C).
- **`Examples/Stereo/EuRoC.yaml`**: a `KLT.*` parameter block (see below).

### Three designs

The fork went through three keyframe designs. They are compared in the results below.

| | Keyframe rule (when a KLT frame turns into an ORB keyframe) | Where |
|---|---|---|
| **A: fixed thresholds** | Fewer than `MinInliers` tracked points, or more than `MaxFrames` frames since the last ORB frame | commit `0f4149d` (historical) |
| **B: relative** | Fewer than `MinTrackedRatio` × the points of the last ORB frame are tracked (r = 0.7), or fewer than `MinInliers` inliers | tag `klt-before-svo`, `KLT.LocalMapAlignment: 0` |
| **C: patch alignment** | Like B, but KLT frames also find more local map points by aligning the affine-warped patch of the keyframe that observed them (as in SVO). A keyframe is made when the tracked ratio drops and local mapping is idle (or the ratio drops below `WeakTrackedRatio`) | `master`, `KLT.LocalMapAlignment: 1` (default) |

Design A lost tracking at the switch from KLT back to ORB: during long KLT runs no keyframes are added, so the map
around the new view is too sparse. B fixes this by tying the keyframe rule to the share of points lost, as ORB-SLAM3
itself does. C keeps more points per KLT frame, so it needs far fewer keyframes.

### Parameters (`KLT.*` in the settings file)

| Parameter | Default | Meaning |
|---|---|---|
| `LocalMapAlignment` | 1 | 1 = Design C (patch alignment), 0 = Design B |
| `MinInliers` | 30 | A KLT frame needs at least this many tracked points and pose inliers, otherwise it is redone with ORB |
| `MinTrackedRatio` | 0.7 | Keyframe when fewer than this share of the last keyframe's points are tracked |
| `WeakTrackedRatio` | 0.5 | (C) Keyframe even when local mapping is busy below this share |
| `MapAlignBelowRatio` | 0.9 | (C) Run the map alignment only below this tracked share |
| `MapCellSize` / `MapSearchRadius` / `MapMaxResidual` | 20 / 8.0 / 12.0 | (C) One aligned point per cell (px), search radius (px), max. mean intensity residual |
| `MaxPoints` | 200 | Track at most this many points (one per grid cell first; 0 = all) |
| `MotionPrediction` | 1 | Start KLT at the position predicted by the constant-velocity model |
| `BrightnessCompensation` | 1 | Compensate global brightness changes between frames and between left and right |
| `StereoDepth` | 1 | Depth of tracked points from a left→right KLT (1) or from the map points only (0) |
| `Levels` / `WinSize` / `FBThreshold` / `MinEigThreshold` | 3 / 21 / 1.0 / 1e-4 | OpenCV `calcOpticalFlowPyrLK` settings and the forward-backward error limit (px) |

## Results

Stereo, viewer on, 5 runs per setting (vanilla V2_03: 12 runs), median of the runs. The EuRoC sequences were played
from ROS 2 bags in real time through the ORB-SLAM3 ROS 2 stereo node; KITTI ran with `stereo_kitti` from disk. APE is
the RMSE of the position error after SE(3) alignment, computed with [evo](https://github.com/MichaelGrupp/evo). The
machine was a Ryzen 7 4800H on AC power with the CPU clock capped at 2.9 GHz. Tracking time includes ORB extraction.

### EuRoC MAV

| Sequence | APE RMSE [m] vanilla / B / C | Tracking [ms/frame] vanilla / B / C | Keyframes vanilla / B / C |
|---|---|---|---|
| MH_01_easy | 0.040 / **0.035** / 0.048 | 27.4 / 14.8 / **8.5** | 157 / 196 / 55 |
| MH_03_medium | 0.033 / **0.026** / 0.052 | 27.2 / 17.1 / **9.3** | 188 / 265 / 64 |
| MH_05_difficult | 0.061 / **0.048** / 0.075 | 26.8 / 12.3 / **8.8** | 297 / 190 / 81 |
| V1_02_medium | 0.036 / **0.024** / 0.030 | 23.7 / 22.9 / **10.6** | 114 / 398 / 78 |
| V1_03_difficult | **0.062** / 0.131 / 0.253 | 23.3 / 22.2 / **11.8** | 201 / 607 / 195 |
| V2_03_difficult\* | 1.632 / 0.991 / **0.671** | 22.2 / 19.5 / **14.2** | 402 / 495 / 317 |

\* All three lose tracking on V2_03 without an IMU (several maps), so its APE mainly shows how much of the run survives.

### KITTI odometry

| Sequence | APE RMSE [m] vanilla / B / C | Tracking [ms/frame] vanilla / B / C | Frame rate [fps] vanilla / B / C |
|---|---|---|---|
| 00 | **1.21** / 1.35 / 1.46 | 36.5 / 35.1 / **14.4** | 27 / 28 / **70** |
| 05 | **0.89** / 1.00 / 1.29 | 37.4 / 33.6 / **13.6** | 27 / 30 / **73** |
| 07 | **0.46** / 0.49 / 1.38 | 34.9 / 29.3 / **13.4** | 29 / 34 / **75** |

### Summary

- **Design B** matches or beats vanilla accuracy on 5 of 6 EuRoC sequences and is within ~10% on KITTI. It tracks up to
  2× faster on smooth sequences, but it inserts more keyframes, so local mapping does more work.
- **Design C** is the cheapest: about 2.5–3× faster tracking than vanilla, ~2.6× the frame rate on KITTI, and fewer
  keyframes than vanilla everywhere. It is less accurate on easy and fast-rotating sequences (V1_03) and did not close
  the loop on KITTI 07 (0 of 5 runs, vanilla 4 of 4, B 5 of 5).
- **Open problem:** Design C inserts too few keyframes. The patch alignment hides the change of view, so the
  ratio-based keyframe rule waits too long.

## Building

Same dependencies as ORB-SLAM3 V1.0: C++14, OpenCV ≥ 4.4 (the KLT uses the `video` module), Eigen3, Pangolin, and the
bundled DBoW2, g2o and Sophus. Tested on Ubuntu 22.04 with ROS 2 Humble.

```bash
git clone https://github.com/terrencealviantos/ORB_SLAM_3_KLT.git
cd ORB_SLAM_3_KLT
chmod +x build.sh
./build.sh
```

`build.sh` builds the third-party libraries, unpacks the vocabulary and builds `lib/libORB_SLAM3.so` and the examples.
Add `CXXFLAGS="-DREGISTER_TIMES"` before `./build.sh` to get ORB-SLAM3's timing statistics (`ExecMean.txt`,
`TrackingTimeStats.txt`) at shutdown.

## Running

### EuRoC (stereo)

Download a sequence in ASL format from the [EuRoC MAV dataset](https://projects.asl.ethz.ch/datasets/euroc-mav/) and run:

```bash
./Examples/Stereo/stereo_euroc Vocabulary/ORBvoc.txt Examples/Stereo/EuRoC.yaml \
    /path/to/MH_01_easy Examples/Stereo/EuRoC_TimeStamps/MH01.txt
```

The trajectory is written to `CameraTrajectory.txt` (EuRoC format) in the working directory.

### KITTI (stereo)

The KITTI settings files still hold an outdated `KLT.*` block. Copy the `KLT.*` block from `Examples/Stereo/EuRoC.yaml`
into `Examples/Stereo/KITTI00-02.yaml` (or `KITTI03.yaml`, `KITTI04-12.yaml`) first, then run:

```bash
./Examples/Stereo/stereo_kitti Vocabulary/ORBvoc.txt Examples/Stereo/KITTI00-02.yaml /path/to/kitti/sequences/00
```

### Choosing a design

Edit the `KLT.*` block of the settings file:

- **Design C** (default): `KLT.LocalMapAlignment: 1`
- **Design B**: `KLT.LocalMapAlignment: 0`. The published Design B numbers come from tag `klt-before-svo`
  (`git checkout klt-before-svo`) with `KLT.MinInliers: 30` and `KLT.MinTrackedRatio: 0.7`.

### ROS 2

The EuRoC results were recorded with the stereo node of an ORB-SLAM3 ROS 2 wrapper built against this library, with
`camera/left` and `camera/right` remapped to `/cam0/image_raw` and `/cam1/image_raw` of the EuRoC bags. Any wrapper
that links `libORB_SLAM3.so` and calls `System::TrackStereo` works unchanged, because all changes are inside the library.

## License and credit

ORB-SLAM3 is by Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M. M. Montiel and Juan D. Tardós
(University of Zaragoza) and is released under [GPLv3](LICENSE). This fork keeps that license. If you use it, please
cite ORB-SLAM3:

```bibtex
@article{ORBSLAM3_TRO,
  title={{ORB-SLAM3}: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map {SLAM}},
  author={Campos, Carlos AND Elvira, Richard AND G\'omez Rodr\'iguez, Juan J. AND Montiel, Jos\'e M. M. AND Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={37},
  number={6},
  pages={1874-1890},
  year={2021}
}
```

The original ORB-SLAM3 instructions are in [Dependencies.md](Dependencies.md) and [Changelog.md](Changelog.md).
