# How the Lynx M20's Point-LIO values were chosen (2026-11, robot01)

A dated record, not a procedure: the measurements and replays behind four values in
`src/syncai_pointlio/params/models/m20.yaml` — `satu_acc`, the `r_il` / `t_il` extrinsic,
`lidar_filter_num` and `dense_filter_num`. The values themselves, and what has to change with
them, are in that file; this is why they are what they are, as it stood when each was set. It is
not kept up to date: a later calibration is a new file beside this one.

Until 2026-11-29 all of this was comment in `m20.yaml` itself. How the M20's merged cloud is cut
into scans (`lidar_time_field`, the `lidar_merge_*` / `lidar_source_*` keys) is in
`src/syncai_pointlio/README.md`, "A cloud of two lidars", with its own bags and replays.

The bags, all robot01:

| Bag | What it is |
|---|---|
| 2026-11-24, 816 s | `/LIDAR/POINTS_UDP` and `/IMU` while driven on one floor; 8156 lidar messages |
| 2026-11-24, 90 s of `/IMU` | Driven back and forth and turned |
| 2026-11-25, `dp_1125` | One floor up a switchback stair and back down |

## `satu_gyro` 35.0, `satu_acc` 150.0

An axis at or over these is left out of the IMU update. **The IMU's range is not known**, so
neither is set from a datasheet: both sit above everything the IMU was seen to read.

On the flat (2026-11-24, the 90 s of `/IMU`): no axis clipped (every extreme was seen once), `|a|` up to 31.2 m/s² (3.18 g, on z) and `|w|` up to 1.47 rad/s.
`satu_acc` was 39.0 (4 g), the G23's, until 2026-11-26.

Over stairs the accelerometer reads far more, and still does not clip. On `dp_1125`, `az` peaked
at 61–80 m/s², each impact about 15 ms wide with no flat top. At 39:

- 123 of those samples were dropped, all of them on the stairs, all of them real readings;
- the descent diverged: the effective share fell to 60 %, and the map's track ended 12.8 m from
  where it had started.

Replayed with 150 (both runs also had the beam-angle correction described under `r_il` below),
the descent no longer diverged: effective share ≥ 73 %, and `|ba|` at the end 0.06 against 0.34.

150 is a ceiling above everything seen, not the part's clip. Replace it with the datasheet's range
minus a margin once DEEP Robotics gives one.

## `t_il` and `r_il`

IMU ← lidar: `p_imu = r_il · p_lidar + t_il`. The cloud is in the vendor's `base_link`
(`lidar_link` is an identity from it).

### `t_il` = −`r_il` · `imu_site`

DEEP Robotics' own MJCF of the M20 (`sdk_deploy`'s `M20_description/m20_mjcf/mjcf/M20.xml`, the
model their controller is trained and simulated on) puts the accelerometer and gyro on an
`imu_site` at (0.0632, −0.0268, 0.0435) in `base_link`, unrotated. So `t_il` is minus that, turned
by `r_il` — under 1 mm of difference from the unrotated value.

Not the `imu` of the vendor's `/tf_static`, (−0.026, 0, 0.042), which was used until the MJCF was
found: that tree is an integrator's template (robotPF's `layout.urdf`, with other vendors' frame
names in it). **Not measured on the robot either.** What the data does say is that the axes are
the body's: at rest gravity reads along +z (`a` = −1.07, 0.04, 9.71 with the body pitched ~6°).

### `r_il` = Exp((−0.39°, +0.47°, 0))

Identity until 2026-11-26. The IMU's axes are turned from the cloud's by roll −0.39°, pitch
+0.47°, yaw 0.

**The fit**, from motion on `dp_1125`, the way LI-Init does it: over 2 s windows, the rotation of
Point-LIO's pose (the cloud's frame turning) against the gyro's integral,

```
phi_lio − phi_gyro = [phi_gyro]× d + b · dt
```

solved for the misalignment `d` and a gyro bias `b`.

| Segment | Roll | Pitch |
|---|---|---|
| Whole run | −0.37° | +0.49° (±0.02°) |
| 1F | −0.39° | +0.52° |
| Stairs up | −0.45° | +0.33° |
| Stairs down | −0.48° | +0.40° |

Each segment agrees with the whole, and the static gravity-against-floor angle, 0.5–0.9°, is the
same order. **Yaw is not observable from that walk** (+0.11° ± 0.14°) and stays 0.

**What it did to the map.** Replayed with it, the map's 2F went from 1.21° yawed against its 1F
to 0.22°, and a 2F wall seen through the hall from 1F keyframes went from 0.44 m off its 2F self
to 0.03 m. Nothing else corrects that: pgo's loop closures are planar and within one floor.

**The caveat, and the replay that answers it.** The fit and that replay had two corrections this
stack does not have: a constant beam-angle correction of each Airy, and the cloud's timestamp
shifted +26 ms onto `/IMU`'s clock. So the file was replayed again exactly as committed
(`satu_acc` 150 and this `r_il`, neither correction), and that map was the best of six runs:

| | As committed | For comparison |
|---|---|---|
| 2F yaw against its 1F | +0.33° | −2.63° originally |
| The 2F wall seen from 1F, off its 2F self | 0.32 m | |
| Each floor straight (registered wing by wing onto `map/dp`) | 2F wings within 0.15° of each other, 1F 0.36° | the beam-angle runs bent 2F by 0.9–1.3° |
| 2F floor height | 4.88 m | `map/dp` 4.95 m; the runs with the 26 ms shift 4.61–4.65 m |
| Back at the start within | 0.09 m | |

**Left open.** One replay per setting. How 0.6° of roll / pitch becomes ~3° of yaw over a climb is
not worked out. The 2F track still tilts 0.68°. `esti_il` stays false, so the committed value is
what runs.

`syncai_bringup`'s `M20.urdf` carries the inverse as `imu_joint` (xyz the `imu_site`, rpy `r_il`
transposed).

## `lidar_filter_num` 5 and `dense_filter_num` 1, behind a relay that keeps one point in four

### One point in 20 of the raw cloud

The merged cloud is 57–93 k points a scan, 3–5× a MID360's (a message is ~103 k points when
both lidars' sweeps are in it; 46 k–156 k seen). Measured on robot01, 2026-11-24,
driving at 0.5–0.9 m/s with all 12 cores online, on the full cloud:

| `lidar_filter_num` | `body_cloud` a scan | `pointlio_node` CPU | Skipped scans | eff / res |
|---|---|---|---|---|
| 20 | ~3–5 k | 60–82 % of a core | none | 86–87 % / 3.0 cm |
| 6 | 16.6 k | 100–123 % | 7 in 10 s | 85–89 % / 2.9–3.7 cm |

The estimator runs on one thread, so the extra cores do not help: at the G23's 6 it fell behind
and the backlog guard skipped scans, for no better matching — what limited matching while moving
was the missing motion compensation (this was before per-point time was read), not the point
count. 20 also gives `body_cloud` the G23's density (a MID360's ~20 k / 6 ≈ 3.3 k), which is what
its consumers — the localizer's GICP, the terrain layer, the planner's overlay — are sized for.
Try 10–15 against the skipped-scan WARN if it ever needs to be denser.

### 20 → 5 on 2026-11-27, with no change in what the filter sees

The relay on 10.21.31.106 (`~/lidarTransfer/run_relay.sh`, `cloud_relay_cpp`) now keeps every 4th
point (`stride:=4`) before it sends `/LIDAR/POINTS_UDP`. `lidar_filter_num` counts the index of
the cloud the node receives, so 4 × 5 picks the raw indices `% 20 == 0` that 20 picked from the
full cloud.

Why the relay: the full cloud was ~2.8 MB (~108 k points) at 10 Hz. The relay's sending of it
(Foxy, asynchronous) put ~78 ms between its stamp and this node's receipt, 3.7 ms of that the
network, and parsing all of it cost this node most of its 46 ms a scan — for 1 point in 20.

### `dense_filter_num` 5 → 1

`body_cloud_dense` is for mapping only: `syncai_mapping`'s pgo maps from it, it is published only
while subscribed, and the estimator never sees it. On the full cloud the shared default of 2 would
have handed pgo 28–46 k points a scan, to be deskewed and published in the same pass as the
estimator's — more than the 16.6 k at which `lidar_filter_num` 6 already skipped scans. 5 gave
11–19 k, the G23's ~10 k order (a MID360's ~20 k / 2), and divided 20, so `body_cloud`'s points
stayed a subset of the dense cloud's (the node warns otherwise; 6 would not have divided).

With the relay's stride of 4 it has to be under `lidar_filter_num` 5 and divide it, which leaves
only 1: every point the relay sends, raw index `% 4` where it was `% 5`, so ~25 % more points a
scan for pgo (~14–24 k). A first guess; not measured while mapping.
