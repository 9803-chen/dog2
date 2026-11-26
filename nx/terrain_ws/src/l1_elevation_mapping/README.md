# L1 candidate surface preview

This is the isolated P2 starting point, not validated terrain navigation. It
publishes **PREVIEW_ONLY**, `actuator_connected=false`, and no motion topic or
SDK call. Every traversability value is NaN. Unknown cells cannot be free.

## Inputs and outputs

- Input `/terrain/points_odom`: float32 XYZ PointCloud2 in `terrain_odom`, already
  dewarped and transformed at the exact scan-end pose by the P1 adapter.
- Input `/terrain/odom`: full 3-D Odometry, `terrain_odom`, exactly the same stamp.
- Output `/terrain/local_map`: standard grid_map_msgs/GridMap, 10 by 10 metres at
  5 cm resolution, 5 Hz. Layer values are metres, square metres, seconds, radians.
- Output `/terrain/elevation_points`: only fresh, non-ambiguous candidate cells.
- Output `/terrain/obstacle_points`: all finite input spatial observations remain
  available. This branch does not claim classified obstacles or cleared space.
- Output `/terrain/mapping_status`: JSON, with counters, freshness, model limits,
  map epoch, timestamp reference, and a bounded 200-sample timing window.
- Service `/terrain/save_map` (std_srvs/Trigger): writes every layer and metadata
  to a new timestamped directory; it never overwrites existing maps.

## Geometry and conservative limits

Each XY cell groups the current scan's heights. A narrow cluster's median is a
candidate surface. There is no assumption about the globally lowest point or a
fixed horizontal floor. A vertical span over 12 cm or a temporal jump over 8 cm
marks that cell ambiguous, removes its displayed elevation, and retains spatial
evidence. Ambiguity is sticky while observations continue; expiration removes it
to unknown and fresh evidence is then required. A single box/table top can be a
candidate surface: it is **not** classified as ground or traversable. The separate
spatial branch retains hanging bars, walls, tops, and mixed surfaces.

Slope/roughness use a 3 by 3 cell display stencil, and discontinuity is the
largest neighboring height difference. They are unvalidated descriptive features.
They do not represent measured foot support, clearance, or the dog's capability.
The variance floor and fusion proxy are uncalibrated and do not assert physical
confidence. Actual support, self-return filtering, ray visibility/negative
obstacles, and calibrated uncertainty remain pending.

The sparse cell store is bounded by the 200 by 200 window. Rolling removes all
layers at evicted coordinates. Every GridMap publication starts with all layers
NaN, preventing metadata left over at a newly exposed cell. Cells expire after
2 seconds without evidence; there is no interpolation or automatic free-space
clearing. The synchronization queue holds at most four clouds and 64 odometries;
an unmatched cloud waits at most 0.3 seconds. Nonincreasing stamps, unsupported
fields, wrong frames, oversized clouds, and stale/future data are rejected.

`last_observed` is float32 seconds **relative to** the exact integer
`timestamp_reference_unix_ns` from the status/metadata companion, avoiding loss of
subsecond resolution from float32 Unix timestamps. `last_input_ns` is the exact
last integrated scan stamp. Snapshot CSV includes every cell and every layer,
including NaN; JSON records geometry, epoch, units, limits, and semantics.
Snapshot reload and global SLAM/atlas are not implemented by this package.
Raw observations must be retained in the session bag for future atlas rebuilds.

## Meaningful synthetic fixtures

`terrain_core_fixtures` exercises the actual mapping core: flat plane; analytic
11.3099 degree slope; a 20 cm step; floor plus hanging/table surface in one cell;
a new top appearing over an old surface; an unobserved hole, aging and timestamp
reversal; rolling coordinates and a 40000-cell bound. These are geometric unit
fixtures, not real sensor metrology, ground segmentation, or robot safety tests.

All defaults are preview thresholds and must not be copied into a motion gate.
