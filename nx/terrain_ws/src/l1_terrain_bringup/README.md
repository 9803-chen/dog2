# L1 terrain preview bringup

This new package does not contain a chassis/SDK interface or motion publishers.
Run it only through the NX terrain workspace session manager. It requires
domain 102, localhost-only FastDDS and the audited factory calibration file.
The old indoor workspace and vendor drivers are not modified.

The session manager starts `sensor_sink.py` and the existing read-only factory
source. `pipeline.launch.py` starts the existing measured-time Livox adapter,
FAST-LIO with its TF disabled, `lio_state_adapter.py`, and `elevation_mapper`.
Every core process exit shuts down the launch. A latched sensor/state fault
terminates its process with a nonzero exit; a new session is required.

At normal replay EOF the session manager calls `/terrain/end_preview`
(`std_srvs/Trigger`) through an already connected client before saving.
This latches ENDED_PREVIEW, stops further state/point/TF updates, and ends
watchdog freshness checks for that completed preview. It never clears an
existing FAULT and never resumes automatically; restart the session to begin
another preview. Live freshness limits are unchanged.

The state adapter pairs the IMU-frame deskewed cloud and LIO odometry by exact
integer nanosecond stamps, with ten pending messages per stream and a 0.6 s
pair timeout. A fixed gravity reference uses >=300 IMU samples spanning >=2 s.
LIO inputs use reliable depth-10 subscriptions. If one observation is missed
(including before DDS discovery), a pending sample is discarded only after the
other strictly monotonic stream has advanced past it without its exact mate.
`dropped_unmatched_by_stream` exposes these losses; no nearest-time pairing is
allowed. Missing streams still trigger bounded pair/stream watchdogs.
Raw factory acceleration is in g (approximately 0.994 g in the initial audit),
not m/s²; the engineering static gates are not calibrated performance claims.
Full XYZ and roll/pitch survive the alignment. The initial terrain_odom origin
is the initial base origin, not a measured ground origin.

TF ownership is solely the state adapter:
`terrain_odom -> terrain_base -> terrain_imu -> terrain_lidar`.
Sensor mounting transforms come from the named matrices in the calibration
file. The same LiDAR/IMU matrix is injected into FAST-LIO at launch.

Outputs are `/terrain/odom`, `/terrain/points_odom` and
`/terrain/state_status`; the elevation package adds its own GridMap, point
views, save service and mapping status. Status remains PREVIEW_ONLY with
`actuator_connected=false`, `motion_allowed=false`, uncalibrated quality,
and no global loop closure. Angular velocity is not estimated in output twist.
Upstream FAST-LIO's nominal pose covariance is one frame late in the audited
source; transformed covariance must not be treated as calibrated confidence.

`test/test_terrain_math.py` covers tilted gravity, 3D lever arms, quaternion
branches, preserved height/pitch, nanosecond pairing and organized cloud rows.
These offline fixtures do not certify sensor accuracy or passability.
