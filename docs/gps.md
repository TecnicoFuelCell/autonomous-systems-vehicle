# GPS: SIM7600X receiver and `gps_pub`

Reference for the car's GPS: what the hardware sends, what `gps_pub` publishes, what the data can and cannot tell the autonomy stack, and what is still to be measured. Written on 11 December 2026. Keep it up to date when the driver, the topics or the measurements change.

**Consumer reference:** the core stack is being rewritten. The only consumer to design for is the future pipeline on branch `feat/pipeline-rebuild` of autonomous-systems-core, described in its `docs/perception-architecture.md` (GPS goes into the ego state EKF, `state_estimation/ego_state`). Ignore the current core code (`graph_slam_cpp`, the old `odom` package, the `utils` benching and calibration tools that read `/gps_pose`): it is being replaced, so it sets no requirement for this driver.

Words used here:

- **GNSS:** global navigation satellite systems (GPS, GLONASS, Galileo, BeiDou). "GPS" is used loosely for all of them.
- **NMEA:** the text protocol of the receiver. One line per sentence, for example `$GPRMC,...*16`. The two hex digits after `*` are a checksum.
- **Epoch:** one solution of the receiver. All sentences of an epoch carry the same UTC time.
- **ENU:** east-north-up local coordinates in meters.
- **Course over ground (COG):** the direction the antenna moves, in degrees clockwise from true north. Not the direction the car points.
- **Speed over ground (SOG):** measured from the Doppler shift of the satellite signals, not by differencing positions.

## Hardware and connection

- **Module:** Waveshare SIM7600X 4G HAT (SIMCom SIM7600, Qualcomm chipset) with a GNSS antenna.
- **Antenna position:** roof, centered, 0.79 m in front of the rear axle and 1.14 m above the ground (`gps_antenna_position` [0.79, 0, 1.14] in `core_params.yaml` of autonomous-systems-core).
- **Connection:** the HAT's **USB** port (not the USB-to-UART port) to the Jetson Orin. Over USB the module appears as several serial ports. With the usual numbering:
  - `/dev/ttyUSB1`: NMEA output. Read-only stream, cannot change settings. This is `gps_device_path`, read by `gps_node`.
  - `/dev/ttyUSB2`: AT command port, for settings.
  - The other ports (diagnostics, modem data, audio) are not used.
- The `ttyUSB` numbers depend on enumeration order. A `/dev/serial/by-id/...` path, as used for the CANToPC and PCToCAN boards, would be more robust (not done yet).
- The baud rate parameter has no effect on a USB serial port.
- **Only one program may read the NMEA port.** Two readers (for example `gps_node` and `cat`) share the same stream and each loses sentences. Record raw NMEA with `gps_node` stopped.

### How the receiver is started

No code in this repository, autonomous-systems-core or autonomous-systems-docker sends AT commands. `gps_node` only opens the NMEA port and reads. The module streams because GNSS was started on the module itself, most likely with its saved auto-start setting, which survives power cycles. If GNSS had been started by hand (`AT+CGPS=1`) instead, it would stop after a full power-off.

To check, on the AT port (commands from the SIMCom SIM7500/SIM7600 AT command manual; check them against the module's firmware):

| Command | Effect |
|---|---|
| `AT+CGPSAUTO?` | Query the auto-start setting (read-only) |
| `AT+CGPSAUTO=1` | Start GNSS automatically at every power-up |
| `AT+CGPS?` / `AT+CGPS=1` | Query / start the GNSS session now |
| `AT+CGPSNMEA=<mask>` | Choose the NMEA sentences (bit mask) |
| `AT+CGPSNMEARATE=<rate>` | NMEA output rate (1 Hz or 10 Hz documented) |
| `AT+CGNSSMODE=<mode>` | Choose the constellations |

The current defaults already send every sentence `gps_node` needs, so no setting has to change.

## What the receiver sends

From a raw NMEA recording (not kept in the repository) made on 11 December 2026 at IST Alameda (about 38.7352 N, 9.1397 W) with the car parked: 9 epochs, one per second. Each epoch contains, in this order:

| Sentence | Content | Used by `gps_node` |
|---|---|---|
| `$GPGGA` | Position, fix quality (1 = standalone), satellites (GPS only: 7-8), HDOP 0.7, altitude 119.1 m above mean sea level, geoid separation 54.0 m | Fix quality, HDOP, altitude, time |
| `$PQXFI` | Qualcomm proprietary: position, horizontal uncertainty 4.2-5.0 m, vertical uncertainty 4.9-6.7 m, velocity uncertainty 0.09 m/s | All three uncertainties, time |
| `$GNGNS` | Combined multi-constellation fix, 15-16 satellites, mode `AAA` | No |
| `$GPVTG` | Course and speed (same information as RMC) | No |
| `$GPRMC` | Position, valid flag (A/V), speed (knots), course, date, magnetic variation | Position, speed, course, time. RMC triggers publishing |
| `$GPGSA`, `$GNGSA` (x3), `$BDGSA`, `$PQGSA` | Satellites used per constellation, fix type, PDOP/HDOP/VDOP | No |
| `$GPGSV` (x5), `$GLGSV` (x3), `$BDGSV` (x2) | Satellites in view: elevation, azimuth, signal strength | No |

Example epoch:

```
$GPGGA,184553.00,3844.114262,N,00908.383225,W,1,07,0.7,119.1,M,54.0,M,,*7C
$PQXFI,184553.0,3844.114262,N,00908.383225,W,119.1,4.98,6.66,0.09*74
$GNGNS,184553.00,3844.114262,N,00908.383225,W,AAA,15,0.7,119.1,54.0,,,V*70
$GPVTG,,T,5.4,M,0.0,N,0.0,K,A*0C
$GPRMC,184553.00,A,3844.114262,N,00908.383225,W,0.0,,111226,5.4,W,A*16
$GPGSA,A,2,07,08,10,16,18,23,26,,,,,,1.0,0.7,0.8*38
```

Observations:

- **Rate is 1 Hz.** Interface 2.0 of autonomous-systems-io asks 5-100 Hz for `gnss_position`; the contract should say 1 Hz.
- **The fix is multi-constellation** (15-16 satellites in GNS and GSA), although GGA counts only GPS satellites.
- **Stationary position moved about 3 cm in 9 s** while PQXFI reports 4-5 m uncertainty. The receiver probably holds the position when it sees no motion. Low drift when parked does not mean high accuracy.
- **Course is empty and speed 0.0 when parked.** Speed and course could not be checked on this recording.
- **Magnetic fields are wrong:** RMC reports 5.4 deg W magnetic variation, Lisbon's real declination is about 1 deg W or less, and VTG fills its magnetic course with that value even without a course. Do not use them.
- **GSA reports a 2D fix** (`A,2`) while GGA gives an altitude, so altitude may be unreliable. The ego estimator is 2D, so this does not matter now.
- **GGA altitude is above mean sea level.** `NavSatFix.altitude` is defined above the WGS84 ellipsoid (here 54.0 m higher). `gps_node` publishes the sea-level value; harmless while altitude is unused.

## What `gps_node` publishes

Package `ros2-vehicle/gps_pub`: `src/gps_node.cpp` (ROS node) and `include/gps_pub/nmea.hpp` (parser without ROS). Topic names are parameters in the `/**` section of `vehicle_params.yaml`.

The node keeps the last GGA and PQXFI, and publishes when a valid RMC (status `A`) arrives. GGA and PQXFI are only used when their UTC time matches the RMC's (within 10 ms). Without a matching GGA the fix is still published, with altitude 0 and a throttled warning.

| Topic (parameter) | Type | Content |
|---|---|---|
| `/gps/fix` (`gps_fix_topic`) | `sensor_msgs/NavSatFix`, frame `gps_link` | Latitude and longitude (WGS84), altitude (sea level, 0 when unknown), status, covariance |
| `/gps/vel` (`gps_velocity_topic`) | `geometry_msgs/TwistWithCovarianceStamped`, frame `gps_link` | Antenna velocity over ground in ENU axes: `linear.x` east, `linear.y` north, m/s |
| `/gps_pose` (`gps_pose_topic`) | `geometry_msgs/PoseStamped`, frame `gps_local` | Legacy: ENU position around a configured origin, identity orientation. Not needed by the future pipeline (see below) |

Stamps are the receive time on the Jetson, not the fix time.

**`/gps/fix` covariance** (diagonal, `COVARIANCE_TYPE_APPROXIMATED`):

- From PQXFI: horizontal sigma = horizontal uncertainty / `pqxfi_sigmas`, vertical likewise (twice the horizontal if missing).
- Fallback without a matching PQXFI: horizontal sigma = 5 x HDOP, vertical twice that (the old rule).
- Unknown covariance type when neither is available.

**`/gps/vel` values and covariance:**

- With a course: east = SOG x sin(COG), north = SOG x cos(COG).
- Without a course (parked or very slow): east = north = 0, and SOG squared is added to the variance because the direction is unknown.
- Variance of east and north: (velocity uncertainty / `pqxfi_sigmas`) squared from PQXFI, else `default_velocity_sigma` squared, with a 0.01 m/s minimum sigma. Vertical and angular components are not measured: variance 1e6.
- Published only when RMC carries a speed. Synthetic mode publishes zero velocity.

**Node parameters** (`gps_node:` section): `pqxfi_sigmas` (1.0: how many standard deviations one PQXFI value stands for, to confirm), `default_velocity_sigma` (0.2 m/s), plus the older `use_first_fix_as_origin`, `origin_*`, `synthetic_mode`, `synthetic_rate_hz`, `publish_pose`.

**`/gps_pose` is legacy.** Its position is `/gps/fix` converted around a hard-coded origin (Taguspark in `vehicle_params.yaml`), and its orientation is always identity. The future ego estimator reads `/gps/fix`, sets its own map origin at the first fix of each run (published on `/ego/map_origin`) and publishes the raw antenna track on `/ego/debug/gps_path`; heading information comes from `/gps/vel`. interface 1.0 of autonomous-systems-io already marks it deprecated and interface 2.0 drops it. It can be switched off with `publish_pose: false`, and the publisher, its parameters and the ENU code in `nmea.hpp` removed later (synthetic mode uses `origin_*` as its fake position, so keep or rename those).

## What GPS can and cannot measure

| Quantity | Available | Notes |
|---|---|---|
| Position | Yes | Standalone multi-GNSS, a few meters. No RTK: the module gives no carrier-phase data and takes no corrections |
| Speed | Yes | Doppler, receiver reports about 0.09 m/s uncertainty |
| Heading | Only while moving forward | Course over ground, see below |
| Roll, pitch | No | Use the IMU accelerometer |
| Heading when stopped | No | Would need a dual-antenna receiver |

**Heading from course over ground:**

- **Noise:** about velocity uncertainty / speed in radians. With 0.09 m/s: about 5 deg at 1 m/s (the MPC's speed), 2.6 deg at 2 m/s, useless below about 0.3 m/s. For comparison, the ego estimator fuses the compass with 0.2 rad (11.5 deg), and its 10 m track fit is typically about 5 deg.
- **Reversing:** course is the direction of motion, so it is 180 deg off the car's heading.
- **Lever arm:** the antenna is 0.79 m ahead of the rear axle. Its velocity in `base_link` is [v, w x 0.79] (v speed at the rear axle, w yaw rate), so in a turn its course differs from the heading by atan(0.79 x curvature): about 10 deg at the tightest measured radius of 4.6 m. A filter must model this, not ignore it.
- **Not affected by the motors or the steel frame**, unlike the magnetometer.

## How the autonomy stack should use it

The ego state estimator (`state_estimation/ego_state` in autonomous-systems-core, branch `feat/pipeline-rebuild`, described in that repository's `docs/perception-architecture.md`) is a custom EKF over IMU, wheel speed, steering and GPS. Today it uses only `/gps/fix`, and finds its heading by fitting its own track to the GPS track after 10 m of driving, because the car has no trusted absolute heading sensor.

Planned changes (in autonomous-systems-core, not in this repository):

1. **Velocity update:** subscribe to `/gps/vel`; measurement model z = R(yaw) [v, w l_x]^T against [east, north], with the message covariance and a chi-square gate. No special low-speed case is needed: at v = 0 the measurement carries no heading information and only constrains speed.
2. **Faster alignment:** before alignment, take the heading from the first fix with enough speed instead of waiting for 10 m of track.
3. **Covariance scale:** set `gps_covariance_scale` to 1.0 (it is 0.25 to shrink the old 5 x HDOP covariance; with PQXFI covariance that makes the filter overconfident). Tune `pqxfi_sigmas` here or there with the logged `mean_nis` (about 2 when the covariance is right).
4. **Calibration from GPS speed:** compare with wheel speed on straight segments to settle the wheel radius and `rpm_ratio`.
5. **Reverse check:** course flipping by 180 deg relative to the estimated heading confirms whether VESC RPM is negative in reverse (an open question of the estimator).

Interface changes (in autonomous-systems-io): add a `gnss_velocity` signal (`/sensors/gnss/velocity`, `TwistWithCovarianceStamped`, frame `gps_link`, 1 Hz, ENU axes) and update `gnss_position` (1 Hz, covariance from the receiver's uncertainty with HDOP as fallback). The vehicle publishes the interface 1.0 style names (`/gps/fix`, `/gps/vel`) until the IO node maps them.

## Data deliberately not used

| Data | Why not |
|---|---|
| Satellites in view (GSV), per-constellation satellite lists and DOPs (GSA), GNS | Diagnostics only; PQXFI already summarizes the quality |
| VTG | Same speed and course as RMC |
| Altitude, vertical velocity | The ego estimator is 2D on a flat road |
| Magnetic variation and magnetic course | Wrong values (see observations) |
| 10 Hz output | The estimator predicts at IMU and wheel rate; 10 Hz fixes from this receiver are strongly correlated and would make the filter overconfident unless de-weighted. Revisit with car data |

## Open questions

- **Confidence level of PQXFI values** (1 sigma or 95 %), and whether the horizontal value is per axis or a radius. Sets `pqxfi_sigmas`.
- **Course quality at about 1 m/s**, and whether the receiver's stationary hold also freezes position or course at low speed.
- **Real delay** between the fix time and the receive stamp (the estimator assumes `gps_delay` 0.1 s). The UTC time in the sentences allows measuring it if the Jetson clock is synchronized.
- **Start-up:** confirm the auto-start setting after a full power cycle.

All need a driving recording: straight segments, turns in both directions and one reverse, with raw NMEA (with `gps_node` stopped) or a bag of `/gps/fix`, `/gps/vel`, `/vesc_data`, `/dir_data` and `/imu_data`.
