# Pending

## Now (no hardware needed)

- [ ] **Ask the company what it wants for GPS-denied position** (Dhiraj, 2026-12-19) - the biggest open question; everything GPS-denied depends on it. Ask: which VIO source or camera is planned (global-shutter camera plus IMU, flow sensor plus rangefinder, or something else), and is 100-120 m a firm requirement?
- [ ] **Fix the E2E scenarios that cannot land** (Dhiraj, 2026-12-19) - the circling mission (GNSS and GPS-denied with wind) now completes in PX4 SITL. `stationary_rover`, `moving_rover_0.5mps` and `gps_denied_wind_moving_rover` in `verify_e2e_mission.py` still time out because the QR pad is fixed at (-1.5, 6.32) and the rover never passes over it; put a QR on the deck or move the pad under the rover. Re-measure the sim video latency (about 1.6 s on this PC) and keep `camera_latency_s` in step.

## Next: props off, on the bench

- [ ] Set the PX4 parameters on the CUAV X7 Plus (`PLD_*` only if precision landing is used).
- [ ] Run `bench_check.py` on the Pi 5 with the SIYI gimbal connected.
- [ ] Tilt the airframe by hand to see whether the A8 mini's pitch is body-relative or horizon-stabilised.
- [ ] Measure the real camera delay and set `camera_latency_s` (0.2 s is only a default).
- [ ] Print the tag at a known size and check the reported distance against a tape measure; confirm the frame rate clears `min_camera_fps`.
- [ ] Confirm the failsafe: switch the flight controller to manual and check the companion hands over cleanly.

## After that: hardware flight, in this order

1. [ ] Tethered hover on CUAV X7 Plus + PX4 with GPS on (`nav_mode: gnss`): tag lock, hold, tag-loss re-acquire, handback.
2. [ ] Free flight with GPS, low altitude, static tag; then a slow-moving rover.
3. [ ] QR landing, with the pilot ready to take over.
4. [ ] GPS-denied low-altitude hover, once the position source from the company answer exists.
5. [ ] Kite H7: repeat the same sequence from the start. Its behaviour is unknown, so do not skip steps.
6. [ ] Higher altitudes: need a bigger tag or a zoom path. The 100-120 m target is a separate project from the tag-based low-altitude landing.

## Parts

- [ ] **Waveshare IMX219-83 stereo camera + built-in IMU** (Dhiraj, 2026-12-19) - decide and test what it is for. Not installed or tested yet; not needed for the first CUAV X7 Plus GNSS flights.
  - Confirmed from the [Waveshare wiki](https://www.waveshare.com/wiki/IMX219-83_Stereo_Camera): two IMX219 sensors, 60 mm baseline, FOV 83/73/50 deg (diag/H/V), ICM20948 9-axis IMU read over I2C (SDA/SCL, supplied 4-pin cable; I2C address not given on the page). Pi 5 needs the supplied 22-pin CSI cable and `dtoverlay=imx219,cam0/cam1`. The IMU and camera frames are not time-synced and the two cameras have no hardware sync.
  - Limits to remember: depth is only useful within a few metres (useless at the 100-120 m in the company brief); IMX219 is a rolling-shutter sensor (the wiki does not say); Pi 3 has one CSI port so stereo is Pi 5 only.
  - Open decision: use it for low-altitude (under ~10 m) VIO / the final QR descent, or skip it and use the FC's own sensors plus a rangefinder, or a global-shutter VIO camera if the company keeps 100 m.
  - If we use it: calibrate camera and IMU together (Kalibr), run a VIO package on the Pi 5 (check CPU headroom next to the tag detector), and write a bridge into the FC `ODOMETRY` input. The repo's `hardware/pi5/config.imx219_*` files only treat it as a fixed downward camera today.
  - First step: bench check on the Pi 5 (both cameras appear, read the IMU over I2C, measure frame rate and IMU/camera timestamp offset).
