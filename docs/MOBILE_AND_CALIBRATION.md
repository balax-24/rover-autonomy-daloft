# Mobile operation and aircraft measurements

## Operator interface

Use QGC Fly View for piloting. Keep native RC and QGC mode indications visible. The Daloft QML panel adds companion observations. The mobile website supports commissioning, token-protected bench observation and a low-rate camera preview. Browser preview start/stop and 1×, 2×, 3× center crop affect only that client's display. Preview traffic is accessible to peers on the bound interface. Use localhost or an isolated trusted bench network.

For physical camera recording, show distinct Start recording and Stop recording actions only when the selected camera integration advertises video capture. Confirm recording through capture status and available storage. Preserve UNKNOWN on timeout. If the hardware only exposes a toggle, read the current state before acting and verify the result before allowing another request. Record both requested and observed state. A preview outage is independent of on-camera recording. Camera control must be verified on the actual firmware and storage media. [MAVLink camera protocol](https://mavlink.io/en/services/camera.html)

The A8 Mini uses a fixed focal length and up to 6× digital zoom. A percentage zoom control on a camera bridge does not establish a particular magnification. Verify requested 1×, 2× and 3× using a chart at a known range, query the actual zoom when available and check which stream changes. Keep navigation on a calibrated fixed image geometry. If onboard zoom changes the perception image, invalidate metric pose until the selected stream and calibration match again. [SIYI A8 Mini specifications](https://www.siyi.biz/en/product/tri-axis-single-camera-gimbal/a8-mini/spec/)

## Hold and manual recovery

| Operator intent or fault | Expected handling and evidence |
| --- | --- |
| Pause rover tracking | The future control gateway must cease pursuit and report the native mode actually entered. Confirm prerequisites for the pinned profile. PX4 multicopter Hold needs a valid global position and can climb to a configured minimum altitude. Test clearance over the deck. |
| Stop hovering | Present explicit destinations such as pilot control or a separately approved landing. Require fresh FC confirmation of the requested mode. Any later resumption of tracking needs deliberate re-engagement. |
| ArduPilot Brake | Requires a valid position estimate. Pilot stick inputs are ignored in Brake. Test a physical RC mode switch that exits Brake and confirm the new mode on the pilot display. |
| Hold rejected or timed out | Indicate outcome unknown and show the last timestamped FC report. Keep direct RC available. Avoid retrying a mode change after takeover. |
| Phone lost or Pi fails | Use direct RC and the verified FC-native loss action. Test both failures separately, with a GCS heartbeat still present. A phone disconnect alone does not prove an aircraft fault. |
| Deck or navigation uncertain during approach | Inhibit any new descent. Above the verified commit point use the approved abort corridor when its prerequisites are valid. After handover, let the tested native action and pilot authority govern. |
| Low battery plus position loss | The pinned FC profile determines precedence. Return and position Hold require their navigation prerequisites. Document the site-specific degraded-state landing/pilot option and demonstrate it before release. |

Sources for mode behavior are [PX4 Hold](https://docs.px4.io/main/en/flight_modes_mc/hold) and [ArduPilot Brake](https://ardupilot.org/copter/docs/brake-mode.html).

## Measure on the actual aircraft and rover

| Measurement | Record | Why |
| --- | --- | --- |
| AprilTag | Family, ID, horizontal and vertical detection-corner span in mm on the final mounted print. For the standard 36h11 square measure along the outer black border. | ID detection works without scale. Metric pose requires the true printed size and camera calibration. |
| Deck and QR | QR payload, printed symbol width excluding quiet zone, usable deck length and width, height above ground, marker positions and orientation relative to the touchdown center. | Seeing both codes in a frame alone cannot prove either lies on the landing surface. |
| Aircraft | Landing gear footprint, camera position/orientation relative to aircraft, gimbal mode, rangefinder model, mounting offset, min/max range and field of view. | Convert sensor readings to clearance under the landing gear and bound the touchdown footprint. |
| Optical calibration | Actual stream resolution, crop, lens intrinsics, distortion, gimbal angle and timing per qualified zoom profile. | Bound position errors from tilt, motion, digital zoom and processing delay. |
| Altitude | Record commanded test altitude separately from measured ground clearance and deck-relative clearance. Validate each with independent bench ground truth. | A home-relative altitude or an off-deck range return can report the wrong touchdown clearance. |
| Operating envelope | Maximum tested rover speed/turn, wind, observation range, braking and handover distance, remaining energy. | Set follow height, camera visibility limits and abort margins from measurements. |

The operator supplies physical geometry and the intended operating envelope once per build. Height above the surface during flight needs a fresh onboard measurement with quality and reference surface identified. [AprilRobotics pose estimation and tag-size convention](https://github.com/AprilRobotics/apriltag#pose-estimation)
