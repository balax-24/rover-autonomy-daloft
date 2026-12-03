# QGroundControl Mobile Custom Fly View Overlay (`companion/qgc/`)

[DaloftBenchTelemetryPanel.qml](DaloftBenchTelemetryPanel.qml) is a **read-only** QML overlay component for QGroundControl (QGC) mobile custom builds. It polls `GET /api/status` on the Daloft companion (`server.py`) and preserves full native QGC and pilot RC control authority.

## Behavior & Safety Guarantees

- **Zero aircraft actuation:** Polls status and reads or writes rover measurements through /api/geometry. Never calls `POST /api/mission` and never invokes QGC `Vehicle` arm, disarm, flight-mode, or guided-target methods.
- **Demo vs. Live distinction:** Renders `DEMO REPLAY` (amber border/badge) when `source === "demo"` and `LIVE BENCH` (blue badge) when `source === "live"`.
- **Stale / Unknown handling:** Marks telemetry `LINK STALE` when HTTP polling fails or exceeds `staleThresholdMs` (`3500 ms` default, aligned above `mission.py`'s `3.0 s` timeout), and displays `UNKNOWN` for `armed === null`, `mode === "unknown"`, or disconnected FC links.
- **Configured vs. Observed stack:** Compares companion `stack` (or `configuredStackOverride`) against `gates.flight_controller` and optional QGC `activeVehicle` (`px4Firmware` / `apmFirmware`), raising a red `STACK MISMATCH` alert on conflict.
- **Camera & Mission state:** Reports `camera_ok`, `phase`, `reason`, gate pills (`FC`, `CAM`, `TAG`, `QR`, `ACT: LOCKED`), and latest event; collapses to a slim top-right chip on narrow mobile screens so native QGC Fly View widgets remain unobstructed.

## Pinned-Version Guidance

Select an exact QGC release tag and use the Qt, Android SDK and NDK versions specified by that tag’s build guide and CI. Record the tag, Qt kit, ABI and Android device in the build record. Integrate the panel inside the version’s FlyViewCustomLayer override and confirm resource resolution and layout on the handset.

For official custom-build structure (`custom/` overlay and QRC resource aliasing), refer to the [QGC Custom Build Guide](https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/custom_build/custom_build.html).

## Fly View Integration Snippet

1. Copy `DaloftBenchTelemetryPanel.qml` into your pinned QGC custom-build repository (e.g., `custom/src/Daloft/DaloftBenchTelemetryPanel.qml`) and register it in `custom/custom.qrc` (for example under alias `/qml/DaloftBenchTelemetryPanel.qml`).
2. Add the read-only overlay inside your custom `FlyView` overlay (e.g., `custom/res/FlightDisplay/FlyView.qml` or `CustomFlyViewOverlay.qml`), anchored away from QGC's top bar, left action strip, and bottom telemetry strip:

```qml
import QtQuick 2.15
import QGroundControl 1.0
import QGroundControl.ScreenTools 1.0

// Place inside FlyView root Item after main map/video layers
DaloftBenchTelemetryPanel {
    id: daloftBenchOverlay
    anchors.top: parent.top
    anchors.right: parent.right
    anchors.topMargin: ScreenTools.defaultFontPixelHeight * 4.0
    anchors.rightMargin: ScreenTools.defaultFontPixelWidth * 1.5
    z: QGroundControl.zOrderWidgets

    // Point to companion IP on the trusted isolated test LAN
    statusUrl: "http://192.168.4.10:8080/api/status"
    // Optional: pin expected stack ("px4" or "ardupilot") or leave "" to follow companion config
    configuredStackOverride: ""
    // Read-only binding to QGC's activeVehicle for stack cross-check
    activeVehicle: QGroundControl.multiVehicleManager.activeVehicle
    expanded: !ScreenTools.isTinyScreen
}
```

## Validation status

The component loaded in the Qt 6.12.1 QML engine on Windows and polled the real companion HTTP API with fixture telemetry. A PX4 profile receiving an ArduPilot heartbeat displayed ARDUPILOT as the observed stack and raised a mismatch. The Android QGC build, native vehicle binding, handset layout and physical aircraft remain unverified.

## Editable rover measurements

Open Rover dimensions in the expanded panel. Enter AprilTag edge, QR edge, deck length, deck width and deck height above ground in millimetres. The operator token authorizes saving. The companion stores the five measurements together and returns them on reopen. Updates require idle or aborted observation. Identification remains scale-independent. The current observer does not estimate metric pose from the entered dimensions.
