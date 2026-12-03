/*
 * DaloftBenchTelemetryPanel.qml
 *
 * Reusable read-only bench telemetry overlay for QGroundControl mobile Fly View.
 * Polls the Daloft companion GET /api/status endpoint and displays:
 *   - Source mode (demo vs. live)
 *   - Companion link staleness / unknown telemetry states
 *   - Configured vs. observed flight-controller stack
 *   - Camera freshness and mission observation phase/gates/reason
 *
 * SAFETY: Strictly read-only. Emits zero MAVLink, mode, arm, or HTTP actuation
 * commands. Native QGC and pilot RC retain full flight-control authority.
 */

import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: root

    // --- Public Integration Properties (Read-Only Configuration) ---
    property string statusUrl: "http://127.0.0.1:8080/api/status"
    property string configuredStackOverride: ""
    // Optional QGC FlyView activeVehicle binding (read-only inspection only)
    property var activeVehicle: null
    property int pollIntervalMs: 1000
    property int staleThresholdMs: 3500
    property bool pollingEnabled: true
    property bool expanded: true
    property int minPanelWidth: 264
    property int maxPanelWidth: 348

    // --- Internal Companion Observation State ---
    property bool _requestInFlight: false
    property bool _hasResponse: false
    property double _lastSuccessMs: 0
    property double _pollAgeMs: 0
    property bool _httpError: false
    property string _httpErrorText: ""

    property string _source: "unknown"
    property string _observedStack: "unknown"
    property string _apiStack: "unknown"
    property bool _connected: false
    property var _armed: null
    property string _mode: "unknown"
    property bool _cameraOk: false
    property string _phase: "unknown"
    property string _reason: "Awaiting companion GET /api/status..."
    property var _gates: ({})
    property var _events: ([])

    // --- Derived Status Properties ---
    readonly property bool isPollStale: !_hasResponse || _httpError || (_pollAgeMs > staleThresholdMs)
    readonly property string normalizedSource: (_source || "unknown").toLowerCase()
    readonly property bool isDemoSource: normalizedSource === "demo"
    readonly property bool isLiveSource: normalizedSource === "live"
    readonly property string configuredStack: (configuredStackOverride.length > 0 ? configuredStackOverride : _apiStack).toLowerCase()

    readonly property string qgcVehicleStack: {
        if (!activeVehicle) {
            return "unbound";
        }
        if (activeVehicle.px4Firmware === true) {
            return "px4";
        }
        if (activeVehicle.apmFirmware === true) {
            return "ardupilot";
        }
        return "unknown";
    }

    readonly property bool fcGatePass: Boolean(_gates && _gates.flight_controller === true)
    readonly property bool stackMismatchFromApi: !isPollStale && _connected && (!fcGatePass || _observedStack !== configuredStack)
    readonly property bool stackMismatchFromQgc: activeVehicle !== null && activeVehicle !== undefined &&
                                                 qgcVehicleStack !== "unknown" &&
                                                 configuredStack !== "unknown" &&
                                                 qgcVehicleStack !== configuredStack

    readonly property string observedStackText: {
        if (isPollStale) {
            return qgcVehicleStack !== "unbound" ? ("STALE (QGC: " + qgcVehicleStack.toUpperCase() + ")") : "STALE / UNKNOWN";
        }
        if (!_connected) {
            return qgcVehicleStack !== "unbound" ? ("NO FC LINK (QGC: " + qgcVehicleStack.toUpperCase() + ")") : "NO FC LINK";
        }
        return _observedStack.toUpperCase();
    }

    readonly property string armedText: {
        if (isPollStale || !_connected || _armed === null || _armed === undefined) {
            return "UNKNOWN";
        }
        return _armed === true ? "ARMED" : "DISARMED";
    }

    readonly property string modeText: {
        if (isPollStale || !_connected || !_mode || _mode.toLowerCase() === "unknown") {
            return "UNKNOWN";
        }
        return _mode;
    }

    readonly property string qgcModeText: {
        if (!activeVehicle || !activeVehicle.flightMode) {
            return "";
        }
        return String(activeVehicle.flightMode);
    }

    readonly property string latestEventText: {
        if (!_events || _events.length === 0) {
            return "No companion events yet.";
        }
        var ev = _events[_events.length - 1];
        if (!ev) {
            return "No companion events yet.";
        }
        var t = ev.time ? String(ev.time) : "--";
        var m = ev.message ? String(ev.message) : "";
        return t + "  " + m;
    }

    // --- Sizing & Visual Styling ---
    implicitWidth: {
        if (parent && parent.width > 0) {
            return Math.max(minPanelWidth, Math.min(maxPanelWidth, parent.width - 24));
        }
        return maxPanelWidth;
    }
    implicitHeight: mainColumn.implicitHeight + 16
    radius: 10
    color: "#E8101720"
    border.width: 1
    border.color: (stackMismatchFromApi || stackMismatchFromQgc || isPollStale) ? "#EF4444" :
                  (isDemoSource ? "#F59E0B" : "#334155")
    clip: true

    // Colors
    readonly property color _cBgCard: "#1A2433"
    readonly property color _cBorder: "#2D3C52"
    readonly property color _cText: "#F1F5F9"
    readonly property color _cMuted: "#94A3B8"
    readonly property color _cOk: "#22C55E"
    readonly property color _cWarn: "#F59E0B"
    readonly property color _cBad: "#EF4444"
    readonly property color _cInfo: "#38BDF8"

    function _phaseColor(phaseStr) {
        var p = String(phaseStr || "").toLowerCase();
        if (isPollStale || p === "aborted" || p === "unknown") {
            return _cBad;
        }
        if (p === "landing_review") {
            return _cWarn;
        }
        if (p === "following") {
            return _cOk;
        }
        if (p === "searching") {
            return _cInfo;
        }
        return _cMuted;
    }

    function _gateColor(gateKey) {
        if (isPollStale) {
            return _cBad;
        }
        if (gateKey === "flight_authorized") {
            return (_gates && _gates[gateKey] === true) ? _cBad : _cWarn;
        }
        return (_gates && _gates[gateKey] === true) ? _cOk : _cBad;
    }

    function _gateText(gateKey, shortLabel) {
        if (isPollStale) {
            return shortLabel + ": ?";
        }
        if (gateKey === "flight_authorized") {
            return (_gates && _gates[gateKey] === true) ? "ACT: UNLOCKED!" : "ACT: LOCKED";
        }
        return shortLabel + ": " + ((_gates && _gates[gateKey] === true) ? "PASS" : "FAIL");
    }

    Timer {
        id: requestDeadline
        interval: 2500
        property var pending: null
        onTriggered: { if (pending) pending.abort(); }
    }

    function _pollStatus() {
        if (_requestInFlight || !pollingEnabled) {
            return;
        }
        _requestInFlight = true;

        var xhr = new XMLHttpRequest();
        xhr.onreadystatechange = function() {
            if (xhr.readyState !== XMLHttpRequest.DONE) {
                return;
            }
            requestDeadline.stop();
            requestDeadline.pending = null;
            _requestInFlight = false;

            if (xhr.status >= 200 && xhr.status < 300) {
                try {
                    var data = JSON.parse(xhr.responseText);
                    if (!data || typeof data !== "object") {
                        throw new Error("Non-object JSON");
                    }
                    _source = data.source !== undefined && data.source !== null ? String(data.source) : "unknown";
                    _apiStack = data.stack !== undefined && data.stack !== null ? String(data.stack) : "unknown";
                    _observedStack = data.observed_stack || "unknown";
                    _connected = data.connected === true;
                    _armed = (data.armed === true || data.armed === false) ? data.armed : null;
                    _mode = data.mode !== undefined && data.mode !== null ? String(data.mode) : "unknown";
                    _cameraOk = Boolean(data.camera_ok);
                    _phase = data.phase !== undefined && data.phase !== null ? String(data.phase) : "unknown";
                    _reason = data.reason !== undefined && data.reason !== null ? String(data.reason) : "No reason reported";
                    _gates = (data.gates && typeof data.gates === "object") ? data.gates : ({});
                    _events = Array.isArray(data.events) ? data.events : ([]);

                    _hasResponse = true;
                    _httpError = false;
                    _httpErrorText = "";
                    _lastSuccessMs = Date.now();
                    _pollAgeMs = 0;
                } catch (err) {
                    _httpError = true;
                    _httpErrorText = "Invalid JSON from /api/status";
                }
            } else {
                _httpError = true;
                _httpErrorText = xhr.status > 0 ? ("HTTP " + xhr.status) : "Companion unreachable";
            }
        };

        try {
            xhr.open("GET", statusUrl, true);
            xhr.setRequestHeader("Accept", "application/json");
            requestDeadline.pending = xhr;
            requestDeadline.restart();
            xhr.send();
        } catch (sendErr) {
            _requestInFlight = false;
            _httpError = true;
            _httpErrorText = "Request error";
        }
    }

    Timer {
        id: pollTimer
        interval: Math.max(250, root.pollIntervalMs)
        running: root.pollingEnabled && root.visible
        repeat: true
        triggeredOnStart: true
        onTriggered: root._pollStatus()
    }

    Timer {
        id: ageTimer
        interval: 250
        running: root.visible
        repeat: true
        onTriggered: {
            if (root._lastSuccessMs > 0) {
                root._pollAgeMs = Math.max(0, Date.now() - root._lastSuccessMs);
            }
        }
    }

    ColumnLayout {
        id: mainColumn
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.margins: 8
        spacing: 6

        // --- Header Strip (Always Visible, Mobile-Compact) ---
        RowLayout {
            Layout.fillWidth: true
            spacing: 6

            // Source Distinction Badge (DEMO vs LIVE vs UNKNOWN)
            Rectangle {
                radius: 4
                color: isPollStale ? "#475569" : (isLiveSource ? "#0369A1" : (isDemoSource ? "#B45309" : "#991B1B"))
                implicitHeight: 22
                implicitWidth: sourceLabel.implicitWidth + 12

                Text {
                    id: sourceLabel
                    anchors.centerIn: parent
                    text: isPollStale ? "LINK STALE" : (isLiveSource ? "LIVE BENCH" : (isDemoSource ? "DEMO REPLAY" : "SRC: " + _source.toUpperCase()))
                    color: "#FFFFFF"
                    font.pixelSize: 10
                    font.bold: true
                }
            }

            // Collapsed Phase Pill
            Rectangle {
                visible: !root.expanded
                radius: 4
                color: _cBgCard
                border.width: 1
                border.color: _phaseColor(_phase)
                implicitHeight: 22
                implicitWidth: miniPhaseLabel.implicitWidth + 10

                Text {
                    id: miniPhaseLabel
                    anchors.centerIn: parent
                    text: (isPollStale ? "STALE" : _phase.toUpperCase()) + " | " + (_cameraOk && !isPollStale ? "CAM OK" : "CAM ?")
                    color: _cText
                    font.pixelSize: 10
                    font.bold: true
                }
            }

            Label {
                Layout.fillWidth: true
                visible: root.expanded
                text: "DALOFT OBSERVER"
                color: _cText
                font.pixelSize: 11
                font.bold: true
                elide: Text.ElideRight
            }

            // Read-Only Poll Toggle Button
            Button {
                implicitHeight: 26
                implicitWidth: 46
                padding: 2
                text: root.pollingEnabled ? "HOLD" : "POLL"
                font.pixelSize: 10
                onClicked: root.pollingEnabled = !root.pollingEnabled
                background: Rectangle {
                    radius: 4
                    color: _cBgCard
                    border.width: 1
                    border.color: _cBorder
                }
                contentItem: Text {
                    text: parent.text
                    color: _cMuted
                    font.pixelSize: 10
                    font.bold: true
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
            }

            // Expand / Collapse Toggle Button
            Button {
                implicitHeight: 26
                implicitWidth: 32
                padding: 2
                text: root.expanded ? "-" : "+"
                onClicked: root.expanded = !root.expanded
                background: Rectangle {
                    radius: 4
                    color: _cBgCard
                    border.width: 1
                    border.color: _cBorder
                }
                contentItem: Text {
                    text: parent.text
                    color: _cText
                    font.pixelSize: 13
                    font.bold: true
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }
            }
        }

        // --- Expanded Telemetry Body ---
        ColumnLayout {
            Layout.fillWidth: true
            visible: root.expanded
            spacing: 6

            // Stale / Unknown / Mismatch Alert Banner
            Rectangle {
                Layout.fillWidth: true
                visible: isPollStale || !_connected || _armed === null || stackMismatchFromApi || stackMismatchFromQgc
                radius: 5
                color: "#33EF4444"
                border.width: 1
                border.color: _cBad
                implicitHeight: alertText.implicitHeight + 10

                Text {
                    id: alertText
                    anchors.fill: parent
                    anchors.margins: 5
                    wrapMode: Text.WordWrap
                    color: "#FECACA"
                    font.pixelSize: 10
                    font.bold: true
                    text: {
                        if (!_hasResponse) {
                            return "NO COMPANION STATUS (" + (_httpErrorText || "waiting") + ")";
                        }
                        if (isPollStale) {
                            return "STALE COMPANION DATA (" + Math.round(_pollAgeMs / 100) / 10 + "s old" + (_httpErrorText ? ", " + _httpErrorText : "") + ")";
                        }
                        if (stackMismatchFromApi || stackMismatchFromQgc) {
                            return "STACK MISMATCH: configured=" + configuredStack.toUpperCase() + " vs observed=" + observedStackText;
                        }
                        if (!_connected) {
                            return "FC TELEMETRY STALE / DISCONNECTED";
                        }
                        return "FC ARM STATE UNKNOWN (null)";
                    }
                }
            }

            // Configured vs Observed Stack Card
            Rectangle {
                Layout.fillWidth: true
                radius: 6
                color: _cBgCard
                border.width: 1
                border.color: (stackMismatchFromApi || stackMismatchFromQgc) ? _cBad : _cBorder
                implicitHeight: stackGrid.implicitHeight + 10

                GridLayout {
                    id: stackGrid
                    anchors.fill: parent
                    anchors.margins: 5
                    columns: 2
                    rowSpacing: 2
                    columnSpacing: 8

                    Text { text: "CONFIGURED STACK"; color: _cMuted; font.pixelSize: 9; font.bold: true }
                    Text { text: "OBSERVED STACK"; color: _cMuted; font.pixelSize: 9; font.bold: true }

                    Text {
                        text: configuredStack.toUpperCase()
                        color: _cInfo
                        font.pixelSize: 11
                        font.bold: true
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                    Text {
                        text: observedStackText
                        color: (stackMismatchFromApi || stackMismatchFromQgc || isPollStale || !_connected) ? _cBad : _cOk
                        font.pixelSize: 11
                        font.bold: true
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                }
            }

            // FC Mode, Arm, Camera, Poll Age Grid
            Rectangle {
                Layout.fillWidth: true
                radius: 6
                color: _cBgCard
                border.width: 1
                border.color: _cBorder
                implicitHeight: telemetryGrid.implicitHeight + 10

                GridLayout {
                    id: telemetryGrid
                    anchors.fill: parent
                    anchors.margins: 5
                    columns: 3
                    rowSpacing: 2
                    columnSpacing: 6

                    Text { text: "FC ARMED"; color: _cMuted; font.pixelSize: 9; font.bold: true }
                    Text { text: "FC MODE"; color: _cMuted; font.pixelSize: 9; font.bold: true }
                    Text { text: "CAMERA"; color: _cMuted; font.pixelSize: 9; font.bold: true }

                    Text {
                        text: armedText
                        color: armedText === "DISARMED" ? _cOk : (armedText === "ARMED" ? _cWarn : _cBad)
                        font.pixelSize: 11
                        font.bold: true
                    }
                    Text {
                        text: qgcModeText.length > 0 && qgcModeText !== modeText ? (modeText + " (" + qgcModeText + ")") : modeText
                        color: modeText === "UNKNOWN" ? _cWarn : _cText
                        font.pixelSize: 11
                        font.bold: true
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                    Text {
                        text: isPollStale ? "STALE" : (_cameraOk ? "OK" : "FAULT")
                        color: (!isPollStale && _cameraOk) ? _cOk : _cBad
                        font.pixelSize: 11
                        font.bold: true
                    }
                }
            }

            // Mission Observation Phase & Reason
            Rectangle {
                Layout.fillWidth: true
                radius: 6
                color: _cBgCard
                border.width: 1
                border.color: _phaseColor(_phase)
                implicitHeight: missionCol.implicitHeight + 10

                ColumnLayout {
                    id: missionCol
                    anchors.fill: parent
                    anchors.margins: 5
                    spacing: 4

                    RowLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "MISSION PHASE"
                            color: _cMuted
                            font.pixelSize: 9
                            font.bold: true
                        }
                        Item { Layout.fillWidth: true }
                        Text {
                            text: isPollStale ? "STALE / OFFLINE" : _phase.toUpperCase()
                            color: _phaseColor(_phase)
                            font.pixelSize: 11
                            font.bold: true
                        }
                    }

                    Text {
                        Layout.fillWidth: true
                        text: isPollStale ? ("Companion status unavailable: " + (_httpErrorText || "poll timeout")) : _reason
                        color: _cText
                        font.pixelSize: 10
                        wrapMode: Text.WordWrap
                    }

                    // Gate Chips
                    Flow {
                        Layout.fillWidth: true
                        spacing: 4

                        Repeater {
                            model: [
                                { key: "flight_controller", label: "FC" },
                                { key: "camera", label: "CAM" },
                                { key: "rover_tag", label: "TAG" },
                                { key: "rover_qr", label: "QR" },
                                { key: "flight_authorized", label: "ACT" }
                            ]

                            delegate: Rectangle {
                                radius: 4
                                color: "#20FFFFFF"
                                border.width: 1
                                border.color: root._gateColor(modelData.key)
                                implicitHeight: 18
                                implicitWidth: gateLbl.implicitWidth + 8

                                Text {
                                    id: gateLbl
                                    anchors.centerIn: parent
                                    text: root._gateText(modelData.key, modelData.label)
                                    color: root._gateColor(modelData.key)
                                    font.pixelSize: 9
                                    font.bold: true
                                }
                            }
                        }
                    }
                }
            }

            // Latest Event Line
            Text {
                Layout.fillWidth: true
                text: "Last event (" + (_events ? _events.length : 0) + "): " + latestEventText
                color: _cMuted
                font.pixelSize: 9
                elide: Text.ElideRight
            }

            Button {
                text: "Rover dimensions�"
                onClicked: geometryEditor.open()
            }
            Dialog {
                id: geometryEditor
                title: "Rover dimensions (mm)"
                modal: true
                property var keys: ["tag_edge_mm","qr_edge_mm","deck_length_mm","deck_width_mm","deck_height_mm"]
                function request(save) {
                    var xhr = new XMLHttpRequest()
                    xhr.open(save ? "POST" : "GET", root.statusUrl.replace(/status$/, "geometry"))
                    var values = {}
                    for (var i=0;i<keys.length;i++) {
                        var entry=fields.itemAt(i).entry.trim()
                        if (save && !entry) { feedback.text="Enter all dimensions"; return }
                        values[keys[i]]=Number(entry)
                    }
                    xhr.onreadystatechange=function() {
                        if(xhr.readyState!==XMLHttpRequest.DONE) return
                        try {
                            var reply=JSON.parse(xhr.responseText)
                            if(!save && xhr.status===200) for(var j=0;j<keys.length;j++)
                                fields.itemAt(j).entry=reply[keys[j]]===undefined ? "" : String(reply[keys[j]])
                            feedback.text=reply.reason || ""
                        } catch(e) {feedback.text="Request outcome unknown"}
                    }
                    if(save) {
                        xhr.setRequestHeader("Content-Type","application/json")
                        xhr.setRequestHeader("X-Daloft-Token",editorToken.text)
                        xhr.send(JSON.stringify(values))
                    } else xhr.send()
                }
                onOpened: request(false)
                onClosed: editorToken.clear()
                contentItem: Column {
                    Repeater {
                        id: fields
                        model: ["AprilTag edge","QR edge","Deck length","Deck width","Deck height above ground"]
                        Row {
                            property alias entry: dimensionInput.text
                            spacing: 4
                            Label { text: modelData; width: 140; anchors.verticalCenter: parent.verticalCenter }
                            TextField { id: dimensionInput; width: 86; inputMethodHints: Qt.ImhFormattedNumbersOnly; Accessible.name: modelData }
                        }
                    }
                    TextField { id: editorToken; placeholderText:"Operator token"; echoMode: TextInput.Password }
                    Label { id: feedback; wrapMode: Text.WordWrap }
                    Button { text:"Save dimensions"; onClicked: geometryEditor.request(true) }
                    Button { text:"Close"; onClicked: geometryEditor.close() }
                }
            }
            // Native QGC Authority Notice
            Rectangle {
                Layout.fillWidth: true
                radius: 4
                color: "#22F59E0B"
                border.width: 1
                border.color: "#88F59E0B"
                implicitHeight: authNotice.implicitHeight + 6

                Text {
                    id: authNotice
                    anchors.fill: parent
                    anchors.margins: 3
                    horizontalAlignment: Text.AlignHCenter
                    wrapMode: Text.WordWrap
                    color: "#FDE68A"
                    font.pixelSize: 9
                    font.bold: true
                    text: "READ-ONLY OVERLAY • QGC & RC RETAIN FULL AUTHORITY • NO ACTUATION"
                }
            }
        }
    }
}
