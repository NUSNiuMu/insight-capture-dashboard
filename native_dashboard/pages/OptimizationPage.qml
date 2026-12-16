import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import "../ui" as Ui

PageFrame {
    id: page
    property var shell
    property var inputs: workspace.data.optimizationInputs || {}
    property var status: workspace.data.optimization || {}
    property var trajectory: ({})
    property bool running: ["running", "stopping"].indexOf(status.state) >= 0 || !!workspace.busy.optimizationAction
    property string loadedRun: ""
    property string requestedRun: ""
    property string lastCompletedRun: ""
    heading: "Optimize"
    description: "Compare VIO with reconstructed trajectories."
    function loadInputs() {
        if (bag.selector) workspace.request("optimizationInputs", "/api/optimization/inputs?bag_name=" + encodeURIComponent(bag.selector));
    }
    function load(name) {
        if (!name)
            return;
        requestedRun = name;
        workspace.request("trajectories", "/api/optimization/trajectories?run_name=" + encodeURIComponent(name));
    }
    Ui.Section {
        eyebrow: "01  INPUT"
        heading: "Reconstruction"
        GridLayout {
            columns: 2
            Layout.fillWidth: true
            enabled: !page.running
            Label {
                text: "Recording"
            }
            BagPicker {
                id: bag
                objectName: "optimization-bag"
                onSelectorChanged: page.loadInputs()
                Layout.fillWidth: true
            }
            Label {
                text: "Camera"
            }
            Ui.ComboBox {
                id: camera
                objectName: "optimization-camera"
                model: page.inputs.bag_name === bag.selector ? (page.inputs.cameras || []) : []
                textRole: "label"
                valueRole: "name"
                Layout.fillWidth: true
            }
            Label {
                text: "Stream"
            }
            Ui.ComboBox {
                id: stream
                objectName: "optimization-stream"
                model: camera.currentIndex >= 0 ? camera.model[camera.currentIndex].streams : []
                textRole: "label"
                valueRole: "topic"
                Layout.fillWidth: true
            }
            Label {
                text: "Run name"
            }
            Ui.TextField {
                id: runName
                Layout.fillWidth: true
                placeholderText: "Automatic"
            }
        }
        RowLayout {
            Ui.Button {
                objectName: "optimization-start"
                text: "Run"
                highlighted: true
                enabled: !!bag.selector && page.inputs.bag_name === bag.selector && !!camera.currentValue && !!stream.currentValue && !workspace.busy.optimizationInputs && !page.running
                onClicked: workspace.request("optimizationAction", "/api/optimization/start", "POST", {
                        "bag_name": bag.selector,
                        "camera_name": camera.currentValue,
                        "image_topic": stream.currentValue,
                        "run_name": runName.text.trim()
                    })
            }
            Ui.Button {
                objectName: "optimization-stop"
                tone: "danger"
                text: "Stop"
                enabled: page.status.state === "running" && !workspace.busy.optimizationAction
                onClicked: workspace.request("optimizationAction", "/api/optimization/stop", "POST")
            }
            Ui.Button {
                text: "View log"
                enabled: !!(page.status.result || {}).colmap_log
                onClicked: workspace.request("optLog", page.status.result.colmap_log, "GET", {}, true)
            }
            Ui.Button {
                text: "Refresh"
                onClicked: { shell.refresh(); page.loadInputs() }
            }
        }
        Label {
            text: "No recorded image/VIO inputs with camera parameters."
            visible: !!bag.selector && page.inputs.bag_name === bag.selector && !workspace.busy.optimizationInputs && camera.count === 0
            wrapMode: Text.Wrap
            Layout.fillWidth: true
        }
    }
    Ui.ProgressBar {
        Layout.fillWidth: true
        value: {
            if (page.status.state === "done")
                return 1;
            var ranges = [[0, 0], [.01, .07], [.07, .15], [.15, .90], [.90, .98]];
            var r = ranges[page.status.step || 0] || [0, 1];
            return r[0] + (r[1] - r[0]) * (page.status.step === 3 ? Number(page.status.sub_progress || 0) : .5);
        }
    }
    ResultPanel {
        value: page.status
    }
    Ui.Panel {
        Layout.fillWidth: true
        visible: (page.status.log_tail || []).length > 0
        Label {
            text: (page.status.log_tail || []).join("\n")
            font.family: Ui.Theme.monoFont
            font.pixelSize: 12
            textFormat: Text.PlainText
            wrapMode: Text.Wrap
            Layout.fillWidth: true
            color: "#776d5a"
        }
    }
    Label {
        text: "Recent log · last 64 KiB"
        visible: !!workspace.data.optLog
        color: Ui.Theme.muted
    }
    ScrollView {
        Layout.fillWidth: true
        Layout.preferredHeight: 240
        visible: !!workspace.data.optLog
        clip: true
        TextArea {
            text: workspace.data.optLog || ""
            textFormat: Text.PlainText
            wrapMode: TextEdit.NoWrap
            readOnly: true
            selectByMouse: true
            font.family: Ui.Theme.monoFont
            font.pixelSize: 12
        }
    }
    Ui.Section {
        eyebrow: "03  COMPARISON"
        heading: "Trajectories"
        RowLayout {
            Layout.fillWidth: true
            Ui.ComboBox {
                id: saved
                Layout.fillWidth: true
                model: (workspace.data.runs || {}).runs || []
                textRole: "run_name"
            }
            Ui.Button {
                objectName: "optimization-load"
                text: "Load"
                enabled: saved.count > 0 && !workspace.busy.trajectories
                onClicked: page.load(saved.currentText)
            }
        }
        Label {
            text: "VIO (red) · Reconstruction (green) · " + page.loadedRun
        }
        NativePlot {
            Layout.fillWidth: true
            lines: [{
                    "points": (page.trajectory.vio || []).map(function (p) {
                            return [p[0], p[2], p[1]];
                        }),
                    "color": "#c2453d"
                }, {
                    "points": (page.trajectory.colmap || []).map(function (p) {
                            return [p[0], p[2], p[1]];
                        }),
                    "color": "#1f8a55"
                }]
        }
    }
    Connections {
        target: workspace
        function onCompleted(key, success) {
            if (key === "optimizationAction")
                workspace.request("optimization", "/api/optimization/status");
            if (key === "trajectories") {
                if (success && workspace.data.trajectories.run_name === page.requestedRun) {
                    page.trajectory = workspace.data.trajectories;
                    page.loadedRun = page.requestedRun;
                }
                page.requestedRun = "";
            }
            if (key === "optimization" && success) {
                var completed = page.status.state === "done" ? page.status.run_name || "" : "";
                if (completed && completed !== page.lastCompletedRun) {
                    if (!page.requestedRun) page.load(completed);
                    workspace.request("runs", "/api/optimization/runs");
                }
                page.lastCompletedRun = completed;
            }
        }
    }
}
