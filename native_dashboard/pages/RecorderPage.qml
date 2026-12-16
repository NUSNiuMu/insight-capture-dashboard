import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import "../ui" as Ui

PageFrame {
    id: page
    objectName: "recorder-page"
    property var shell
    // null follows the backend defaults. A manual choice survives temporary
    // topic loss, but only topics in the current catalog can be submitted.
    property var chosen: null
    readonly property var known: catalog.topics || []
    readonly property var selected: {
        var wanted = chosen || catalog.default_selected_topics || [];
        return known.filter(function (name) { return wanted.indexOf(name) >= 0; });
    }
    property var status: dashboard.recordingStatus
    property var catalog: workspace.data.topics || {}
    property var directories: workspace.data.directories || {}
    property var distributed: status.distributed || {}
    property bool finalizing: status.merge_state === "merging" || status.merge_state === "finalizing"
    property bool locked: dashboard.captureLocked || !!workspace.busy.action
    readonly property var activeTask: (dashboard.state.task || {}).task || {}
    property bool taskActive: !!(dashboard.state.task || {}).active && !!activeTask.task_id
    property bool starting: dashboard.state.captureAction === "starting"
    heading: "Recorder"
    description: distributed.enabled ? "Ego records to SD; Jetson records the wrists. Merge later in Recordings." : "Choose topics and storage, then record."
    function browse(path) {
        workspace.request("directories", "/api/recording/storage/directories" + (path ? "?path=" + encodeURIComponent(path) : ""));
    }
    function toggle(topics, checked) {
        var wanted = (chosen || selected).slice();
        topics.forEach(function (topic) {
            var i = wanted.indexOf(topic.name);
            if (checked && i < 0) wanted.push(topic.name);
            if (!checked && i >= 0) wanted.splice(i, 1);
        });
        chosen = wanted;
    }
    Ui.Section {
        eyebrow: "01  CAPTURE"
        heading: "Capture"
        RowLayout {
            Layout.fillWidth: true
            Ui.TaskPicker {
                id: captureTask
                objectName: "recording-task"
                Layout.fillWidth: true
                model: dashboard.tasks
                activeTaskId: page.activeTask.task_id || ""
                enabled: !page.locked
            }
            Ui.Button {
                objectName: "recording-enter-task"
                text: "Use task"
                highlighted: !page.taskActive
                enabled: !page.locked && !!captureTask.currentValue && !dashboard.playback && !dashboard.playbackBusy
                onClicked: dashboard.command("task", captureTask.currentValue)
            }
        }
        Label {
            text: page.taskActive ? "Task: " + (page.activeTask.name || page.activeTask.task_id) : "Select a task first."
            color: page.taskActive ? Ui.Theme.secondary : Ui.Theme.red
            Layout.fillWidth: true
            wrapMode: Text.Wrap
        }
        RowLayout {
            Layout.fillWidth: true
            Ui.TextField {
                id: name
                objectName: "recording-name"
                Layout.fillWidth: true
                placeholderText: "Recording name (optional)"
                enabled: !page.locked
            }
            Ui.Button {
                objectName: "recording-start"
                text: page.starting ? "Starting…" : !page.taskActive ? "Select a task" : "Record"
                highlighted: true
                enabled: !page.locked && (!page.taskActive || page.selected.length > 0) && !dashboard.playback && !dashboard.playbackBusy
                onClicked: {
                    if (page.taskActive) dashboard.command("record", name.text, {"topics": page.selected});
                    else shell.openTasks();
                }
            }
            Ui.Button {
                id: stopButton
                objectName: "recording-stop"
                tone: "danger"
                text: dashboard.state.captureAction === "stopping" ? "Stopping…" : "Stop"
                enabled: dashboard.canStop
                onClicked: dashboard.command("stop")
            }
            Ui.Button {
                text: "Refresh"
                onClicked: shell.refresh()
            }
        }
    }
    Ui.Section {
        visible: !!page.distributed.enabled
        heading: "Devices and clocks"
        Label {
            text: "Status: " + ({idle: "Idle", starting: "Starting devices", recording: "Recording", stop_pending: "Waiting for save", saved: "Saved on both devices", copying: "Retrieving Ego data", merging: "Merging by capture time", done: "Merged", error: "Needs review"}[page.distributed.phase] || page.distributed.phase || "Idle")
            Layout.fillWidth: true
            wrapMode: Text.Wrap
        }
        Label {
            text: "Session: " + (page.distributed.session_id || "Assigned on start")
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            color: Ui.Theme.muted
        }
        Label {
            text: "Ego SD: " + (page.distributed.ego_path || "/userdata/sdcard/capture") + (page.distributed.remote_saved ? " · Saved" : "")
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            color: Ui.Theme.muted
        }
        Label {
            text: "Jetson wrist data: " + (page.distributed.jetson_path || "Assigned on start") + (page.distributed.local_saved ? " · Saved" : "")
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            color: Ui.Theme.muted
        }
        Repeater {
            model: Object.keys((page.distributed.clock || {}).devices || {})
            delegate: Label {
                required property string modelData
                property var clock: ((page.distributed.clock || {}).devices || {})[modelData] || {}
                text: modelData + " · " + (clock.offset_ms !== undefined ? "Clock offset " + Number(clock.offset_ms).toFixed(2) + " ms · Bound " + Number(clock.offset_bound_ms).toFixed(2) + " ms" : Ui.Texts.value(clock.error) || "Not measured")
                color: clock.ok ? Ui.Theme.secondary : Ui.Theme.red
                Layout.fillWidth: true
                wrapMode: Text.Wrap
            }
        }
        Label {
            text: "Clock bound ≤ " + ((page.distributed.clock || {}).max_clock_bound_ms || 10) + " ms. Checked throughout recording; NTP does not synchronize exposure."
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            color: Ui.Theme.muted
        }
        Label {
            text: (page.distributed.clock || {}).checked_at_epoch_s ? "Last checked: " + new Date(page.distributed.clock.checked_at_epoch_s * 1000).toLocaleTimeString() : "Clocks are checked before recording."
            color: Ui.Theme.muted
            Layout.fillWidth: true
        }
        Label {
            text: page.distributed.error || (page.distributed.clock_violations || []).length ? (Ui.Texts.value(page.distributed.error) || "Clock issue · Review timing report") : (page.distributed.quality_issues || []).length ? "Video gaps · Review quality report" : ""
            visible: text.length > 0
            Layout.fillWidth: true
            wrapMode: Text.Wrap
            color: Ui.Theme.red
        }
    }
    Ui.Section {
        heading: "Recording status"
        RowLayout {
            Layout.fillWidth: true
            Ui.Badge {
                text: page.finalizing ? "Saving" : page.status.recording ? "Recording" : page.status.merge_state === "error" ? "Save failed" : "Idle"
                tone: page.finalizing ? "accent" : page.status.recording ? "success" : page.status.merge_state === "error" ? "danger" : "neutral"
            }
            Label {
                text: page.finalizing ? "Saving or merging…" : page.status.recording ? (page.distributed.enabled ? "Recording to Ego SD and Jetson" : "Recording selected topics") : page.status.merge_state === "saved" ? "Saved. Ready for the next take. Merge in Recordings." : page.status.merge_state === "done" ? "Recording saved" + ((page.status.merge_timings || {}).total_sec !== undefined ? " · Elapsed " + Number(page.status.merge_timings.total_sec).toFixed(1) + " s" : "") : page.status.merge_state === "error" ? "Check the save error below." : "Ready to record"
                Layout.fillWidth: true
                wrapMode: Text.Wrap
                color: Ui.Theme.secondary
                font.pixelSize: 14
            }
        }
        Label {
            text: page.status.output_path || ""
            visible: text.length > 0
            textFormat: Text.PlainText
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            color: Ui.Theme.muted
            font.pixelSize: 13
        }
        Label {
            text: Ui.Texts.value(page.status.merge_error) + (page.status.merge_state === "error" && page.status.staging_path ? " · Staging: " + page.status.staging_path : "")
            visible: text.length > 0
            textFormat: Text.PlainText
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            color: Ui.Theme.red
        }
        Label {
            property var taskStatus: page.status.task_status || {}
            property var stats: taskStatus.stats || {}
            text: taskStatus.active ? ((taskStatus.task || {}).name || "Current task") + " · Recorded " + (stats.recorded_takes || 0) + " takes · Next " + (stats.next_take_id || 1) : "No active task"
            Layout.fillWidth: true
            textFormat: Text.PlainText
            wrapMode: Text.Wrap
            color: Ui.Theme.muted
            font.pixelSize: 13
        }
    }
    Ui.Section {
        eyebrow: "02  STORAGE"
        heading: "Storage"
        Layout.fillWidth: true
        ColumnLayout {
            Layout.fillWidth: true
            Label {
                text: "Recording folder"
                font.bold: true
            }
            Label {
                text: (page.status.storage || {}).active_path || "Loading…"
                Layout.fillWidth: true
                wrapMode: Text.WrapAnywhere
                color: Ui.Theme.ink
                font.pixelSize: 14
            }
            Ui.Badge {
                property var space: page.status.disk_space || {}
                text: space.free_bytes !== undefined ? "Free " + (Number(space.free_bytes) / (1024 * 1024 * 1024)).toFixed(1) + " GB · " + (Number(space.free_ratio) * 100).toFixed(0) + "%" : "Free space unknown"
                tone: space.free_ratio < 0.1 ? "danger" : space.free_ratio < 0.3 ? "accent" : "neutral"
            }
            Label {
                text: "Folder: " + (page.directories.path || "Loading…")
                Layout.fillWidth: true
                wrapMode: Text.WrapAnywhere
                color: Ui.Theme.muted
            }
            RowLayout {
                Ui.Button {
                    objectName: "storage-up"
                    text: "Up"
                    enabled: !!page.directories.parent
                    onClicked: page.browse(page.directories.parent)
                }
                Ui.Button {
                    objectName: "storage-select"
                    text: "Use folder"
                    enabled: !!page.directories.selectable && !page.locked && !workspace.busy.directories
                    onClicked: shell.mutate("/api/recording/storage/select", {
                            "path": page.directories.path
                        })
                }
            }
            Flow {
                Layout.fillWidth: true
                spacing: 8
                Repeater {
                    model: page.directories.roots || []
                    delegate: Ui.Button {
                        required property var modelData
                        text: modelData.name
                        enabled: !!modelData.available
                        onClicked: page.browse(modelData.path)
                    }
                }
            }
            Repeater {
                model: page.directories.directories || []
                delegate: Ui.Button {
                    required property var modelData
                    text: "▸ " + modelData.name
                    enabled: !!modelData.writable
                    onClicked: page.browse(modelData.path)
                }
            }
        }
    }
    RowLayout {
        Label {
            text: "Topics · Selected " + page.selected.length + " / " + page.known.length
            font.bold: true
        }
        Ui.Button {
            text: "Select all"
            enabled: !page.locked
            onClicked: page.chosen = page.known.slice()
        }
        Ui.Button {
            objectName: "topics-clear"
            text: "Clear"
            enabled: !page.locked
            onClicked: page.chosen = []
        }
        Ui.Button {
            objectName: "topics-defaults"
            text: "Defaults"
            enabled: !page.locked
            onClicked: page.chosen = null
        }
    }
    Repeater {
        model: (page.catalog.cameras || []).concat((page.catalog.other || []).length ? [{
                    "label": "Other",
                    "topics": page.catalog.other
                }] : [])
        delegate: Ui.Panel {
            id: group
            required property var modelData
            Layout.fillWidth: true
            ColumnLayout {
                anchors.fill: parent
                Ui.CheckBox {
                    font.weight: Font.DemiBold
                    text: (group.modelData.label || group.modelData.namespace) + (page.distributed.enabled && group.modelData.namespace === "egohalo" ? " (SD recording)" : "")
                    enabled: !page.locked && !(page.distributed.enabled && group.modelData.namespace === "egohalo")
                    checked: (group.modelData.topics || []).length > 0 && (group.modelData.topics || []).every(function (t) {
                            return page.selected.indexOf(t.name) >= 0;
                        })
                    onToggled: page.toggle(group.modelData.topics || [], checked)
                }
                Repeater {
                    model: group.modelData.topics || []
                    delegate: Ui.CheckBox {
                        required property var modelData
                        Layout.fillWidth: true
                        text: modelData.name + " · " + (modelData.type || "")
                        enabled: !page.locked && !(page.distributed.enabled && modelData.name.indexOf("/egohalo/") === 0)
                        checked: page.selected.indexOf(modelData.name) >= 0
                        onToggled: page.toggle([modelData], checked)
                    }
                }
            }
        }
    }
    // Keep a single accessible Stop as the recorder's long topic list scrolls.
    Binding {
        target: page.shell || null
        property: "recorderStopVisible"
        when: !!page.shell && page.visible
        value: {
            var view = page.contentItem;
            if (!view || !view.contentItem) return false;
            var y = stopButton.mapToItem(view.contentItem, 0, 0).y - view.contentY;
            return y >= 0 && y + stopButton.height <= view.height;
        }
    }
}
