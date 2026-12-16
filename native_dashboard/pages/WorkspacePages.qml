import QtQuick
import QtQuick.Controls

Item {
    id: pages
    required property string page
    property string scope: "all"
    property var cacheStats: ({})
    property var lastSwitch: ({})
    property real switchStarted: 0
    property bool lastRecording: false
    property string lastTaskState: ""
    property string lastMergeState: ""
    readonly property bool liveIdle: !dashboard.captureLocked && !dashboard.playback && !dashboard.playbackBusy
    property bool recorderStopVisible: false
    signal openSpatial(string bag)
    signal openTasks()
    property var definitions: [{
            "key": "sessions",
            "file": "SessionsPage.qml"
        }, {
            "key": "bags",
            "file": "BagsPage.qml"

        }, {
            "key": "scoring",
            "file": "ScoringPage.qml"
        }, {
            "key": "optimization",
            "file": "OptimizationPage.qml"
        }, {
            "key": "recording",
            "file": "RecorderPage.qml"
        }, {
            "key": "settings",
            "file": "SettingsPage.qml"
        }]
    property var titles: ({
            "sessions": "Tasks",
            "bags": "Recordings",
            "scoring": "Scoring",
            "optimization": "Optimize",
            "recording": "Recorder",
            "settings": "Settings"
        })
    function get(key, path, force) {
        if (force)
            workspace.request(key, path);
        else
            workspace.ensure(key, path, key === "bags" ? 60000 : key === "tasks" || key === "runs" ? 15000 : 2000);
    }
    function mutate(path, body, method) {
        workspace.request("action", path, method || "POST", body || {});
    }
    function refresh(force) {
        if (force === undefined)
            force = true;
        if (page === "sessions") {
            get("tasks", "/api/tasks", force);
            get("sessions", "/api/sessions", force);
        }
        if (["bags", "scoring", "optimization"].indexOf(page) >= 0)
            get("bags", "/api/rosbags?scope=" + scope, force);
        if (page === "bags")
            get("savedRecordings", "/api/postprocessing/recordings", force);
        if (page === "scoring")
            get("scoring", "/api/scoring/status", force);
        if (page === "optimization") {
            get("optimization", "/api/optimization/status", force);
            get("runs", "/api/optimization/runs", force);
        }
        if (page === "recording") {
            if (force) dashboard.refreshRecording();
            get("topics", "/api/recording/topics", force);
            get("directories", "/api/recording/storage/directories", force);
        }
        if (page === "settings")
            get("settings", "/api/settings", force);
    }
    function poll() {
        var key = {
            "bags": "savedRecordings",
            "scoring": "scoring",
            "optimization": "optimization"
        }[page];
        var path = {
            "bags": "/api/postprocessing/recordings",
            "scoring": "/api/scoring/status",
            "optimization": "/api/optimization/status"
        }[page];
        if (key)
            workspace.request(key, path);
    }
    function ready(key, created) {
        if (created) {
            var stats = Object.assign({}, cacheStats);
            stats[key] = (stats[key] || 0) + 1;
            cacheStats = stats;
        }
        if (page === key) {
            lastSwitch = {
                "page": key,
                "reused": !created,
                "ready_ms": Date.now() - switchStarted
            };
            Qt.callLater(function () {
                    if (pages.page === key)
                        pages.refresh(false);
                });
        }
    }
    function selectPage() {
        switchStarted = Date.now();
        for (var i = 0; i < definitions.length; ++i)
            if (definitions[i].key === page) {
                var loader = pageRepeater.itemAt(i);
                if (!loader)
                    return;
                if (loader.status === Loader.Ready)
                    ready(page, false);
                else
                    loader.loadedOnce = true;
                return;
            }
    }
    onPageChanged: selectPage()
    Component.onCompleted: selectPage()
    Repeater {
        id: pageRepeater
        model: pages.definitions
        delegate: Loader {
            required property var modelData
            property bool loadedOnce: false
            anchors.fill: parent
            visible: pages.visible && pages.page === modelData.key
            active: loadedOnce
            asynchronous: true
            source: "qrc:/pages/" + modelData.file
            onLoaded: {
                item.shell = pages;
                pages.ready(modelData.key, true);
            }
        }
    }
    Label {
        anchors.centerIn: parent
        text: "Opening…"
        color: "#7a7060"
        visible: pages.visible && !!pages.page && !pages.cacheStats[pages.page]
    }
    Timer {
        interval: 2000
        running: pages.visible
        repeat: true
        onTriggered: pages.poll()
    }
    Connections {
        target: dashboard
        function onStateChanged() {
            var recording = !!dashboard.state.recording;
            var task = JSON.stringify(dashboard.state.task || {});
            var merge = dashboard.state.mergeState || "";
            var saved = (merge === "done" || merge === "saved") && pages.lastMergeState !== merge;
            var changedTask = task !== pages.lastTaskState;
            if (recording !== pages.lastRecording || changedTask || saved) {
                workspace.invalidate("tasks");
                workspace.invalidate("sessions");
                if (saved) workspace.invalidate("savedRecordings");
                if ((saved && merge === "done") || (changedTask && pages.scope === "current"))
                    workspace.invalidate("bags");
                if (pages.page === "sessions" || ((saved || changedTask) && ["bags", "scoring", "optimization"].indexOf(pages.page) >= 0))
                    pages.refresh(false);
            }
            pages.lastRecording = recording;
            pages.lastTaskState = task;
            pages.lastMergeState = merge;
        }
    }
    Connections {
        target: workspace
        function onCompleted(key, success) {
            if (key === "action" && success)
                pages.refresh();
        }
    }
}
