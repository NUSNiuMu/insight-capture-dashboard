import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import "../ui" as Ui

PageFrame {
    id: page
    property var shell
    property var integrityReport: null
    property string integrityBag: ""
    property bool awaitingResult: false
    property var scoring: workspace.data.scoring || {}
    property bool running: scoring.status === "running" || !!workspace.busy.scoringStart || awaitingResult
    property bool selectedResult: !!bag.selector && scoring.bag_name === bag.selector
    property string scoreError: (integrityBag === bag.selector && workspace.errors.scoringStart) || workspace.errors.scoring
        || (selectedResult && !running && scoring.status === "error" ? scoring.error || "Scoring failed" : "")
    heading: "Scoring"
    description: "Check video integrity and score trajectories."
    Ui.Section {
        eyebrow: "01  QUALITY"
        heading: "Recording"
        RowLayout {
            Layout.fillWidth: true
            BagPicker {
                id: bag
                objectName: "scoring-bag"
                Layout.fillWidth: true
                enabled: !page.running
            }
            Ui.TextField {
                id: topic
                placeholderText: "Trajectory topic (optional)"
                Layout.preferredWidth: 280
                enabled: !page.running
            }
            Ui.Button {
                text: "Refresh"
                onClicked: shell.refresh()
            }
            Ui.Button {
                objectName: "scoring-run"
                text: "Check and score"
                highlighted: true
                enabled: !!bag.selector && !page.running && !workspace.busy.scoringIntegrity
                onClicked: {
                    page.integrityReport = null;
                    page.integrityBag = bag.selector;
                    page.awaitingResult = true;
                    var body = {
                        "bag_name": bag.selector
                    };
                    if (topic.text.trim())
                        body.topic = topic.text.trim();
                    workspace.request("scoringStart", "/api/scoring/run", "POST", body);
                    workspace.request("scoringIntegrity", "/api/integrity/run", "POST", {
                            "bag_name": bag.selector
                        });
                }
            }
        }
    }
    BusyIndicator {
        running: page.running
        visible: running
    }
    IntegrityPanel {
        report: page.integrityBag === bag.selector ? page.integrityReport : null
        checking: page.integrityBag === bag.selector && !!workspace.busy.scoringIntegrity
        error: page.integrityBag === bag.selector ? (workspace.errors.scoringIntegrity || "") : ""
    }
    Ui.Section {
        heading: "Scores"
        Layout.fillWidth: true
        Label {
            text: page.scoreError || (page.running ? "Scoring…" : page.selectedResult && page.scoring.status === "done" ? "Scored: " + bag.currentText : "Select a recording to score.")
            textFormat: Text.PlainText
            color: page.scoreError ? Ui.Theme.red : Ui.Theme.muted
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
        }
        ScoringResults {
            objectName: "scoring-results"
            result: page.selectedResult && !page.scoreError && !page.running && page.scoring.status === "done" ? page.scoring.result || null : null
            Layout.fillWidth: true
        }
    }
    Connections {
        target: workspace
        function onCompleted(key, success) {
            if (key === "scoringIntegrity")
                page.integrityReport = success ? workspace.data.scoringIntegrity : null;
            if (key === "scoringStart") {
                if (success) workspace.request("scoring", "/api/scoring/status");
                else page.awaitingResult = false;
            }
            if (key === "scoring" && !workspace.busy.scoringStart)
                page.awaitingResult = false;
        }
    }
}
