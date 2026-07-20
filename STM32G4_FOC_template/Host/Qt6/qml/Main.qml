import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtCharts

ApplicationWindow {
    visible: true
    width: 1280
    height: 820
    minimumWidth: 1020
    minimumHeight: 680
    title: "Odriver Studio"
    color: "#f4f6f8"

    property color ink: "#17202b"
    property color secondaryInk: "#697586"
    property color line: "#dfe4ea"
    property color surface: "#ffffff"
    property color surfaceAlt: "#f8fafc"
    property color blue: "#2563eb"
    property color green: "#159570"
    property color red: "#d14343"
    property bool waveformPaused: false
    property int selectedPage: 0

    function metric(label, value, unit, color) {
        return { label: label, value: value, unit: unit, color: color }
    }

    header: Rectangle {
        height: 72
        color: surface
        border.color: line
        RowLayout {
            anchors.fill: parent
            anchors.leftMargin: 24
            anchors.rightMargin: 24
            spacing: 18
            ColumnLayout {
                spacing: 1
                Label { text: "ODRIVER"; color: blue; font.bold: true; font.pixelSize: 18 }
                Label { text: "Motor control studio"; color: secondaryInk; font.pixelSize: 11 }
            }
            Rectangle { width: 1; height: 32; color: line }
            Label { text: selectedPage === 0 ? "Overview" : selectedPage === 1 ? "Waveforms" : "Configuration"; color: ink; font.pixelSize: 18; font.bold: true }
            Item { Layout.fillWidth: true }
            Label { text: "Serial"; color: secondaryInk }
            ComboBox { id: ports; model: host.ports; Layout.preferredWidth: 140 }
            Button { text: "Refresh"; onClicked: host.refreshPorts() }
            Button {
                text: host.connected ? "Disconnect" : "Connect"
                highlighted: !host.connected
                onClicked: host.toggleConnection(ports.currentText)
            }
            Rectangle {
                width: 82; height: 30; radius: 15
                color: host.connected ? "#e7f7f1" : "#eef1f4"
                RowLayout { anchors.fill: parent; anchors.leftMargin: 10; spacing: 7
                    Rectangle { width: 8; height: 8; radius: 4; color: host.connected ? green : secondaryInk }
                    Label { text: host.connected ? "Online" : "Offline"; color: host.connected ? green : secondaryInk; font.bold: true; font.pixelSize: 11 }
                }
            }
        }
    }

    RowLayout {
        anchors.fill: parent
        anchors.topMargin: 72
        spacing: 0

        Rectangle {
            Layout.fillHeight: true
            Layout.preferredWidth: 190
            color: "#1f2937"
            ColumnLayout {
                anchors.fill: parent
                anchors.topMargin: 22
                spacing: 6
                Label { text: "WORKSPACE"; color: "#9aa6b5"; font.pixelSize: 10; font.bold: true; leftPadding: 22; bottomPadding: 8 }
                Repeater {
                    model: ["Overview", "Waveforms", "Configuration"]
                    delegate: Rectangle {
                        Layout.fillWidth: true; height: 44
                        color: index === selectedPage ? "#334155" : "transparent"
                        Rectangle { width: 3; height: parent.height; color: blue; visible: index === selectedPage }
                        RowLayout { anchors.fill: parent; anchors.leftMargin: 22; spacing: 12
                            Label { text: index === 0 ? "O" : index === 1 ? "W" : "C"; color: index === selectedPage ? "#ffffff" : "#9aa6b5"; font.bold: true }
                            Label { text: modelData; color: index === selectedPage ? "#ffffff" : "#c5ced8"; font.pixelSize: 13 }
                        }
                        MouseArea { anchors.fill: parent; onClicked: selectedPage = index }
                    }
                }
                Item { Layout.fillHeight: true }
                ColumnLayout { Layout.fillWidth: true; Layout.leftMargin: 22; Layout.rightMargin: 18; spacing: 5
                    Label { text: "DEVICE"; color: "#9aa6b5"; font.pixelSize: 10; font.bold: true }
                    Label { text: "Axis 0"; color: "#e5e7eb"; font.bold: true }
                    Label { text: host.connected ? "Ready for commands" : "Connect a controller"; color: "#9aa6b5"; font.pixelSize: 11; wrapMode: Text.WordWrap }
                }
                Item { height: 24 }
            }
        }

        StackLayout {
            Layout.fillWidth: true; Layout.fillHeight: true
            currentIndex: selectedPage

            Item {
                Flickable {
                    anchors.fill: parent; contentWidth: width; contentHeight: overviewColumn.height + 36; clip: true
                    ColumnLayout { id: overviewColumn; x: 24; y: 24; width: parent.width - 48; spacing: 18
                        RowLayout { Layout.fillWidth: true; spacing: 12
                            Label { text: "Overview"; color: ink; font.pixelSize: 22; font.bold: true }
                            Label { text: "Live telemetry and drive health"; color: secondaryInk; font.pixelSize: 13 }
                            Item { Layout.fillWidth: true }
                            Button { text: "Clear faults"; enabled: host.connected; onClicked: host.clearErrors() }
                        }
                        RowLayout { Layout.fillWidth: true; spacing: 12
                            Repeater {
                                model: [
                                    { name: "Axis state", value: host.axisState, unit: "", tone: blue },
                                    { name: "Position", value: host.position.toFixed(3), unit: "turn", tone: ink },
                                    { name: "Velocity", value: host.velocity.toFixed(2), unit: "turn/s", tone: ink },
                                    { name: "Bus voltage", value: host.busVoltage.toFixed(2), unit: "V", tone: ink }
                                ]
                                delegate: Rectangle {
                                    Layout.fillWidth: true; Layout.preferredHeight: 106; color: surface; border.color: line; radius: 6
                                    ColumnLayout { anchors.fill: parent; anchors.margins: 16; spacing: 6
                                        Label { text: modelData.name; color: secondaryInk; font.pixelSize: 12 }
                                        RowLayout { spacing: 6
                                            Label { text: modelData.value; color: modelData.tone; font.pixelSize: 25; font.bold: true }
                                            Label { text: modelData.unit; color: secondaryInk; font.pixelSize: 11; Layout.alignment: Qt.AlignBottom }
                                        }
                                        Rectangle { Layout.fillWidth: true; height: 3; color: modelData.tone; opacity: 0.18; radius: 2 }
                                    }
                                }
                            }
                        }
                        RowLayout { Layout.fillWidth: true; spacing: 18
                            Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 270; color: surface; border.color: line; radius: 6
                                ColumnLayout { anchors.fill: parent; anchors.margins: 18; spacing: 12
                                    Label { text: "Control snapshot"; color: ink; font.pixelSize: 16; font.bold: true }
                                    GridLayout { Layout.fillWidth: true; columns: 2; rowSpacing: 13; columnSpacing: 25
                                        Label { text: "Torque"; color: secondaryInk }
                                        Label { text: host.torque.toFixed(3) + " Nm"; color: ink; font.bold: true }
                                        Label { text: "Bus current"; color: secondaryInk }
                                        Label { text: host.busCurrent.toFixed(3) + " A"; color: ink; font.bold: true }
                                        Label { text: "Axis errors"; color: secondaryInk }
                                        Label { text: "0x" + host.axisError.toString(16); color: host.axisError ? red : green; font.bold: true }
                                        Label { text: "Motor errors"; color: secondaryInk }
                                        Label { text: "0x" + host.motorError.toString(16); color: host.motorError ? red : green; font.bold: true }
                                    }
                                    Item { Layout.fillHeight: true }
                                    Label { text: host.connected ? "Telemetry link active" : "No telemetry received"; color: host.connected ? green : secondaryInk; font.pixelSize: 12 }
                                }
                            }
                            Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 270; color: surface; border.color: line; radius: 6
                                ColumnLayout { anchors.fill: parent; anchors.margins: 18; spacing: 12
                                    Label { text: "Fault monitor"; color: ink; font.pixelSize: 16; font.bold: true }
                                    Rectangle { Layout.fillWidth: true; height: 42; radius: 5; color: host.axisError || host.motorError ? "#fff0f0" : "#eaf8f3"
                                        RowLayout { anchors.fill: parent; anchors.margins: 12; spacing: 9
                                            Rectangle { width: 9; height: 9; radius: 5; color: host.axisError || host.motorError ? red : green }
                                            Label { text: host.axisError || host.motorError ? "Fault requires attention" : "System healthy"; color: host.axisError || host.motorError ? red : green; font.bold: true }
                                        }
                                    }
                                    Label { text: "Axis  0x" + host.axisError.toString(16); color: secondaryInk }
                                    Label { text: "Motor 0x" + host.motorError.toString(16); color: secondaryInk }
                                    Item { Layout.fillHeight: true }
                                    Button { text: "Open diagnostics"; Layout.fillWidth: true; onClicked: selectedPage = 1 }
                                }
                            }
                        }
                    }
                }
            }

            Item {
                ColumnLayout { anchors.fill: parent; anchors.margins: 24; spacing: 16
                    RowLayout { Layout.fillWidth: true
                        ColumnLayout {
                            spacing: 2
                            Label { text: "Waveforms"; color: ink; font.pixelSize: 22; font.bold: true }
                            Label { text: "Inspect control-loop telemetry"; color: secondaryInk }
                        }
                        Item { Layout.fillWidth: true }
                        ComboBox { model: ["Phase current A", "Iq measured", "Bus voltage", "Velocity"] }
                        ComboBox { model: ["10 s", "30 s", "60 s"]; currentIndex: 0 }
                        Button { text: waveformPaused ? "Resume" : "Pause"; onClicked: waveformPaused = !waveformPaused }
                        Button { text: "Clear"; onClicked: series.clear() }
                    }
                    Rectangle { Layout.fillWidth: true; Layout.fillHeight: true; color: surface; border.color: line; radius: 6
                        ColumnLayout { anchors.fill: parent; anchors.margins: 18; spacing: 12
                            RowLayout { Layout.fillWidth: true
                                Label { text: "Live channel"; color: ink; font.bold: true }
                                Label { text: waveformPaused ? "Paused" : "Streaming"; color: waveformPaused ? secondaryInk : green; font.pixelSize: 12 }
                                Item { Layout.fillWidth: true }
                                Label { text: host.waveform.length + " samples"; color: secondaryInk; font.pixelSize: 12 }
                            }
                            ChartView {
                                id: chart
                                Layout.fillWidth: true; Layout.fillHeight: true
                                antialiasing: true; backgroundColor: surface; legend.visible: false
                                plotAreaColor: "#fbfcfd"
                                ValueAxis { id: axisX; min: 0; max: 10; labelsColor: secondaryInk; gridLineColor: "#e6eaf0" }
                                ValueAxis { id: axisY; min: -10; max: 10; labelsColor: secondaryInk; gridLineColor: "#e6eaf0" }
                                LineSeries { id: series; axisX: axisX; axisY: axisY; color: blue; width: 2 }
                                Connections {
                                    target: host
                                    function onWaveformChanged() {
                                        if (waveformPaused)
                                            return
                                        series.clear()
                                        for (let i = 0; i < host.waveform.length; ++i) {
                                            series.append(host.waveform[i].x, host.waveform[i].y)
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            Item {
                Flickable { anchors.fill: parent; contentWidth: width; contentHeight: configColumn.height + 40; clip: true
                    ColumnLayout { id: configColumn; x: 24; y: 24; width: parent.width - 48; spacing: 18
                        ColumnLayout {
                            spacing: 2
                            Label { text: "Configuration"; color: ink; font.pixelSize: 22; font.bold: true }
                            Label { text: "Tune limits and operating parameters"; color: secondaryInk }
                        }
                        Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 220; color: surface; border.color: line; radius: 6
                            ColumnLayout { anchors.fill: parent; anchors.margins: 20; spacing: 14
                                Label { text: "Motor limits"; color: ink; font.pixelSize: 16; font.bold: true }
                                RowLayout { Layout.fillWidth: true; spacing: 24
                                    Label { text: "Current limit"; color: secondaryInk; Layout.preferredWidth: 130 }
                                    SpinBox { id: currentLimit; from: 0; to: 30000; stepSize: 100; value: 5000; editable: true; Layout.preferredWidth: 220 }
                                    Label { text: "mA"; color: secondaryInk }
                                    Item { Layout.fillWidth: true }
                                }
                                Label { text: "Changes are applied to the live configuration and should be saved only while the axis is idle."; color: secondaryInk; font.pixelSize: 12 }
                                RowLayout { spacing: 10
                                    Button { text: "Write parameter"; enabled: host.connected; highlighted: true; onClicked: host.writeCurrentLimit(currentLimit.value / 1000.0) }
                                    Button { text: "Clear faults"; enabled: host.connected; onClicked: host.clearErrors() }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
