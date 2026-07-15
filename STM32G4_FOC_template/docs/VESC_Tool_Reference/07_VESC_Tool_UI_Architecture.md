# VESC Tool UI Architecture

> **Scope:** Desktop (Qt Widgets) and Mobile (QML) dual-interface design
> **Target Audience:** Developers porting STM32G4 / ODrive-style motor controllers who want to build or extend their own VESC Tool--compatible upper computer

---

## Table of Contents

1. [UI Architecture Overview](#1-ui-architecture-overview)
2. [Desktop UI (Qt Widgets) Architecture](#2-desktop-ui-qt-widgets-architecture)
3. [Desktop Pages -- Complete Specification](#3-desktop-pages)
4. [Custom Widget Components](#4-custom-widget-components)
5. [Mobile UI (QML) Architecture](#5-mobile-ui-qml-architecture)
6. [Theming and Styling](#6-theming-and-styling)
7. [Internationalization (i18n)](#7-internationalization-i18n)
8. [Accessibility Features](#8-accessibility-features)
9. [UI Design Patterns and Best Practices](#9-ui-design-patterns-and-best-practices)
10. [How to Design Your Own Upper Computer UI](#10-how-to-design-your-own-upper-computer-ui)

---

## 1. UI Architecture Overview

### 1.1 Dual-Interface Design Philosophy

VESC Tool ships _two_ complete user interfaces from a single C++ codebase:

```
                  +--------------------------------------------+
                  |          VESC Tool Application              |
                  |  (C++ Core: Commands, Parameters, CANopen)  |
                  +--------------------------------------------+
                             |                  |
                   +---------+                  +---------+
                   |                                    |
          +--------v--------+                +----------v---------+
          |  Desktop UI     |                |   Mobile UI        |
          |  Qt Widgets     |                |   QML (Qt Quick)   |
          |  (pages/*.cpp)  |                |   (qml/*.qml)      |
          +-----------------+                +--------------------+
```

The desktop interface targets Windows, macOS, and Linux users who need full access to every configuration parameter, real-time plotting, firmware flashing, and scripting. The mobile interface (iOS/Android) provides a streamlined subset of these capabilities optimized for touch screens, BLE connectivity, and on-the-go tuning.

Both UIs share the same `Commands` and `Config` C++ classes, which encapsulate the VESC packet protocol. This means any feature added to the backend immediately becomes available on both interfaces without duplication of protocol logic.

### 1.2 Shared Backend Model

The architecture follows a classic Model-View pattern where the Model is entirely in C++ and the Views are either Qt Widgets (desktop) or QML (mobile):

```
 +-------------------+       +---------------------------+
 |   Commands        |       |   Config / ParamManager   |
 |  (packet I/O)     |<----->|  (parameter tree, MCCONF, |
 |   send/recv       |       |   APPCONF, firmware info) |
 +-------------------+       +---------------------------+
          |                              |
          v                              v
 +-------------------+       +---------------------------+
 |   Signal/Slot      |       |   Q_PROPERTY bindings     |
 |   (Qt Widgets)     |       |   (QML)                   |
 +-------------------+       +---------------------------+
```

Key shared classes:

- **Commands**: Wraps the packet serialization layer. Methods like `getVesc()`, `setCurrent()`, `getDecodedConf()`, `getDecodedAppConf()`, `reboot()` etc. Emit Qt signals on data arrival.
- **Config**: Holds MCCONF (motor configuration) and APPCONF (application configuration) data. Provides getter/setter pairs for every parameter with range validation and units.
- **Packet**: Low-level framing (COBS-encoded) and CRC-32 verification.

### 1.3 Desktop vs Mobile Comparison

| Feature | Desktop (Qt Widgets) | Mobile (QML) |
|---|---|---|
| **GUI Framework** | Qt Widgets (QMainWindow, QStackedWidget, QCustomPlot) | Qt Quick (QML + JavaScript) |
| **Connection Types** | Serial (QSerialPort), TCP (QTcpSocket), USB (libusb) | BLE (QLowEnergyController), serial (Android USB), WiFi |
| **Page Count** | 25+ dedicated page classes | ~15 screens, many composable |
| **Real-Time Plotting** | QCustomPlot (native C++, high perf) | Canvas2D / ChartView (JS, lower perf) |
| **Scripting** | Embedded QCodeEditor with LispBM and QML | Not available |
| **Firmware Flashing** | STM32 DFU, SWD (OpenOCD), ESP32 flasher | BLE DFU only |
| **Terminal** | Full VT100-style terminal widget | No terminal |
| **Custom GUI** | HTML-based dynamic panel (QWebEngine) | QML-based HwUi/AppUi loader |
| **Touch Optimization** | No (mouse-first) | Yes (swipe, pinch, large targets) |
| **Theme** | QSS stylesheets + palette | QML QtQuick.Controls 2 theme |
| **Translation** | Qt Linguist .ts/.qm | Same .ts/.qm (shared strings) |

---

## 2. Desktop UI (Qt Widgets) Architecture

### 2.1 MainWindow Class -- Deep Dive

`MainWindow` is the top-level QMainWindow subclass that owns all desktop UI components. It is declared in `mainwindow.h` and implemented in `mainwindow.cpp`.

#### 2.1.1 Class Declaration Outline

```cpp
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

    // Singleton-like access (only one instance)
    static MainWindow* getInstance();

    // Page registration
    void addPage(QString name, QWidget *page);
    void setPage(int index);
    QWidget* getPage(const QString &name) const;

    // Connection management
    void connectSerial(const QString &port, int baud);
    void connectTCP(const QString &host, int port);
    void connectBLE(const QString &address);
    void disconnectDevice();
    bool isConnected() const;

    // Status bar helpers
    void showStatus(const QString &msg, int timeout = 0);
    void setFirmwareVersion(const QString &version);
    void setCanId(int id);

    // Accessors for subsystems
    Commands* getCommands() const;
    Config* getConfig() const;
    SidebarWidget* getSidebar() const;

signals:
    void connected();
    void disconnected();
    void firmwareVersionReceived(QString version);

private slots:
    void onConnectClicked();
    void onDisconnectClicked();
    void onFirmwareClicked();
    void onSettingsClicked();
    void onTimerTick();
    void onRtDataReceived(QLinkedList<canData> data);

private:
    void setupUI();
    void createMenuBar();
    void createToolBar();
    void createStatusBar();
    void createCentralWidget();
    void createSidebar();
    void createPages();
    void connectSignals();

    // Subcomponents
    SidebarWidget       *m_sidebar;
    QStackedWidget      *m_stack;
    QToolBar            *m_toolbar;
    QStatusBar          *m_statusbar;
    ConnectionPanel     *m_connectionPanel;
    BottomControlPanel  *m_bottomControl;

    // Core backend
    Commands            *m_commands;
    Config              *m_config;

    // Timer for periodic updates
    QTimer              *m_timer;

    // Page map for named lookup
    QMap<QString, QWidget*> m_pages;
};
```

#### 2.1.2 Constructor Implementation Pattern

The constructor follows a strict initialization order:

```cpp
MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , m_commands(new Commands(this))
    , m_config(new Config(this))
    , m_timer(new QTimer(this))
{
    // 1. Create the backend objects FIRST
    m_commands->setConfig(m_config);

    // 2. Build the widget hierarchy
    setupUI();

    // 3. Register all pages
    createPages();

    // 4. Wire signals and slots
    connectSignals();

    // 5. Start periodic refresh timer
    connect(m_timer, &QTimer::timeout,
            this, &MainWindow::onTimerTick);
    m_timer->start(50); // 20 Hz refresh

    // 6. Restore window geometry from QSettings
    QSettings settings;
    restoreGeometry(settings.value("geometry").toByteArray());
    restoreState(settings.value("windowState").toByteArray());
}
```

#### 2.1.3 setupUI() Method

```cpp
void MainWindow::setupUI() {
    // Window properties
    setWindowTitle(tr("VESC Tool"));
    setMinimumSize(1024, 680);
    resize(1280, 800);

    // Menu bar (File, View, Tools, Help)
    createMenuBar();

    // Toolbar at top
    createToolBar();

    // Central area: sidebar + stacked widget
    createCentralWidget();

    // Bottom control panel (duty/current/position sliders)
    m_bottomControl = new BottomControlPanel(m_commands, this);
    addDockWidget(Qt::BottomDockWidgetArea, m_bottomControl);

    // Status bar at bottom
    createStatusBar();
}
```

### 2.2 Sidebar Navigation System

The sidebar uses a `QListWidget` paired with a `QStackedWidget` -- a classic pattern that provides tab-less page switching.

#### 2.2.1 SidebarWidget Class

```cpp
class SidebarWidget : public QWidget {
    Q_OBJECT
public:
    explicit SidebarWidget(QWidget *parent = nullptr);

    void addItem(const QIcon &icon, const QString &text,
                 const QString &category = QString());
    void setCurrentRow(int row);
    int currentRow() const;

signals:
    void currentRowChanged(int row);

private:
    QListWidget *m_list;
};

// Construction:
SidebarWidget::SidebarWidget(QWidget *parent) : QWidget(parent) {
    QVBoxLayout *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);

    m_list = new QListWidget(this);
    m_list->setIconSize(QSize(24, 24));
    m_list->setSpacing(2);
    m_list->setFrameShape(QFrame::NoFrame);
    // Stylesheet for dark sidebar:
    m_list->setStyleSheet(R"(
        QListWidget {
            background-color: #2b2b2b;
            color: #dcdcdc;
            border: none;
        }
        QListWidget::item:selected {
            background-color: #3a3a3a;
            color: #ffffff;
            border-left: 3px solid #4a9eff;
        }
        QListWidget::item:hover {
            background-color: #353535;
        }
    )");

    lay->addWidget(m_list);

    connect(m_list, &QListWidget::currentRowChanged,
            this, &SidebarWidget::currentRowChanged);
}
```

#### 2.2.2 Page Registration Pattern

```cpp
void MainWindow::addPage(const QString &name, QWidget *page) {
    int idx = m_stack->addWidget(page);
    m_pages[name] = page;
    // Sidebar item is added separately so that the order
    // in the sidebar can differ from the stack order:
    // m_sidebar->addItem(icon, displayName, category);
}

void MainWindow::setPage(int index) {
    m_stack->setCurrentIndex(index);
    m_sidebar->setCurrentRow(index);
}
```

The `QListWidget::currentRowChanged` signal is connected to `QStackedWidget::setCurrentIndex` to keep them synchronized:

```cpp
connect(m_sidebar, &SidebarWidget::currentRowChanged,
        m_stack, &QStackedWidget::setCurrentIndex);
```

Category headers in the sidebar (separator items) are disabled and unselectable:

```cpp
QListWidgetItem *cat = new QListWidgetItem("Detection");
cat->setFlags(cat->flags() & ~Qt::ItemIsSelectable);
cat->setForeground(QColor("#888888"));
m_sidebar->addItem(cat);
```

### 2.3 Toolbar Design

The toolbar provides the most frequently used actions: connection, control, and firmware operations.

```cpp
void MainWindow::createToolBar() {
    m_toolbar = addToolBar(tr("Main"));
    m_toolbar->setMovable(false);
    m_toolbar->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);

    // --- Connection group ---
    QAction *connectAct = m_toolbar->addAction(
        QIcon(":/res/icons/connect.png"), tr("Connect"));
    QAction *disconnectAct = m_toolbar->addAction(
        QIcon(":/res/icons/disconnect.png"), tr("Disconnect"));
    disconnectAct->setEnabled(false);
    m_toolbar->addSeparator();

    // --- Firmware group ---
    QAction *fwAct = m_toolbar->addAction(
        QIcon(":/res/icons/firmware.png"), tr("Firmware"));
    QAction *settingsAct = m_toolbar->addAction(
        QIcon(":/res/icons/settings.png"), tr("Settings"));
    m_toolbar->addSeparator();

    // --- Control group ---
    QAction *rebootAct = m_toolbar->addAction(
        QIcon(":/res/icons/reboot.png"), tr("Reboot"));
    QAction *readConfAct = m_toolbar->addAction(
        QIcon(":/res/icons/read.png"), tr("Read Config"));
    QAction *writeConfAct = m_toolbar->addAction(
        QIcon(":/res/icons/write.png"), tr("Write Config"));

    // Signal connections
    connect(connectAct, &QAction::triggered,
            this, &MainWindow::onConnectClicked);
    connect(disconnectAct, &QAction::triggered,
            this, &MainWindow::onDisconnectClicked);
    connect(fwAct, &QAction::triggered,
            this, &MainWindow::onFirmwareClicked);
    connect(settingsAct, &QAction::triggered,
            this, &MainWindow::onSettingsClicked);
    connect(rebootAct, &QAction::triggered, [this]() {
        m_commands->reboot();
    });
    connect(readConfAct, &QAction::triggered, [this]() {
        if (m_commands->isLimitedMode()) return;
        m_commands->getDecodedConf();
        m_commands->getDecodedAppConf();
    });
    connect(writeConfAct, &QAction::triggered, [this]() {
        if (m_commands->isLimitedMode()) return;
        m_commands->setDecodedConf(m_config);
    });
}
```

### 2.4 Bottom Control Panel

The bottom control panel is a QDockWidget that houses sliders for real-time motor control. It appears only when connected.

```cpp
class BottomControlPanel : public QDockWidget {
    Q_OBJECT
public:
    explicit BottomControlPanel(Commands *cmd,
                                 QWidget *parent = nullptr);

private slots:
    void onDutyChanged(double value);
    void onCurrentChanged(double value);
    void onSpeedChanged(double value);
    void onPositionChanged(double value);
    void onBrakeClicked();
    void onDirectionChanged(int index);

private:
    Commands *m_cmd;
    QSlider  *m_dutySlider;
    QSlider  *m_currentSlider;
    QSlider  *m_speedSlider;
    QSlider  *m_positionSlider;
    QLabel   *m_dutyValue;
    QLabel   *m_currentValue;
    QLabel   *m_speedValue;
    QLabel   *m_positionValue;
    QPushButton *m_brakeBtn;
    QComboBox   *m_directionCombo;
};
```

Construction and layout:

```cpp
BottomControlPanel::BottomControlPanel(Commands *cmd, QWidget *parent)
    : QDockWidget(tr("Motor Control"), parent), m_cmd(cmd) {
    setAllowedAreas(Qt::BottomDockWidgetArea);
    setFeatures(QDockWidget::NoDockWidgetFeatures);

    QWidget *w = new QWidget(this);
    QHBoxLayout *lay = new QHBoxLayout(w);

    // Duty Cycle
    QVBoxLayout *dutyLay = new QVBoxLayout();
    dutyLay->addWidget(new QLabel(tr("Duty")));
    m_dutySlider = new QSlider(Qt::Horizontal);
    m_dutySlider->setRange(-1000, 1000); // -1.0 to 1.0 * 1000
    dutyLay->addWidget(m_dutySlider);
    m_dutyValue = new QLabel("0.00");
    dutyLay->addWidget(m_dutyValue);
    lay->addLayout(dutyLay);

    // Current Control
    QVBoxLayout *curLay = new QVBoxLayout();
    curLay->addWidget(new QLabel(tr("Current (A)")));
    m_currentSlider = new QSlider(Qt::Horizontal);
    m_currentSlider->setRange(-20000, 20000);
    curLay->addWidget(m_currentSlider);
    m_currentValue = new QLabel("0.00");
    curLay->addWidget(m_currentValue);
    lay->addLayout(curLay);

    // Speed Control (RPM)
    QVBoxLayout *spdLay = new QVBoxLayout();
    spdLay->addWidget(new QLabel(tr("Speed (RPM)")));
    m_speedSlider = new QSlider(Qt::Horizontal);
    m_speedSlider->setRange(-50000, 50000);
    spdLay->addWidget(m_speedSlider);
    m_speedValue = new QLabel("0");
    spdLay->addWidget(m_speedValue);
    lay->addLayout(spdLay);

    // Position Control (degrees)
    QVBoxLayout *posLay = new QVBoxLayout();
    posLay->addWidget(new QLabel(tr("Position (deg)")));
    m_positionSlider = new QSlider(Qt::Horizontal);
    m_positionSlider->setRange(0, 36000); // 0.0 to 360.00
    posLay->addWidget(m_positionSlider);
    m_positionValue = new QLabel("0.0");
    posLay->addWidget(m_positionValue);
    lay->addLayout(posLay);

    // Brake button
    m_brakeBtn = new QPushButton(tr("BRAKE"));
    m_brakeBtn->setStyleSheet(
        "QPushButton { background-color: #cc3333; color: white;"
        " font-weight: bold; padding: 12px; border-radius: 4px; }");
    lay->addWidget(m_brakeBtn);

    // Direction combobox
    m_directionCombo = new QComboBox();
    m_directionCombo->addItem(tr("Forward"));
    m_directionCombo->addItem(tr("Reverse"));
    lay->addWidget(m_directionCombo);

    setWidget(w);

    // Signal connections
    connect(m_dutySlider, &QSlider::valueChanged,
            this, &BottomControlPanel::onDutyChanged);
    connect(m_currentSlider, &QSlider::valueChanged,
            this, &BottomControlPanel::onCurrentChanged);
    connect(m_speedSlider, &QSlider::valueChanged,
            this, &BottomControlPanel::onSpeedChanged);
    connect(m_positionSlider, &QSlider::valueChanged,
            this, &BottomControlPanel::onPositionChanged);
    connect(m_brakeBtn, &QPushButton::clicked,
            this, &BottomControlPanel::onBrakeClicked);
}
```

### 2.5 Status Bar

The status bar shows connection state, firmware version, and CAN ID.

```cpp
void MainWindow::createStatusBar() {
    m_statusbar = statusBar();

    // Connection status indicator (colored dot + text)
    m_connectionLabel = new QLabel(tr("Disconnected"));
    m_connectionLabel->setStyleSheet(
        "QLabel { color: #ff4444; font-weight: bold; }");
    m_statusbar->addPermanentWidget(m_connectionLabel);

    // Firmware version
    m_fwVersionLabel = new QLabel(tr("FW: ---"));
    m_statusbar->addPermanentWidget(m_fwVersionLabel);

    // CAN ID display
    m_canIdLabel = new QLabel(tr("CAN: ---"));
    m_statusbar->addPermanentWidget(m_canIdLabel);

    // General status message (left side)
    m_statusMessage = new QLabel(tr("Ready"));
    m_statusbar->addWidget(m_statusMessage, 1);
}

void MainWindow::showStatus(const QString &msg, int timeout) {
    m_statusMessage->setText(msg);
    if (timeout > 0) {
        QTimer::singleShot(timeout, [this]() {
            m_statusMessage->setText(tr("Ready"));
        });
    }
}

void MainWindow::setFirmwareVersion(const QString &version) {
    m_fwVersionLabel->setText(QString("FW: %1").arg(version));
}

void MainWindow::setCanId(int id) {
    m_canIdLabel->setText(QString("CAN: %1").arg(id));
}
```

---

## 3. Desktop Pages

This section provides a complete specification for every page class in the VESC Tool desktop interface. Each page is a `QWidget` registered in the `QStackedWidget` via `MainWindow::addPage()`.

### 3.1 PageRtData -- Real-Time Telemetry

**File:** `pagertdata.h` / `pagertdata.cpp`

PageRtData displays live telemetry from the motor controller: currents, voltages, temperatures, RPM, duty cycle, and more. It is the default page shown when connecting.

#### 3.1.1 Class Structure

```cpp
class PageRtData : public QWidget {
    Q_OBJECT
public:
    explicit PageRtData(Commands *commands, Config *config,
                         QWidget *parent = nullptr);

signals:
    void dataUpdated();

private slots:
    void onRtDataReceived(QLinkedList<canData> data);
    void onPlotTimerTick();

private:
    void setupUI();
    void setupPlots();
    void setupGauges();
    void addRtValue(const QString &name, const QString &unit,
                     int decimalPlaces, QGridLayout *layout,
                     int row, int col);

    // Plot group: circular buffer + QCustomPlot
    struct RtPlot {
        QCustomPlot   *plot;
        QCPGraph      *graph;
        QVector<double> xData, yData;
        int            maxSamples;
        QString        name, unit;
        double         scaleFactor;
    };

    void initPlot(RtPlot &plt, const QString &title,
                  const QString &yLabel, int maxSamples,
                  QColor color);
    void updatePlot(RtPlot &plt, double value);

    Commands *m_commands;
    Config   *m_config;
    QTimer   *m_plotTimer;

    // Individual plots
    RtPlot m_erpmPlot;
    RtPlot m_currentPlot;
    RtPlot m_dutyPlot;
    RtPlot m_voltagePlot;
    RtPlot m_tempPlot;
    RtPlot m_powerPlot;

    // Gauge widgets for key metrics
    CustomGauge *m_rpmGauge;
    CustomGauge *m_currentGauge;
    CustomGauge *m_tempGauge;
    CustomGauge *m_powerGauge;

    // Value labels
    QList<QWidget*> m_rtValues;

    // Current data snapshot
    mc_values m_lastValues;
};
```

#### 3.1.2 Initialization

```cpp
void PageRtData::setupUI() {
    QVBoxLayout *mainLay = new QVBoxLayout(this);

    // Top row: gauge cluster
    QHBoxLayout *gaugeLay = new QHBoxLayout();
    m_rpmGauge = new CustomGauge(this);
    m_rpmGauge->setRange(0, 50000);
    m_rpmGauge->setTitle("RPM");
    m_rpmGauge->setUnit("rpm");
    gaugeLay->addWidget(m_rpmGauge);

    m_currentGauge = new CustomGauge(this);
    m_currentGauge->setRange(-200, 200);
    m_currentGauge->setTitle("Current");
    m_currentGauge->setUnit("A");
    gaugeLay->addWidget(m_currentGauge);

    m_tempGauge = new CustomGauge(this);
    m_tempGauge->setRange(0, 120);
    m_tempGauge->setTitle("Temperature");
    m_tempGauge->setUnit("degC");
    gaugeLay->addWidget(m_tempGauge);

    m_powerGauge = new CustomGauge(this);
    m_powerGauge->setRange(0, 5000);
    m_powerGauge->setTitle("Power");
    m_powerGauge->setUnit("W");
    gaugeLay->addWidget(m_powerGauge);
    mainLay->addLayout(gaugeLay);

    // Middle row: numeric values grid
    QGridLayout *valueGrid = new QGridLayout();
    addRtValue("ERPM", "rpm", 0, valueGrid, 0, 0);
    addRtValue("Current (A)", "A", 2, valueGrid, 0, 1);
    addRtValue("Duty", "%", 1, valueGrid, 0, 2);
    addRtValue("Voltage (V)", "V", 2, valueGrid, 0, 3);
    addRtValue("Temp MOSFET", "degC", 1, valueGrid, 1, 0);
    addRtValue("Temp Motor", "degC", 1, valueGrid, 1, 1);
    addRtValue("Power (W)", "W", 1, valueGrid, 1, 2);
    addRtValue("Amp Hours", "Ah", 3, valueGrid, 1, 3);
    mainLay->addLayout(valueGrid);

    // Bottom: plots in a QSplitter
    QSplitter *splitter = new QSplitter(Qt::Horizontal);

    // Left column: ERPM + Current
    QVBoxLayout *leftPlotLay = new QVBoxLayout();
    initPlot(m_erpmPlot, "ERPM", "RPM", 1000, QColor(0, 114, 189));
    leftPlotLay->addWidget(m_erpmPlot.plot);
    initPlot(m_currentPlot, "Current", "A", 1000, QColor(217, 83, 25));
    leftPlotLay->addWidget(m_currentPlot.plot);

    QWidget *leftPlotWidget = new QWidget();
    leftPlotWidget->setLayout(leftPlotLay);
    splitter->addWidget(leftPlotWidget);

    // Right column: Duty + Voltage + Temp
    QVBoxLayout *rightPlotLay = new QVBoxLayout();
    initPlot(m_dutyPlot, "Duty Cycle", "%", 1000, QColor(119, 172, 48));
    rightPlotLay->addWidget(m_dutyPlot.plot);
    initPlot(m_voltagePlot, "Voltage", "V", 1000, QColor(162, 20, 47));
    rightPlotLay->addWidget(m_voltagePlot.plot);
    initPlot(m_tempPlot, "Temperature", "degC", 1000, QColor(0, 162, 130));
    rightPlotLay->addWidget(m_tempPlot.plot);

    QWidget *rightPlotWidget = new QWidget();
    rightPlotWidget->setLayout(rightPlotLay);
    splitter->addWidget(rightPlotWidget);

    mainLay->addWidget(splitter, 1); // stretch factor 1
}
```

#### 3.1.3 Plot Initialization Helper

```cpp
void PageRtData::initPlot(RtPlot &plt, const QString &title,
                           const QString &yLabel, int maxSamples,
                           QColor color) {
    plt.maxSamples = maxSamples;
    plt.plot = new QCustomPlot(this);
    plt.plot->setMinimumHeight(150);

    // Axis configuration
    plt.plot->xAxis->setLabel("Time (s)");
    plt.plot->yAxis->setLabel(yLabel);
    plt.plot->xAxis->setRange(0, maxSamples * 0.05); // 50ms samples
    plt.plot->yAxis->setRange(-1, 1);
    plt.plot->axisRect()->setupFullAxesBox();

    // Graph
    plt.graph = plt.plot->addGraph();
    plt.graph->setPen(QPen(color, 1.5));
    plt.graph->setAntialiased(true);
    plt.graph->setLineStyle(QCPGraph::lsLine);

    // Legend
    plt.plot->legend->setVisible(true);
    plt.plot->legend->setFont(QFont("Consolas", 8));
    plt.plot->graph(0)->setName(title);

    // Theme-aware colors
    QColor bg = palette().color(QPalette::Window);
    QColor fg = palette().color(QPalette::WindowText);
    plt.plot->setBackground(bg);
    plt.plot->xAxis->setBasePen(QPen(fg, 1));
    plt.plot->yAxis->setBasePen(QPen(fg, 1));
    plt.plot->xAxis->setTickLabelColor(fg);
    plt.plot->yAxis->setTickLabelColor(fg);
    plt.plot->xAxis->setLabelColor(fg);
    plt.plot->yAxis->setLabelColor(fg);

    // Pre-allocate data vectors for performance
    plt.xData.resize(maxSamples);
    plt.yData.resize(maxSamples);
}
```

#### 3.1.4 Data Update -- Circular Buffer Pattern

```cpp
void PageRtData::onRtDataReceived(QLinkedList<canData> data) {
    // Called from Commands signal at up to 50 Hz
    // Stores the latest snapshot for the timer to consume
    if (!data.isEmpty()) {
        m_lastValues = data.last().values;
        emit dataUpdated();
    }
}

void PageRtData::onPlotTimerTick() {
    // Timer runs at 20 Hz to decouple plotting from data reception
    mc_values &v = m_lastValues;

    // Update gauges
    m_rpmGauge->setValue(fabs(v.rpm));
    m_currentGauge->setValue(v.current_motor);
    m_tempGauge->setValue(v.temp_motor);
    m_powerGauge->setValue(fabs(v.current_motor) * v.v_in);

    // Update plots using circular buffer shift
    updatePlot(m_erpmPlot, v.rpm);
    updatePlot(m_currentPlot, v.current_motor);
    updatePlot(m_dutyPlot, v.duty_now * 100.0);
    updatePlot(m_voltagePlot, v.v_in);
    updatePlot(m_tempPlot, v.temp_motor);

    // Update value labels
    // ... (QLabel::setText for each rt value)
}

void PageRtData::updatePlot(RtPlot &plt, double value) {
    // Shift circular buffer left by one element
    memmove(plt.xData.data(), plt.xData.data() + 1,
            (plt.maxSamples - 1) * sizeof(double));
    memmove(plt.yData.data(), plt.yData.data() + 1,
            (plt.maxSamples - 1) * sizeof(double));

    // New value at the end
    plt.xData[plt.maxSamples - 1] = plt.xData[plt.maxSamples - 2] + 0.05;
    plt.yData[plt.maxSamples - 1] = value;

    // Update graph data
    plt.graph->setData(plt.xData, plt.yData);

    // Auto-scale Y axis with 10% padding
    double yMin = *std::min_element(plt.yData.begin(), plt.yData.end());
    double yMax = *std::max_element(plt.yData.begin(), plt.yData.end());
    double yRange = qMax(yMax - yMin, 1.0);
    plt.plot->yAxis->setRange(yMin - yRange * 0.1,
                               yMax + yRange * 0.1);

    // Scroll X axis
    plt.plot->xAxis->setRange(plt.xData.last(),
                              plt.maxSamples * 0.05,
                              Qt::AlignRight);

    plt.plot->replot();
}
```

#### 3.1.5 Decoupling Real-Time Reception from GUI Rendering

The decoupling works as follows:

```
 Serial RX Interrupt / Packet Decoder
              |
              v
    Commands::dataReady signal
   (may fire at 50 Hz or higher)
              |
              v
    PageRtData::onRtDataReceived()
    stores data in m_lastValues
              |
    +---------+---------+
    |         |         |
    v         v         v
  [QCustomPlot replot at 20 Hz via QTimer]

  Timer fires → updatePlot() → plot->replot()
```

This prevents the GUI from being overwhelmed by rapid data reception. The timer-based approach guarantees a consistent frame rate regardless of incoming data rate.

### 3.2 PageSampledData -- Oscilloscope View

**File:** `pagesampleddata.h` / `pagesampleddata.cpp`

PageSampledData provides an oscilloscope-like view of sampled signals. It supports multiple trigger modes, double-buffering for glitch-free display, FFT/FRF analysis, and digital filtering.

#### 3.2.1 Class Structure

```cpp
class PageSampledData : public QWidget {
    Q_OBJECT
public:
    explicit PageSampledData(Commands *commands,
                              QWidget *parent = nullptr);

    enum TriggerMode {
        TRIGGER_AUTO,
        TRIGGER_NORMAL,
        TRIGGER_SINGLE,
        TRIGGER_NONE
    };

    enum TriggerEdge {
        EDGE_RISING,
        EDGE_FALLING,
        EDGE_BOTH
    };

    enum AnalysisMode {
        MODE_SCOPE,
        MODE_FFT,
        MODE_FRF
    };

private slots:
    void onStartSampling();
    void onStopSampling();
    void onSingleTrigger();
    void onTriggerModeChanged(int index);
    void onTriggerChannelChanged(int index);
    void onTriggerLevelChanged(double level);
    void onSampleRateChanged(int index);
    void onDataReceived(QVector<double> samples);
    void onAnalysisModeChanged(int index);
    void onFilterConfigured();

private:
    void setupUI();
    void setupScopePlot();
    void setupFftPlot();
    void setupFrfPlot();
    void setupControls();
    void setupFilterUI();

    void processSamples(QVector<double> &samples);
    void applyDigitalFilter(QVector<double> &samples);
    void computeFft(const QVector<double> &samples);
    void computeFrf(const QVector<double> &input,
                    const QVector<double> &output);

    Commands *m_commands;

    // Plots
    QCustomPlot *m_scopePlot;
    QCustomPlot *m_fftPlot;
    QCustomPlot *m_frfPlot;
    QStackedWidget *m_plotStack; // Scope / FFT / FRF

    // Double buffer for glitch-free updates
    QVector<double> m_bufferA;
    QVector<double> m_bufferB;
    QVector<double> *m_frontBuffer;
    QVector<double> *m_backBuffer;
    QMutex m_bufferMutex;

    // Trigger state machine
    TriggerMode m_triggerMode;
    TriggerEdge m_triggerEdge;
    int m_triggerChannel;
    double m_triggerLevel;
    double m_triggerHoldoff;
    bool m_triggerArmed;

    // Analysis state
    AnalysisMode m_analysisMode;
    int m_sampleRate;
    int m_samplesPerChannel;

    // Digital filter
    DigitalFiltering *m_filterWidget;
    bool m_filterEnabled;

    // Display channels
    struct Channel {
        QCPGraph *graph;
        bool      visible;
        QColor    color;
        QString   name;
        double    scale;
        double    offset;
    };
    QVector<Channel> m_channels;
};
```

#### 3.2.2 Trigger State Machine

```cpp
void PageSampledData::onDataReceived(QVector<double> samples) {
    // Samples arrive from VESC's sampled data command
    // Each sample packet contains N samples per channel

    // If filter enabled, process first
    if (m_filterEnabled) {
        applyDigitalFilter(samples);
    }

    // Determine trigger point
    int triggerIndex = -1;
    if (m_triggerMode != TRIGGER_NONE) {
        int chOffset = m_triggerChannel * m_samplesPerChannel;
        for (int i = 1; i < m_samplesPerChannel; i++) {
            double prev = samples[chOffset + i - 1];
            double curr = samples[chOffset + i];
            bool edgeDetected = false;
            switch (m_triggerEdge) {
            case EDGE_RISING:
                edgeDetected = (prev < m_triggerLevel &&
                                curr >= m_triggerLevel);
                break;
            case EDGE_FALLING:
                edgeDetected = (prev > m_triggerLevel &&
                                curr <= m_triggerLevel);
                break;
            case EDGE_BOTH:
                edgeDetected = ((prev < m_triggerLevel &&
                                 curr >= m_triggerLevel) ||
                                (prev > m_triggerLevel &&
                                 curr <= m_triggerLevel));
                break;
            }
            if (edgeDetected) {
                triggerIndex = i;
                break;
            }
        }
    }

    // Double-buffer swap
    {
        QMutexLocker locker(&m_bufferMutex);
        // Copy samples to back buffer
        m_backBuffer->resize(samples.size());
        memcpy(m_backBuffer->data(), samples.data(),
               samples.size() * sizeof(double));

        if (triggerIndex >= 0) {
            // Align display to trigger point
            // ... (shift samples so trigger point is at 25% of display)
            m_triggerArmed = (m_triggerMode == TRIGGER_SINGLE) ?
                             false : true;
        }

        // Swap buffers
        qSwap(m_frontBuffer, m_backBuffer);
    }

    // Trigger replot from main thread
    QMetaObject::invokeMethod(this, "updateScopeDisplay",
                              Qt::QueuedConnection);
}
```

#### 3.2.3 Scope Plot Setup

```cpp
void PageSampledData::setupScopePlot() {
    m_scopePlot = new QCustomPlot(this);
    m_scopePlot->setMinimumHeight(300);

    // Grid configuration
    m_scopePlot->xAxis->grid()->setVisible(true);
    m_scopePlot->yAxis->grid()->setVisible(true);
    m_scopePlot->xAxis->grid()->setPen(QPen(QColor(200, 200, 200), 0.5));
    m_scopePlot->yAxis->grid()->setPen(QPen(QColor(200, 200, 200), 0.5));

    // Zero line (for differential signals)
    QCPItemStraightLine *zeroLine = new QCPItemStraightLine(m_scopePlot);
    zeroLine->point1->setCoords(0, 0);
    zeroLine->point2->setCoords(1, 0);
    zeroLine->setPen(QPen(QColor(128, 128, 128), 1, Qt::DashLine));

    // Configure default channels
    const int numChannels = 6;
    const QColor channelColors[] = {
        QColor(255, 255, 0),    // CH1 - Yellow
        QColor(0, 255, 255),    // CH2 - Cyan
        QColor(255, 0, 255),    // CH3 - Magenta
        QColor(0, 255, 0),      // CH4 - Green
        QColor(255, 128, 0),    // CH5 - Orange
        QColor(128, 128, 255)   // CH6 - Blue
    };

    m_channels.resize(numChannels);
    for (int i = 0; i < numChannels; i++) {
        m_channels[i].graph = m_scopePlot->addGraph();
        m_channels[i].graph->setPen(QPen(channelColors[i], 1.5));
        m_channels[i].graph->setVisible(true);
        m_channels[i].color = channelColors[i];
        m_channels[i].visible = true;
        m_channels[i].scale = 1.0;
        m_channels[i].offset = 0.0;
    }

    // Interactivity
    m_scopePlot->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom);
    m_scopePlot->axisRect()->setRangeDragAxes(m_scopePlot->xAxis,
                                               m_scopePlot->yAxis);
    m_scopePlot->axisRect()->setRangeZoomAxes(m_scopePlot->xAxis,
                                               m_scopePlot->yAxis);
}
```

### 3.3 PageMotor -- Motor Configuration

**File:** `pagemotor.h` / `pagemotor.cpp`

PageMotor provides the most fundamental motor configuration: motor type, basic limits, and sensor port settings.

#### 3.3.1 Motor Type Selection

```cpp
void PageMotor::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // Motor Type group
    QGroupBox *typeGroup = new QGroupBox(tr("Motor Type"));
    QVBoxLayout *typeLay = new QVBoxLayout(typeGroup);

    m_motorType = new QComboBox();
    m_motorType->addItem(tr("Custom"), MCCONF_MOTOR_TYPE_CUSTOM);
    m_motorType->addItem(tr("BLDC"), MCCONF_MOTOR_TYPE_BLDC);
    m_motorType->addItem(tr("FOC"), MCCONF_MOTOR_TYPE_FOC);
    m_motorType->addItem(tr("PMSM FOC"), MCCONF_MOTOR_TYPE_PMSM_FOC);
    typeLay->addWidget(m_motorType);
    lay->addWidget(typeGroup);

    // Basic Limits group
    QGroupBox *limitsGroup = new QGroupBox(tr("Basic Limits"));
    QFormLayout *limitsLay = new QFormLayout(limitsGroup);

    m_limitCurrent = new ParamEditDouble(0, 500, 2);
    m_limitCurrent->setSuffix(" A");
    limitsLay->addRow(tr("Max Current:"), m_limitCurrent);

    m_limitCurrentIn = new ParamEditDouble(0, 500, 2);
    m_limitCurrentIn->setSuffix(" A");
    limitsLay->addRow(tr("Max Input Current:"), m_limitCurrentIn);

    m_limitErpm = new ParamEditInt(0, 200000);
    m_limitErpm->setSuffix(" ERPM");
    limitsLay->addRow(tr("Max ERPM:"), m_limitErpm);

    m_limitWatt = new ParamEditDouble(0, 100000, 0);
    m_limitWatt->setSuffix(" W");
    limitsLay->addRow(tr("Max Wattage:"), m_limitWatt);
    lay->addWidget(limitsGroup);

    // Sensor Port group
    QGroupBox *sensorGroup = new QGroupBox(tr("Sensor Port"));
    QFormLayout *sensorLay = new QFormLayout(sensorGroup);

    m_sensorMode = new QComboBox();
    m_sensorMode->addItem(tr("Hall Sensors"), 0);
    m_sensorMode->addItem(tr("Encoder (ABI)"), 1);
    m_sensorMode->addItem(tr("Encoder (AS5047)"), 2);
    m_sensorMode->addItem(tr("Encoder (MA730)"), 3);
    m_sensorMode->addItem(tr("Encoder (TS5700N8501)"), 4);
    m_sensorMode->addItem(tr("Encoder (Generic SPI)"), 5);
    m_sensorMode->addItem(tr("Sensorless"), 6);
    sensorLay->addRow(tr("Sensor Type:"), m_sensorMode);

    m_hallPoles = new ParamEditInt(1, 28);
    m_hallPoles->setSuffix(" poles");
    sensorLay->addRow(tr("Hall Poles:"), m_hallPoles);

    m_encoderCpr = new ParamEditInt(1, 65536);
    m_encoderCpr->setSuffix(" CPR");
    sensorLay->addRow(tr("Encoder CPR:"), m_encoderCpr);
    lay->addWidget(sensorGroup);

    lay->addStretch();
}
```

### 3.4 PageFoc -- FOC Configuration

**File:** `pagefoc.h` / `pagefoc.cpp`

PageFoc provides the complete field-oriented control parameter set: PI controller gains, observer gains, sensor mode, and detection wizards.

#### 3.4.1 Class Structure

```cpp
class PageFoc : public QWidget {
    Q_OBJECT
public:
    explicit PageFoc(Commands *commands, Config *config,
                      QWidget *parent = nullptr);

    void readConfig();
    void writeConfig();

private slots:
    void onDetectResistance();
    void onDetectInductance();
    void onDetectFluxLinkage();
    void onDetectObserver();
    void onAutoDetectAll();
    void onDetectionFinished();
    void onMotorParamChanged();

private:
    void setupUI();
    void setupCurrentControllerGroup();
    void setupObserverGroup();
    void setupDetectionGroup();
    void setupSensorGroup();
    void setupAdvancedGroup();
    void setupMotorParamsGroup();

    Commands *m_commands;
    Config   *m_config;

    // Motor params
    ParamEditDouble *m_lInductance;
    ParamEditDouble *m_rResistance;
    ParamEditDouble *m_fluxLinkage;

    // Current controller PI
    ParamEditDouble *m_pidKp;
    ParamEditDouble *m_pidKi;
    ParamEditDouble *m_pidKd;
    ParamEditDouble *m_currentBandwidth;

    // Observer gains
    ParamEditDouble *m_observerGain;
    ParamEditDouble *m_observerKp;
    ParamEditDouble *m_observerKi;
    ParamEditDouble *m_pllKp;
    ParamEditDouble *m_pllKi;

    // Sensor mode
    QComboBox       *m_sensorMode;

    // Detection wizard buttons
    QPushButton     *m_detectR;
    QPushButton     *m_detectL;
    QPushButton     *m_detectFlux;
    QPushButton     *m_detectObserver;
    QPushButton     *m_detectAll;
    QProgressBar    *m_detectProgress;
    QLabel          *m_detectStatus;

    // Results display
    QTextEdit       *m_resultLog;
};
```

#### 3.4.2 Current Controller Group Setup

```cpp
void PageFoc::setupCurrentControllerGroup() {
    QGroupBox *group = new QGroupBox(tr("Current Controller PI"));
    QGridLayout *grid = new QGridLayout(group);

    // Kp
    grid->addWidget(new QLabel(tr("Kp:")), 0, 0);
    m_pidKp = new ParamEditDouble(0.0, 1.0, 6);
    grid->addWidget(m_pidKp, 0, 1);

    // Ki
    grid->addWidget(new QLabel(tr("Ki:")), 0, 2);
    m_pidKi = new ParamEditDouble(0.0, 1.0, 6);
    grid->addWidget(m_pidKi, 0, 3);

    // Bandwidth display (calculated)
    grid->addWidget(new QLabel(tr("Bandwidth:")), 0, 4);
    m_currentBandwidth = new ParamEditDouble(0, 10000, 0);
    m_currentBandwidth->setSuffix(" Hz");
    m_currentBandwidth->setReadOnly(true);
    grid->addWidget(m_currentBandwidth, 0, 5);

    // Observer gain group below
    grid->addWidget(new QLabel(tr("Observer Gain:")), 1, 0);
    m_observerGain = new ParamEditDouble(0.0, 1.0, 6);
    grid->addWidget(m_observerGain, 1, 1);

    // Live update of bandwidth when Kp/Ki changes
    connect(m_pidKp, &ParamEditDouble::valueChanged, this, [this]() {
        double bw = m_pidKp->value() / (2.0 * M_PI * m_pidKi->value());
        m_currentBandwidth->setValue(bw);
    });
    connect(m_pidKi, &ParamEditDouble::valueChanged, this, [this]() {
        double bw = m_pidKp->value() / (2.0 * M_PI * m_pidKi->value());
        m_currentBandwidth->setValue(bw);
    });

    m_mainLayout->addWidget(group);
}
```

#### 3.4.3 Detection Wizards

The detection wizards send commands to the VESC firmware to auto-measure motor parameters:

```cpp
void PageFoc::onDetectResistance() {
    m_detectStatus->setText(tr("Measuring resistance..."));
    m_detectProgress->setValue(10);
    m_commands->measureResistance();
    // Results arrive asynchronously via Commands signal
}

void PageFoc::onDetectionFinished() {
    // Called when the VESC firmware returns detection results
    // Update the parameter fields with measured values
    double r = m_commands->getLastMeasuredResistance();
    double l = m_commands->getLastMeasuredInductance();
    double flux = m_commands->getLastMeasuredFluxLinkage();

    m_rResistance->setValue(r);
    m_lInductance->setValue(l);
    m_fluxLinkage->setValue(flux);

    m_detectStatus->setText(tr("Detection complete"));
    m_detectProgress->setValue(100);

    // Append to result log
    m_resultLog->append(tr("R = %1 Ohm").arg(r, 0, 'f', 6));
    m_resultLog->append(tr("L = %1 H").arg(l, 0, 'f', 9));
    m_resultLog->append(tr("Flux = %1 Wb").arg(flux, 0, 'f', 6));
}
```

### 3.5 PageBldc -- BLDC Configuration

**File:** `pagebldc.h` / `pagebldc.cpp`

PageBldc provides BLDC-specific settings: commutation mode, hall timing, and duty cycle ramp.

```cpp
void PageBldc::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    QGroupBox *commGroup = new QGroupBox(tr("Commutation"));
    QFormLayout *commLay = new QFormLayout(commGroup);

    m_commMode = new QComboBox();
    m_commMode->addItem(tr("Integrated"), 0);
    m_commMode->addItem(tr("Hall Sensor"), 1);
    m_commMode->addItem(tr("Encoder"), 2);
    commLay->addRow(tr("Mode:"), m_commMode);

    m_hallAdvance = new ParamEditDouble(0, 90, 1);
    m_hallAdvance->setSuffix(" deg");
    commLay->addRow(tr("Hall Advance:"), m_hallAdvance);

    m_hallInterpolation = new ParamEditBool();
    commLay->addRow(tr("Hall Interpolation:"), m_hallInterpolation);

    m_pwmFreq = new ParamEditInt(10000, 100000);
    m_pwmFreq->setSuffix(" Hz");
    commLay->addRow(tr("PWM Frequency:"), m_pwmFreq);
    lay->addWidget(commGroup);

    QGroupBox *dutyGroup = new QGroupBox(tr("Duty Cycle Control"));
    QFormLayout *dutyLay = new QFormLayout(dutyGroup);

    m_dutyRamp = new ParamEditDouble(0, 1, 4);
    dutyLay->addRow(tr("Duty Ramp:"), m_dutyRamp);

    m_dutyMin = new ParamEditDouble(0, 1, 4);
    dutyLay->addRow(tr("Min Duty:"), m_dutyMin);

    m_dutyMax = new ParamEditDouble(0, 1, 4);
    dutyLay->addRow(tr("Max Duty:"), m_dutyMax);
    lay->addWidget(dutyGroup);

    lay->addStretch();
}
```

### 3.6 PageAppGeneral -- General Application Settings

**File:** `pageappgeneral.h` / `pageappgeneral.cpp`

This is the main application configuration page, controlling control mode and input source routing.

```cpp
void PageAppGeneral::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // Control Mode
    QGroupBox *modeGroup = new QGroupBox(tr("Control Mode"));
    QFormLayout *modeLay = new QFormLayout(modeGroup);

    m_appControlMode = new QComboBox();
    m_appControlMode->addItem(tr("Current"), 0);
    m_appControlMode->addItem(tr("Duty"), 1);
    m_appControlMode->addItem(tr("Speed"), 2);
    m_appControlMode->addItem(tr("Position"), 3);
    m_appControlMode->addItem(tr("Current Brake"), 4);
    m_appControlMode->addItem(tr("Speed (Open Loop)"), 5);
    modeLay->addRow(tr("Control Mode:"), m_appControlMode);
    lay->addWidget(modeGroup);

    // Input Source Routing
    QGroupBox *inputGroup = new QGroupBox(tr("Input Sources"));
    QFormLayout *inputLay = new QFormLayout(inputGroup);

    // PPM Input
    m_ppmEnabled = new ParamEditBool();
    inputLay->addRow(tr("PPM Enabled:"), m_ppmEnabled);

    // ADC Input
    m_adcEnabled = new ParamEditBool();
    inputLay->addRow(tr("ADC Enabled:"), m_adcEnabled);

    // NRF Input
    m_nrfEnabled = new ParamEditBool();
    inputLay->addRow(tr("NRF Enabled:"), m_nrfEnabled);

    // UART Input
    m_uartEnabled = new ParamEditBool();
    inputLay->addRow(tr("UART Enabled:"), m_uartEnabled);
    lay->addWidget(inputGroup);

    // Multi-ESC
    QGroupBox *multiGroup = new QGroupBox(tr("Multi-ESC"));
    QFormLayout *multiLay = new QFormLayout(multiGroup);

    m_canId = new ParamEditInt(0, 255);
    multiLay->addRow(tr("CAN ID:"), m_canId);

    m_canBaud = new QComboBox();
    m_canBaud->addItem("125 kbps", 125000);
    m_canBaud->addItem("250 kbps", 250000);
    m_canBaud->addItem("500 kbps", 500000);
    m_canBaud->addItem("1 Mbps", 1000000);
    multiLay->addRow(tr("CAN Baud:"), m_canBaud);

    m_commMad = new ParamEditInt(0, 255);
    multiLay->addRow(tr("CAN Forward Target:"), m_commMad);
    lay->addWidget(multiGroup);

    lay->addStretch();
}
```

### 3.7 PageAppPpm -- PPM Input Configuration

**File:** `pageappppm.h` / `pageappppm.cpp`

```cpp
void PageAppPpm::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    QGroupBox *mapGroup = new QGroupBox(tr("PPM Mapping"));
    QFormLayout *mapLay = new QFormLayout(mapGroup);

    m_ppmPulseMin = new ParamEditInt(500, 2500);
    m_ppmPulseMin->setSuffix(" us");
    mapLay->addRow(tr("Pulse Min:"), m_ppmPulseMin);

    m_ppmPulseMax = new ParamEditInt(500, 2500);
    m_ppmPulseMax->setSuffix(" us");
    mapLay->addRow(tr("Pulse Max:"), m_ppmPulseMax);

    m_ppmPulseCenter = new ParamEditInt(500, 2500);
    m_ppmPulseCenter->setSuffix(" us");
    mapLay->addRow(tr("Pulse Center:"), m_ppmPulseCenter);
    lay->addWidget(mapGroup);

    QGroupBox *deadbandGroup = new QGroupBox(tr("Deadband"));
    QFormLayout *deadbandLay = new QFormLayout(deadbandGroup);

    m_ppmDeadband = new ParamEditDouble(0, 1, 4);
    deadbandLay->addRow(tr("Deadband:"), m_ppmDeadband);

    m_ppmExp = new ParamEditDouble(0, 1, 4);
    deadbandLay->addRow(tr("Exponential:"), m_ppmExp);
    lay->addWidget(deadbandGroup);

    QGroupBox *rampGroup = new QGroupBox(tr("Ramping"));
    QFormLayout *rampLay = new QFormLayout(rampGroup);

    m_ppmRampMs = new ParamEditDouble(0, 10000, 2);
    m_ppmRampMs->setSuffix(" ms");
    rampLay->addRow(tr("Ramp Time:"), m_ppmRampMs);

    m_ppmTmoMs = new ParamEditDouble(100, 60000, 0);
    m_ppmTmoMs->setSuffix(" ms");
    rampLay->addRow(tr("Timeout:"), m_ppmTmoMs);
    lay->addWidget(rampGroup);

    lay->addStretch();
}
```

### 3.8 PageAppAdc -- ADC Input Configuration

**File:** `pageappadc.h` / `pageappadc.cpp`

```cpp
void PageAppAdc::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    QGroupBox *adcGroup = new QGroupBox(tr("ADC Input"));
    QFormLayout *adcLay = new QFormLayout(adcGroup);

    m_adcMode = new QComboBox();
    m_adcMode->addItem(tr("Current"), APP_ADC_MODE_CURRENT);
    m_adcMode->addItem(tr("Duty"), APP_ADC_MODE_DUTY);
    m_adcMode->addItem(tr("Speed"), APP_ADC_MODE_SPEED);
    m_adcMode->addItem(tr("Position"), APP_ADC_MODE_POSITION);
    m_adcMode->addItem(tr("Current Brake"), APP_ADC_MODE_CURRENT_BRAKE);
    adcLay->addRow(tr("Function:"), m_adcMode);

    m_adcVoltMin = new ParamEditDouble(0, 5, 2);
    m_adcVoltMin->setSuffix(" V");
    adcLay->addRow(tr("Voltage Min:"), m_adcVoltMin);

    m_adcVoltMax = new ParamEditDouble(0, 5, 2);
    m_adcVoltMax->setSuffix(" V");
    adcLay->addRow(tr("Voltage Max:"), m_adcVoltMax);

    m_adcRampMs = new ParamEditDouble(0, 10000, 2);
    m_adcRampMs->setSuffix(" ms");
    adcLay->addRow(tr("Ramp Time:"), m_adcRampMs);

    m_adcTmoMs = new ParamEditDouble(100, 60000, 0);
    m_adcTmoMs->setSuffix(" ms");
    adcLay->addRow(tr("Timeout:"), m_adcTmoMs);
    lay->addWidget(adcGroup);

    // Second ADC channel
    QGroupBox *adc2Group = new QGroupBox(tr("ADC2 Input"));
    QFormLayout *adc2Lay = new QFormLayout(adc2Group);

    m_adc2Enabled = new ParamEditBool();
    adc2Lay->addRow(tr("Enabled:"), m_adc2Enabled);

    m_adc2Mode = new QComboBox();
    m_adc2Mode->addItem(tr("Invert"), 0);
    m_adc2Mode->addItem(tr("Current"), 1);
    adc2Lay->addRow(tr("Function:"), m_adc2Mode);
    lay->addWidget(adc2Group);

    lay->addStretch();
}
```

### 3.9 PageAppNrf -- NRF / Nunchuk Configuration

**File:** `pageappnrf.h` / `pageappnrf.cpp`

```cpp
void PageAppNrf::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    QGroupBox *nrfGroup = new QGroupBox(tr("NRF Configuration"));
    QFormLayout *nrfLay = new QFormLayout(nrfGroup);

    m_nrfChannel = new ParamEditInt(0, 125);
    nrfLay->addRow(tr("Channel:"), m_nrfChannel);

    m_nrfSpeed = new QComboBox();
    m_nrfSpeed->addItem("250 kbps", 0);
    m_nrfSpeed->addItem("1 Mbps", 1);
    m_nrfSpeed->addItem("2 Mbps", 2);
    nrfLay->addRow(tr("Speed:"), m_nrfSpeed);

    m_nrfCrc = new ParamEditBool();
    nrfLay->addRow(tr("CRC Enabled:"), m_nrfCrc);
    lay->addWidget(nrfGroup);

    QGroupBox *nunchukGroup = new QGroupBox(tr("Nunchuk Mapping"));
    QFormLayout *nunchukLay = new QFormLayout(nunchukGroup);

    m_joyMode = new QComboBox();
    m_joyMode->addItem(tr("Current"), 0);
    m_joyMode->addItem(tr("Duty"), 1);
    m_joyMode->addItem(tr("Speed"), 2);
    nunchukLay->addRow(tr("Joystick Mode:"), m_joyMode);

    m_joyDeadband = new ParamEditDouble(0, 1, 4);
    nunchukLay->addRow(tr("Deadband:"), m_joyDeadband);

    m_joyExp = new ParamEditDouble(0, 1, 4);
    nunchukLay->addRow(tr("Exponential:"), m_joyExp);
    lay->addWidget(nunchukGroup);

    m_useLatching = new ParamEditBool();
    lay->addWidget(m_useLatching);

    lay->addStretch();
}
```

### 3.10 PageConnection -- Connection Settings

**File:** `pageconnection.h` / `pageconnection.cpp`

The connection page provides serial port enumeration, BLE scanning, TCP manual entry, CAN forwarding configuration, and auto-connect settings.

```cpp
class PageConnection : public QWidget {
    Q_OBJECT
public:
    explicit PageConnection(Commands *commands,
                             QWidget *parent = nullptr);

    void startAutoScan();

signals:
    void connectionRequested(QString type, QString address, int port);

private slots:
    void onScanSerial();
    void onScanBLE();
    void onConnectSerial();
    void onConnectTCP();
    void onConnectBLE();
    void onScanFinished();
    void onCanForwardToggle(bool enabled);

private:
    void setupUI();
    void populateSerialPorts();
    void populateBleDevices();

    Commands *m_commands;

    // Serial section
    QComboBox       *m_serialPortList;
    QComboBox       *m_baudRateList;
    QPushButton     *m_serialConnectBtn;
    QPushButton     *m_serialRefreshBtn;

    // BLE section
    QListWidget     *m_bleList;
    QPushButton     *m_bleScanBtn;
    QLabel          *m_bleStatus;

    // TCP section
    QLineEdit       *m_tcpAddress;
    QSpinBox        *m_tcpPort;
    QPushButton     *m_tcpConnectBtn;

    // CAN forwarding
    QCheckBox       *m_canForward;
    QSpinBox        *m_canForwardDest;

    // Auto-connect
    QCheckBox       *m_autoConnect;
    QComboBox       *m_autoConnectType;
};
```

```cpp
void PageConnection::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // --- Serial Port Section ---
    QGroupBox *serialGroup = new QGroupBox(tr("Serial Port"));
    QGridLayout *serialGrid = new QGridLayout(serialGroup);

    serialGrid->addWidget(new QLabel(tr("Port:")), 0, 0);
    m_serialPortList = new QComboBox();
    m_serialPortList->setMinimumWidth(200);
    serialGrid->addWidget(m_serialPortList, 0, 1);

    m_serialRefreshBtn = new QPushButton(tr("Refresh"));
    serialGrid->addWidget(m_serialRefreshBtn, 0, 2);

    serialGrid->addWidget(new QLabel(tr("Baud:")), 1, 0);
    m_baudRateList = new QComboBox();
    m_baudRateList->addItems({"9600", "19200", "38400",
                              "57600", "115200", "230400",
                              "460800", "921600"});
    m_baudRateList->setCurrentText("115200");
    serialGrid->addWidget(m_baudRateList, 1, 1);

    m_serialConnectBtn = new QPushButton(tr("Connect"));
    m_serialConnectBtn->setStyleSheet(
        "QPushButton { background-color: #4a9eff;"
        " color: white; padding: 6px 16px;"
        " border-radius: 4px; font-weight: bold; }");
    serialGrid->addWidget(m_serialConnectBtn, 1, 2);
    lay->addWidget(serialGroup);

    // --- BLE Section ---
    QGroupBox *bleGroup = new QGroupBox(tr("Bluetooth LE"));
    QVBoxLayout *bleLay = new QVBoxLayout(bleGroup);
    QHBoxLayout *bleBtnLay = new QHBoxLayout();

    m_bleScanBtn = new QPushButton(tr("Scan"));
    bleBtnLay->addWidget(m_bleScanBtn);
    m_bleStatus = new QLabel(tr("Idle"));
    bleBtnLay->addWidget(m_bleStatus);
    bleBtnLay->addStretch();
    bleLay->addLayout(bleBtnLay);

    m_bleList = new QListWidget();
    m_bleList->setMinimumHeight(120);
    bleLay->addWidget(m_bleList);
    lay->addWidget(bleGroup);

    // --- TCP Section ---
    QGroupBox *tcpGroup = new QGroupBox(tr("TCP Connection"));
    QHBoxLayout *tcpLay = new QHBoxLayout(tcpGroup);

    tcpLay->addWidget(new QLabel(tr("Address:")));
    m_tcpAddress = new QLineEdit("192.168.1.1");
    tcpLay->addWidget(m_tcpAddress);

    tcpLay->addWidget(new QLabel(tr("Port:")));
    m_tcpPort = new QSpinBox();
    m_tcpPort->setRange(1, 65535);
    m_tcpPort->setValue(6510);
    tcpLay->addWidget(m_tcpPort);

    m_tcpConnectBtn = new QPushButton(tr("Connect"));
    tcpLay->addWidget(m_tcpConnectBtn);
    lay->addWidget(tcpGroup);

    // --- CAN Forwarding ---
    QGroupBox *canGroup = new QGroupBox(tr("CAN Forwarding"));
    QHBoxLayout *canLay = new QHBoxLayout(canGroup);

    m_canForward = new QCheckBox(tr("Forward to CAN ID:"));
    canLay->addWidget(m_canForward);
    m_canForwardDest = new QSpinBox();
    m_canForwardDest->setRange(0, 255);
    canLay->addWidget(m_canForwardDest);
    canLay->addStretch();
    lay->addWidget(canGroup);

    // --- Auto-Connect ---
    QGroupBox *autoGroup = new QGroupBox(tr("Auto-Connect"));
    QHBoxLayout *autoLay = new QHBoxLayout(autoGroup);

    m_autoConnect = new QCheckBox(tr("Auto-connect on startup:"));
    autoLay->addWidget(m_autoConnect);
    m_autoConnectType = new QComboBox();
    m_autoConnectType->addItem(tr("Last Used"));
    m_autoConnectType->addItem(tr("Serial"));
    m_autoConnectType->addItem(tr("BLE"));
    autoLay->addWidget(m_autoConnectType);
    autoLay->addStretch();
    lay->addWidget(autoGroup);

    lay->addStretch();
}
```

### 3.11 PageTerminal -- Command-Line Interface

**File:** `pageterminal.h` / `pageterminal.cpp`

PageTerminal provides a VT100-like terminal for sending raw commands to the VESC firmware.

```cpp
class PageTerminal : public QWidget {
    Q_OBJECT
public:
    explicit PageTerminal(Commands *commands,
                           QWidget *parent = nullptr);

private slots:
    void onSendCommand();
    void onTerminalDataReceived(QString data);
    void onClear();
    void onHistoryUp();
    void onHistoryDown();

private:
    void setupUI();
    void processCommand(const QString &cmd);
    void appendOutput(const QString &text,
                      const QColor &color = Qt::white);

    Commands    *m_commands;
    QTextEdit   *m_output;
    QLineEdit   *m_input;
    QStringList  m_history;
    int          m_historyIndex;

    // Terminal state
    QString m_currentLine;
    enum TerminalState {
        STATE_IDLE,
        STATE_RUNNING,
        STATE_BUSY
    };
    TerminalState m_state;
};
```

```cpp
void PageTerminal::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // Terminal output (read-only, styled)
    m_output = new QTextEdit(this);
    m_output->setReadOnly(true);
    m_output->setFont(QFont("Consolas", 10));
    m_output->setStyleSheet(
        "QTextEdit { background-color: #1e1e1e;"
        " color: #dcdcdc;"
        " border: 1px solid #333;"
        " padding: 8px; }"
    );
    m_output->setMinimumHeight(300);
    lay->addWidget(m_output);

    // Input bar
    QHBoxLayout *inputLay = new QHBoxLayout();
    m_input = new QLineEdit();
    m_input->setFont(QFont("Consolas", 10));
    m_input->setPlaceholderText(tr("Enter VESC command..."));
    inputLay->addWidget(m_input);

    QPushButton *sendBtn = new QPushButton(tr("Send"));
    sendBtn->setStyleSheet(
        "QPushButton { background-color: #4a9eff;"
        " color: white; padding: 6px 16px;"
        " border-radius: 4px; }");
    inputLay->addWidget(sendBtn);

    QPushButton *clearBtn = new QPushButton(tr("Clear"));
    inputLay->addWidget(clearBtn);
    lay->addLayout(inputLay);

    // Signal connections
    connect(sendBtn, &QPushButton::clicked,
            this, &PageTerminal::onSendCommand);
    connect(clearBtn, &QPushButton::clicked,
            this, &PageTerminal::onClear);
    connect(m_input, &QLineEdit::returnPressed,
            this, &PageTerminal::onSendCommand);
    connect(m_commands, &Commands::terminalDataReceived,
            this, &PageTerminal::onTerminalDataReceived);
}

void PageTerminal::onSendCommand() {
    QString cmd = m_input->text().trimmed();
    if (cmd.isEmpty()) return;

    // Append to output
    appendOutput("> " + cmd, QColor(0, 255, 0));

    // Add to history
    m_history.append(cmd);
    m_historyIndex = m_history.size();

    // Send via VESC terminal protocol
    QByteArray payload = cmd.toUtf8();
    m_commands->sendTerminalCmd(payload);

    m_input->clear();
}

### 3.12 PageScripting -- Code Editor

**File:** `pagescripting.h` / `pagescripting.cpp`

PageScripting provides an embedded code development environment with syntax highlighting for LispBM and QML. It is the most complex page after RtData.

#### 3.12.1 Class Structure

```cpp
class PageScripting : public QWidget {
    Q_OBJECT
public:
    explicit PageScripting(Commands *commands,
                            QWidget *parent = nullptr);

private slots:
    void onNewFile();
    void onOpenFile();
    void onSaveFile();
    void onRunScript();
    void onStopScript();
    void onScriptOutput(QString text);
    void onTabChanged(int index);
    void onSuggestionAccepted(const QString &text);

private:
    void setupUI();
    void setupToolbar();
    void createEditorTab(const QString &name, const QString &content);
    void runLispScript(const QString &script);
    void runQmlScript(const QString &script);

    Commands   *m_commands;

    // Editor tabs (LispBM and QML)
    QTabWidget *m_editorTabs;
    QCodeEditor *m_currentEditor();

    // File management
    QString m_currentFilePath;
    QStringList m_recentFiles;

    // Run/Stop controls
    QPushButton *m_runBtn;
    QPushButton *m_stopBtn;
    QLabel      *m_statusLabel;

    // Output console
    QTextEdit   *m_outputConsole;

    // Auto-completion model
    QCompleter  *m_completer;
    QStringListModel *m_completionModel;
};
```

#### 3.12.2 UI Setup

```cpp
void PageScripting::setupUI() {
    QVBoxLayout *mainLay = new QVBoxLayout(this);
    mainLay->setContentsMargins(4, 4, 4, 4);

    // Toolbar
    setupToolbar();

    // Editor area with tabs
    m_editorTabs = new QTabWidget();
    m_editorTabs->setTabsClosable(true);

    // Default LispBM tab
    QCodeEditor *lispEditor = new QCodeEditor();
    lispEditor->setSyntaxHighlighter(new LispHighlighter());
    lispEditor->setPlainText(
        "; VESC LispBM Script\n"
        "(println \"Hello VESC!\")\n"
    );
    m_editorTabs->addTab(lispEditor, "untitled.lisp");

    // Default QML tab
    QCodeEditor *qmlEditor = new QCodeEditor();
    qmlEditor->setSyntaxHighlighter(new QmlHighlighter());
    qmlEditor->setPlainText(
        "import QtQuick 2.0\n\n"
        "Rectangle {\n"
        "    width: 200; height: 100\n"
        "    color: \"lightblue\"\n"
        "    Text { text: \"Hello VESC\"; anchors.centerIn: parent }\n"
        "}\n"
    );
    m_editorTabs->addTab(qmlEditor, "untitled.qml");

    mainLay->addWidget(m_editorTabs, 1);

    // Splitter for output console below
    QSplitter *splitter = new QSplitter(Qt::Vertical);
    splitter->addWidget(m_editorTabs);

    m_outputConsole = new QTextEdit();
    m_outputConsole->setReadOnly(true);
    m_outputConsole->setFont(QFont("Consolas", 9));
    m_outputConsole->setMaximumHeight(150);
    m_outputConsole->setStyleSheet(
        "QTextEdit { background-color: #1e1e1e;"
        " color: #dcdcdc;"
        " border: 1px solid #333; }"
    );
    splitter->addWidget(m_outputConsole);
    mainLay->addWidget(splitter);

    // Connect signals
    connect(m_editorTabs, &QTabWidget::currentChanged,
            this, &PageScripting::onTabChanged);
    connect(m_editorTabs, &QTabWidget::tabCloseRequested, [this](int idx) {
        QWidget *w = m_editorTabs->widget(idx);
        m_editorTabs->removeTab(idx);
        delete w;
    });
    connect(m_commands, &Commands::scriptOutput,
            this, &PageScripting::onScriptOutput);
}

void PageScripting::setupToolbar() {
    QToolBar *tb = new QToolBar();
    tb->setIconSize(QSize(16, 16));

    QAction *newAct = tb->addAction(
        QIcon(":/res/icons/new.png"), tr("New"));
    QAction *openAct = tb->addAction(
        QIcon(":/res/icons/open.png"), tr("Open"));
    QAction *saveAct = tb->addAction(
        QIcon(":/res/icons/save.png"), tr("Save"));
    tb->addSeparator();
    m_runBtn = tb->addAction(
        QIcon(":/res/icons/run.png"), tr("Run"))->associatedWidget();
    m_stopBtn = tb->addAction(
        QIcon(":/res/icons/stop.png"), tr("Stop"))->associatedWidget();
    m_stopBtn->setEnabled(false);
    tb->addSeparator();
    m_statusLabel = new QLabel(tr("Ready"));
    tb->addWidget(m_statusLabel);

    dynamic_cast<QVBoxLayout*>(layout())->insertWidget(0, tb);

    connect(newAct, &QAction::triggered, this, &PageScripting::onNewFile);
    connect(openAct, &QAction::triggered, this, &PageScripting::onOpenFile);
    connect(saveAct, &QAction::triggered, this, &PageScripting::onSaveFile);
    connect(m_runBtn, &QPushButton::clicked,
            this, &PageScripting::onRunScript);
    connect(m_stopBtn, &QPushButton::clicked,
            this, &PageScripting::onStopScript);
}
```

### 3.13 PageLisp -- LispBM Editor and REPL

**File:** `pagelisp.h` / `pagelisp.cpp`

Dedicated page for LispBM scripting with a read-eval-print loop (REPL) and CPU/memory monitoring.

```cpp
class PageLisp : public QWidget {
    Q_OBJECT
public:
    explicit PageLisp(Commands *commands,
                       QWidget *parent = nullptr);

private slots:
    void onEvalLine();
    void onLoadFile();
    void onSaveFile();
    void onClearConsole();
    void onInterrupt();
    void onLispResult(QString result);
    void onCpuMemUpdated(double cpu, double mem);

private:
    void setupUI();

    Commands *m_commands;

    // Editor pane
    QCodeEditor *m_editor;

    // REPL console
    QTextEdit   *m_replConsole;

    // CPU/Memory monitors
    QLabel      *m_cpuUsage;
    QLabel      *m_memUsage;
    QProgressBar *m_cpuBar;
    QProgressBar *m_memBar;

    // Control buttons
    QPushButton *m_runBtn;
    QPushButton *m_interruptBtn;
    QPushButton *m_loadBtn;
    QPushButton *m_saveBtn;
    QPushButton *m_clearBtn;
};
```

```cpp
void PageLisp::setupUI() {
    QHBoxLayout *mainLay = new QHBoxLayout(this);

    // Left: editor + controls
    QVBoxLayout *leftLay = new QVBoxLayout();

    QLabel *editLabel = new QLabel(tr("LispBM Editor"));
    editLabel->setStyleSheet("font-weight: bold; font-size: 12px;");
    leftLay->addWidget(editLabel);

    m_editor = new QCodeEditor();
    m_editor->setSyntaxHighlighter(new LispHighlighter());
    m_editor->setMinimumWidth(400);
    leftLay->addWidget(m_editor, 1);

    // Editor buttons
    QHBoxLayout *btnLay = new QHBoxLayout();
    m_runBtn = new QPushButton(tr("Eval"));
    m_runBtn->setStyleSheet(
        "QPushButton { background-color: #4CAF50;"
        " color: white; padding: 6px 16px;"
        " border-radius: 4px; }");
    btnLay->addWidget(m_runBtn);

    m_interruptBtn = new QPushButton(tr("Interrupt"));
    m_interruptBtn->setStyleSheet(
        "QPushButton { background-color: #f44336;"
        " color: white; padding: 6px;"
        " border-radius: 4px; }");
    btnLay->addWidget(m_interruptBtn);
    btnLay->addStretch();

    m_loadBtn = new QPushButton(tr("Load"));
    m_saveBtn = new QPushButton(tr("Save"));
    btnLay->addWidget(m_loadBtn);
    btnLay->addWidget(m_saveBtn);
    leftLay->addLayout(btnLay);

    mainLay->addLayout(leftLay, 3);

    // Right: REPL console + system monitor
    QVBoxLayout *rightLay = new QVBoxLayout();

    QLabel *replLabel = new QLabel(tr("REPL Console"));
    replLabel->setStyleSheet("font-weight: bold; font-size: 12px;");
    rightLay->addWidget(replLabel);

    m_replConsole = new QTextEdit();
    m_replConsole->setReadOnly(true);
    m_replConsole->setFont(QFont("Consolas", 10));
    m_replConsole->setStyleSheet(
        "QTextEdit { background-color: #1a1a2e;"
        " color: #00ff00; border: 1px solid #333; }");
    rightLay->addWidget(m_replConsole, 1);

    // REPL input
    QHBoxLayout *replInputLay = new QHBoxLayout();
    QLineEdit *replInput = new QLineEdit();
    replInput->setFont(QFont("Consolas", 10));
    replInput->setPlaceholderText("Enter Lisp expression...");
    replInputLay->addWidget(replInput);

    QPushButton *evalBtn = new QPushButton(tr("Eval"));
    replInputLay->addWidget(evalBtn);
    m_clearBtn = new QPushButton(tr("Clear"));
    replInputLay->addWidget(m_clearBtn);
    rightLay->addLayout(replInputLay);

    // System monitor
    QGroupBox *sysGroup = new QGroupBox(tr("CPU & Memory"));
    QFormLayout *sysLay = new QFormLayout(sysGroup);

    m_cpuBar = new QProgressBar();
    m_cpuBar->setRange(0, 100);
    sysLay->addRow(tr("CPU:"), m_cpuBar);

    m_memBar = new QProgressBar();
    m_memBar->setRange(0, 100);
    sysLay->addRow(tr("Memory:"), m_memBar);

    m_cpuUsage = new QLabel("0%");
    m_memUsage = new QLabel("0%");
    sysLay->addRow(m_cpuUsage);
    sysLay->addRow(m_memUsage);
    rightLay->addWidget(sysGroup);

    mainLay->addLayout(rightLay, 2);

    // Signal connections
    connect(m_runBtn, &QPushButton::clicked, this, [this, replInput]() {
        QString code = m_editor->toPlainText();
        m_commands->evalLisp(code);
        m_replConsole->append("> " + code);
    });
    connect(evalBtn, &QPushButton::clicked, this, [this, replInput]() {
        QString expr = replInput->text();
        if (!expr.isEmpty()) {
            m_commands->evalLisp(expr);
            m_replConsole->append("> " + expr);
            replInput->clear();
        }
    });
    connect(m_clearBtn, &QPushButton::clicked,
            this, &PageLisp::onClearConsole);
    connect(m_interruptBtn, &QPushButton::clicked,
            this, &PageLisp::onInterrupt);
    connect(m_loadBtn, &QPushButton::clicked,
            this, &PageLisp::onLoadFile);
    connect(m_saveBtn, &QPushButton::clicked,
            this, &PageLisp::onSaveFile);
    connect(m_commands, &Commands::lispResult,
            this, &PageLisp::onLispResult);
    connect(m_commands, &Commands::cpuMemUpdated,
            this, &PageLisp::onCpuMemUpdated);
}
```

### 3.14 PageFirmware -- Firmware Upload

**File:** `pagefirmware.h` / `pagefirmware.cpp`

PageFirmware handles firmware file selection, upload, bootloader update, and DFU mode.

```cpp
class PageFirmware : public QWidget {
    Q_OBJECT
public:
    explicit PageFirmware(Commands *commands,
                           QWidget *parent = nullptr);

private slots:
    void onBrowseFirmware();
    void onUploadFirmware();
    void onUpdateBootloader();
    void onPutInDfuMode();
    void onUploadProgress(qint64 sent, qint64 total);
    void onUploadFinished(bool success);
    void onVerifyFirmware();

private:
    void setupUI();

    Commands *m_commands;

    QLineEdit   *m_firmwarePath;
    QPushButton *m_browseBtn;
    QPushButton *m_uploadBtn;
    QPushButton *m_verifyBtn;
    QPushButton *m_dfuBtn;
    QPushButton *m_bootloaderBtn;

    QProgressBar *m_progressBar;
    QLabel       *m_statusLabel;
    QLabel       *m_fileInfoLabel;

    // Firmware metadata
    QString m_selectedFile;
    QString m_fwVersion;
    QString m_fwTarget;
    qint64  m_fwSize;
};

void PageFirmware::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // File selection
    QGroupBox *fileGroup = new QGroupBox(tr("Firmware File"));
    QHBoxLayout *fileLay = new QHBoxLayout(fileGroup);

    m_firmwarePath = new QLineEdit();
    m_firmwarePath->setPlaceholderText(
        tr("Select .bin or .dfu firmware file..."));
    fileLay->addWidget(m_firmwarePath);

    m_browseBtn = new QPushButton(tr("Browse..."));
    fileLay->addWidget(m_browseBtn);
    lay->addWidget(fileGroup);

    // File info
    m_fileInfoLabel = new QLabel();
    m_fileInfoLabel->setStyleSheet("color: #888; font-style: italic;");
    lay->addWidget(m_fileInfoLabel);

    // Upload controls
    QHBoxLayout *ctrlLay = new QHBoxLayout();
    m_uploadBtn = new QPushButton(tr("Upload Firmware"));
    m_uploadBtn->setStyleSheet(
        "QPushButton { background-color: #4a9eff;"
        " color: white; padding: 10px 20px;"
        " font-size: 14px; border-radius: 4px; }");
    m_uploadBtn->setEnabled(false);
    ctrlLay->addWidget(m_uploadBtn);

    m_verifyBtn = new QPushButton(tr("Verify"));
    m_verifyBtn->setEnabled(false);
    ctrlLay->addWidget(m_verifyBtn);

    m_dfuBtn = new QPushButton(tr("Enter DFU Mode"));
    ctrlLay->addWidget(m_dfuBtn);

    m_bootloaderBtn = new QPushButton(tr("Update Bootloader"));
    ctrlLay->addWidget(m_bootloaderBtn);
    lay->addLayout(ctrlLay);

    // Progress
    m_progressBar = new QProgressBar();
    m_progressBar->setRange(0, 100);
    m_progressBar->setValue(0);
    lay->addWidget(m_progressBar);

    m_statusLabel = new QLabel(tr("Ready"));
    lay->addWidget(m_statusLabel);

    lay->addStretch();

    // File browser connection
    connect(m_browseBtn, &QPushButton::clicked, this, [this]() {
        QString file = QFileDialog::getOpenFileName(
            this, tr("Select Firmware"),
            QString(), tr("Firmware (*.bin *.dfu);;All Files (*)"));
        if (!file.isEmpty()) {
            m_firmwarePath->setText(file);
            m_selectedFile = file;
            QFileInfo fi(file);
            m_fwSize = fi.size();
            m_fileInfoLabel->setText(
                QString("%1 | %2 bytes")
                    .arg(fi.fileName())
                    .arg(m_fwSize));
            m_uploadBtn->setEnabled(true);
        }
    });

    connect(m_uploadBtn, &QPushButton::clicked,
            this, &PageFirmware::onUploadFirmware);
    connect(m_commands, &Commands::firmwareUploadProgress,
            this, &PageFirmware::onUploadProgress);
    connect(m_commands, &Commands::firmwareUploadFinished,
            this, &PageFirmware::onUploadFinished);
}
```

### 3.15 PageSwdProg -- SWD Debug Probe

**File:** `pageswdprog.h` / `pageswdprog.cpp`

PageSwdProg provides an interface for SWD (Serial Wire Debug) programming via supported probes (ST-Link, J-Link, CMSIS-DAP).

```cpp
class PageSwdProg : public QWidget {
    Q_OBJECT
public:
    explicit PageSwdProg(Commands *commands,
                          QWidget *parent = nullptr);

    enum SwdProbeType {
        PROBE_STLINK,
        PROBE_JLINK,
        PROBE_CMSIS_DAP,
        PROBE_OPENOCD
    };

private slots:
    void onDetectTarget();
    void onFlashFirmware();
    void onEraseFlash();
    void onVerifyFlash();
    void onReadProtection(bool enable);
    void onTargetDetected(QString targetInfo);
    void onFlashProgress(int percent);
    void onOperationFinished(bool success);

private:
    void setupUI();

    Commands *m_commands;

    // Probe selection
    QComboBox   *m_probeType;
    QPushButton *m_detectBtn;

    // Target info
    QLabel      *m_targetInfo;
    QLabel      *m_deviceIdLabel;
    QLabel      *m_flashSizeLabel;
    QLabel      *m_ramSizeLabel;

    // Firmware file
    QLineEdit   *m_firmwarePath;
    QPushButton *m_browseBtn;

    // Operations
    QPushButton *m_flashBtn;
    QPushButton *m_eraseBtn;
    QPushButton *m_verifyBtn;
    QCheckBox   *m_readProtect;
    QProgressBar *m_progress;

    // Log
    QTextEdit   *m_log;
};

void PageSwdProg::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);

    // Probe selection
    QGroupBox *probeGroup = new QGroupBox(tr("Debug Probe"));
    QHBoxLayout *probeLay = new QHBoxLayout(probeGroup);

    probeLay->addWidget(new QLabel(tr("Probe:")));
    m_probeType = new QComboBox();
    m_probeType->addItem("ST-Link", PROBE_STLINK);
    m_probeType->addItem("J-Link", PROBE_JLINK);
    m_probeType->addItem("CMSIS-DAP", PROBE_CMSIS_DAP);
    m_probeType->addItem("OpenOCD", PROBE_OPENOCD);
    probeLay->addWidget(m_probeType);

    m_detectBtn = new QPushButton(tr("Detect Target"));
    probeLay->addWidget(m_detectBtn);
    probeLay->addStretch();
    lay->addWidget(probeGroup);

    // Target information
    QGroupBox *targetGroup = new QGroupBox(tr("Target Information"));
    QGridLayout *targetGrid = new QGridLayout(targetGroup);

    m_targetInfo = new QLabel(tr("No target detected"));
    m_targetInfo->setStyleSheet(
        "QLabel { color: #ff4444; font-weight: bold;"
        " padding: 8px; }");
    targetGrid->addWidget(m_targetInfo, 0, 0, 1, 2);

    targetGrid->addWidget(new QLabel(tr("Device ID:")), 1, 0);
    m_deviceIdLabel = new QLabel("---");
    targetGrid->addWidget(m_deviceIdLabel, 1, 1);

    targetGrid->addWidget(new QLabel(tr("Flash Size:")), 2, 0);
    m_flashSizeLabel = new QLabel("---");
    targetGrid->addWidget(m_flashSizeLabel, 2, 1);

    targetGrid->addWidget(new QLabel(tr("RAM Size:")), 3, 0);
    m_ramSizeLabel = new QLabel("---");
    targetGrid->addWidget(m_ramSizeLabel, 3, 1);
    lay->addWidget(targetGroup);

    // Firmware selection
    QGroupBox *fwGroup = new QGroupBox(tr("Firmware"));
    QHBoxLayout *fwLay = new QHBoxLayout(fwGroup);
    m_firmwarePath = new QLineEdit();
    m_firmwarePath->setPlaceholderText(tr("Select firmware binary..."));
    fwLay->addWidget(m_firmwarePath);
    m_browseBtn = new QPushButton(tr("Browse..."));
    fwLay->addWidget(m_browseBtn);
    lay->addWidget(fwGroup);

    // Operation buttons
    QHBoxLayout *opLay = new QHBoxLayout();
    m_flashBtn = new QPushButton(tr("Flash"));
    m_flashBtn->setStyleSheet(
        "QPushButton { background-color: #4CAF50;"
        " color: white; padding: 8px 20px;"
        " border-radius: 4px; }");
    opLay->addWidget(m_flashBtn);

    m_eraseBtn = new QPushButton(tr("Erase"));
    m_eraseBtn->setStyleSheet(
        "QPushButton { background-color: #f44336;"
        " color: white; padding: 8px 20px;"
        " border-radius: 4px; }");
    opLay->addWidget(m_eraseBtn);

    m_verifyBtn = new QPushButton(tr("Verify"));
    opLay->addWidget(m_verifyBtn);

    m_readProtect = new QCheckBox(tr("Read Protection"));
    opLay->addWidget(m_readProtect);
    opLay->addStretch();
    lay->addLayout(opLay);

    // Progress
    m_progress = new QProgressBar();
    lay->addWidget(m_progress);

    // Log output
    m_log = new QTextEdit();
    m_log->setReadOnly(true);
    m_log->setFont(QFont("Consolas", 9));
    m_log->setMaximumHeight(200);
    m_log->setStyleSheet(
        "QTextEdit { background-color: #1e1e1e;"
        " color: #dcdcdc; border: 1px solid #333; }");
    lay->addWidget(m_log, 1);

    // Connections
    connect(m_detectBtn, &QPushButton::clicked,
            this, &PageSwdProg::onDetectTarget);
    connect(m_flashBtn, &QPushButton::clicked,
            this, &PageSwdProg::onFlashFirmware);
    connect(m_eraseBtn, &QPushButton::clicked,
            this, &PageSwdProg::onEraseFlash);
    connect(m_verifyBtn, &QPushButton::clicked,
            this, &PageSwdProg::onVerifyFlash);
}
```

### 3.16 PageEspProg -- ESP32 Flasher

**File:** `pageespprog.h` / `pageespprog.cpp`

PageEspProg provides ESP32 firmware flashing via UART (ESP32 download mode).

```cpp
class PageEspProg : public QWidget {
    Q_OBJECT
public:
    explicit PageEspProg(Commands *commands,
                          QWidget *parent = nullptr);

private slots:
    void onSelectPort();
    void onBrowseFirmware();
    void onStartFlashing();
    void onFlashProgress(int percent, const QString &stage);
    void onFlashFinished(bool success);
    void onEraseFlash();

private:
    void setupUI();

    Commands *m_commands;

    // Serial port for ESP flashing
    QComboBox   *m_portList;
    QPushButton *m_refreshBtn;

    // Firmware
    QLineEdit   *m_firmwarePath;
    QPushButton *m_browseBtn;

    // ESP32 parameters
    QSpinBox    *m_baudRate;
    QSpinBox    *m_flashSize;
    QComboBox   *m_flashMode;
    QComboBox   *m_flashFreq;

    // Operations
    QPushButton *m_flashBtn;
    QPushButton *m_eraseBtn;
    QProgressBar *m_progress;
    QLabel      *m_statusLabel;

    // Console output
    QTextEdit   *m_console;
};
```

### 3.17 PageBms -- Battery Management System

**File:** `pagebms.h` / `pagebms.cpp`

PageBms provides battery monitoring and configuration for VESC-compatible BMS hardware.

```cpp
class PageBms : public QWidget {
    Q_OBJECT
public:
    explicit PageBms(Commands *commands, QWidget *parent = nullptr);

private slots:
    void onBmsDataReceived(bms_data data);
    void onBalancingConfig();
    void onProtectionConfig();

private:
    void setupUI();
    Commands *m_commands;

    QLabel *m_packVoltage;
    QLabel *m_packCurrent;
    QLabel *m_packSoc;
    QLabel *m_packCapacity;
    QVector<QProgressBar*> m_cellBars;
    QLabel *m_balanceStatus;
    QLabel *m_faultStatus;
};

void PageBms::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);
    QGroupBox *infoGroup = new QGroupBox(tr("Battery Status"));
    QGridLayout *infoGrid = new QGridLayout(infoGroup);
    infoGrid->addWidget(new QLabel(tr("Pack Voltage:")), 0, 0);
    m_packVoltage = new QLabel("0.00 V");
    m_packVoltage->setStyleSheet("font-size: 18px; font-weight: bold;");
    infoGrid->addWidget(m_packVoltage, 0, 1);
    infoGrid->addWidget(new QLabel(tr("SOC:")), 1, 0);
    m_packSoc = new QLabel("0%");
    infoGrid->addWidget(m_packSoc, 1, 1);
    lay->addWidget(infoGroup);

    QGroupBox *cellGroup = new QGroupBox(tr("Cell Voltages"));
    QGridLayout *cellGrid = new QGridLayout(cellGroup);
    for (int i = 0; i < 16; i++) {
        QProgressBar *bar = new QProgressBar();
        bar->setRange(2500, 4200);
        bar->setFormat(QString("Cell %1").arg(i + 1));
        m_cellBars.append(bar);
        cellGrid->addWidget(bar, i / 2, i % 2);
    }
    lay->addWidget(cellGroup);

    QGroupBox *statusGroup = new QGroupBox(tr("Status"));
    QHBoxLayout *statusLay = new QHBoxLayout(statusGroup);
    m_balanceStatus = new QLabel(tr("Balancing: Idle"));
    statusLay->addWidget(m_balanceStatus);
    m_faultStatus = new QLabel(tr("Fault: None"));
    statusLay->addWidget(m_faultStatus);
    lay->addWidget(statusGroup);
    lay->addStretch();
}
```

### 3.18 PageCan -- CAN Bus Configuration

**File:** `pagecan.h` / `pagecan.cpp`

```cpp
class PageCan : public QWidget {
    Q_OBJECT
public:
    explicit PageCan(Commands *commands, QWidget *parent = nullptr);
private slots:
    void onScanCanBus();
    void onDeviceSelected(int row);
    void onScanFinished(QList<canDeviceInfo> devices);
private:
    void setupUI();
    Commands *m_commands;
    QComboBox *m_canBaud;
    QPushButton *m_scanBtn;
    QLabel *m_scanStatus;
    QTableWidget *m_deviceTable;
};

void PageCan::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);
    QHBoxLayout *toolLay = new QHBoxLayout();
    toolLay->addWidget(new QLabel(tr("CAN Baud:")));
    m_canBaud = new QComboBox();
    m_canBaud->addItems({"125 kbps", "250 kbps", "500 kbps", "1 Mbps"});
    toolLay->addWidget(m_canBaud);
    m_scanBtn = new QPushButton(tr("Scan Bus"));
    toolLay->addWidget(m_scanBtn);
    m_scanStatus = new QLabel(tr("Not scanning"));
    toolLay->addWidget(m_scanStatus);
    lay->addLayout(toolLay);
    m_deviceTable = new QTableWidget(0, 6);
    m_deviceTable->setHorizontalHeaderLabels({"ID", "Name", "FW", "Temp", "Current", "ERPM"});
    lay->addWidget(m_deviceTable, 1);
}
```

### 3.19 PageLogAnalysis -- Log Replay and Analysis

**File:** `pageloganalysis.h` / `pageloganalysis.cpp`

```cpp
class PageLogAnalysis : public QWidget {
    Q_OBJECT
public:
    explicit PageLogAnalysis(QWidget *parent = nullptr);
private slots:
    void onOpenLog();
    void onPlayPause();
    void onReplayTimerTick();
private:
    void setupUI();
    QPushButton *m_openBtn, *m_playBtn, *m_stopBtn;
    QSlider *m_positionSlider;
    QCustomPlot *m_erpmPlot, *m_gpsPlot, *m_imuPlot;
    QList<LogEntry> m_entries;
    QTimer *m_replayTimer;
    bool m_playing;
};
```

### 3.20 PageMcconf / PageAppconf -- Raw Parameter Editor

**Files:** `pagemcconf.h/.cpp` and `pageappconf.h/.cpp`

```cpp
class PageMcconf : public QWidget {
    Q_OBJECT
public:
    explicit PageMcconf(Commands *commands, Config *config, QWidget *parent = nullptr);
    void readConfig();
    void writeConfig();
private:
    void setupUI();
    QWidget* createParamWidget(ConfigParam *param);
    Commands *m_commands;
    Config *m_config;
    QPushButton *m_readBtn, *m_writeBtn, *m_applyBtn;
    QLineEdit *m_filterEdit;
    QTableWidget *m_paramTable;
};

QWidget* PageMcconf::createParamWidget(ConfigParam *param) {
    switch (param->type) {
    case PARAM_DOUBLE: return new ParamEditDouble(param->min, param->max, 4);
    case PARAM_INT:    return new ParamEditInt(param->min, param->max);
    case PARAM_ENUM: {
        ParamEditEnum *combo = new ParamEditEnum();
        for (const auto &opt : param->enumOptions) combo->addItem(opt.name, opt.value);
        return combo;
    }
    case PARAM_BOOL:   return new ParamEditBool();
    case PARAM_STRING: return new ParamEditString(256);
    default:           return new QLabel(tr("Unknown"));
    }
}
```

### 3.21 WelcomePage -- Landing Screen

**File:** `welcomepage.h` / `welcomepage.cpp`

```cpp
class WelcomePage : public QWidget {
    Q_OBJECT
public:
    explicit WelcomePage(Commands *commands, QWidget *parent = nullptr);
signals:
    void quickConnectRequested(QString type, QString addr);
private:
    void setupUI();
    QListWidget *m_recentList;
    QPushButton *m_quickSerial, *m_quickBLE, *m_quickTCP;
    QLabel *m_logo;
};

void WelcomePage::setupUI() {
    QVBoxLayout *mainLay = new QVBoxLayout(this);
    mainLay->setAlignment(Qt::AlignCenter);
    m_logo = new QLabel();
    QPixmap pixmap(":/res/icons/vesc_logo.png");
    m_logo->setPixmap(pixmap.scaled(200, 200, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    m_logo->setAlignment(Qt::AlignCenter);
    mainLay->addWidget(m_logo);
    QLabel *title = new QLabel(tr("VESC Tool"));
    title->setStyleSheet("font-size: 28px; font-weight: bold; color: #4a9eff;");
    title->setAlignment(Qt::AlignCenter);
    mainLay->addWidget(title);
    mainLay->addSpacing(20);
    QHBoxLayout *qcLay = new QHBoxLayout();
    qcLay->setAlignment(Qt::AlignCenter);
    m_quickSerial = new QPushButton(tr("Serial"));
    m_quickSerial->setMinimumSize(120, 40);
    qcLay->addWidget(m_quickSerial);
    m_quickBLE = new QPushButton(tr("BLE"));
    m_quickBLE->setMinimumSize(120, 40);
    qcLay->addWidget(m_quickBLE);
    m_quickTCP = new QPushButton(tr("TCP"));
    mainLay->addLayout(qcLay);
    mainLay->addStretch();
}
```

### 3.22 SetupWizardMotor -- Motor Setup Wizard

**File:** `wizardmotor.h` / `wizardmotor.cpp`

```cpp
class SetupWizardMotor : public QWizard {
    Q_OBJECT
public:
    explicit SetupWizardMotor(Commands *commands, Config *config, QWidget *parent = nullptr);
private:
    void setupPages();
    QWizardPage *m_welcomePage, *m_motorTypePage, *m_basicLimitsPage;
    QWizardPage *m_sensorPage, *m_detectionPage, *m_summaryPage;
};

void SetupWizardMotor::setupPages() {
    m_welcomePage = new QWizardPage();
    m_welcomePage->setTitle(tr("Welcome to the Motor Setup Wizard"));
    QLabel *welcome = new QLabel(tr("This wizard will guide you through configuring your motor."));
    welcome->setWordWrap(true);
    QVBoxLayout *wl = new QVBoxLayout(m_welcomePage);
    wl->addWidget(welcome);
    addPage(m_welcomePage);

    m_motorTypePage = new QWizardPage();
    m_motorTypePage->setTitle(tr("Select Motor Type"));
    QVBoxLayout *tl = new QVBoxLayout(m_motorTypePage);
    QComboBox *mt = new QComboBox();
    mt->addItem(tr("BLDC"));
    mt->addItem(tr("FOC"));
    tl->addWidget(mt);
    addPage(m_motorTypePage);

    m_basicLimitsPage = new QWizardPage();
    m_basicLimitsPage->setTitle(tr("Set Basic Limits"));
    QFormLayout *fl = new QFormLayout(m_basicLimitsPage);
    ParamEditDouble *mc = new ParamEditDouble(0, 500, 2);
    mc->setSuffix(" A");
    fl->addRow(tr("Max Current:"), mc);
    addPage(m_basicLimitsPage);
}
```

---

## 4. Custom Widget Components

### 4.1 ParamEdit System

The ParamEdit system provides parameter editing widgets with validation, unit display, and config synchronization.

```
QObject -> QWidget -> ParamEditDouble (double precision float)
                    -> ParamEditInt (integer)
                    -> ParamEditString (string)
                    -> ParamEditEnum (combobox)
                    -> ParamEditBool (checkbox)
                    -> ParamEditBitfield (bitfield editor)
```

#### 4.1.1 ParamEditDouble

```cpp
class ParamEditDouble : public QWidget {
    Q_OBJECT
    Q_PROPERTY(double value READ value WRITE setValue NOTIFY valueChanged)
public:
    explicit ParamEditDouble(double min, double max, int decimals = 4,
                              const QString &unit = QString(), QWidget *parent = nullptr);
    double value() const;
    void setValue(double val);
    void setSuffix(const QString &suffix);
    void setReadOnly(bool ro);
signals:
    void valueChanged(double value);
private:
    QDoubleSpinBox *m_spinBox;
    QSlider *m_slider;
    double m_min, m_max;
};

ParamEditDouble::ParamEditDouble(double min, double max, int decimals,
                                  const QString &unit, QWidget *parent)
    : QWidget(parent), m_min(min), m_max(max) {
    QHBoxLayout *lay = new QHBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    m_slider = new QSlider(Qt::Horizontal);
    m_slider->setRange(0, 1000);
    lay->addWidget(m_slider, 1);
    m_spinBox = new QDoubleSpinBox();
    m_spinBox->setRange(min, max);
    m_spinBox->setDecimals(decimals);
    if (!unit.isEmpty()) m_spinBox->setSuffix(" " + unit);
    lay->addWidget(m_spinBox);

    connect(m_slider, &QSlider::valueChanged, this, [this](int s) {
        double v = m_min + (m_max - m_min) * (s / 1000.0);
        m_spinBox->setValue(v);
        emit valueChanged(v);
    });
    connect(m_spinBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double v) {
        int s = qRound((v - m_min) / (m_max - m_min) * 1000.0);
        m_slider->setValue(s);
        emit valueChanged(v);
    });
}
```

#### 4.1.2 ParamEditEnum

```cpp
class ParamEditEnum : public QWidget {
    Q_OBJECT
public:
    explicit ParamEditEnum(QWidget *parent = nullptr);
    void addItem(const QString &text, int value);
    int value() const;
    void setValue(int val);
signals:
    void valueChanged(int value);
private:
    QComboBox *m_combo;
    QMap<int, int> m_valueToIndex;
    QMap<int, int> m_indexToValue;
};
```

#### 4.1.3 ParamEditBool

```cpp
class ParamEditBool : public QWidget {
    Q_OBJECT
public:
    explicit ParamEditBool(QWidget *parent = nullptr);
    bool value() const;
    void setValue(bool val);
signals:
    void valueChanged(bool value);
private:
    QCheckBox *m_checkBox;
};
```

### 4.2 CustomGauge -- Round Gauge with Needle

The CustomGauge widget renders a round gauge using QPainter.

```cpp
class CustomGauge : public QWidget {
    Q_OBJECT
    Q_PROPERTY(double value READ value WRITE setValue NOTIFY valueChanged)
    Q_PROPERTY(double min READ min WRITE setMin)
    Q_PROPERTY(double max READ max WRITE setMax)
public:
    explicit CustomGauge(QWidget *parent = nullptr);
    double value() const { return m_value; }
    void setValue(double val);
    void setRange(double min, double max);
    void setTitle(const QString &title);
    void setUnit(const QString &unit);
signals:
    void valueChanged(double value);
protected:
    void paintEvent(QPaintEvent *event) override;
private:
    void drawBackground(QPainter &p);
    void drawScale(QPainter &p);
    void drawTicks(QPainter &p);
    void drawNeedle(QPainter &p);
    void drawValueText(QPainter &p);
    double m_value = 0, m_min = 0, m_max = 100;
    QString m_title, m_unit;
    static constexpr double START_ANGLE = 135.0;
    static constexpr double SPAN_ANGLE = 270.0;
};
```

### 4.3 RtDataPlot -- QCustomPlot Wrapper

```cpp
class RtDataPlot : public QWidget {
    Q_OBJECT
public:
    explicit RtDataPlot(const QString &title, const QString &yAxisLabel,
                         QColor color = QColor(0, 114, 189), QWidget *parent = nullptr);
    void addDataPoint(double x, double y);
    void clear();
    void setMaxSamples(int samples);
private:
    QCustomPlot *m_plot;
    QCPGraph *m_graph;
    QVector<double> m_xData, m_yData;
    int m_maxSamples;
};
```

### 4.4 DigitalFiltering -- FIR Filter Designer

```cpp
class DigitalFiltering : public QWidget {
    Q_OBJECT
public:
    explicit DigitalFiltering(QWidget *parent = nullptr);
    enum FilterType { LOW_PASS, HIGH_PASS, BAND_PASS, BAND_STOP };
    QVector<double> getCoefficients() const;
private:
    void plotFrequencyResponse();
    QCustomPlot *m_responsePlot;
    QComboBox *m_filterType;
    QSpinBox *m_order;
    QDoubleSpinBox *m_cutoffFreq;
    QVector<double> m_coefficients;
};
```

---

## 5. Mobile UI (QML) Architecture

### 5.1 Design Principles

The mobile UI is built with Qt Quick (QML) targeting iOS and Android. It is a functional subset of the desktop interface.

```
+---------------------------+
|   Qt QML Engine            |
|   (C++ singletons)         |
+---------------------------+
          |
+---------v---------+
|   main.qml         |
|   ApplicationWindow|
|   TabBar + SwipeView|
+---------------------+
```

### 5.2 QmlUi Class (C++ Bridge)

```cpp
class QmlUi : public QObject {
    Q_OBJECT
    Q_PROPERTY(Commands* commands READ commands CONSTANT)
    Q_PROPERTY(Config* config READ config CONSTANT)
    Q_PROPERTY(bool isConnected READ isConnected NOTIFY connectedChanged)
    Q_PROPERTY(QString firmwareVersion READ firmwareVersion NOTIFY firmwareChanged)
public:
    explicit QmlUi(QObject *parent = nullptr);
    void registerQmlTypes();
    void loadMainQml(const QString &qmlPath);
signals:
    void connectedChanged();
    void rtDataUpdated(QVariantMap data);
};
```

### 5.3 main.qml

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import VESC.Utils 1.0

ApplicationWindow {
    id: app
    visible: true
    width: 360; height: 640
    title: "VESC Tool"

    palette { window: "#1e1e1e"; windowText: "#dcdcdc"; base: "#2d2d2d"; text: "#dcdcdc" }

    header: TabBar {
        id: tabBar
        currentIndex: swipeView.currentIndex
        TabButton { text: "Connect" }
        TabButton { text: "RT Data" }
        TabButton { text: "CAN" }
        TabButton { text: "Settings" }
    }

    SwipeView {
        id: swipeView
        anchors.fill: parent
        currentIndex: tabBar.currentIndex
        interactive: true
        ConnectScreen { id: connectScreen }
        RtData { id: rtDataScreen }
        CanScreen { id: canScreen }
        SettingsPage { id: settingsPage }
    }

    Drawer {
        id: drawer
        width: Math.min(app.width * 0.7, 280)
        height: app.height
    }
}
```

### 5.4 ConnectScreen.qml

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import VESC.Utils 1.0

Item {
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 16; spacing: 16
        Label { text: "Connect to VESC"; font.pixelSize: 24; font.bold: true; color: "#4a9eff" }

        GroupBox {
            title: "Bluetooth LE"; Layout.fillWidth: true; Layout.preferredHeight: 200
            ColumnLayout {
                anchors.fill: parent
                Button { text: "Scan"; onClicked: bleModel.startScan() }
                ListView {
                    Layout.fillWidth: true; Layout.fillHeight: true
                    model: bleModel; clip: true
                    delegate: ItemDelegate {
                        text: model.name + " (" + model.address + ")"
                        onClicked: VescUtils.commands.connectBLE(model.address)
                    }
                }
            }
        }

        GroupBox {
            title: "TCP Connection"; Layout.fillWidth: true
            RowLayout {
                TextField { id: tcpAddress; placeholderText: "IP"; text: "192.168.1.1"; Layout.fillWidth: true }
                SpinBox { id: tcpPort; from: 1; to: 65535; value: 6510 }
                Button { text: "Connect"; onClicked: VescUtils.commands.connectTCP(tcpAddress.text, tcpPort.value) }
            }
        }
    }
}
```

### 5.5 RtData.qml

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import VESC.Utils 1.0

Item {
    SwipeView {
        id: rtSwipeView; anchors.fill: parent; interactive: true

        Item {
            GridLayout { anchors.fill: parent; anchors.margins: 8; columns: 2
                CustomGauge { id: rpmGauge; title: "RPM"; unit: "rpm"; min: 0; max: 50000 }
                CustomGauge { id: currentGauge; title: "Current"; unit: "A"; min: -200; max: 200 }
                CustomGauge { id: tempGauge; title: "Temp"; unit: "C"; min: 0; max: 120 }
                CustomGauge { id: powerGauge; title: "Power"; unit: "W"; min: 0; max: 5000 }
            }
        }

        Item {
            GridLayout { anchors.fill: parent; anchors.margins: 16; columns: 2; rowSpacing: 12
                Repeater {
                    model: [{ label: "ERPM", value: "0", unit: "rpm" }, { label: "Current", value: "0.00", unit: "A" },
                            { label: "Voltage", value: "0.00", unit: "V" }, { label: "Temp", value: "0.0", unit: "C" }]
                    delegate: ColumnLayout {
                        Label { text: modelData.label; font.pixelSize: 10; color: "#888" }
                        Label { text: modelData.value + " " + modelData.unit; font.pixelSize: 18; font.bold: true; color: "#dcdcdc" }
                    }
                }
            }
        }
    }

    PageIndicator {
        anchors.bottom: parent.bottom; anchors.horizontalCenter: parent.horizontalCenter
        currentIndex: rtSwipeView.currentIndex; count: rtSwipeView.count
    }

    Timer {
        interval: 50; running: VescUtils.isConnected; repeat: true
        onTriggered: {
            rpmGauge.value = VescUtils.rtData.rpm
            currentGauge.value = VescUtils.rtData.currentMotor
        }
    }
}
```

### 5.6 CustomGauge.qml -- QML Canvas Rendering

```qml
import QtQuick 2.15

Canvas {
    id: gauge
    property real value: 0
    property real min: 0
    property real max: 100
    property string title: "Gauge"
    property string unit: ""
    property color activeColor: "#4a9eff"

    onValueChanged: requestPaint()

    onPaint: {
        var ctx = getContext("2d")
        var w = width, h = height, cx = w/2, cy = h/2
        var radius = Math.min(w, h)/2 - 10

        ctx.clearRect(0, 0, w, h)
        ctx.beginPath()
        ctx.arc(cx, cy, radius, -0.75*Math.PI, 0.75*Math.PI)
        ctx.lineWidth = 12; ctx.strokeStyle = "#3a3a3a"; ctx.stroke()

        var activeAngle = -0.75*Math.PI + 1.5*Math.PI * (value - min)/(max - min)
        ctx.beginPath()
        ctx.arc(cx, cy, radius, -0.75*Math.PI, activeAngle)
        ctx.lineWidth = 12; ctx.strokeStyle = activeColor; ctx.lineCap = "round"; ctx.stroke()

        ctx.font = "bold 20px sans-serif"; ctx.fillStyle = "#dcdcdc"
        ctx.textAlign = "center"; ctx.textBaseline = "middle"
        ctx.fillText(value.toFixed(1), cx, cy + 10)
        ctx.font = "10px sans-serif"; ctx.fillStyle = "#888"
        ctx.fillText(unit, cx, cy + 30)
    }
}
```

### 5.7 CanScreen.qml

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import VESC.Utils 1.0

Item {
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 8
        RowLayout {
            Label { text: "Baud:"; color: "#888" }
            ComboBox { model: ["125 kbps", "250 kbps", "500 kbps", "1 Mbps"]; currentIndex: 2 }
            Button { text: "Scan"; onClicked: VescUtils.commands.scanCanBus() }
        }
        ListView {
            Layout.fillWidth: true; Layout.fillHeight: true; clip: true
            model: ListModel { id: deviceModel }
            delegate: ItemDelegate { text: "ID " + model.id + ": " + model.name }
        }
        RowLayout {
            Switch { id: forwardSwitch; text: "Forward" }
            SpinBox { from: 0; to: 255; value: 0; enabled: forwardSwitch.checked }
        }
    }
}
```

### 5.8 Settings.qml

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Page {
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 16; spacing: 12
        Label { text: "App Settings"; font.pixelSize: 20; font.bold: true; color: "#4a9eff" }
        GroupBox {
            title: "Appearance"; Layout.fillWidth: true
            ColumnLayout {
                RowLayout { Label { text: "Theme" }; ComboBox { model: ["System", "Dark", "Light"] } }
                RowLayout { Label { text: "Font Size" }; SpinBox { from: 8; to: 24; value: 14 } }
            }
        }
        GroupBox {
            title: "Data"; Layout.fillWidth: true
            ColumnLayout {
                RowLayout { Label { text: "RT Data Rate" }; ComboBox { model: ["10 Hz", "20 Hz", "50 Hz"]; currentIndex: 1 } }
            }
        }
    }
}
```

### 5.9 DynamicLoader.qml

```qml
import QtQuick 2.15

Item {
    id: loader
    property string qmlCode: ""
    property var loadedObject: null

    onQmlCodeChanged: {
        if (loadedObject) { loadedObject.destroy(); loadedObject = null }
        if (qmlCode.length > 0) {
            try { loadedObject = Qt.createQmlObject(qmlCode, loader, "dynamicPreview") }
            catch (err) { console.error("QML error:", err) }
        }
    }

    Rectangle {
        anchors.fill: parent; color: "#1e1e1e"; visible: !loadedObject
        Label { anchors.centerIn: parent; text: "Enter QML code to preview"; color: "#888" }
    }
}
```

### 5.10 Packages.qml -- Package Browser

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Page {
    title: "Packages"
    property var packageModel: ListModel {}

    Component.onCompleted: {
        packageModel.append({ name: "VESC BMS", version: "1.2.0", description: "BMS support", installed: true })
        packageModel.append({ name: "IMU Filter", version: "0.9.1", description: "IMU sensor fusion", installed: false })
    }

    ColumnLayout {
        anchors.fill: parent; anchors.margins: 8
        ListView {
            Layout.fillWidth: true; Layout.fillHeight: true; clip: true; model: packageModel
            delegate: Frame {
                width: parent.width; padding: 12
                ColumnLayout {
                    RowLayout {
                        Label { text: model.name; font.bold: true; font.pixelSize: 16 }
                        Label { text: "v" + model.version; color: "#888" }
                        Item { Layout.fillWidth: true }
                        Label { text: model.installed ? "INSTALLED" : "AVAILABLE"; color: model.installed ? "#4CAF50" : "#4a9eff" }
                    }
                    Label { text: model.description; color: "#aaa"; wrapMode: Text.WordWrap }
                    RowLayout {
                        Item { Layout.fillWidth: true }
                        Button { text: model.installed ? "Uninstall" : "Install" }
                    }
                }
            }
        }
    }
}
```

### 5.11 WelcomeQmlPanel -- Dynamic UI Injection

```qml
import QtQuick 2.15
import QtQuick.Controls 2.15

Item {
    id: panel
    property string qmlSource: ""
    property var qmlObject: null

    onQmlSourceChanged: {
        if (qmlObject) qmlObject.destroy()
        if (qmlSource.length > 0)
            qmlObject = Qt.createQmlObject(qmlSource, panel, "dynamicPanel")
    }

    Rectangle {
        anchors.fill: parent; color: "#2d2d2d"; visible: !qmlObject
        Label { anchors.centerIn: parent; text: "No custom UI loaded"; color: "#888" }
    }
}
```

---

## 6. Theming and Styling

### 6.1 Dark/Light Theme Architecture

VESC Tool supports both dark and light themes via QPalette and QSS.

#### 6.1.1 ThemeManager

```cpp
class ThemeManager : public QObject {
    Q_OBJECT
public:
    enum Theme { DARK, LIGHT, SYSTEM };
    static void applyTheme(Theme theme, QApplication *app);
    static QPalette darkPalette();
    static QString darkStylesheet();
};

QPalette ThemeManager::darkPalette() {
    QPalette p;
    p.setColor(QPalette::Window, QColor(30, 30, 30));
    p.setColor(QPalette::WindowText, QColor(220, 220, 220));
    p.setColor(QPalette::Base, QColor(45, 45, 45));
    p.setColor(QPalette::Text, QColor(220, 220, 220));
    p.setColor(QPalette::Button, QColor(58, 58, 58));
    p.setColor(QPalette::ButtonText, QColor(220, 220, 220));
    p.setColor(QPalette::Highlight, QColor(74, 158, 255));
    p.setColor(QPalette::HighlightedText, Qt::white);
    return p;
}
```

#### 6.1.2 Dark Theme QSS Example

```css
QGroupBox { border: 1px solid #3a3a3a; border-radius: 4px; margin-top: 12px; color: #dcdcdc; }
QGroupBox::title { color: #4a9eff; }
QPushButton { background-color: #3a3a3a; color: #dcdcdc; border: 1px solid #555; border-radius: 4px; padding: 6px 16px; }
QPushButton:hover { background-color: #4a4a4a; border-color: #4a9eff; }
QComboBox { background-color: #3a3a3a; color: #dcdcdc; border: 1px solid #555; border-radius: 4px; padding: 4px 8px; }
QSpinBox, QDoubleSpinBox { background-color: #3a3a3a; color: #dcdcdc; border: 1px solid #555; border-radius: 4px; }
QSlider::groove:horizontal { background-color: #3a3a3a; height: 6px; border-radius: 3px; }
QSlider::handle:horizontal { background-color: #4a9eff; width: 16px; border-radius: 8px; }
QProgressBar { background-color: #3a3a3a; border: 1px solid #555; border-radius: 4px; text-align: center; color: #dcdcdc; }
QProgressBar::chunk { background-color: #4a9eff; border-radius: 3px; }
QTabWidget::pane { background-color: #1e1e1e; border: 1px solid #3a3a3a; }
QTabBar::tab { background-color: #2d2d2d; color: #888; padding: 8px 16px; }
QTabBar::tab:selected { color: #dcdcdc; border-bottom: 2px solid #4a9eff; }
```

### 6.2 QML Theme Singleton

```qml
pragma Singleton
import QtQuick 2.15

QtObject {
    readonly property color primaryColor: "#4a9eff"
    readonly property color accentColor: "#4CAF50"
    readonly property color dangerColor: "#f44336"
    readonly property color backgroundColor: "#1e1e1e"
    readonly property color surfaceColor: "#2d2d2d"
    readonly property color textPrimary: "#dcdcdc"
    readonly property color textSecondary: "#888888"
    readonly property real fontSizeSmall: 12
    readonly property real fontSizeMedium: 14
    readonly property real fontSizeLarge: 18
    readonly property real fontSizeXLarge: 24
}
```

---

## 7. Internationalization (i18n)

### 7.1 Qt Linguist Integration

All user-facing strings use `tr()` in C++ and `qsTr()` in QML.

```cpp
// C++
button->setText(tr("Connect"));
statusLabel->setText(tr("Connected to %1").arg(deviceName));
```

```qml
// QML
Label { text: qsTr("Connect to VESC") }
```

### 7.2 Translation File Structure

```
i18n/
  vesc_tool_en.ts    (English - source)
  vesc_tool_zh.ts    (Chinese)
  vesc_tool_ja.ts    (Japanese)
  vesc_tool_de.ts    (German)
  vesc_tool_fr.ts    (French)
```

### 7.3 Loading Translations

```cpp
void loadTranslations(QApplication &app, const QString &locale) {
    QTranslator translator;
    if (translator.load(QString(":/i18n/vesc_tool_%1").arg(locale))) {
        app.installTranslator(&translator);
    }
}
// In main.cpp:
loadTranslations(app, QLocale::system().name().left(2));
```

---

## 8. Accessibility Features

### 8.1 Widget Accessibility

```cpp
connectBtn->setAccessibleName(tr("Connect to device"));
connectBtn->setAccessibleDescription(tr("Opens the connection dialog"));
```

### 8.2 Keyboard Shortcuts

```cpp
QShortcut *s;
s = new QShortcut(QKeySequence("Ctrl+O"), this);
connect(s, &QShortcut::activated, this, [this]() { setPage(PAGE_CONNECTION); });
s = new QShortcut(QKeySequence("Ctrl+R"), this);
connect(s, &QShortcut::activated, this, [this]() { setPage(PAGE_RT_DATA); });
s = new QShortcut(QKeySequence("Ctrl+L"), this);
connect(s, &QShortcut::activated, this, [this]() { setPage(PAGE_TERMINAL); });
```

### 8.3 High-Contrast Mode Detection

```cpp
bool highContrast = QGuiApplication::palette().color(QPalette::Window) == Qt::black;
if (highContrast) {
    QPalette p;
    p.setColor(QPalette::Window, Qt::black);
    p.setColor(QPalette::WindowText, Qt::white);
    p.setColor(QPalette::Base, Qt::black);
    p.setColor(QPalette::Text, Qt::white);
    p.setColor(QPalette::Button, Qt::darkGray);
    p.setColor(QPalette::ButtonText, Qt::white);
    app->setPalette(p);
}
```

---

## 9. UI Design Patterns and Best Practices

### 9.1 Three-Layer Signal Architecture

```
Layer 1: Hardware/Protocol
  Commands::dataReady(QLinkedList<canData>)
  Emitted on packet thread.

Layer 2: Data Cache
  Pages store the latest data snapshot in a member variable.

Layer 3: Timer-Based Rendering
  QTimer at 20-30 Hz drives plot updates and widget refreshes.
```

```cpp
// Layer 2
void PageRtData::onRtDataReceived(QLinkedList<canData> data) {
    if (!data.isEmpty()) m_lastValues = data.last().values;
}

// Layer 3
void PageRtData::onPlotTimerTick() {
    m_rpmGauge->setValue(m_lastValues.rpm);
    updatePlot(m_erpmPlot, m_lastValues.rpm);
}
```

### 9.2 Timer-Based Refresh Decoupling

Benefits: consistent frame rate, CPU load management, battery saving.

```cpp
class TimerRefreshMixin {
public:
    void setupRefreshTimer(int ms) {
        m_timer = new QTimer(this);
        m_timer->setInterval(ms);
        connect(m_timer, &QTimer::timeout, this, &TimerRefreshMixin::onRefreshTick);
    }
    void startRefresh() { m_timer->start(); }
    void stopRefresh()  { m_timer->stop(); }
    virtual void onRefreshTick() = 0;
private:
    QTimer *m_timer = nullptr;
};
```

### 9.3 Circular Buffer Pattern

```cpp
template<typename T>
class CircularBuffer {
public:
    CircularBuffer(size_t cap) : m_capacity(cap), m_data(cap), m_head(0), m_size(0) {}
    void push_back(const T &val) {
        m_data[m_head] = val;
        m_head = (m_head + 1) % m_capacity;
        if (m_size < m_capacity) m_size++;
    }
    const T& operator[](size_t i) const {
        return m_data[(m_head - m_size + i) % m_capacity];
    }
    size_t size() const { return m_size; }
private:
    size_t m_capacity;
    QVector<T> m_data;
    size_t m_head, m_size;
};
```

### 9.4 Pre-Allocation Strategy

```cpp
// Pre-allocate buffers during construction
PageRtData::PageRtData(...) {
    const int maxSamples = 5000;
    m_erpmPlot.xData.resize(maxSamples);
    m_erpmPlot.yData.resize(maxSamples);
    m_currentPlot.xData.resize(maxSamples);
    m_currentPlot.yData.resize(maxSamples);
}
```

### 9.5 Queued Connections for Thread Safety

```cpp
connect(m_commands, &Commands::dataReady,
        this, &PageRtData::onRtDataReceived,
        Qt::QueuedConnection);
```

### 9.6 Configuration Read/Write Flow

```
User clicks "Read Config"
  -> Page calls m_commands->getDecodedConf()
  -> Commands sends packet COMM_GET_DECODED_CONF
  -> VESC firmware serializes MCCONF
  -> Commands receives response
  -> Commands emits receivedDecodedConf(Config*)
  -> Page slot reads Config params -> setValue on each ParamEdit
```

### 9.7 Lazy Page Initialization

```cpp
class LazyPage : public QWidget {
public:
    explicit LazyPage(QWidget *parent = nullptr) : QWidget(parent) {}
protected:
    void showEvent(QShowEvent *event) override {
        if (!m_initialized) { setupUI(); m_initialized = true; }
        QWidget::showEvent(event);
    }
    virtual void setupUI() = 0;
private:
    bool m_initialized = false;
};
```

---

## 10. How to Design Your Own Upper Computer UI

### 10.1 Recommended Layout for STM32G4 Tool

```
+-------------------------------------------------------------+
| [Toolbar: Connect | Disconnect | Read Config | Write Config] |
+----------+--------------------------------------------------+
|          |  STACKED WIDGET (QStackedWidget)                  |
| SIDEBAR  |                                                    |
| Welcome  |  PageRtData     (Default when connected)           |
| RT Data  |  PageMotor      (Motor type, limits)              |
| Motor    |  PageFoc        (FOC parameters, detection)       |
| FOC      |  PageAppGeneral (Control mode, inputs)            |
| App Gen  |  PageTerminal   (Command line)                    |
| Terminal |  PageConnection (Serial, CAN)                     |
+----------+--------------------------------------------------+
| [Status Bar: Connected | FW: v1.0 | CAN: 0]                  |
+-------------------------------------------------------------+
| [Motor Control Dock: Duty | Current | Speed | Position]      |
+-------------------------------------------------------------+
```

### 10.2 Essential Pages to Implement First

1. **PageConnection** -- Establish serial/CAN communication
2. **PageRtData** -- Real-time telemetry (verify the board works)
3. **PageTerminal** -- Debug via command line
4. **PageMotor** -- Configure motor type, limits, sensor type
5. **PageFoc** -- FOC tuning, PI gains, detection wizards
6. **PageAppGeneral** -- Control mode, input source, CAN ID
7. **PageFirmware** -- Upload new firmware
8. **PageCan** -- Multi-device management

### 10.3 Minimal Page Template

```cpp
// mypage.h
#ifndef MYPAGE_H
#define MYPAGE_H
#include <QWidget>
#include "commands.h"
#include "config.h"

class MyPage : public QWidget {
    Q_OBJECT
public:
    explicit MyPage(Commands *commands, Config *config, QWidget *parent = nullptr);
    void readConfig();
    void writeConfig();
private slots:
    void onApplyClicked();
private:
    void setupUI();
    Commands *m_commands;
    Config *m_config;
    QDoubleSpinBox *m_param1;
    QSpinBox *m_param2;
    QPushButton *m_applyBtn;
    QLabel *m_statusLabel;
};
#endif

// mypage.cpp
MyPage::MyPage(Commands *commands, Config *config, QWidget *parent)
    : QWidget(parent), m_commands(commands), m_config(config) { setupUI(); }

void MyPage::setupUI() {
    QVBoxLayout *lay = new QVBoxLayout(this);
    QGroupBox *group = new QGroupBox(tr("My Parameters"));
    QFormLayout *form = new QFormLayout(group);
    m_param1 = new QDoubleSpinBox(); m_param1->setRange(0, 1000);
    form->addRow(tr("Param 1:"), m_param1);
    m_param2 = new QSpinBox(); m_param2->setRange(0, 10000);
    form->addRow(tr("Param 2:"), m_param2);
    lay->addWidget(group);
    m_applyBtn = new QPushButton(tr("Apply"));
    lay->addWidget(m_applyBtn);
    m_statusLabel = new QLabel(tr("Ready"));
    lay->addWidget(m_statusLabel);
    lay->addStretch();
    connect(m_applyBtn, &QPushButton::clicked, this, &MyPage::onApplyClicked);
}

void MyPage::readConfig() {
    m_param1->setValue(m_config->getParamDouble("my_param1"));
    m_param2->setValue(m_config->getParamInt("my_param2"));
}

void MyPage::writeConfig() {
    m_config->setParam("my_param1", m_param1->value());
    m_config->setParam("my_param2", m_param2->value());
}

void MyPage::onApplyClicked() {
    writeConfig();
    m_commands->setDecodedConf(m_config);
    m_statusLabel->setText(tr("Configuration written"));
}
```

### 10.4 Custom ParamEdit for Your Project

```cpp
// Example: Color-coded resistance editor
class ParamEditPhaseResistance : public ParamEditDouble {
    Q_OBJECT
public:
    explicit ParamEditPhaseResistance(QWidget *parent = nullptr)
        : ParamEditDouble(0.0, 1.0, 6, "Ohm", parent) {
        connect(this, &ParamEditDouble::valueChanged, this, [this](double v) {
            setStyleSheet(v > 0.5 ? "QDoubleSpinBox { color: #ff4444; }"
                                  : "QDoubleSpinBox { color: #4CAF50; }");
        });
    }
};
```

### 10.5 UI/UX Design Principles

1. **Data visibility first** -- RT data page is the default connected view
2. **Progressive disclosure** -- Common settings on dedicated pages, advanced in raw tables
3. **Wizard-driven setup** -- Complex tasks guided by QWizard
4. **Live preview** -- Changes should show immediate effect
5. **Fault recovery** -- Easy fault identification and clearing
6. **Consistent layout** -- GroupBox + QFormLayout pattern for all config pages
7. **Touch-aware targets** -- Min 32px button height even on desktop
8. **Performance budget** -- Never below 15 FPS during plotting
9. **Session persistence** -- QSettings for geometry, recent files, connection state
10. **Dark theme first** -- Default for workshop/outdoor use

---

## Appendix A: File Layout Reference

```
src/
  mainwindow.h/.cpp          Main desktop window
  welcomepage.h/.cpp         Landing page

  pages/
    pagertdata.h/.cpp        Real-time telemetry
    pagesampleddata.h/.cpp   Oscilloscope view
    pagemotor.h/.cpp         Motor configuration
    pagefoc.h/.cpp           FOC parameters
    pagebldc.h/.cpp          BLDC settings
    pageappgeneral.h/.cpp    Application settings
    pageappppm.h/.cpp        PPM input config
    pageappadc.h/.cpp        ADC input config
    pageappnrf.h/.cpp        NRF input config
    pageconnection.h/.cpp    Connection settings
    pageterminal.h/.cpp      Terminal emulator
    pagescripting.h/.cpp     Code editor
    pagelisp.h/.cpp          LispBM editor
    pagefirmware.h/.cpp      Firmware upload
    pageswdprog.h/.cpp       SWD programming
    pageespprog.h/.cpp       ESP32 flashing
    pagebms.h/.cpp           BMS configuration
    pagecan.h/.cpp           CAN bus tools
    pageloganalysis.h/.cpp   Log analysis
    pagemcconf.h/.cpp        Raw motor config
    pageappconf.h/.cpp       Raw app config
    wizardmotor.h/.cpp       Motor setup wizard

  widgets/
    paramedit.h/.cpp         Parameter editor widgets
    customgauge.h/.cpp       Round gauge widget
    rtdataplot.h/.cpp        Realtime plot wrapper
    digitalfiltering.h/.cpp  FIR filter designer
    qcodeeditor.h/.cpp       Code editor widget
    sidebarwidget.h/.cpp     Sidebar navigation

  qml/
    main.qml                 Root QML application
    ConnectScreen.qml        BLE/serial connection UI
    RtData.qml               Real-time gauges and values
    CustomGauge.qml          Canvas gauge component
    CanScreen.qml            CAN bus UI
    Settings.qml             App settings
    Packages.qml             Package browser
    Theme.qml                Theme singleton
    DynamicLoader.qml        Live QML preview
    WelcomeQmlPanel.qml      Custom panel injection
```

---

## Appendix B: Key Qt Module Dependencies

```
Qt Core        - QObject, signals/slots, QSettings, threading
Qt Widgets     - QMainWindow, QWidget, QStackedWidget, QSlider
Qt SerialPort  - QSerialPort for serial communication
Qt Network     - QTcpSocket for TCP connection
Qt Bluetooth   - QLowEnergyController for BLE
Qt QML         - QQmlEngine, QQmlApplicationEngine
Qt Quick       - QML runtime, Qt Quick Controls 2
Qt Linguist    - QTranslator, .ts/.qm files
QCustomPlot    - Third-party plotting library
```

---

*End of Document*


