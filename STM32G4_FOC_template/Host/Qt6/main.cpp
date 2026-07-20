#include "qml/HostController.hpp"
#include <QQmlApplicationEngine>
#include <QApplication>
#include <QQmlContext>
#include <QDebug>

int main(int argc, char* argv[]) {
    qInfo() << "Starting OdriverHost";
    QApplication app(argc, argv);
    HostController controller;
    QQmlApplicationEngine engine;
    engine.rootContext()->setContextProperty(QStringLiteral("host"), &controller);
    QObject::connect(&engine, &QQmlApplicationEngine::warnings,
                     [](const QList<QQmlError>& warnings) {
                         for (const auto& warning : warnings)
                             qWarning().noquote() << warning.toString();
                     });
    engine.load(QUrl(QStringLiteral("qrc:/qml/Main.qml")));
    if (engine.rootObjects().isEmpty()) {
        qCritical() << "Failed to load QML: qrc:/qml/Main.qml";
        return 1;
    }
    return app.exec();
}
