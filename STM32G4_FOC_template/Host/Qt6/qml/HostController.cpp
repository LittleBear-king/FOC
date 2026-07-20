#include "HostController.hpp"
#include <QDataStream>
#include <QPointF>

HostController::HostController(QObject* parent) : QObject(parent) {
    connect(&transport_, &SerialTransport::frameReceived, this, &HostController::consume);
    connect(&transport_, &SerialTransport::opened, this, &HostController::connectedChanged);
    connect(&transport_, &SerialTransport::closed, this, &HostController::connectedChanged);
    connect(&transport_, &SerialTransport::errorMessage, this, &HostController::messageChanged);
    connect(&model_, &DeviceModel::statusChanged, this, &HostController::statusChanged);
    connect(&model_, &DeviceModel::waveformSample, this, [this](float time, float value) {
        lastWaveformTime_ = time;
        waveform_.append(QVariant::fromValue(QPointF(time, value)));
        while (waveform_.size() > 2000) waveform_.removeFirst();
        emit waveformChanged();
    });
    refreshPorts();
}

QStringList HostController::ports() const { return ports_; }
bool HostController::connected() const { return transport_.isOpen(); }
int HostController::axisState() const { return model_.status().axisState; }
quint32 HostController::axisError() const { return model_.status().axisError; }
quint32 HostController::motorError() const { return model_.status().motorError; }
double HostController::position() const { return model_.status().position; }
double HostController::velocity() const { return model_.status().velocity; }
double HostController::torque() const { return model_.status().torque; }
double HostController::busVoltage() const { return model_.status().busVoltage; }
double HostController::busCurrent() const { return model_.status().busCurrent; }
QVariantList HostController::waveform() const { return waveform_; }

void HostController::refreshPorts() {
    ports_ = transport_.ports();
    emit portsChanged();
}

void HostController::toggleConnection(const QString& portName) {
    if (transport_.isOpen()) { transport_.close(); return; }
    if (transport_.open(portName)) send(OdriverProtocol::Command::GetInfo);
}

void HostController::writeCurrentLimit(double ampere) {
    if (!connected()) return;
    QByteArray payload;
    QDataStream stream(&payload, QIODevice::WriteOnly);
    stream.setByteOrder(QDataStream::LittleEndian);
    stream << quint16(1) << float(ampere);
    send(OdriverProtocol::Command::WriteParameter, payload);
}

void HostController::clearErrors() { if (connected()) send(OdriverProtocol::Command::ClearErrors); }

void HostController::consume(const OdriverProtocol::Frame& frame) { model_.consume(frame); }
void HostController::send(OdriverProtocol::Command command, const QByteArray& payload) { transport_.send({command, 0, 0, payload}); }
