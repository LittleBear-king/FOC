#include "devicemodel.hpp"
#include <QDataStream>

DeviceModel::DeviceModel(QObject* parent) : QObject(parent) {}
const DeviceStatus& DeviceModel::status() const { return status_; }

void DeviceModel::consume(const OdriverProtocol::Frame& frame) {
    QDataStream stream(frame.payload);
    stream.setByteOrder(QDataStream::LittleEndian);
    if (frame.command == OdriverProtocol::Command::GetStatus && frame.payload.size() >= 28) {
        stream >> status_.axisState >> status_.axisError >> status_.motorError
               >> status_.position >> status_.velocity >> status_.torque
               >> status_.busVoltage;
        stream >> status_.busCurrent;
        emit statusChanged();
    } else if (frame.command == OdriverProtocol::Command::Waveform && frame.payload.size() >= 8) {
        float time = 0, value = 0;
        stream >> time >> value;
        emit waveformSample(time, value);
    } else if (frame.command == OdriverProtocol::Command::Error) {
        emit message(QStringLiteral("Device rejected command"));
    }
}
