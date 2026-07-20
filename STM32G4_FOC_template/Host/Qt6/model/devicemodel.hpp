#pragma once

#include "protocol/serialprotocol.hpp"
#include <QObject>

struct DeviceStatus {
    quint8 axisState = 0;
    quint32 axisError = 0;
    quint32 motorError = 0;
    float position = 0;
    float velocity = 0;
    float torque = 0;
    float busVoltage = 0;
    float busCurrent = 0;
};

class DeviceModel : public QObject {
    Q_OBJECT
public:
    explicit DeviceModel(QObject* parent = nullptr);
    const DeviceStatus& status() const;
    void consume(const OdriverProtocol::Frame& frame);

signals:
    void statusChanged();
    void waveformSample(float time, float value);
    void message(const QString& text);

private:
    DeviceStatus status_;
};
