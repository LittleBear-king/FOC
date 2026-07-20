#pragma once

#include "model/devicemodel.hpp"
#include "transport/serialtransport.hpp"
#include <QObject>
#include <QVariantList>

class HostController : public QObject {
    Q_OBJECT
    Q_PROPERTY(QStringList ports READ ports NOTIFY portsChanged)
    Q_PROPERTY(bool connected READ connected NOTIFY connectedChanged)
    Q_PROPERTY(int axisState READ axisState NOTIFY statusChanged)
    Q_PROPERTY(quint32 axisError READ axisError NOTIFY statusChanged)
    Q_PROPERTY(quint32 motorError READ motorError NOTIFY statusChanged)
    Q_PROPERTY(double position READ position NOTIFY statusChanged)
    Q_PROPERTY(double velocity READ velocity NOTIFY statusChanged)
    Q_PROPERTY(double torque READ torque NOTIFY statusChanged)
    Q_PROPERTY(double busVoltage READ busVoltage NOTIFY statusChanged)
    Q_PROPERTY(double busCurrent READ busCurrent NOTIFY statusChanged)
    Q_PROPERTY(QVariantList waveform READ waveform NOTIFY waveformChanged)
public:
    explicit HostController(QObject* parent = nullptr);

    QStringList ports() const;
    bool connected() const;
    int axisState() const;
    quint32 axisError() const;
    quint32 motorError() const;
    double position() const;
    double velocity() const;
    double torque() const;
    double busVoltage() const;
    double busCurrent() const;
    QVariantList waveform() const;

    Q_INVOKABLE void refreshPorts();
    Q_INVOKABLE void toggleConnection(const QString& portName);
    Q_INVOKABLE void writeCurrentLimit(double ampere);
    Q_INVOKABLE void clearErrors();

signals:
    void portsChanged();
    void connectedChanged();
    void statusChanged();
    void waveformChanged();
    void messageChanged(const QString& message);

private slots:
    void consume(const OdriverProtocol::Frame& frame);

private:
    void send(OdriverProtocol::Command command, const QByteArray& payload = {});
    SerialTransport transport_;
    DeviceModel model_;
    QStringList ports_;
    QVariantList waveform_;
    double lastWaveformTime_ = 0.0;
};
