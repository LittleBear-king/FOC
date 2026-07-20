#pragma once

#include "protocol/serialprotocol.hpp"
#include <QObject>
#include <QSerialPort>

class SerialTransport : public QObject {
    Q_OBJECT
public:
    explicit SerialTransport(QObject* parent = nullptr);
    QStringList ports() const;
    bool open(const QString& portName, qint32 baudRate = 921600);
    void close();
    bool isOpen() const;
    void send(const OdriverProtocol::Frame& frame);

signals:
    void opened();
    void closed();
    void frameReceived(const OdriverProtocol::Frame& frame);
    void errorMessage(const QString& message);

private slots:
    void readAvailable();

private:
    QSerialPort port_;
    OdriverProtocol::Decoder decoder_;
    quint16 sequence_ = 0;
};
