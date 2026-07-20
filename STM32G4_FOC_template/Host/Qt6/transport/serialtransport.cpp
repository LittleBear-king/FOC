#include "serialtransport.hpp"
#include <QSerialPortInfo>

SerialTransport::SerialTransport(QObject* parent) : QObject(parent) {
    connect(&port_, &QSerialPort::readyRead, this, &SerialTransport::readAvailable);
    connect(&port_, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError error) {
        if (error != QSerialPort::NoError) emit errorMessage(port_.errorString());
    });
}

QStringList SerialTransport::ports() const {
    QStringList result;
    for (const auto& info : QSerialPortInfo::availablePorts()) result << info.portName();
    return result;
}

bool SerialTransport::open(const QString& portName, qint32 baudRate) {
    close();
    port_.setPortName(portName);
    port_.setBaudRate(baudRate);
    port_.setDataBits(QSerialPort::Data8);
    port_.setParity(QSerialPort::NoParity);
    port_.setStopBits(QSerialPort::OneStop);
    port_.setFlowControl(QSerialPort::NoFlowControl);
    if (!port_.open(QIODevice::ReadWrite)) {
        emit errorMessage(port_.errorString());
        return false;
    }
    emit opened();
    return true;
}

void SerialTransport::close() {
    if (port_.isOpen()) { port_.close(); emit closed(); }
}

bool SerialTransport::isOpen() const { return port_.isOpen(); }

void SerialTransport::send(const OdriverProtocol::Frame& source) {
    auto frame = source;
    frame.sequence = sequence_++;
    const auto bytes = OdriverProtocol::encode(frame);
    if (bytes.isEmpty()) { emit errorMessage(QStringLiteral("Invalid frame payload")); return; }
    if (port_.write(bytes) != bytes.size()) emit errorMessage(port_.errorString());
}

void SerialTransport::readAvailable() {
    decoder_.append(port_.readAll());
    for (const auto& frame : decoder_.takeFrames()) emit frameReceived(frame);
}
