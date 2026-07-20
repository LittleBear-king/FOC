#pragma once

#include <QByteArray>
#include <QList>
#include <QtGlobal>

namespace OdriverProtocol {

constexpr quint8 Version = 1;
constexpr quint16 Header = 0xA55A;
constexpr int MaxPayload = 1024;

enum class Command : quint8 {
    GetInfo = 0x01,
    GetStatus = 0x02,
    ReadParameter = 0x10,
    WriteParameter = 0x11,
    SaveParameters = 0x12,
    ClearErrors = 0x13,
    SubscribeWaveform = 0x20,
    Waveform = 0x21,
    Ack = 0x80,
    Error = 0x81
};

struct Frame {
    Command command = Command::Error;
    quint8 flags = 0;
    quint16 sequence = 0;
    QByteArray payload;
};

quint16 crc16(const QByteArray& data);
QByteArray encode(const Frame& frame);
bool decode(const QByteArray& bytes, Frame* frame);

class Decoder {
public:
    void append(const QByteArray& bytes);
    QList<Frame> takeFrames();

private:
    QByteArray buffer_;
    QList<Frame> frames_;
};

}
