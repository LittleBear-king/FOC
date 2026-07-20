#include "serialprotocol.hpp"

namespace OdriverProtocol {

static void put16(QByteArray& out, quint16 value) {
    out.append(char(value & 0xff));
    out.append(char((value >> 8) & 0xff));
}

static quint16 get16(const char* p) {
    return quint16(quint8(p[0])) | (quint16(quint8(p[1])) << 8);
}

quint16 crc16(const QByteArray& data) {
    quint16 crc = 0xffff;
    for (const auto byte : data) {
        crc ^= quint8(byte);
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1) ? quint16((crc >> 1) ^ 0xA001) : quint16(crc >> 1);
    }
    return crc;
}

QByteArray encode(const Frame& frame) {
    if (frame.payload.size() > MaxPayload)
        return {};
    QByteArray body;
    body.append(char(Version));
    body.append(char(frame.command));
    body.append(char(frame.flags));
    put16(body, frame.sequence);
    put16(body, quint16(frame.payload.size()));
    body.append(frame.payload);
    QByteArray result;
    put16(result, Header);
    result.append(body);
    put16(result, crc16(body));
    return result;
}

bool decode(const QByteArray& bytes, Frame* frame) {
    if (!frame || bytes.size() < 11 || get16(bytes.constData()) != Header)
        return false;
    const quint16 length = get16(bytes.constData() + 7);
    if (length > MaxPayload || bytes.size() != 11 + length)
        return false;
    const QByteArray body = bytes.mid(2, 7 + length);
    if (crc16(body) != get16(bytes.constData() + 9 + length))
        return false;
    frame->command = Command(quint8(bytes[3]));
    frame->flags = quint8(bytes[4]);
    frame->sequence = get16(bytes.constData() + 5);
    frame->payload = bytes.mid(9, length);
    return quint8(bytes[2]) == Version;
}

void Decoder::append(const QByteArray& bytes) {
    buffer_.append(bytes);
    while (buffer_.size() >= 2) {
        int start = -1;
        for (int i = 0; i + 1 < buffer_.size(); ++i) {
            if (get16(buffer_.constData() + i) == Header) { start = i; break; }
        }
        if (start < 0) { buffer_.clear(); return; }
        if (start > 0) buffer_.remove(0, start);
        if (buffer_.size() < 9) return;
        const quint16 length = get16(buffer_.constData() + 7);
        if (length > MaxPayload) { buffer_.remove(0, 2); continue; }
        const int total = 11 + length;
        if (buffer_.size() < total) return;
        Frame frame;
        const QByteArray candidate = buffer_.left(total);
        if (decode(candidate, &frame)) frames_.append(frame);
        buffer_.remove(0, total);
    }
}

QList<Frame> Decoder::takeFrames() {
    const QList<Frame> result = frames_;
    frames_.clear();
    return result;
}

}
