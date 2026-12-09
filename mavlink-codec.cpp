// mavlink-codec.cpp — dependency-free MAVLink frame codec (Qt Core only).
//
// Encodes MAVLink 2 frames and decodes v1/v2 with X.25 CRC validation.
// Drop into any Qt project; no QObject, no event loop required.
//
// Build check (macOS/Homebrew Qt — include/ must precede include/QtCore):
//   c++ -std=c++17 -fPIC -fsyntax-only mavlink-codec.cpp \
//       -I$(brew --prefix qt)/include -I$(brew --prefix qt)/include/QtCore \
//       -F$(brew --prefix qt)/lib -framework QtCore
//
// Usage:
//   quint8 seq = 0;
//   QByteArray buf = mavEncode(76, commandLongPayload, seq); // -> wire bytes
//   QByteArray rx; rx += datagram;
//   for (const MavFrame &f : mavParse(rx)) { ... }           // rx is consumed

#include <QByteArray>
#include <QHash>
#include <QList>
#include <QtGlobal>

struct MavFrame
{
    quint8 version = 0;   // 1 or 2
    int msgId = 0;
    quint8 sysId = 0;
    quint8 compId = 0;
    quint8 seq = 0;
    QByteArray payload;
};

namespace {

constexpr quint8 kStxV1 = 0xFE;
constexpr quint8 kStxV2 = 0xFD;
constexpr quint8 kV2SignatureFlag = 0x01;
constexpr int    kV2SignatureLen = 13;
constexpr quint8 kGcsSysId = 255;
constexpr quint8 kGcsCompId = 190;   // MAV_COMP_ID_MISSIONPLANNER

// CRC extra bytes for common MAVLink messages. Unknown ids parse
// leniently (no CRC check) — extend as needed from the xml definitions.
const QHash<int, quint8> kCrcExtra = {
    {0,   50},   // HEARTBEAT
    {1,   124},  // SYS_STATUS
    {24,  24},   // GPS_RAW_INT
    {30,  39},   // ATTITUDE
    {33,  104},  // GLOBAL_POSITION_INT
    {40,  230},  // MISSION_REQUEST
    {42,  28},   // MISSION_CURRENT
    {44,  221},  // MISSION_COUNT
    {47,  153},  // MISSION_ACK
    {51,  196},  // MISSION_REQUEST_INT
    {66,  148},  // REQUEST_DATA_STREAM
    {73,  38},   // MISSION_ITEM_INT
    {74,  20},   // VFR_HUD
    {76,  152},  // COMMAND_LONG
    {77,  143},  // COMMAND_ACK
    {84,  143},  // SET_POSITION_TARGET_LOCAL_NED
    {86,  5},    // SET_POSITION_TARGET_GLOBAL_INT
    {242, 104},  // HOME_POSITION
    {245, 83},   // STATUSTEXT
};

// MAVLink X.25 CRC-16 (MCRF4XX), init 0xFFFF
void crcAccumulate(quint8 byte, quint16 &crc)
{
    quint8 tmp = byte ^ static_cast<quint8>(crc & 0xFF);
    tmp ^= static_cast<quint8>(tmp << 4);
    crc = static_cast<quint16>((crc >> 8)
        ^ (static_cast<quint16>(tmp) << 8)
        ^ (static_cast<quint16>(tmp) << 3)
        ^ (static_cast<quint16>(tmp) >> 4));
}

} // namespace

// Serialize one MAVLink v2 frame. Caller owns the sequence counter —
// MAVLink wants one monotonically increasing seq per channel.
QByteArray mavEncode(int msgId, const QByteArray &payload, quint8 &seq,
                     quint8 sysId = kGcsSysId, quint8 compId = kGcsCompId)
{
    QByteArray frame;
    frame.reserve(10 + payload.size() + 2);
    frame.append(char(kStxV2));
    frame.append(char(payload.size()));
    frame.append(char(0x00));              // incompat flags
    frame.append(char(0x00));              // compat flags
    frame.append(char(seq++));
    frame.append(char(sysId));
    frame.append(char(compId));
    frame.append(char(msgId & 0xFF));
    frame.append(char((msgId >> 8) & 0xFF));
    frame.append(char((msgId >> 16) & 0xFF));
    frame.append(payload);

    quint16 crc = 0xFFFF;
    for (int i = 1; i < frame.size(); ++i)
        crcAccumulate(quint8(frame[i]), crc);
    crcAccumulate(kCrcExtra.value(msgId, 0), crc);
    frame.append(char(crc & 0xFF));
    frame.append(char(crc >> 8));
    return frame;
}

// Drain complete, CRC-valid frames from buffer (consumed in place).
// Resyncs on stx markers; tolerates garbage between frames.
QList<MavFrame> mavParse(QByteArray &buffer)
{
    QList<MavFrame> out;
    const auto u = [&](int i) { return quint8(buffer[i]); };

    while (buffer.size() >= 8) {
        int stx = -1;
        quint8 ver = 0;
        for (int i = 0; i < buffer.size(); ++i) {
            quint8 b = u(i);
            if (b == kStxV1 || b == kStxV2) { stx = i; ver = b; break; }
        }
        if (stx < 0) { buffer.clear(); break; }
        if (stx > 0) buffer.remove(0, stx);

        int headerLen = (ver == kStxV1) ? 6 : 10;
        if (buffer.size() < headerLen + 2)
            break;

        int payloadLen = u(1), frameLen, msgId;
        quint8 sysId = u(3), compId = u(4), seq = u(2);
        if (ver == kStxV1) {
            msgId = u(5);
            frameLen = headerLen + payloadLen + 2;
        } else {
            bool signed_ = (u(2) & kV2SignatureFlag) != 0;
            seq = u(4); sysId = u(5); compId = u(6);
            msgId = u(7) | (u(8) << 8) | (u(9) << 16);
            frameLen = headerLen + payloadLen + 2 + (signed_ ? kV2SignatureLen : 0);
        }
        if (buffer.size() < frameLen)
            break;

        QByteArray frame = buffer.left(frameLen);
        buffer.remove(0, frameLen);

        auto it = kCrcExtra.constFind(msgId);
        if (it != kCrcExtra.constEnd()) {
            quint16 crc = 0xFFFF;
            for (int i = 1; i < headerLen + payloadLen; ++i)
                crcAccumulate(quint8(frame[i]), crc);
            crcAccumulate(*it, crc);
            quint16 wire = quint16(quint8(frame[headerLen + payloadLen]))
                | (quint16(quint8(frame[headerLen + payloadLen + 1])) << 8);
            if (crc != wire)
                continue;
        }

        out.append({ver, msgId, sysId, compId, seq,
                    frame.mid(headerLen, payloadLen)});
    }
    return out;
}
