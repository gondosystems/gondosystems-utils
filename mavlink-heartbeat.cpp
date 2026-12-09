// mavlink-heartbeat.cpp — minimal Qt MAVLink HEARTBEAT listener.
//
// Prints a line whenever a HEARTBEAT (msg id 0) arrives or any decoded
// field changes. Two transports, same framing:
//   udp:PORT       — bind and listen (radios, WiFi bridges, MAVProxy --out)
//   tcp:HOST:PORT  — dial out (ArduPilot SITL :5760, companion links)
//
// Build (macOS/Homebrew Qt):
//   c++ -std=c++17 -fPIC mavlink-heartbeat.cpp -o mavlink-heartbeat \
//       -I$(brew --prefix qt)/include -I$(brew --prefix qt)/include/QtCore \
//       -I$(brew --prefix qt)/include/QtNetwork \
//       -F$(brew --prefix qt)/lib -framework QtCore -framework QtNetwork
//
// Run:
//   ./sitl-up.sh                          # ArduPilot SITL in Docker
//   ./mavlink-heartbeat tcp:localhost:5760   # dial SITL directly
//   ./mavlink-heartbeat                   # or listen on UDP :14550
//   ./mavlink-heartbeat 14551             # or any UDP port

#include <QCoreApplication>
#include <QTcpSocket>
#include <QUdpSocket>
#include <QHostAddress>
#include <QByteArray>
#include <QTextStream>
#include <QDateTime>
#include <cstdint>

namespace {

// MAVLink 1 / 2 framing
constexpr quint8 kStxV1 = 0xFE;
constexpr quint8 kStxV2 = 0xFD;
constexpr quint8 kMsgHeartbeat = 0;
constexpr quint8 kHeartbeatCrcExtra = 50;
constexpr quint8 kV2SignatureFlag = 0x01;   // incompat_flags bit 0
constexpr int    kV2SignatureLen = 13;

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

QString mavType(quint8 t)
{
    switch (t) {
    case 0:  return "generic";
    case 1:  return "fixed-wing";
    case 2:  return "quadrotor";
    case 3:  return "coaxial";
    case 4:  return "helicopter";
    case 10: return "ground-rover";
    case 11: return "surface-vessel";
    case 12: return "submarine";
    default: return QString("type-%1").arg(t);
    }
}

QString mavAutopilot(quint8 a)
{
    switch (a) {
    case 0:  return "generic";
    case 3:  return "ardupilot";
    case 8:  return "px4";
    case 12: return "ppz";
    case 17: return "uasm";
    default: return QString("ap-%1").arg(a);
    }
}

QString mavState(quint8 s)
{
    switch (s) {
    case 0: return "UNINIT";
    case 1: return "BOOT";
    case 2: return "CALIBRATING";
    case 3: return "STANDBY";
    case 4: return "ACTIVE";
    case 5: return "CRITICAL";
    case 6: return "EMERGENCY";
    case 7: return "POWEROFF";
    default: return QString("state-%1").arg(s);
    }
}

// ArduPilot Copter custom_mode values (only meaningful when autopilot is
// ardupilotmega and type is a copter; other firmware encodes differently)
QString arduCopterMode(quint32 customMode)
{
    static const char *names[] = {
        "STABILIZE", "ACRO", "ALT_HOLD", "AUTO", "GUIDED", "LOITER",
        "RTL", "CIRCLE", "?", "LAND", "?", "DRIFT", "?", "SPORT",
        "FLIP", "AUTOTUNE", "POSHOLD", "BRAKE", "THROW", "AVOID_ADSB",
        "GUIDED_NOGPS", "SMART_RTL", "FLOWHOLD", "FOLLOW", "ZIGZAG",
        "SYSTEMID", "AUTOROTATE", "AUTO_RTL"
    };
    if (customMode < sizeof(names) / sizeof(names[0])
        && names[customMode][0] != '?')
        return names[customMode];
    return QString("mode-%1").arg(customMode);
}

} // namespace

class HeartbeatListener : public QObject
{
public:
    explicit HeartbeatListener(const QString &endpoint,
                               QObject *parent = nullptr)
        : QObject(parent)
    {
        if (endpoint.startsWith(QLatin1String("tcp:"))) {
            QString hp = endpoint.mid(4);
            int colon = hp.lastIndexOf(QLatin1Char(':'));
            QString host = (colon > 0) ? hp.left(colon) : hp;
            quint16 port = quint16((colon > 0 ? hp.mid(colon + 1) : hp)
                                       .toUShort());
            connect(&m_tcp, &QTcpSocket::readyRead,
                    this, &HeartbeatListener::onTcpReadyRead);
            connect(&m_tcp, &QTcpSocket::disconnected, this, [] {
                QTextStream(stdout) << "TCP link closed\n";
            });
            QTextStream(stdout) << "dialing TCP " << host << ':' << port
                                << " — waiting for HEARTBEATs…\n";
            m_tcp.connectToHost(host, port);
            return;
        }

        quint16 port = quint16(endpoint.startsWith(QLatin1String("udp:"))
                                   ? endpoint.mid(4).toUShort()
                                   : endpoint.toUShort());
        connect(&m_udp, &QUdpSocket::readyRead,
                this, &HeartbeatListener::onUdpReadyRead);
        if (!m_udp.bind(QHostAddress::AnyIPv4, port,
                        QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint)) {
            QTextStream(stderr) << "bind failed on UDP :" << port << "\n";
            QCoreApplication::exit(1);
            return;
        }
        QTextStream(stdout) << "listening on UDP :" << port
                            << " — waiting for HEARTBEATs…\n";
    }

private:
    void onUdpReadyRead()
    {
        while (m_udp.hasPendingDatagrams()) {
            QByteArray d;
            d.resize(int(m_udp.pendingDatagramSize()));
            m_udp.readDatagram(d.data(), d.size());
            m_buf.append(d);
        }
        drain();
    }

    void onTcpReadyRead()
    {
        m_buf.append(m_tcp.readAll());
        drain();
    }

    // Consume complete frames from m_buf; resync on stx if needed.
    void drain()
    {
        while (true) {
            if (m_buf.size() < 8)
                return;

            int stx = -1;
            quint8 ver = 0;
            for (int i = 0; i < m_buf.size(); ++i) {
                quint8 b = quint8(m_buf[i]);
                if (b == kStxV1 || b == kStxV2) { stx = i; ver = b; break; }
            }
            if (stx < 0) { m_buf.clear(); return; }
            if (stx > 0) m_buf.remove(0, stx);
            int headerLen = (ver == kStxV1) ? 6 : 10;
            if (m_buf.size() < headerLen + 2)
                return;

            const auto u = [&](int i) { return quint8(m_buf[i]); };
            int payloadLen, frameLen, msgId;
            if (ver == kStxV1) {
                payloadLen = u(1);
                msgId = u(5);
                frameLen = headerLen + payloadLen + 2;
            } else {
                payloadLen = u(1);
                bool signed_ = (u(2) & kV2SignatureFlag) != 0;
                msgId = u(7) | (u(8) << 8) | (u(9) << 16);
                frameLen = headerLen + payloadLen + 2 + (signed_ ? kV2SignatureLen : 0);
            }
            if (m_buf.size() < frameLen)
                return;                         // wait for rest

            QByteArray frame = m_buf.left(frameLen);
            m_buf.remove(0, frameLen);

            if (!crcOk(frame, ver, payloadLen))
                continue;                       // drop bad frame

            if (msgId == kMsgHeartbeat)
                decodeHeartbeat(frame, ver, payloadLen);
        }
    }

    bool crcOk(const QByteArray &f, quint8 ver, int payloadLen)
    {
        quint16 crc = 0xFFFF;
        int headerLen = (ver == kStxV1) ? 6 : 10;
        for (int i = 1; i < headerLen + payloadLen; ++i)
            crcAccumulate(quint8(f[i]), crc);
        crcAccumulate(kHeartbeatCrcExtra, crc);   // heartbeat extra
        quint16 wire = quint16(quint8(f[headerLen + payloadLen]))
                     | (quint16(quint8(f[headerLen + payloadLen + 1])) << 8);
        return crc == wire;
    }

    void decodeHeartbeat(const QByteArray &f, quint8 ver, int payloadLen)
    {
        int base = (ver == kStxV1) ? 6 : 10;
        if (payloadLen < 7)
            return;
        const auto u = [&](int i) { return quint8(f[base + i]); };

        quint32 customMode = quint32(u(0)) | (quint32(u(1)) << 8)
            | (quint32(u(2)) << 16) | (quint32(u(3)) << 24);
        quint8 type = u(4), autopilot = u(5), baseMode = u(6), state = u(7);
        quint8 sysId = quint8(f[ver == kStxV1 ? 3 : 5]);   // sysid lives in the header

        bool armed = (baseMode & 0x80) != 0;   // MAV_MODE_FLAG_SAFETY_ARMED
        QString mode = (autopilot == 3)
            ? arduCopterMode(customMode)
            : QString("custom-%1").arg(customMode);

        QString line = QString("[sys %1] %2/%3 %4 %5  %6")
            .arg(sysId)
            .arg(mavType(type), mavAutopilot(autopilot))
            .arg(armed ? "ARMED   " : "DISARMED", mode, mavState(state));

        if (line != m_lastLine) {
            m_lastLine = line;
            QTextStream(stdout) << QDateTime::currentDateTime().toString("HH:mm:ss")
                                << "  " << line << "\n";
        }
    }

    QUdpSocket m_udp;
    QTcpSocket m_tcp;
    QByteArray m_buf;
    QString m_lastLine;
};

int main(int argc, char *argv[])
{
    QCoreApplication app(argc, argv);
    QString endpoint = (argc > 1) ? QString::fromLocal8Bit(argv[1])
                                  : QStringLiteral("udp:14550");
    HeartbeatListener listener(endpoint, &app);
    return app.exec();
}
