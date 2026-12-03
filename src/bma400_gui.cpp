#include <yarp/os/Bottle.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/ContactStyle.h>
#include <yarp/os/Network.h>

#include <QApplication>
#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QFileInfo>
#include <QFontMetrics>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QProcess>
#include <QProcessEnvironment>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr auto historyDuration = 10s;
constexpr auto signalTimeout = 1s;
constexpr auto plotGap = 250ms;

enum class Link { Checking, Unavailable, Connecting, Connected };

template <std::size_t N>
struct Sample {
    std::array<double, N> values{};
    Clock::time_point received;
};

template <std::size_t N>
using History = std::deque<Sample<N>>;

template <std::size_t N>
class ImuStream {
public:
    bool start(const std::string& source, std::size_t packetSize, std::size_t firstField) {
        if (!input_.open("...")) return false;
        const auto destination = input_.getName();
        running_ = true;
        worker_ = std::thread([this, source, destination, packetSize, firstField] {
            yarp::os::ContactStyle connection;
            connection.carrier = "tcp";
            connection.quiet = true;
            connection.timeout = 0.5;
            auto nextConnect = Clock::now();
            while (running_) {
                if (const auto* packet = input_.read(false)) {
                    if (packet->size() == packetSize) accept(*packet, firstField);
                }
                if (input_.getInputCount() > 0) {
                    link_ = Link::Connected;
                } else if (Clock::now() >= nextConnect) {
                    if (yarp::os::Network::exists(source, connection)) {
                        link_ = Link::Connecting;
                        if (yarp::os::Network::connect(source, destination, connection)) {
                            link_ = Link::Connected;
                        }
                    } else {
                        link_ = Link::Unavailable;
                    }
                    nextConnect = Clock::now() + 1s;
                }
                std::this_thread::sleep_for(10ms);
            }
        });
        return true;
    }

    ~ImuStream() {
        running_ = false;
        if (worker_.joinable()) worker_.join();
    }

    Link link() const { return link_.load(); }

    History<N> history() {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto cutoff = Clock::now() - historyDuration;
        while (!samples_.empty() && samples_.front().received < cutoff) samples_.pop_front();
        return samples_;
    }

private:
    void accept(const yarp::os::Bottle& packet, std::size_t firstField) {
        Sample<N> sample;
        for (std::size_t i = 0; i < N; ++i) {
            const auto& field = packet.get(firstField + i);
            if (!field.isFloat64() && !field.isFloat32() && !field.isInt32() && !field.isInt64()) return;
            const auto value = field.asFloat64();
            if (!std::isfinite(value)) return;
            sample.values[i] = value;
        }
        sample.received = Clock::now();
        const std::lock_guard<std::mutex> lock(mutex_);
        while (!samples_.empty() && samples_.front().received < sample.received - historyDuration) {
            samples_.pop_front();
        }
        samples_.push_back(sample);
    }

    yarp::os::BufferedPort<yarp::os::Bottle> input_;
    std::atomic<bool> running_{false};
    std::atomic<Link> link_{Link::Checking};
    std::thread worker_;
    std::mutex mutex_;
    History<N> samples_;
};

class AccelerationPlot : public QWidget {
public:
    AccelerationPlot() { setMinimumSize(480, 260); }

    void setSamples(const History<3>& raw, const History<1>& filtered) {
        raw_ = raw;
        filtered_ = filtered;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        const auto now = Clock::now();
        const QRectF plot(57, 48, width() - 75, height() - 87);
        const double peak = std::max({10.0, peakValue(raw_), peakValue(filtered_)});
        const double limit = std::ceil((peak / 5.0) * 1.05) * 5.0;
        const std::array<QColor, 4> colors{QColor("#245fb6"), QColor("#007d59"),
                                          QColor("#bb3f4b"), QColor("#763aa8")};
        const std::array<QString, 4> names{QStringLiteral("Raw X"), QStringLiteral("Raw Y"),
            QStringLiteral("Raw Z"), QStringLiteral("Filtered vertical")};

        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), QColor("#f8fafc"));
        painter.fillRect(plot, Qt::white);
        painter.setPen(QColor("#263449"));
        painter.drawText(QRectF(8, 24, 46, 20), Qt::AlignRight | Qt::AlignVCenter,
                         QStringLiteral("m/s²"));
        double legendX = plot.left();
        for (std::size_t i = 0; i < names.size(); ++i) {
            painter.setPen(QPen(colors[i], 2, i == 3 ? Qt::DashLine : Qt::SolidLine));
            painter.drawLine(QPointF(legendX, 20), QPointF(legendX + 18, 20));
            const int labelWidth = painter.fontMetrics().horizontalAdvance(names[i]);
            painter.setPen(QColor("#263449"));
            painter.drawText(QRectF(legendX + 24, 8, labelWidth + 4, 24),
                             Qt::AlignLeft | Qt::AlignVCenter, names[i]);
            legendX += 38 + labelWidth;
        }

        for (int tick = 0; tick <= 4; ++tick) {
            const double y = plot.top() + plot.height() * tick / 4.0;
            painter.setPen(QColor(tick == 2 ? "#9aa7b8" : "#e2e8f0"));
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
            painter.setPen(QColor("#526178"));
            painter.drawText(QRectF(0, y - 10, plot.left() - 8, 20),
                             Qt::AlignRight | Qt::AlignVCenter,
                             QString::number(limit * (1.0 - tick / 2.0)));
        }
        for (int tick = 0; tick <= 5; ++tick) {
            const double x = plot.left() + plot.width() * tick / 5.0;
            painter.setPen(QColor("#e2e8f0"));
            painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
            painter.setPen(QColor("#526178"));
            painter.drawText(QRectF(x - 18, plot.bottom() + 5, 36, 22), Qt::AlignCenter,
                             tick == 5 ? QStringLiteral("Now") : QString::number(2 * tick - 10) + " s");
        }

        painter.setClipRect(plot.adjusted(-1, -1, 1, 1));
        for (std::size_t axis = 0; axis < 3; ++axis) {
            painter.setPen(QPen(colors[axis], 1.7));
            drawTrace(painter, plot, now, limit, raw_, axis);
        }
        painter.setPen(QPen(colors[3], 1.7, Qt::DashLine));
        drawTrace(painter, plot, now, limit, filtered_, 0);
    }

private:
    template <std::size_t N>
    static double peakValue(const History<N>& history) {
        double peak = 0.0;
        for (const auto& sample : history) {
            for (double value : sample.values) peak = std::max(peak, std::abs(value));
        }
        return peak;
    }

    template <std::size_t N>
    static void drawTrace(QPainter& painter, const QRectF& plot, Clock::time_point now,
                          double limit, const History<N>& history, std::size_t axis) {
        QPainterPath line;
        auto previous = Clock::time_point{};
        for (const auto& sample : history) {
            const double fraction = std::chrono::duration<double>(now - sample.received) / historyDuration;
            const QPointF point(plot.right() - fraction * plot.width(),
                                plot.center().y() - (sample.values[axis] / limit) * plot.height() / 2.0);
            if (previous == Clock::time_point{} || sample.received - previous > plotGap) {
                line.moveTo(point);
                painter.drawPoint(point);
            } else {
                line.lineTo(point);
            }
            previous = sample.received;
        }
        painter.drawPath(line);
    }

    History<3> raw_;
    History<1> filtered_;
};

template <std::size_t N>
bool live(const History<N>& history) {
    return !history.empty() && Clock::now() - history.back().received < signalTimeout;
}
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Live BMA400 accelerometer monitor"));
    parser.addHelpOption();
    const QCommandLineOption rawOption(QStringLiteral("port"), QStringLiteral("Raw YARP output port."),
        QStringLiteral("name"), QStringLiteral("/primi-ball-balance/imu/bma400:o"));
    const QCommandLineOption filteredOption(QStringLiteral("filtered-port"),
        QStringLiteral("Filtered YARP output port. Defaults to the raw port with /filtered:o."),
        QStringLiteral("name"));
    const QCommandLineOption connectOnly(QStringLiteral("connect-only"),
        QStringLiteral("Use an existing or remote reader without launching one."));
    parser.addOption(rawOption);
    parser.addOption(filteredOption);
    parser.addOption(connectOnly);
    parser.process(app);

    const auto rawPort = parser.value(rawOption);
    auto filteredPort = parser.value(filteredOption);
    if (!parser.isSet(filteredOption)) {
        filteredPort = rawPort;
        if (filteredPort.endsWith(QStringLiteral(":o"))) filteredPort.chop(2);
        filteredPort += QStringLiteral("/filtered:o");
    }
    if (!rawPort.startsWith('/') || !filteredPort.startsWith('/') || rawPort == filteredPort
        || !parser.positionalArguments().isEmpty()) {
        parser.showHelp(2);
    }

    yarp::os::Network network;
    if (!network.checkNetwork(2.0)) {
        QMessageBox::critical(nullptr, QStringLiteral("BMA400 monitor"),
                              QStringLiteral("Could not reach the YARP name server."));
        return 1;
    }

    ImuStream<3> raw;
    ImuStream<1> filtered;
    // Raw: Feather time, XYZ, PC time. Filtered: Feather time, gravity XYZ,
    // vertical specific force, vertical linear acceleration, PC time.
    if (!raw.start(rawPort.toStdString(), 5, 1) || !filtered.start(filteredPort.toStdString(), 7, 5)) {
        QMessageBox::critical(nullptr, QStringLiteral("BMA400 monitor"),
                              QStringLiteral("Could not open the YARP monitor ports."));
        return 1;
    }

    QWidget window;
    window.setWindowTitle(QStringLiteral("BMA400 monitor"));
    window.resize(720, 420);
    auto* layout = new QVBoxLayout(&window);
    auto* graph = new AccelerationPlot;
    auto* status = new QLabel(QStringLiteral("Looking for BMA400 publisher…"));
    status->setTextFormat(Qt::PlainText);
    status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    status->setWordWrap(true);
    status->setToolTip(rawPort + '\n' + filteredPort);
    layout->addWidget(graph, 1);
    layout->addWidget(status);

    // The launcher loads the same Feather device settings used during recording.
    QProcess reader;
    auto environment = QProcessEnvironment::systemEnvironment();
    const auto siblingReader = QCoreApplication::applicationDirPath() + QStringLiteral("/bma400_reader");
    if (!environment.contains(QStringLiteral("BMA400_EXECUTABLE")) && QFileInfo(siblingReader).isExecutable()) {
        environment.insert(QStringLiteral("BMA400_EXECUTABLE"), siblingReader);
    }
    reader.setProcessEnvironment(environment);
    reader.setStandardOutputFile(QProcess::nullDevice());
    QString lastReaderError;
    bool readerAttempted = false;
    QObject::connect(&reader, &QProcess::readyReadStandardError, &window, [&] {
        const auto output = QString::fromLocal8Bit(reader.readAllStandardError()).trimmed();
        if (!output.isEmpty()) lastReaderError = output.right(800);
    });
    QObject::connect(&reader, &QProcess::errorOccurred, &window, [&](QProcess::ProcessError) {
        lastReaderError = reader.errorString();
    });

    QTimer refresh;
    QObject::connect(&refresh, &QTimer::timeout, &window, [&] {
        const auto rawSamples = raw.history();
        const auto filteredSamples = filtered.history();
        graph->setSamples(rawSamples, filteredSamples);

        if (live(rawSamples)) {
            status->setText(live(filteredSamples) ? QStringLiteral("Raw and filtered streams live")
                                                  : QStringLiteral("Raw stream live · waiting for filtered data"));
        } else if (readerAttempted && reader.state() == QProcess::NotRunning) {
            status->setText(lastReaderError.isEmpty() ? QStringLiteral("The local BMA400 reader stopped.")
                                                     : lastReaderError);
        } else if (raw.link() == Link::Unavailable && !readerAttempted && !parser.isSet(connectOnly)) {
            readerAttempted = true;
            status->setText(QStringLiteral("Starting local BMA400 reader…"));
            reader.start(QStringLiteral("bash"),
                {QStringLiteral(BMA400_LAUNCHER), QStringLiteral("--yarp-port"), rawPort,
                 QStringLiteral("--filtered-yarp-port"), filteredPort,
                 QStringLiteral("--csv"), QString()});
        } else if (readerAttempted && raw.link() == Link::Unavailable) {
            status->setText(QStringLiteral("Waiting for the local BMA400 reader…"));
        } else if (raw.link() == Link::Connected) {
            status->setText(QStringLiteral("Connected · waiting for BMA400 samples"));
        } else {
            status->setText(QStringLiteral("Waiting for %1").arg(rawPort));
        }
    });
    refresh.start(50);
    window.show();
    const int result = app.exec();
    if (reader.state() != QProcess::NotRunning) {
        reader.terminate();
        if (!reader.waitForFinished(1500)) {
            reader.kill();
            reader.waitForFinished(1000);
        }
    }
    return result;
}
