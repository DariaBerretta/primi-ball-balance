#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s [--bma400] [--bma400-filtered] [--no-plot] [TOUCH_LAUNCHER]\n' "${0##*/}"
    printf '       %s --build-plot\n' "${0##*/}"
    printf '  --bma400-filtered  Record raw BMA400 data and an additional vertical-acceleration log.\n'
    printf '  --no-plot          Run without the live BMA400 plot.\n'
    printf '  --build-plot       Build the embedded monitor using CMake, Qt Widgets and YARP.\n'
}

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

plot_build_dir="$PROJECT_DIR/build/record-touch-plot"

if [[ "$#" == 1 && "$1" == --build-plot ]]; then
    command -v cmake >/dev/null || {
        printf 'Building the BMA400 plot requires CMake 3.19+, a C++17 compiler, Qt Widgets and YARP development files.\n' >&2
        exit 1
    }
    plot_source_dir="$plot_build_dir/source"
    mkdir -p "$plot_source_dir"
    # The monitor sources are embedded so this recorder can be distributed as one file.
    cat > "$plot_source_dir/CMakeLists.txt" <<'BMA400_CMAKE'
cmake_minimum_required(VERSION 3.19)
project(bma400_monitor LANGUAGES CXX)

find_package(YARP REQUIRED COMPONENTS os)
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)
find_package(Threads REQUIRED)

add_executable(bma400_monitor main.cpp)
target_compile_features(bma400_monitor PRIVATE cxx_std_17)
target_link_libraries(bma400_monitor PRIVATE
    YARP::YARP_os YARP::YARP_init Qt${QT_VERSION_MAJOR}::Widgets Threads::Threads
)
BMA400_CMAKE
    cat > "$plot_source_dir/main.cpp" <<'BMA400_CPP'
#include <yarp/os/Bottle.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/ContactStyle.h>
#include <yarp/os/Network.h>

#include <QApplication>
#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QFontMetrics>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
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
                    link_ = Link::Checking;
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
    explicit AccelerationPlot(bool rawOnly) : rawOnly_(rawOnly) { setMinimumSize(480, 260); }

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
        for (std::size_t i = 0; i < (rawOnly_ ? 3 : names.size()); ++i) {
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
        if (!rawOnly_) {
            painter.setPen(QPen(colors[3], 1.7, Qt::DashLine));
            drawTrace(painter, plot, now, limit, filtered_, 0);
        }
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

    const bool rawOnly_;
    History<3> raw_;
    History<1> filtered_;
};

template <std::size_t N>
bool live(const History<N>& history) {
    return !history.empty() && Clock::now() - history.back().received < signalTimeout;
}

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("Live BMA400 acceleration monitor"));
    parser.addHelpOption();
    const QCommandLineOption rawOption(QStringLiteral("port"), QStringLiteral("Raw YARP output port."),
                                       QStringLiteral("name"),
                                       QStringLiteral("/primi-ball-balance/imu/bma400:o"));
    const QCommandLineOption filteredOption(QStringLiteral("filtered-port"),
        QStringLiteral("Filtered YARP output port. Defaults to the raw port with /filtered:o."),
        QStringLiteral("name"));
    const QCommandLineOption rawOnlyOption(QStringLiteral("raw-only"),
                                           QStringLiteral("Display only raw BMA400 acceleration."));
    parser.addOption(rawOption);
    parser.addOption(filteredOption);
    parser.addOption(rawOnlyOption);
    parser.process(app);

    const auto rawPort = parser.value(rawOption);
    const bool rawOnly = parser.isSet(rawOnlyOption);
    auto filteredPort = parser.value(filteredOption);
    if (!rawOnly && !parser.isSet(filteredOption)) {
        filteredPort = rawPort;
        if (filteredPort.endsWith(QStringLiteral(":o"))) filteredPort.chop(2);
        filteredPort += QStringLiteral("/filtered:o");
    }
    if (!rawPort.startsWith('/') || !parser.positionalArguments().isEmpty() ||
        (!rawOnly && (!filteredPort.startsWith('/') || rawPort == filteredPort))) {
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
    if (!raw.start(rawPort.toStdString(), 5, 1) ||
        (!rawOnly && !filtered.start(filteredPort.toStdString(), 7, 5))) {
        QMessageBox::critical(nullptr, QStringLiteral("BMA400 monitor"),
                              QStringLiteral("Could not open the YARP monitor ports."));
        return 1;
    }

    QWidget window;
    window.setWindowTitle(QStringLiteral("BMA400 monitor"));
    window.resize(720, 420);
    auto* layout = new QVBoxLayout(&window);
    auto* graph = new AccelerationPlot(rawOnly);
    auto* status = new QLabel(QStringLiteral("Looking for BMA400 publisher…"));
    status->setTextFormat(Qt::PlainText);
    status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    status->setWordWrap(true);
    status->setToolTip(rawOnly ? rawPort : rawPort + '\n' + filteredPort);
    layout->addWidget(graph, 1);
    layout->addWidget(status);

    QTimer refresh;
    QObject::connect(&refresh, &QTimer::timeout, &window, [&] {
        const auto rawSamples = raw.history();
        const auto filteredSamples = filtered.history();
        graph->setSamples(rawSamples, filteredSamples);

        if (live(rawSamples)) {
            if (rawOnly) {
                status->setText(QStringLiteral("Raw stream live"));
            } else {
                status->setText(live(filteredSamples) ? QStringLiteral("Raw and filtered streams live")
                    : QStringLiteral("Raw stream live · waiting for filtered data"));
            }
        } else if (live(filteredSamples)) {
            status->setText(QStringLiteral("Filtered stream live · waiting for raw data"));
        } else if (raw.link() == Link::Connected) {
            status->setText(QStringLiteral("Connected · waiting for BMA400 samples"));
        } else {
            status->setText(QStringLiteral("Waiting for %1").arg(rawPort));
        }
    });
    refresh.start(50);

    window.show();
    return app.exec();
}
BMA400_CPP
    cmake -S "$plot_source_dir" -B "$plot_build_dir"
    cmake --build "$plot_build_dir"
    printf 'BMA400 plot built at %s\n' "$plot_build_dir/bma400_monitor"
    exit 0
fi

with_bma400=false
with_bma400_filtered=false
show_plot=true
while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --bma400) with_bma400=true ;;
        --bma400-filtered) with_bma400=true; with_bma400_filtered=true ;;
        --no-plot) show_plot=false ;;
        --) shift; break ;;
        -*) usage >&2; exit 2 ;;
        *) break ;;
    esac
    shift
done
if (( $# > 1 )); then
    usage >&2
    exit 2
fi

touch_launcher="${1:-$PROJECT_DIR/run_touch.sh}"
touch_source="${RIGHT_COMPENSATED_SOURCE:-/icub/skin/right_hand_comp}"
spike_source="${RIGHT_SPIKE_OUTPUT:-/primi-ball-balance/skin/right_hand/spikes:o}"
sources=("$touch_source" "$spike_source")
stream_names=(touch touch_spikes)
if "$with_bma400"; then
    if [[ -z "${BMA400_YARP_PORT:-}" ]]; then
        BMA400_YARP_PORT="$(
            source "$PROJECT_DIR/config/bma400.env"
            printf '%s' "$BMA400_YARP_PORT"
        )"
    fi
    sources+=("$BMA400_YARP_PORT")
    stream_names+=(bma400)
fi
if "$with_bma400_filtered"; then
    filtered_port="${BMA400_YARP_PORT%:o}/filtered:o"
    sources+=("$filtered_port")
    stream_names+=(bma400_filtered)
fi

for command in yarp yarpdatadumper timeout; do
    command -v "$command" >/dev/null || { echo "Missing command: $command" >&2; exit 1; }
done

launcher_pids=()
dumper_pids=()
dumper_ports=()
connected=0
plot_pid=
plot="${BMA400_PLOT_EXECUTABLE:-$plot_build_dir/bma400_monitor}"
if [[ "$plot" != /* ]]; then
    plot="$PWD/$plot"
fi

port_exists() {
    timeout 2 yarp exists "$1" >/dev/null 2>&1
}

wait_for_port() {
    local port="$1" pid="$2"
    local deadline=$((SECONDS + $3))
    while (( SECONDS < deadline )) && kill -0 "$pid" 2>/dev/null; do
        if port_exists "$port"; then
            return 0
        fi
        sleep 0.2
    done
    printf 'Failed to open %s (process %s). Check its output above.\n' "$port" "$pid" >&2
    return 1
}

stop_dumpers() {
    local ok=0 i pid attempt
    for ((i = 0; i < connected; ++i)); do
        timeout 3 yarp disconnect "${sources[i]}" "${dumper_ports[i]}" >/dev/null 2>&1 || ok=1
    done
    connected=0

    for i in "${!dumper_pids[@]}"; do
        pid="${dumper_pids[i]}"
        if ! kill -0 "$pid" 2>/dev/null ||
           ! printf 'quit\n' | timeout 3 yarp rpc "${dumper_ports[i]}/rpc" >/dev/null 2>&1; then
            printf 'Could not stop the %s dumper cleanly.\n' "${stream_names[i]}" >&2
            kill -TERM "$pid" 2>/dev/null || true
            ok=1
        fi
    done
    for i in "${!dumper_pids[@]}"; do
        pid="${dumper_pids[i]}"
        for ((attempt = 0; attempt < 50; ++attempt)); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$pid" 2>/dev/null; then
            printf '%s dumper did not exit; its log may be incomplete.\n' "${stream_names[i]}" >&2
            kill -KILL "$pid" 2>/dev/null || true
            ok=1
        fi
        wait "$pid" || ok=1
    done
    dumper_pids=()
    return "$ok"
}

start_plot() {
    local args=(--port "$BMA400_YARP_PORT")

    if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
        printf 'No graphical display available for the BMA400 plot. Recording continues.\n' >&2
        return 0
    fi
    if [[ ! -x "$plot" ]]; then
        printf 'BMA400 plot executable unavailable at %s. Recording continues.\n' "$plot" >&2
        printf 'To build the embedded plot, run %s --build-plot from your project.\n' "${0##*/}" >&2
        return 0
    fi
    if "$with_bma400_filtered"; then
        args+=(--filtered-port "$filtered_port")
    else
        args+=(--raw-only)
    fi
    "$plot" "${args[@]}" </dev/null &
    plot_pid=$!
}

cleanup() {
    stop_dumpers || true
    if [[ -n "$plot_pid" ]]; then
        kill -TERM "$plot_pid" 2>/dev/null || true
        wait "$plot_pid" 2>/dev/null || true
    fi
    if (( ${#launcher_pids[@]} )); then
        kill -TERM "${launcher_pids[@]}" 2>/dev/null || true
        wait "${launcher_pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if ! port_exists "$touch_source" || ! port_exists "$spike_source"; then
    bash "$touch_launcher" &
    touch_pid=$!
    launcher_pids+=("$touch_pid")
    wait_for_port "$touch_source" "$touch_pid" 75
    wait_for_port "$spike_source" "$touch_pid" 15 || {
        printf 'The touch reader must publish spikes on %s. Check the reader build and RIGHT_SPIKE_OUTPUT.\n' "$spike_source" >&2
        exit 1
    }
fi

if "$with_bma400"; then
    if port_exists "$BMA400_YARP_PORT"; then
        if "$with_bma400_filtered" && ! port_exists "$filtered_port"; then
            printf 'The running BMA400 reader has no filtered port at %s.\n' "$filtered_port" >&2
            printf 'Stop that reader and rerun, or restart it with --filtered-yarp-port %s.\n' \
                "$filtered_port" >&2
            exit 1
        fi
    else
        reader_args=(--yarp-port "$BMA400_YARP_PORT")
        if "$with_bma400_filtered"; then
            reader_args+=(--filtered-yarp-port "$filtered_port")
        fi
        bash "$PROJECT_DIR/run_bma400.sh" "${reader_args[@]}" &
        bma400_pid=$!
        launcher_pids+=("$bma400_pid")
        wait_for_port "$BMA400_YARP_PORT" "$bma400_pid" 20
        if "$with_bma400_filtered"; then
            wait_for_port "$filtered_port" "$bma400_pid" 20
        fi
    fi
fi

while read -r -p "Type yes to start recording: " answer; do
    [[ "$answer" == yes ]] && break
done
[[ "${answer:-}" == yes ]] || exit 0

output_root="$PROJECT_DIR/data"
mkdir -p "$output_root"
session="$(mktemp -d "$output_root/touch_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
cd "$session"
echo "Session directory: $session"

# Each dumper uses the recording PC's system clock for reception timestamps.
# Sharing a clock does not make the hardware samples synchronous.
for i in "${!sources[@]}"; do
    port="/primi-ball-balance/record/${HOSTNAME:-localhost}/${session##*/}/${stream_names[i]}"
    dumper_ports+=("$port")
    env -u YARP_CLOCK yarpdatadumper --name "$port" --type bottle \
        --dir "${stream_names[i]}" --txTime --rxTime &
    dumper_pids+=("$!")
done

for i in "${!sources[@]}"; do
    wait_for_port "${dumper_ports[i]}" "${dumper_pids[i]}" 10
    wait_for_port "${dumper_ports[i]}/rpc" "${dumper_pids[i]}" 10
done
for i in "${!sources[@]}"; do
    if ! timeout 5 yarp connect "${sources[i]}" "${dumper_ports[i]}" tcp; then
        printf 'Could not connect %s. Recording incomplete. Check %s\n' "${sources[i]}" "$session" >&2
        exit 1
    fi
    connected=$((connected + 1))
done

echo "Recording ${stream_names[*]}."
if "$with_bma400" && "$show_plot"; then
    start_plot
fi
while read -r -p "Type stop to finish: " answer; do
    [[ "$answer" == stop ]] && break
done

result=0
stop_dumpers || result=1
for stream in "${stream_names[@]}"; do
    if [[ "$stream" == touch_spikes && -f "$stream/data.log" && ! -s "$stream/data.log" ]]; then
        echo "No spike batches received during this recording."
    elif [[ ! -s "$stream/data.log" ]]; then
        printf 'No samples saved for %s.\n' "$stream" >&2
        result=1
    fi
done
if (( result )); then
    printf 'Recording incomplete. Check %s\n' "$session" >&2
else
    printf 'Recording saved in %s\n' "$session"
fi
exit "$result"
