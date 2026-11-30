// PRIMI: online MoveEnet positions + event-based optical flow and Kalman fusion.
// The camera reader and robot controller run independently of this module.
#include <event-driven/core.h>
#include <event-driven/algs.h>
#include <event-driven/vis/filters.h>
#include <hpe-core/utility.h>
#include <hpe-core/representations.h>
#include <hpe-core/motion.h>
#include <hpe-core/fusion.h>
#include <yarp/os/Bottle.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/Network.h>
#include <yarp/os/ResourceFinder.h>
#include <yarp/os/Stamp.h>
#include <yarp/sig/Image.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using Mono = yarp::sig::ImageOf<yarp::sig::PixelMono>;
using Rgb = yarp::sig::ImageOf<yarp::sig::PixelRgb>;
using BottlePort = yarp::os::BufferedPort<yarp::os::Bottle>;

std::atomic<bool> stopping{false};
void onSignal(int) { stopping.store(true); }

constexpr std::array<int, 7> joints{{hpecore::head, hpecore::shoulderR,
    hpecore::shoulderL, hpecore::elbowR, hpecore::elbowL,
    hpecore::handR, hpecore::handL}};

bool upper(int id) {
    for (int j : joints) if (j == id) return true;
    return false;
}

struct Config {
    std::string camera = "left";
    int width = 640, height = 480, roi = 20, noiseRadius = 1;
    double fNet = 20, fFlow = 200, fVis = 30, threshold = 0.2;
    double timeout = 1, pu = 0.77, muD = 0.06, muV = 0.97;
    double refractoryMs = 1, spatialMs = 5;
    bool useLC = true, noise = true, showNet = true, showOFK = true;

    explicit Config(yarp::os::ResourceFinder &rf) {
        using yarp::os::Value;
        camera = rf.check("camera", Value("left")).asString();
        width = rf.check("width", Value(640)).asInt32();
        height = rf.check("height", Value(480)).asInt32();
        roi = rf.check("roi", Value(20)).asInt32();
        fNet = rf.check("f_net", Value(20.0)).asFloat64();
        fFlow = rf.check("f_flow", Value(200.0)).asFloat64();
        fVis = rf.check("f_vis", Value(30.0)).asFloat64();
        threshold = rf.check("confidence_th", Value(0.2)).asFloat64();
        timeout = rf.check("track_timeout", Value(1.0)).asFloat64();
        pu = rf.check("pu", Value(0.77)).asFloat64();
        muD = rf.check("muD", Value(0.06)).asFloat64();
        muV = rf.check("muV", Value(0.97)).asFloat64();
        useLC = rf.check("use_lc", Value(true)).asBool();
        noise = rf.check("noise_filter", Value(true)).asBool();
        refractoryMs = rf.check("noise_refractory_ms", Value(1.0)).asFloat64();
        spatialMs = rf.check("noise_spatial_ms", Value(5.0)).asFloat64();
        noiseRadius = rf.check("noise_radius", Value(1)).asInt32();
        showNet = rf.check("show_movenet", Value(true)).asBool();
        showOFK = rf.check("show_ofk", Value(true)).asBool();
    }

    bool valid() const {
        // Reject only values that would break allocation, indexing or timing.
        return (camera == "left" || camera == "right") &&
            width > 0 && height > 0 && roi >= 3 && roi < width &&
            roi < height && fNet > 0 && fFlow > 0 && fVis > 0 &&
            pu > 0 && muD > 0 && timeout > 0 &&
            std::isfinite(fNet) && std::isfinite(fFlow) &&
            std::isfinite(fVis) && std::isfinite(refractoryMs) &&
            std::isfinite(spatialMs) && refractoryMs >= 0 &&
            spatialMs >= 0 && noiseRadius >= 1 && noiseRadius <= 3;
    }
};

// Independent scheduling; missed deadlines do not generate backlogged work.
struct Rate {
    Clock::duration period;
    Clock::time_point next = Clock::now();
    explicit Rate(double hz) : period(std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / hz))) {}
    bool due(Clock::time_point now) {
        if (now < next) return false;
        next = now + period;
        return true;
    }
};

// A single request/reply slot transfers ownership between the processing
// thread and the MoveEnet I/O thread. Release/acquire ensures neither thread
// touches a frame or detection while the other owns it; no mutex is required.
enum class Phase { Free, FrameReady, Waiting, ReplyReady };
struct Exchange {
    std::atomic<Phase> phase{Phase::Free};
    cv::Mat image;  // One 8-bit network frame; EROS and SAE are never copied.
    int sequence = 0;
    double time = 0, sourceTime = 0;
    hpecore::skeleton13 pose{};
    hpecore::confidence13 confidence{};
    bool valid = false, timedOut = false;
    std::atomic<std::uint64_t> requests{0}, replies{0};
};

// Only the processing thread accesses surfaces, flow and Kalman state.
struct Shared {
    explicit Shared(const Config &config) : cfg(config) {
        eros.init(cfg.width, cfg.height, 7, 0.3);
        sae.init(cfg.width, cfg.height);
        if (cfg.noise) {
            filter.initialise(cfg.width, cfg.height);
            if (cfg.refractoryMs > 0)
                filter.use_temporal_filter(cfg.refractoryMs * 0.001);
            if (cfg.spatialMs > 0)
                filter.use_spatial_filter(cfg.spatialMs * 0.001, cfg.noiseRadius);
        }
        // hpe-core's latency-compensation histories must be zero-initialized.
        if (!tracker.initialise({cfg.pu, cfg.muD, cfg.muV, cfg.useLC ? 1.0 : 0.0}))
            throw std::runtime_error("Cannot initialize hpe-core Kalman filter");
        lastDetection.fill(-1.0);
        flow.prev_update_ts = 0;
    }

    Config cfg;
    ev::vNoiseFilter filter;
    ev::EROS eros;
    hpecore::SAE sae;
    double time = 0, sourceTime = 0;

    hpecore::multiJointLatComp tracker{};
    hpecore::pwtripletvelocity flow{};
    hpecore::skeleton13 rawPose{};
    hpecore::confidence13 rawConf{}, confidence{};
    std::array<double, 13> lastDetection{};
    double rawTime = -1, previousFlowTime = 0;
    int nextSequence = 0, flowSequence = 0, imageSequence = 0;
    std::uint64_t rawEvents = 0, usedEvents = 0, results = 0, steps = 0;
};

// Translate the hpe-core 13-joint message and mask unobserved/invalid joints.
// The Python sidecar always transmits one SKLT label followed by 39 values.
bool decode(const yarp::os::Bottle &msg, const Config &cfg,
            hpecore::skeleton13 &pose, hpecore::confidence13 &confidence) {
    if (msg.size() != 2 || msg.get(0).asString() != "SKLT") return false;
    const yarp::os::Bottle *values = msg.get(1).asList();
    if (!values || values->size() != 39) return false;
    for (int j = 0; j < 13; ++j) {
        const double x = values->get(2*j).asFloat64();
        const double y = values->get(2*j+1).asFloat64();
        const double c = values->get(26+j).asFloat64();
        if (upper(j) && c >= cfg.threshold && std::isfinite(c) &&
            std::isfinite(x) && std::isfinite(y) && x >= 0 && y >= 0 &&
            x < cfg.width && y < cfg.height) {
            pose[j] = {static_cast<float>(x), static_cast<float>(y)};
            confidence[j] = c;
        }
    }
    return true;
}

void publishPose(BottlePort &port, const char *label,
                 const hpecore::skeleton13 &pose,
                 const hpecore::confidence13 &confidence, int id, double time) {
    if (!port.getOutputCount()) return;
    yarp::os::Bottle &msg = port.prepare();
    msg.clear();
    msg.addString(label);
    yarp::os::Bottle &values = msg.addList();
    for (const hpecore::joint &joint : pose) {
        values.addFloat64(joint.u);
        values.addFloat64(joint.v);
    }
    for (double c : confidence) values.addFloat64(c);
    yarp::os::Stamp stamp(id, time);
    port.setEnvelope(stamp);
    port.write();
}

template<typename Pixel>
void publishImage(yarp::os::BufferedPort<yarp::sig::ImageOf<Pixel>> &port,
                  const cv::Mat &pixels, int id, double time) {
    if (!port.getOutputCount()) return;
    yarp::sig::ImageOf<Pixel> &image = port.prepare();
    image.resize(pixels.cols, pixels.rows);
    cv::Mat target(image.height(), image.width(), pixels.type(),
                   image.getRawImage(), image.getRowSize());
    pixels.copyTo(target);
    // The YARP installation requires an lvalue PortWriter, not a temporary.
    yarp::os::Stamp stamp(id, time);
    port.setEnvelope(stamp);
    port.write();
}

// Pull all available events without blocking the 200 Hz processing loop.
// ev::window owns its YARP receive thread; this application thread alone
// updates EROS/SAE, so accepted events can be applied immediately.
void acquire(Shared &s, ev::window<ev::AE> &input, double &epoch, double &previousTime) {
    const ev::info info = input.readAll(false);
    if (!info.count) return;

    ev::window<ev::AE>::iterator cursor = input.begin();
    const ev::window<ev::AE>::iterator end = input.end();
    while (cursor != end) {
        const ev::window<ev::AE>::iterator first = cursor;
        const double sourceTime = cursor.timestamp();
        const double packetId = cursor.packetID();
        unsigned int lastTick = 0;
        do {
            if (ev::ts_status) lastTick = cursor->ts;
            ++cursor;
        } while (cursor != end && cursor.timestamp() == sourceTime &&
                 cursor.packetID() == packetId);

        // Packet-level timing is required when individual AE timestamps are off.
        // A reversed timestamp would invalidate the Kalman velocity history.
        if (!std::isfinite(sourceTime) || sourceTime <= 0 ||
            (previousTime > 0 && sourceTime + 0.001 < previousTime)) {
            std::cerr << "[ERROR] Invalid or reversed event timestamp\n";
            stopping = 1;
            return;
        }
        previousTime = sourceTime;
        if (epoch == 0) epoch = sourceTime;
        const double time = 1.0 + sourceTime - epoch;

        for (ev::window<ev::AE>::iterator it = first; it != cursor; ++it) {
            const ev::AE &event = *it;
            ++s.rawEvents;
            const int x = event.x, y = event.y;
            // The native filter indexes image matrices: reject invalid pixels.
            if (x < 0 || y < 0 || x >= s.cfg.width || y >= s.cfg.height)
                continue;
            double eventTime = time;
            if (ev::ts_status) {
                const double age = ev::deltaS(static_cast<int>(lastTick),
                                               static_cast<int>(event.ts));
                if (age >= 0 && age < 2) eventTime -= age;
            }
            if (s.cfg.noise && !s.filter.check(x, y, event.p, eventTime))
                continue;
            s.eros.update(x, y);
            s.sae.update(x, y, eventTime);
            ++s.usedEvents;
        }
        // EROS, SAE and their clock advance together in the same thread.
        s.time = time;
        s.sourceTime = sourceTime;
    }
}

// The processing thread prepares a frame only when the previous request has
// completed. The I/O thread never accesses EROS or the Kalman tracker.
void request(Shared &s, Exchange &exchange) {
    if (s.time == 0 || exchange.phase.load(std::memory_order_acquire) != Phase::Free)
        return;

    // Keep EDPR-APRIL network preprocessing: CV_8U + 5x5 blur, no normalization.
    s.eros.getSurface().convertTo(exchange.image, CV_8U);
    cv::GaussianBlur(exchange.image, exchange.image, cv::Size(5, 5), 0);
    exchange.sequence = ++s.nextSequence;
    exchange.time = s.time;
    exchange.sourceTime = s.sourceTime;
    exchange.phase.store(Phase::FrameReady, std::memory_order_release);
}

// Only this thread sends images and receives Python replies. A single slot
// permits one in-flight inference; waiting for Python never blocks optical flow.
void networkIO(Exchange &exchange, const Config &cfg,
               yarp::os::BufferedPort<Mono> &output, BottlePort &input) {
    Clock::time_point sent;
    while (!stopping) {
        const Phase phase = exchange.phase.load(std::memory_order_acquire);
        if (phase == Phase::FrameReady) {
            if (!output.getOutputCount()) {
                exchange.image.release();
                exchange.phase.store(Phase::Free, std::memory_order_release);
            } else {
                Mono &target = output.prepare();
                target.resize(exchange.image.cols, exchange.image.rows);
                cv::Mat view(target.height(), target.width(), CV_8UC1,
                             target.getRawImage(), target.getRowSize());
                exchange.image.copyTo(view);
                yarp::os::Stamp stamp(exchange.sequence, exchange.sourceTime);
                output.setEnvelope(stamp);
                output.write();
                exchange.image.release();
                sent = Clock::now();
                ++exchange.requests;
                exchange.phase.store(Phase::Waiting, std::memory_order_release);
            }
        } else if (phase == Phase::Waiting) {
            const yarp::os::Bottle *message = input.read(false);
            if (message) {
                yarp::os::Stamp stamp;
                if (input.getEnvelope(stamp) &&
                    stamp.getCount() == exchange.sequence &&
                    std::abs(stamp.getTime() - exchange.sourceTime) <= 1e-4) {
                    exchange.pose = {};
                    exchange.confidence = {};
                    exchange.valid = decode(*message, cfg, exchange.pose,
                                            exchange.confidence);
                    if (exchange.valid) ++exchange.replies;
                    exchange.phase.store(Phase::ReplyReady, std::memory_order_release);
                }
            }
            if (exchange.phase.load(std::memory_order_relaxed) == Phase::Waiting &&
                Clock::now() - sent > std::chrono::seconds(10)) {
                std::cerr << "[ERROR] MoveEnet response timed out\n";
                exchange.timedOut = true;
                stopping.store(true);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Apply a delayed position measurement at its ORIGINAL image time. The same
// processing thread later propagates the corrected state using SAE velocities.
void receive(Shared &s, Exchange &exchange, BottlePort &rawOutput) {
    if (exchange.phase.load(std::memory_order_acquire) != Phase::ReplyReady)
        return;
    if (exchange.valid) {
        const hpecore::skeleton13 &pose = exchange.pose;
        const hpecore::confidence13 &conf = exchange.confidence;
        const double time = exchange.time;
        s.rawPose = pose;
        s.rawConf = conf;
        s.rawTime = time;
        bool detected = false;
        for (int j : joints) {
            if (conf[j] == 0 || time <= s.lastDetection[j]) continue;
            if (!s.tracker.poseIsInitialised()) {
                // Initialize once, then correct subsequent detections at capture time.
                s.tracker.set(pose, time);
                for (int k : joints) if (conf[k]) {
                    s.lastDetection[k] = time;
                    s.confidence[k] = conf[k];
                }
                detected = true;
                break;
            }
            s.tracker.updateFromPosition(
                static_cast<hpecore::jointName>(j), pose[j], time);
            s.lastDetection[j] = time;
            s.confidence[j] = conf[j];
            detected = true;
        }
        if (detected) ++s.results;
        publishPose(rawOutput, "SKLT", pose, conf, exchange.sequence,
                    exchange.sourceTime);
    }
    exchange.phase.store(Phase::Free, std::memory_order_release);
}

// hpe-core computes velocity only around valid joints, reading SAE directly.
// The vector overload has no 1.4 multiplier. Velocity propagation then updates
// the same latency-compensated Kalman state corrected by receive().
void opticalFlow(Shared &s, BottlePort &output) {
    const double time = s.time;
    if (time <= s.previousFlowTime) return;
    s.previousFlowTime = time;
    if (!s.tracker.poseIsInitialised()) {
        s.flow.prev_update_ts = time;
        return;
    }

    hpecore::skeleton13 pose = s.tracker.query();
    std::vector<hpecore::joint> positions;
    std::vector<int> ids;
    positions.reserve(joints.size());
    ids.reserve(joints.size());
    for (int j : joints) {
        if (s.lastDetection[j] < 0 || time <= s.lastDetection[j] ||
            time - s.lastDetection[j] > s.cfg.timeout) continue;
        positions.push_back(pose[j]);
        ids.push_back(j);
    }
    const std::vector<hpecore::jDot> velocities =
        s.flow.multi_area_velocity(s.sae.getSurface(), time, positions, s.cfg.roi);
    hpecore::skeleton13_vel allVel{};
    for (std::size_t i = 0; i < ids.size(); ++i) {
        allVel[ids[i]] = velocities[i];
        s.tracker.updateFromVelocity(
            static_cast<hpecore::jointName>(ids[i]), velocities[i], time);
    }
    s.tracker.setVelocity(allVel);
    pose = s.tracker.query();
    hpecore::confidence13 conf{};
    for (int j = 0; j < 13; ++j) {
        if (s.lastDetection[j] < 0 || !upper(j) ||
            time - s.lastDetection[j] > s.cfg.timeout)
            pose[j] = {0, 0};
        else conf[j] = s.confidence[j];
    }
    ++s.steps;
    publishPose(output, "SKLT", pose, conf, ++s.flowSequence, s.sourceTime);
}

// Draw the original neural skeleton as red circles and the OF+KF state as
// green crosses. The hpe-core tracker has only seven meaningful joints.
void drawPose(cv::Mat &image, const hpecore::skeleton13 &pose,
              const hpecore::confidence13 &conf, const Config &cfg,
              const cv::Scalar &color, bool circles) {
    const auto visible = [&](int j) {
        return conf[j] > 0 && std::isfinite(pose[j].u) &&
            std::isfinite(pose[j].v) && pose[j].u >= 0 && pose[j].v >= 0 &&
            pose[j].u < cfg.width && pose[j].v < cfg.height;
    };
    const auto point = [&](int j) {
        return cv::Point(cvRound(pose[j].u), cvRound(pose[j].v));
    };
    constexpr std::array<std::array<int, 2>, 5> edges{{
        {{hpecore::shoulderR, hpecore::shoulderL}},
        {{hpecore::shoulderR, hpecore::elbowR}},
        {{hpecore::elbowR, hpecore::handR}},
        {{hpecore::shoulderL, hpecore::elbowL}},
        {{hpecore::elbowL, hpecore::handL}}
    }};
    for (const std::array<int, 2> &edge : edges)
        if (visible(edge[0]) && visible(edge[1]))
            cv::line(image, point(edge[0]), point(edge[1]), color, 2);
    if (visible(hpecore::head) && visible(hpecore::shoulderR) &&
        visible(hpecore::shoulderL)) {
        const cv::Point neck((point(hpecore::shoulderR).x +
                              point(hpecore::shoulderL).x) / 2,
                             (point(hpecore::shoulderR).y +
                              point(hpecore::shoulderL).y) / 2);
        cv::line(image, point(hpecore::head), neck, color, 2);
    }
    for (int j : joints) if (visible(j)) {
        if (circles) cv::circle(image, point(j), 5, color, 2);
        else cv::drawMarker(image, point(j), color, cv::MARKER_CROSS, 10, 2);
    }
}

// Generate the same EROS visualization as cleanup (5x5 blur, no normalize).
// Raw MoveEnet detections stay red; flow/Kalman estimates stay green.
void visualize(Shared &s, yarp::os::BufferedPort<Mono> &erosPort,
               yarp::os::BufferedPort<Rgb> &overlayPort,
               BottlePort &posePort, BottlePort &velocityPort) {
    if (s.time == 0) return;
    hpecore::skeleton13 pose{};
    hpecore::skeleton13_vel velocity{};
    hpecore::confidence13 conf{};
    if (s.tracker.poseIsInitialised()) {
        pose = s.tracker.query();
        velocity = s.tracker.queryVelocity();
        for (int j = 0; j < 13; ++j) {
            if (!upper(j) || s.lastDetection[j] < 0 ||
                s.time - s.lastDetection[j] > s.cfg.timeout) {
                pose[j] = {0, 0};
                velocity[j] = {0, 0};
            } else conf[j] = s.confidence[j];
        }
    }
    const int id = ++s.imageSequence;
    publishPose(posePort, "SKLT", pose, conf, id, s.sourceTime);
    publishPose(velocityPort, "JVEL", velocity, conf, id, s.sourceTime);

    if (!erosPort.getOutputCount() && !overlayPort.getOutputCount()) return;
    cv::Mat image;
    s.eros.getSurface().convertTo(image, CV_8U);
    cv::GaussianBlur(image, image, cv::Size(5, 5), 0);
    publishImage(erosPort, image, id, s.sourceTime);
    if (!overlayPort.getOutputCount()) return;

    cv::Mat bgr;
    cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    if (s.cfg.showOFK)
        drawPose(bgr, pose, conf, s.cfg, {0, 255, 0}, false);
    if (s.cfg.showNet && s.rawTime >= 0 && s.rawTime <= s.time &&
        s.time - s.rawTime <= s.cfg.timeout)
        drawPose(bgr, s.rawPose, s.rawConf, s.cfg, {0, 0, 255}, true);
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    publishImage(overlayPort, rgb, id, s.sourceTime);
}

}  // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    yarp::os::ResourceFinder rf;
    rf.configure(argc, argv);
    const Config cfg(rf);
    if (!cfg.valid()) {
        std::cerr << "Invalid MoveEnetOFK configuration\n";
        return 1;
    }
    yarp::os::Network network;
    if (!yarp::os::Network::checkNetwork(2.0)) return 1;
    Shared state(cfg);
    const std::string base = "/primi-ball-balance/moveEnetOFK/" + cfg.camera;
    ev::window<ev::AE> events;
    yarp::os::BufferedPort<Mono> modelImages, erosImages;
    yarp::os::BufferedPort<Rgb> overlayImages;
    BottlePort modelReplies, poseImages, velocityImages, rawPoses, flowPoses;
    if (!events.open(base + "/events:i") ||
        !modelImages.open(base + "/model/img:o") ||
        !modelReplies.open(base + "/model/sklt:i") ||
        !erosImages.open(base + "/eros:o") ||
        !overlayImages.open(base + "/overlay:o") ||
        !poseImages.open(base + "/skeleton:o") ||
        !velocityImages.open(base + "/velocity:o") ||
        !rawPoses.open(base + "/movenet/skeleton:o") ||
        !flowPoses.open(base + "/ofk/skeleton:o")) {
        std::cerr << "Cannot open MoveEnetOFK YARP ports\n";
        events.stop();
        return 1;
    }
    if (!ev::ts_status)
        std::cerr << "[WARN] Individual AE timestamps disabled; SAE uses packet time\n";
    std::cout << "[noise] " << (cfg.noise ? "enabled" : "disabled")
              << "; refractory=" << cfg.refractoryMs << " ms; spatial="
              << cfg.spatialMs << " ms; radius=" << cfg.noiseRadius << "\n";

    // The main thread owns EROS, SAE, optical flow and Kalman. A second C++
    // thread handles BOTH request and reply I/O; Python remains asynchronous.
    Exchange exchange;
    std::thread inferenceIO(networkIO, std::ref(exchange), std::cref(cfg),
                            std::ref(modelImages), std::ref(modelReplies));
    Rate netRate(cfg.fNet), flowRate(cfg.fFlow), viewRate(cfg.fVis);
    Clock::time_point nextReport = Clock::now() + std::chrono::seconds(5);
    double epoch = 0, previousEventTime = 0;
    while (!stopping && events.isRunning()) {
        acquire(state, events, epoch, previousEventTime);
        if (stopping) break;
        receive(state, exchange, rawPoses);

        // A delayed position correction precedes this cycle's OF propagation.
        const Clock::time_point now = Clock::now();
        if (flowRate.due(now)) opticalFlow(state, flowPoses);
        if (netRate.due(now)) request(state, exchange);
        if (viewRate.due(now))
            visualize(state, erosImages, overlayImages, poseImages, velocityImages);

        if (Clock::now() >= nextReport) {
            std::cout << "[stats] raw_events=" << state.rawEvents
                      << " events_used=" << state.usedEvents
                      << " events_dropped=" << state.rawEvents - state.usedEvents
                      << " net_requests=" << exchange.requests.load()
                      << " net_replies=" << exchange.replies.load()
                      << " net_results=" << state.results
                      << " flow_steps=" << state.steps << '\n';
            nextReport = Clock::now() + std::chrono::seconds(5);
        }
        // Never wait for Python here; poll for completed detections without
        // disturbing optical-flow deadlines or event acquisition.
        std::this_thread::sleep_until(std::min({netRate.next, flowRate.next,
                                                viewRate.next, nextReport,
                                                Clock::now() + std::chrono::milliseconds(1)}));
    }
    // Also terminate I/O if the event window ended without a signal.
    stopping.store(true);
    events.stop();
    modelImages.interrupt();
    inferenceIO.join();
    return exchange.timedOut ? 1 : 0;
}
