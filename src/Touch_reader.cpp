// ball_balance/src/Touch_reader.cpp — build the existing touch_reader target.
// run_touch.sh connects the compensated iCub vector to the input below.
// Each nonempty spike Bottle contains (receptor taxel time_s) lists, sorted
// by time. Receptor 0 = RA-I, 1 = SA-II. Taxels use the input vector indices.
// Times use the sender clock when stamped, otherwise the reader PC's clock.
// Each batch is published when the sample closing its time window arrives.
#include <yarp/os/Bottle.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/Network.h>
#include <yarp/os/Stamp.h>
#include <yarp/sig/Vector.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

namespace {
using Millis = std::int64_t;
constexpr int raThreshold = 3;
constexpr Millis refractoryMs = 3;
constexpr float saMaxHz = 300.0f;
constexpr Millis phaseScale = 65536;  // Feather Q16 units per millisecond
constexpr double maxGapSeconds = 0.250;  // usual iCub sample interval is ~20 ms

struct Taxel {
    int raReference = -1;  // first valid pressure establishes a baseline
    Millis lastRaMs = 0;
    Millis saPhase = 0;    // last SA spike, including its fractional millisecond
};

struct Spike {
    Millis timeMs;
    int receptor;
    int taxel;
};

void encodeRa(Taxel& state, int id, int pressure, Millis start, Millis end,
              std::vector<Spike>& spikes)
{
    const int requested = std::abs(pressure - state.raReference) / raThreshold;
    if (requested == 0) {
        return;  // keep the reference so small changes can accumulate
    }
    state.raReference = pressure;
    const Millis first = std::max(start + 1, state.lastRaMs + refractoryMs);
    if (first > end) {
        return;
    }
    const Millis count = std::min<Millis>(requested, 1 + (end - first) / refractoryMs);
    for (Millis t = end - (count - 1) * refractoryMs; t <= end; t += refractoryMs) {
        spikes.push_back({t, 0, id});
    }
    state.lastRaMs = end;
}

void encodeSa(Taxel& state, int id, int pressure, Millis start, Millis end,
              std::vector<Spike>& spikes)
{
    if (pressure == 0) {
        return;
    }
    const float hz = pressure * (saMaxHz / 255.0f);
    const Millis period = std::max(refractoryMs * phaseScale,
        static_cast<Millis>(((1.0f / hz) * 1000.0f) * phaseScale));

    // Jump to the first tick whose integer millisecond lies in (start, end].
    // Keeping the fractional phase avoids rounding every spike interval down.
    const Millis distance = (start + 1) * phaseScale - state.saPhase;
    const Millis steps = 1 + (distance - 1) / period;
    for (Millis tick = state.saPhase + steps * period; tick / phaseScale <= end; tick += period) {
        spikes.push_back({tick / phaseScale, 1, id});
        state.saPhase = tick;
    }
}

class HandEncoder {
public:
    void update(const yarp::sig::Vector& values, double sampleSeconds, bool senderClock)
    {
        spikes.clear();
        // A new stream, clock or long acquisition gap starts a fresh window.
        if (values.size() != states.size() || senderClock != usedSenderClock ||
            sampleSeconds < previousSeconds || sampleSeconds - previousSeconds > maxGapSeconds) {
            states.assign(values.size(), Taxel{});
            originSeconds = sampleSeconds;
            previousMs = 0;
        }
        usedSenderClock = senderClock;
        previousSeconds = sampleSeconds;
        const auto now = static_cast<Millis>((sampleSeconds - originSeconds) * 1000.0);

        for (std::size_t i = 0; i < values.size(); ++i) {
            auto& state = states[i];
            if (!std::isfinite(values[i])) {
                state = Taxel{};
                continue;
            }
            // Compensated pressure already increases with touch. Round to the
            // Feather's 8-bit pressure scale only on the encoder branch.
            const int pressure = static_cast<int>(std::clamp(values[i], 0.0, 255.0) + 0.5);
            if (state.raReference < 0) {
                state = {pressure, now, now * phaseScale};
                continue;
            }
            const int id = static_cast<int>(i);
            encodeRa(state, id, pressure, previousMs, now, spikes);
            encodeSa(state, id, pressure, previousMs, now, spikes);
        }
        previousMs = now;
        std::sort(spikes.begin(), spikes.end(), [](const Spike& a, const Spike& b) {
            return a.timeMs < b.timeMs;
        });
    }

    std::vector<Spike> spikes;
    double originSeconds = 0.0;

private:
    std::vector<Taxel> states;
    double previousSeconds = 0.0;
    Millis previousMs = 0;
    bool usedSenderClock = false;
};

std::string portName(const char* variable, const char* fallback)
{
    const char* value = std::getenv(variable);
    return value && *value ? value : fallback;
}
} // namespace

int main()
{
    yarp::os::Network network;
    if (!network.checkNetwork(2.0)) {
        std::cerr << "Could not connect to the YARP network.\n";
        return 1;
    }
    const auto inputName = portName("RIGHT_LOCAL_INPUT", "/primi-ball-balance/skin/right_hand:i");
    const auto relayName = portName("RIGHT_LOCAL_OUTPUT", "/primi-ball-balance/skin/right_hand/compensated:o");
    const auto spikeName = portName("RIGHT_SPIKE_OUTPUT", "/primi-ball-balance/skin/right_hand/spikes:o");
    yarp::os::BufferedPort<yarp::sig::Vector> input, relay;
    yarp::os::BufferedPort<yarp::os::Bottle> output;
    if (!output.open(spikeName) || !input.open(inputName) || !relay.open(relayName)) {
        std::cerr << "Could not open touch ports: " << inputName << ", " << relayName
                  << ", " << spikeName << '\n';
        return 1;
    }
    std::cout << "Touch input: " << inputName << "\nCompensated output: " << relayName
              << "\nSpike output: " << spikeName << '\n';

    HandEncoder encoder;
    yarp::os::Stamp receiverStamp;
    std::size_t frames = 0;
    while (const auto* values = input.read(true)) {
        yarp::os::Stamp sourceStamp;
        const bool hasEnvelope = input.getEnvelope(sourceStamp);
        const bool senderClock = hasEnvelope && sourceStamp.isValid() &&
            std::isfinite(sourceStamp.getTime()) && sourceStamp.getTime() > 0.0;
        if (!senderClock) {
            const auto received = std::chrono::system_clock::now().time_since_epoch();
            receiverStamp.update(std::chrono::duration<double>(received).count());
        }
        auto& frameStamp = senderClock ? sourceStamp : receiverStamp;

        relay.prepare() = *values;
        if (hasEnvelope) {
            relay.setEnvelope(sourceStamp);
        }
        relay.write();

        encoder.update(*values, frameStamp.getTime(), senderClock);
        if (!encoder.spikes.empty() && output.getOutputCount() > 0) {
            auto& batch = output.prepare();
            batch.clear();
            for (const auto& spike : encoder.spikes) {
                auto& row = batch.addList();
                row.addInt32(spike.receptor);
                row.addInt32(spike.taxel);
                row.addFloat64(encoder.originSeconds + spike.timeMs / 1000.0);
            }
            output.setEnvelope(frameStamp);
            output.writeStrict();
        }
        ++frames;
        if (frames % 30 == 0 && values->size() != 0) {
            const auto strongest = std::max_element(values->begin(), values->end());
            std::cout << "right hand: received " << values->size() << " taxels - strongest at #"
                      << std::distance(values->begin(), strongest) << " (" << *strongest
                      << ") - total frames: " << frames << '\n';
        }
    }
    return 0;
}
