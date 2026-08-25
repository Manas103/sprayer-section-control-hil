#pragma once
// GpioDriver: the boundary between the control logic and the physical
// valve/solenoid hardware. The section controller only ever calls
// command(section, on) and later reads actual_state(section); it has no
// idea whether those calls reach a real relay driving a real solenoid valve
// or a simulated one.
//
// SimulatedGpioDriver is the only implementation exercised in this
// repository: no physical Raspberry Pi and no physical spray boom were
// available to build against. It stands in for a real relay/solenoid's
// finite response time with a fixed, configurable actuation delay (a
// commanded on/off transition takes `delay_ticks` control-loop ticks to
// become the section's actual on/off state). A real hardware-backed
// implementation (Linux gpiod or pigpio driving actual relay GPIO pins from
// C++ on a Raspberry Pi, or RPi.GPIO if the same interface were driven from
// a Python control loop) would satisfy this exact interface and could be
// dropped in without changing SectionController or CoverageOracle at all --
// that substitutability is the entire point of the interface boundary --
// but it was not exercised on physical hardware here. See the README's
// "Honest framing" section.

#include <cstddef>
#include <deque>
#include <stdexcept>
#include <vector>

namespace sprayer {

class GpioDriver {
public:
    virtual ~GpioDriver() = default;

    // Latch a commanded on/off state for `section` for the tick about to be
    // advanced by tick(). Call once per section per tick, then tick().
    virtual void command(int section, bool on) = 0;

    // Advance the driver by one control-loop tick, resolving whatever
    // actual_state() will report for this tick from the history of
    // commanded states.
    virtual void tick() = 0;

    // The section's actual physical on/off state as of the most recent
    // tick() call.
    virtual bool actual_state(int section) const = 0;

    virtual int num_sections() const = 0;
};

// Simulated valve/solenoid bank with a fixed actuation delay measured in
// control-loop ticks. At delay_ticks == 0 this is a pure passthrough
// (actual == commanded on the same tick, matching an idealized instant
// valve). At delay_ticks == N > 0, actual_state(s) at tick t equals the
// value passed to command(s, ...) N ticks earlier, and for the first N
// ticks after construction (or after reset()), actual_state(s) is false
// (off) regardless of what was commanded -- a real solenoid cannot report a
// state it hasn't physically reached yet, including "on" at t=0 for a
// valve that starts closed. This first-N-ticks-off behavior is a real,
// deliberate edge case (see tests/cpp and the README Findings section for
// what it does to a pass's opening strip under delay).
class SimulatedGpioDriver : public GpioDriver {
public:
    SimulatedGpioDriver(int n_sections, int delay_ticks)
        : n_(n_sections), delay_ticks_(delay_ticks),
          pending_(static_cast<size_t>(n_sections), false),
          actual_(static_cast<size_t>(n_sections), false),
          lines_(static_cast<size_t>(n_sections)) {
        if (n_ <= 0) throw std::invalid_argument("n_sections must be positive");
        if (delay_ticks_ < 0) throw std::invalid_argument("delay_ticks must be >= 0");
        reset();
    }

    // Reset to the power-on state: every valve physically closed, delay
    // lines pre-filled with `false` (a real valve that hasn't been
    // commanded yet is closed, not "unknown"). Used to start each new pass
    // from a clean valve state, since the multi-second turn between real
    // passes is far longer than the ~120ms delay being modeled here (an
    // assumption stated explicitly in the README, not hidden).
    void reset() {
        for (int s = 0; s < n_; ++s) {
            pending_[s] = false;
            actual_[s] = false;
            lines_[s].assign(static_cast<size_t>(delay_ticks_), false);
        }
    }

    void command(int section, bool on) override {
        check_section(section);
        pending_[static_cast<size_t>(section)] = on;
    }

    void tick() override {
        for (int s = 0; s < n_; ++s) {
            auto &line = lines_[static_cast<size_t>(s)];
            line.push_back(pending_[static_cast<size_t>(s)]);
            actual_[static_cast<size_t>(s)] = line.front();
            line.pop_front();
        }
    }

    bool actual_state(int section) const override {
        check_section(section);
        return actual_[static_cast<size_t>(section)];
    }

    int num_sections() const override { return n_; }
    int delay_ticks() const { return delay_ticks_; }

private:
    void check_section(int section) const {
        if (section < 0 || section >= n_) throw std::out_of_range("section index out of range");
    }

    int n_;
    int delay_ticks_;
    std::vector<bool> pending_;
    std::vector<bool> actual_;
    std::vector<std::deque<bool>> lines_;
};

} // namespace sprayer
