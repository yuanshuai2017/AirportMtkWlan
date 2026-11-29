#pragma once

#include <stdint.h>

namespace MwxOffchannel {

enum class Phase : uint8_t { Home, Entering, Away, Leaving };

struct Channel {
    uint8_t primary, width, center;
};

struct Latency {
    uint32_t minimum, last, maximum;
    void record(uint64_t us) {
        last = uint32_t(us);
        if (!minimum || last < minimum) minimum = last;
        if (last > maximum) maximum = last;
    }
};

struct State {
    Phase phase;
    bool enabled, twoGHz, paused, cancelled;
    uint16_t dwellMs, homeMs;
    uint8_t slots[16], home, away;
    uint64_t homeSince, lastHomeData, retryAfter;
    uint32_t enters, returns, fails, pmFail, lastErr, rx, tx;
    Latency enterTime, returnTime;

    static uint16_t clamp(int value, int low, int high) {
        return uint16_t(value < low ? low : value > high ? high : value);
    }
    uint8_t physical() const {
        return phase == Phase::Home ? home : phase == Phase::Away ? away : 0;
    }
    bool accepts(uint8_t ch) const {
        return ch && ch != home && (ch == 149 || ch == 44 || (ch == 6 && twoGHz));
    }
    uint64_t runEnd(uint64_t now, uint8_t &ch) const {
        constexpr uint64_t period = 65536;
        const unsigned slot = unsigned(now / period) & 15;
        ch = slots[slot];
        unsigned n = 1;
        while (n < 16 && slots[(slot + n) & 15] == ch) ++n;
        return (now / period + n) * period;
    }
    bool due(uint64_t now, uint8_t &ch, uint64_t &end) const {
        if (phase != Phase::Home || !enabled || paused || !home ||
            now < homeSince + uint64_t(homeMs) * 1000 || now < retryAfter ||
            (lastHomeData && now < lastHomeData + 500000)) return false;
        end = runEnd(now, ch);
        return accepts(ch) && end - now >= 20000;
    }

    // The caller holds the workloop gate on the state-queue worker. Each wait releases it.
    template<class Radio>
    void visit(Radio &radio, Channel base, uint8_t target, uint64_t end) {
        cancelled = false;
        away = target;
        phase = Phase::Entering;
        radio.changed();
        bool pmSent = false;
        int error = radio.drain();
        if (!error && !cancelled) {
            error = radio.pm1(pmSent);
            if (error) ++pmFail;
        }
        if (!error && !cancelled && radio.now() < end) {
            const uint32_t filter = radio.filter();
            const Channel visitChannel{target, 0, target};
            const bool crossBand = (base.primary <= 14) != (target <= 14);
            uint64_t start = radio.now();
            error = radio.move(visitChannel, crossBand);
            radio.restore(filter, target);
            enterTime.record(radio.now() - start);
            if (!error) {
                ++enters;
                phase = Phase::Away;
                radio.changed();
                const auto now = radio.now();
                const uint64_t limit = now + uint64_t(dwellMs) * 1000;
                const auto deadline = limit < end ? limit : end;
                while (!cancelled && radio.now() < deadline)
                    radio.sleepUntil(deadline);
            }
            // A timed-out switch may still complete in firmware. Restore home even then.
            phase = Phase::Leaving;
            radio.changed();
            (void)radio.drain();
            start = radio.now();
            for (unsigned attempt = 0; attempt < 2; ++attempt) {
                int back = radio.move(base, crossBand);
                radio.restore(filter, base.primary);
                if (!back) { ++returns; break; }
                ++fails;
                lastErr = uint32_t(back);
                paused = true;
            }
            returnTime.record(radio.now() - start);
        }
        homeSince = radio.now();
        if (error) {
            ++fails;
            if (!paused) lastErr = uint32_t(error);
            retryAfter = homeSince + 500000;
        }
        phase = Phase::Home;
        away = 0;
        if (pmSent) radio.pm0();
        radio.resume();
        radio.changed();
    }
};
} // namespace MwxOffchannel
