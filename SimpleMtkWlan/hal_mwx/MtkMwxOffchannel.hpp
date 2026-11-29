#pragma once

#include <HAL/Awdl/AWDLVisitPlan.hpp>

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

struct Visit {
    uint8_t channel;
    uint64_t end;
    uint16_t dwellMs, homeMs;
    bool active;
};

struct State {
    Phase phase;
    bool enabled, syncEnabled, twoGHz, paused, cancelled, dwellTuned, homeTuned;
    uint8_t urgentChannel, lastAwayChannel;
    uint64_t urgentUntil, lastAwayData, visitEnd, awaySince, latestReturn;
    bool activeVisit;
    uint16_t visitDwellMs;
    // Leave time for the five-millisecond TX drain and a same-band radio move.
    static constexpr uint64_t returnMarginUS = 5000 + MtkAwdl::visitLeadUS;
    static constexpr uint64_t maxVisitUS = 240000;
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
        return ch != home && MtkAwdl::visitSocialChannel(ch, twoGHz);
    }
    uint8_t windowChannel() const {
        return phase == Phase::Entering ? away : phase == Phase::Leaving ? home : physical();
    }
    void noteAwayData(uint8_t ch, uint64_t now) {
        lastAwayChannel = ch;
        lastAwayData = now;
        if (phase == Phase::Away && !activeVisit && ch == away && !cancelled) {
            const auto request = plan(now);
            if (request.channel == ch && request.active)
                applyPlan(request);
        }
    }
    Visit plan(uint64_t now) const {
        constexpr auto period = MtkAwdl::visitPeriodUS;
        const uint64_t slotNumber = (now + MtkAwdl::visitLeadUS) / period;
        const unsigned slot = slotNumber & 15;
        const uint8_t scheduled = slots[slot];
        uint8_t demand = 0;
        if (accepts(urgentChannel) && now < urgentUntil)
            demand = urgentChannel;
        else if (lastAwayData && now - lastAwayData < 2000000 && accepts(lastAwayChannel))
            demand = lastAwayChannel;
        const bool run = accepts(scheduled) &&
            (slots[(slot + 15) & 15] == scheduled || slots[(slot + 1) & 15] == scheduled);

        // Follow contiguous discovery slots. Traffic can also request a visit during low power.
        const uint8_t ch = !run && demand ? demand : scheduled;
        if (!accepts(ch)) return {};
        const bool active = run || demand == ch;
        const int activeLimitMs = run ? 240 : 200;
        const auto dwell = active ? clamp(dwellTuned ? dwellMs : activeLimitMs, 20, activeLimitMs) : dwellMs;
        const auto gap = active ? clamp(homeTuned ? homeMs : 100, 100, 2000) : homeMs;

        uint64_t end = UINT64_MAX;
        if (run || !active) {
            unsigned count = 1;
            while (count < 16 && slots[(slot + count) & 15] == ch) ++count;
            end = (slotNumber + count) * period - returnMarginUS;
        }
        return {ch, end, dwell, gap, active};
    }
    bool due(uint64_t now, Visit &visit) const {
        if (phase != Phase::Home || !enabled || !syncEnabled || paused || !home || now < retryAfter ||
            (lastHomeData && now - lastHomeData < 500000)) return false;
        visit = plan(now);
        return visit.channel && now - homeSince >= uint64_t(visit.homeMs) * 1000 &&
            visit.end >= now + 20000;
    }

    void applyPlan(Visit request) {
        activeVisit = request.active;
        visitDwellMs = request.dwellMs;
        visitEnd = request.end < latestReturn ? request.end : latestReturn;
        if (phase == Phase::Away) {
            const auto dwellEnd = awaySince + uint64_t(request.dwellMs) * 1000;
            if (dwellEnd < visitEnd) visitEnd = dwellEnd;
        }
    }

    // The caller holds the workloop gate on the state-queue worker. Each wait releases it.
    template<class Radio>
    void visit(Radio &radio, Channel base, Visit request) {
        const auto target = request.channel;
        latestReturn = radio.now() + maxVisitUS - returnMarginUS;
        applyPlan(request);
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
        if (!error && !cancelled && radio.now() < visitEnd) {
            const uint32_t filter = radio.filter();
            const Channel visitChannel{target, 0, target};
            const bool crossBand = (base.primary <= 14) != (target <= 14);
            uint64_t start = radio.now();
            error = radio.move(visitChannel, crossBand);
            radio.restore(filter, target);
            enterTime.record(radio.now() - start);
            if (!error) ++enters;
            if (!error && !cancelled && radio.now() < visitEnd) {
                phase = Phase::Away;
                awaySince = radio.now();
                const uint64_t dwellEnd = awaySince + uint64_t(visitDwellMs) * 1000;
                if (dwellEnd < visitEnd) visitEnd = dwellEnd;
                radio.changed();
                while (!cancelled && radio.now() < visitEnd)
                    radio.sleepUntil(visitEnd);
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
