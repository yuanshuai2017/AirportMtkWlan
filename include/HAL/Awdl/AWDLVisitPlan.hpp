#pragma once

#include <stdint.h>
#include <string.h>

namespace MtkAwdl {
constexpr uint64_t visitPeriodUS = 65536;
constexpr uint64_t visitLeadUS = 10000;
constexpr uint64_t visitTxMarginUS = 15000;
constexpr uint64_t peerTxHoldUS = 800000;

inline bool visitSocialChannel(uint32_t channel, bool twoGHz)
{
    return channel == 149 || channel == 44 || (twoGHz && channel == 6);
}

// Prefer evidence on the tuned channel, then home, then the most recently heard social channel.
template <class Observations>
uint8_t peerTxChannel(const Observations &peers, const uint8_t *dst, uint8_t home,
                      uint8_t physical, bool twoGHz, uint64_t now)
{
    if (dst[0] & 1) return 0;
    bool heardHome = false;
    uint64_t latest = 0;
    uint8_t away = 0;
    for (const auto &peer : peers) {
        if (!peer.frames || !peer.channel || memcmp(peer.address, dst, 6)) continue;
        const auto heard = peer.lastFrameUS > peer.lastDataRxUS ? peer.lastFrameUS : peer.lastDataRxUS;
        if (now - heard >= 15000000) continue;
        if (peer.channel == physical) return physical;
        if (peer.channel == home) heardHome = true;
        else if (visitSocialChannel(peer.channel, twoGHz) && heard >= latest) {
            latest = heard;
            away = uint8_t(peer.channel);
        }
    }
    return heardHome ? home : away;
}

constexpr uint64_t visitPeerFreshUS = 3000000;

struct VisitTraffic {
    uint8_t address[6], channel;
    uint64_t timeUS;

    bool matches(const uint8_t *peer, uint8_t ch) const {
        return timeUS && channel == ch && !memcmp(address, peer, 6);
    }
};

struct VisitRun {
    uint64_t enterUS, endUS;
};

struct VisitPeerWindow {
    uint64_t cyclePhaseUS, validUntilUS;
    uint32_t periodUS;
    uint16_t mask;
    uint8_t channel;

    // cyclePhaseUS is the local clock modulo one peer cycle at the start of slot zero.
    VisitRun nextRun(uint64_t now, uint64_t lead = visitLeadUS) const {
        if (!mask || !periodUS || now >= validUntilUS) return {};
        const uint64_t look = now + lead;
        const uint64_t cycle = uint64_t(periodUS) * 16;
        const uint64_t phase = (look % cycle + cycle - cyclePhaseUS) % cycle;
        unsigned slot = unsigned(phase / periodUS);
        uint64_t end = look + periodUS - phase % periodUS;
        uint64_t enter = now;
        while (!(mask & (1u << slot))) {
            enter = end - lead;
            end += periodUS;
            slot = (slot + 1) & 15;
        }
        for (unsigned i = 1; i < 16 && (mask & (1u << ((slot + i) & 15))); ++i)
            end += periodUS;
        if (end > validUntilUS) end = validUntilUS;
        return enter < end ? VisitRun{enter, end} : VisitRun{};
    }
};

struct VisitIntent {
    VisitPeerWindow peer;
    uint64_t urgentUntil;
    uint8_t urgentChannel;
    bool discoveryBoost;
};

template <class Observations>
VisitPeerWindow activeVisitPeer(const Observations &peers, uint8_t home, bool twoGHz,
                               const VisitTraffic &ack, const VisitTraffic &held, uint64_t now) {
    VisitPeerWindow best{};
    uint64_t latest = 0;
    bool selectedHeld = false;
    for (const auto &p : peers) {
        if (!p.frames || p.channel == home || !visitSocialChannel(p.channel, twoGHz) ||
            !p.lastScheduleUS || now - p.lastScheduleUS >= visitPeerFreshUS) continue;
        const bool pending = held.matches(p.address, p.channel) && now - held.timeUS < peerTxHoldUS;
        uint64_t active = p.lastDataRxUS;
        if (ack.matches(p.address, p.channel) && ack.timeUS > active) active = ack.timeUS;
        uint64_t until = active ? active + visitPeerFreshUS : 0;
        if (pending) {
            if (held.timeUS + peerTxHoldUS > until) until = held.timeUS + peerTxHoldUS;
            if (held.timeUS > active) active = held.timeUS;
        }
        if (now >= until || (selectedHeld && !pending) ||
            (selectedHeld == pending && active <= latest)) continue;
        uint16_t mask = 0;
        for (unsigned i = 0; i < 16; ++i)
            if (p.sync.channels[i] == p.channel) mask |= uint16_t(1u << i);
        const uint32_t period = uint32_t(p.sync.awPeriodTU) * 4096;
        if (!mask || !period) continue;
        const uint64_t end = p.lastScheduleUS + uint64_t(p.sync.downCounterTU) * 1024;
        const unsigned next = (p.sync.awCounter / 4 + 1) & 15;
        const uint64_t cycle = uint64_t(period) * 16;
        const auto scheduleEnd = p.lastScheduleUS + visitPeerFreshUS;
        best = {(end % cycle + cycle - uint64_t(next) * period) % cycle,
                until < scheduleEnd ? until : scheduleEnd, period, mask, uint8_t(p.channel)};
        latest = active;
        selectedHeld = pending;
    }
    return best;
}

inline bool holdPeerTx(uint8_t wanted, uint8_t physical,
                       uint64_t queuedAt, uint64_t now)
{
    return wanted && wanted != physical && now - queuedAt < peerTxHoldUS;
}
} // namespace MtkAwdl
