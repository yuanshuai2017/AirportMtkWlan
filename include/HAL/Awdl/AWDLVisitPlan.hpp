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

inline uint64_t visitEntryLead(uint32_t lastEnterUS, uint8_t homeChannel, uint8_t targetChannel)
{
    const bool crossBand = homeChannel && targetChannel && ((homeChannel <= 14) != (targetChannel <= 14));
    uint64_t lead = crossBand ? 26000 : visitLeadUS;
    if (lastEnterUS) {
        const uint64_t measured = uint64_t(lastEnterUS) + 6000;
        if (measured > lead) lead = measured;
    }
    return lead > 35000 ? 35000 : lead;
}

struct VisitPeerWindow {
    uint64_t cyclePhaseUS, validUntilUS;
    uint32_t periodUS;
    uint16_t mask;
    uint8_t channel;
    uint16_t awayMask = 0;

    unsigned slotCount() const {
        unsigned n = 0;
        for (unsigned m = mask; m; m &= m - 1) ++n;
        return n;
    }
    bool sparse() const { return slotCount() <= 3; }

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

    // While already on the peer's channel with active traffic, allow staying across
    // unspecified (0) extension slots until an explicitly different channel slot.
    VisitRun extendRun(uint64_t now) const {
        if (!mask || !periodUS || now >= validUntilUS) return {};
        const uint64_t cycle = uint64_t(periodUS) * 16;
        const uint64_t phase = (now % cycle + cycle - cyclePhaseUS) % cycle;
        const unsigned slot = unsigned(phase / periodUS);
        if (awayMask & (1u << slot)) return {};
        uint64_t end = now + periodUS - phase % periodUS;
        for (unsigned i = 1; i < 16 && !(awayMask & (1u << ((slot + i) & 15))); ++i)
            end += periodUS;
        if (end > validUntilUS) end = validUntilUS;
        return now < end ? VisitRun{now, end} : VisitRun{};
    }
};

struct VisitIntent {
    VisitPeerWindow peer;
    uint64_t urgentUntil;
    uint8_t urgentChannel;
    bool discoveryBoost;
};

inline bool discoveryBoostActive(const uint8_t (&slots)[16], uint8_t infraChannel, bool twoGHz,
                                 bool hasAirDropPtr, bool hasAirDrop) {
    if (hasAirDropPtr || hasAirDrop) return true;
    unsigned socialSlots = 0;
    for (uint8_t ch : slots)
        if (ch != infraChannel && visitSocialChannel(ch, twoGHz))
            ++socialSlots;
    return socialSlots >= 4;
}

// Choose the winning fresh peer on an away visit channel for election and clock sync
// without touching home-channel peerSchedule calibration.
template <class Observation, size_t N>
const Observation *selectVisitAnnouncementPeer(const Observation (&peers)[N], uint8_t channel,
                                               const uint8_t *local, const VisitTraffic &ack,
                                               const VisitTraffic &held, uint64_t now,
                                               uint64_t staleUS) {
    if (!channel || !local) return nullptr;
    auto validElection = [&](const Observation &p) {
        const auto &e = p.election;
        if (!e.heardUS || now < e.heardUS || now - e.heardUS >= staleUS || !e.metric || e.hops >= 10)
            return false;
        if (!memcmp(e.master, local, 6) || !memcmp(e.peer, local, 6)) return false;
        for (unsigned i = 0; i < e.treeSize && i < 11; ++i)
            if (!memcmp(e.tree[i], local, 6)) return false;
        return true;
    };
    auto validSchedule = [&](const Observation &p) {
        return p.lastScheduleUS && now >= p.lastScheduleUS && now - p.lastScheduleUS < staleUS;
    };
    auto activeScore = [&](const Observation &p) -> uint64_t {
        uint64_t score = p.lastDataRxUS;
        if (ack.matches(p.address, channel) && ack.timeUS > score) score = ack.timeUS;
        if (held.matches(p.address, channel) && now >= held.timeUS &&
            now - held.timeUS < peerTxHoldUS && held.timeUS > score)
            score = held.timeUS;
        return score && now >= score && now - score < visitPeerFreshUS ? score : 0;
    };

    const Observation *best = nullptr;
    bool bestHasElection = false;
    bool bestHasSchedule = false;
    uint64_t bestActive = 0;
    for (const auto &p : peers) {
        if (!p.frames || p.channel != channel) continue;
        const bool hasElection = validElection(p);
        const bool hasSchedule = validSchedule(p);
        if (!hasElection && !hasSchedule) continue;
        const uint64_t active = activeScore(p);
        bool better = !best;
        if (!better && hasElection != bestHasElection) {
            better = hasElection;
        } else if (!better && hasElection) {
            const auto &a = p.election;
            const auto &b = best->election;
            if (a.metric != b.metric) {
                better = a.metric > b.metric;
            } else if (a.counter != b.counter) {
                better = a.counter > b.counter;
            } else {
                const int cmpMaster = memcmp(a.master, b.master, 6);
                if (cmpMaster != 0) {
                    better = cmpMaster > 0;
                } else if (a.hops != b.hops) {
                    better = a.hops < b.hops;
                } else if (hasSchedule != bestHasSchedule) {
                    better = hasSchedule;
                } else if ((active != 0) != (bestActive != 0)) {
                    better = active != 0;
                } else if (active != bestActive) {
                    better = active > bestActive;
                } else {
                    better = a.heardUS > b.heardUS;
                }
            }
        } else if (!better) {
            if ((active != 0) != (bestActive != 0)) better = active != 0;
            else if (active != bestActive) better = active > bestActive;
            else better = p.lastScheduleUS > best->lastScheduleUS;
        }
        if (better) {
            best = &p;
            bestHasElection = hasElection;
            bestHasSchedule = hasSchedule;
            bestActive = active;
        }
    }
    return best;
}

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
        uint16_t mask = 0, awayMask = 0;
        for (unsigned i = 0; i < 16; ++i) {
            if (p.sync.channels[i] == p.channel) mask |= uint16_t(1u << i);
            else if (p.sync.channels[i]) awayMask |= uint16_t(1u << i);
        }
        const uint32_t period = uint32_t(p.sync.awPeriodTU) * 4096;
        if (!mask || !period) continue;
        const uint64_t end = p.lastScheduleUS + uint64_t(p.sync.downCounterTU) * 1024;
        const unsigned next = (p.sync.awCounter / 4 + 1) & 15;
        const uint64_t cycle = uint64_t(period) * 16;
        const auto scheduleEnd = p.lastScheduleUS + visitPeerFreshUS;
        best = {(end % cycle + cycle - uint64_t(next) * period) % cycle,
                until < scheduleEnd ? until : scheduleEnd, period, mask, uint8_t(p.channel), awayMask};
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
