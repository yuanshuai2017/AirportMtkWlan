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

inline bool holdPeerTx(uint8_t wanted, uint8_t physical,
                       uint64_t queuedAt, uint64_t now)
{
    return wanted && wanted != physical && now - queuedAt < peerTxHoldUS;
}
} // namespace MtkAwdl
