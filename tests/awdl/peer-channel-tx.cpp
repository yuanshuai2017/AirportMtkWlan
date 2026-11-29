#include <algorithm>
#include <cassert>
#include <vector>
#include <HAL/MtkAwdlAnnouncement.hpp>
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <HAL/Awdl/AWDLVisitPlan.hpp>

using std::min;
enum { kIOReturnSuccess, kIOReturnBusy, kIOReturnNotReady, kIOReturnBadArgument };
static uint64_t nowUS = 20000000;
static uint64_t clockUS() { return nowUS; }
static const uint8_t dst[] = {2,2,3,4,5,6};

struct AirportItlwm {
    MtkAwdl::AnnouncementCompletions counts{};
    uint8_t physical = 157;
    unsigned submitUS = 0, flushes = 0;
    std::vector<uint8_t> sent;
    bool readAwdlAnnouncementCompletions(MtkAwdl::AnnouncementCompletions &out) { out = counts; return true; }
    int transmitAwdlAnnouncement(const uint8_t *frame, size_t, MtkAwdl::TxKind kind, uint8_t channel, bool) {
        if (physical == 149) assert(frame[0] == 0x08 && kind == MtkAwdl::TxKind::Data);
        assert(channel == physical);
        sent.push_back(channel);
        nowUS += submitUS;
        return kIOReturnSuccess;
    }
    void flushAwdlData() { ++flushes; }
};

struct MtkAWDLInterface {
    struct Observation { uint8_t address[6], channel; unsigned frames; uint64_t lastFrameUS, lastDataRxUS; };
    Observation observedPeers[8]{};
    struct Packet { uint16_t length; uint8_t bytes[64], heldForChannel; uint64_t queuedUS; };
    enum { dataCapacity = 32, kDataResumeLateUS = 4000 };
    Packet dataFrames[dataCapacity]{};
    unsigned dataHead{}, dataQueued{}, dataDoneCount{}, dataAckQueued{}, offchanTxHeld{}, offchanTxFlushed{};
    unsigned dataTxQueued{}, dataEct1Cleared{}, dataRejected{}, visitRequests{};
    uint8_t activeChannel = 157, infraChannel = 157, urgentChannel{}, timingPeer[6]{};
    uint64_t urgentUntil{}, requestedMac = 4;
    uint16_t announcementSequence{};
    uint8_t announcementFrame[2048]{};
    bool visiting{}, dataPumpPending{}, ipv6Enabled = true;
    ItlAWDL::PeerWindowEvidence windowEvidence{};
    ItlAWDL::PeerSchedule peerSchedule{};
    ItlAWDL::PeerPauseState dataPause{};
    ItlAWDL::PeerDataProbe dataProbe{};
    MtkAwdl::RecentDataPeers dataActivity{};
    struct Timer { unsigned delay{}; void setTimeoutUS(unsigned us) { delay = us; } };
    Timer pump, announcement, *dataPump = &pump, *announcementTimer = &announcement;
    const uint8_t *queuedUnicastPeer() const;
    bool isInactive() const { return false; }
    bool autoTimingAllowed() const { return true; }
    void bindTimingPeer(const uint8_t *mac, uint64_t) { memcpy(timingPeer, mac, 6); }
    void setProperty(const char *, unsigned, unsigned) {}
    void refreshChannel(AirportItlwm *c) { activeChannel = c->physical; visiting = activeChannel != infraChannel; }
    void serviceVisitPlan(AirportItlwm *) { ++visitRequests; }
    void serviceData(AirportItlwm *, uint64_t);
    void scheduleDataPump(bool);
    void radioChanged(AirportItlwm *);
    void hear(unsigned i, uint8_t ch, uint64_t at) {
        observedPeers[i] = {{},ch,1,at,0};
        memcpy(observedPeers[i].address, dst, 6);
    }
    void enqueue() {
        auto &p = dataFrames[(dataHead + dataQueued++) % dataCapacity];
        p = {}; p.length = 58; p.queuedUS = nowUS;
        memcpy(p.bytes, dst, 6); memcpy(p.bytes + 6, &requestedMac, 6);
        p.bytes[12] = 0x86; p.bytes[13] = 0xdd;
        auto ip = p.bytes + 14;
        ip[0] = 0x60; ip[5] = 4; ip[6] = 58; ip[7] = 64;
        ip[8] = ip[24] = 0xfe; ip[9] = ip[25] = 0x80; ip[40] = 128;
    }
};
#include "pump.inc"

int main() {
    AirportItlwm radio;
    radio.counts.visitTxUntil = UINT64_MAX;
    radio.counts.visitsAvailable = true;
    MtkAWDLInterface iface;
    auto pump = [&] { iface.dataPumpPending = false; iface.serviceData(&radio, nowUS); };
    auto move = [&](uint8_t ch) { radio.physical = ch; iface.radioChanged(&radio); };
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 15000000);
    iface.enqueue(); pump(); pump();
    assert(iface.dataQueued == 1 && radio.sent.empty() && iface.visitRequests == 1);
    assert(iface.offchanTxHeld == 1 && iface.urgentChannel == 149);
    move(0); assert(!iface.dataPumpPending);
    iface.dataProbe.lastTxUS = nowUS;
    move(149); assert(iface.dataPumpPending && iface.pump.delay == 1);
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 149 && iface.offchanTxFlushed == 1);
    nowUS += ItlAWDL::PeerDataProbe::intervalUS;
    iface.hear(1, 157, nowUS);
    move(157); iface.enqueue(); pump();
    assert(!iface.dataQueued && radio.sent.back() == 157 && iface.offchanTxHeld == 1);
    iface.hear(0, 149, nowUS - 15000000);
    move(149); iface.enqueue(); pump();
    assert(iface.dataQueued == 1 && iface.offchanTxHeld == 2 && !iface.urgentChannel);
    move(157); assert(iface.dataPumpPending); pump();
    assert(!iface.dataQueued && radio.sent.back() == 157 && iface.offchanTxFlushed == 2);
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 15000000);
    iface.enqueue(); pump(); nowUS += 799999; pump();
    assert(iface.dataQueued == 1);
    ++nowUS; pump(); assert(!iface.dataQueued && radio.sent.back() == 157);
    iface.enqueue(); pump(); assert(iface.dataQueued == 1);
    radio.counts.visitsAvailable = false; nowUS += 20000; pump();
    assert(!iface.dataQueued && iface.offchanTxFlushed == 2);
    // Freshly queued away traffic can fill the non-aggregated window without a probe tick.
    radio.counts.visitsAvailable = true;
    radio.counts.peerWcidActive = true;
    radio.counts.peerBaState = MtkAwdl::PeerBaState::Active;
    radio.counts.peerBw = 80;
    memcpy(radio.counts.peerMac, dst, 6);
    move(149);
    for (int rate : {0, 6, 10}) {
        const unsigned limit = rate >= 6 ? 16 : 8;
        radio.counts.txRateIdx = rate;
        radio.counts.dataInFlight = 0;
        iface.dataProbe.lastTxUS = nowUS;
        const auto before = radio.sent.size();
        for (unsigned i = 0; i <= limit; ++i) iface.enqueue();
        pump();
        assert(radio.sent.size() == before + limit && iface.dataQueued == 1);
        radio.counts.dataInFlight = limit;
        pump(); assert(iface.dataQueued == 1);
        --radio.counts.dataInFlight;
        pump(); assert(!iface.dataQueued);
    }
    // The first submission crosses the cutoff. Keep its successor queued across the return.
    radio.counts.dataInFlight = 0;
    radio.submitUS = 1;
    radio.counts.visitTxUntil = nowUS + 1;
    const auto sent = radio.sent.size();
    const auto flushes = radio.flushes;
    iface.enqueue(); iface.enqueue(); pump();
    assert(nowUS == radio.counts.visitTxUntil && radio.sent.size() == sent + 1);
    assert(iface.dataQueued == 1 && radio.flushes == flushes + 1);
    pump(); ++nowUS; pump(); move(0); pump(); move(157); pump();
    assert(iface.dataQueued == 1 && radio.sent.size() == sent + 1);
    move(149); radio.counts.visitTxUntil = nowUS + 100000; pump();
    assert(!iface.dataQueued && radio.sent.size() == sent + 2 && radio.sent.back() == 149);
    iface.hear(0, 6, nowUS);
    assert(!MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 157, false, nowUS));
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 157, true, nowUS) == 6);
}
