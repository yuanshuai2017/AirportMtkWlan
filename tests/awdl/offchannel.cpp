#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <vector>
#include "MtkMwxOffchannel.hpp"
using MwxOffchannel::Phase;
using std::min;
#define __packed __attribute__((packed))
#define __aligned(x) __attribute__((aligned(x)))
#define IEEE80211_ADDR_LEN 6
#define IEEE80211_NWID_LEN 32
#include "if_mwxreg.h"
#define MTK_NATIVE_AWDL 1
#define AIRPORT_WCL 1
#define __IO80211_TARGET __MAC_26_0
#ifndef __MAC_26_0
#define __MAC_26_0 260000
#endif
enum { MWX_HW_MT7922 = 1, IEEE80211_M_STA = 2, IEEE80211_S_RUN = 3,
       IFF_RUNNING = 1, LINK_STATE_UP = 1, IEEE80211_CHAN_5GHZ = 1,
       IEEE80211_CHAN_DFS = 2, IEEE80211_CHAN_PASSIVE = 4, MWX_FLAG_SCANNING = 1, MWX_FLAG_BGSCAN = 2 };
struct ieee80211_channel { int ic_freq, ic_flags; };
#define IEEE80211_CHAN_ANYC ((ieee80211_channel*)-1)
struct Node { ieee80211_channel *ni_chan; };
struct If { int if_flags = IFF_RUNNING, if_link_state = LINK_STATE_UP, if_snd = 0; };
struct Ic {
    int ic_state = IEEE80211_S_RUN, ic_opmode = IEEE80211_M_STA;
    If ic_if;
    bool ic_wcl_scan_requested = false;
    Node *ic_bss;
    ieee80211_channel ic_channels[256]{}, *ic_ibss_chan;
};
struct mwx_softc {
    MwxOffchannel::State sc_offchan{};
    Ic sc_ic{};
    Node node{&sc_ic.ic_channels[157]};
    int sc_hwtype = MWX_HW_MT7922, sc_ns_state = IEEE80211_S_RUN, sc_flags = 0;
    bool sc_awdl_dev_active = true, sc_awdl_peer_busy = false, sc_fw_loaded = true, sc_memh = true;
    bool sc_detaching = false, sc_suspended = false, sc_sys_suspended = false, sc_resetting = false;
    uint64_t sc_awdl_peer_retry_us = 0, sc_offchan_late_until[16]{};
    bool sc_awdl_want_dev = true;
    uint32_t sc_offchan_filter_bits = 0;
    uint16_t sc_offchan_late_mask = 0;
    struct { int mcu_done; } sc_mcu_wait[16]{};
    bool sc_offchan_pm_done = false, sc_offchan_ack = false, sc_offchan_tag_pm = false;
    unsigned sc_offchan_pm_index = 0;
    struct { unsigned mt_nfree = 64 - MT_PACKET_ID_FIRST, mt_count = 64; } sc_txwi;
    struct { unsigned dataInFlight = 0; } sc_awdl_completions;
    struct { uint8_t antenna_mask = 3, num_streams = 2; } sc_capa;
    void *sc_awdl_controller = this;
    uint8_t sc_awdl_mac[6] = {2,1,2,3,4,5};
    mwx_softc() {
        sc_ic.ic_bss = &node;
        for (unsigned ch : {44,149,157}) sc_ic.ic_channels[ch] = {int(5000 + 5*ch), IEEE80211_CHAN_5GHZ};
        sc_ic.ic_channels[6] = {2437,0};
        sc_offchan.syncEnabled = sc_offchan.enabled = true; sc_offchan.home = 157;
        sc_offchan.homeMs = 250; sc_offchan.dwellMs = 60;
        std::fill_n(sc_offchan.slots,16,149);
    }
};
struct Command { int cmd, seq; uint8_t bytes[76]; };
struct Simulation {
    uint64_t now = 1000000, moveUS = 457;
    uint32_t savedFilter = UINT32_MAX, rf = savedFilter;
    bool retainPmSlot = false, expectOpen = false;
    std::vector<uint32_t> returnFilters;
    unsigned nulls[2]{}, resumes = 0, waits = 0;
    bool pmAck = true, noAck = false, preempt = false;
    std::vector<int> errors, timing, channels;
    std::vector<Command> commands;
};
static Simulation sim;
uint64_t mwx_now_us() { return sim.now; }
int ieee80211_mhz2ieee(int freq, int) { return freq == 2437 ? 6 : (freq - 5000)/5; }
int ieee80211_chan2ieee(Ic *, ieee80211_channel *c) { return ieee80211_mhz2ieee(c->ic_freq,0); }
void mwx_node_chan_width(Node *, uint8_t *w, uint8_t *c) { *w = CMD_CBW_80MHZ; *c = 155; }
int mwx_mcu_send_msg(mwx_softc *sc, int cmd, void *bytes, size_t size, int *seq) {
    assert(size == 76);
    *seq = int(sim.commands.size()) + 1;
    Command c{cmd,*seq,{}}; memcpy(c.bytes,bytes,size); sim.commands.push_back(c);
    if (sc->sc_offchan.phase == Phase::Leaving && cmd == MCU_EXT_CMD_CHANNEL_SWITCH)
        sim.returnFilters.push_back(sim.rf);
    sim.rf = 0;
    return 0;
}
int mwx_mcu_wait_resp_int(mwx_softc *, int, int seq, uint32_t *, bool reset, int ms) {
    assert(!reset && ms == 500);
    ++sim.waits;
    const int error = unsigned(seq) <= sim.errors.size() ? sim.errors[seq-1] : 0;
    sim.now += error == ETIMEDOUT ? 500000 : sim.moveUS;
    return error;
}
int mwx_awdl_send_command(mwx_softc *, int, void *, size_t, const char *) { assert(false); return 1; }
int mwx_mcu_send_wait(mwx_softc *, int, void *, size_t) { assert(false); return 1; }
int mwx_send_null_pm(mwx_softc *sc, int pm) {
    assert(bool(pm) == sc->sc_offchan_tag_pm);
    if (pm) {
        sc->sc_offchan_pm_done = !sim.noAck;
        sc->sc_offchan_ack = sim.pmAck;
        if (sim.retainPmSlot) --sc->sc_txwi.mt_nfree;
    }
    else assert(sc->sc_offchan.phase == Phase::Home && sc->sc_ic.ic_if.if_snd);
    ++sim.nulls[pm];
    return 0;
}
void tsleep_nsec(void *ident, int, const char *, uint64_t ns) {
    auto *v = static_cast<MwxOffchannel::State *>(ident);
    if (sim.preempt && v->phase == Phase::Away) { v->cancelled = true; sim.now += 100; }
    else sim.now += ns / 1000;
}
uint32_t mwx_read(mwx_softc *, int) { return sim.rf; }
void mwx_write(mwx_softc *, int, uint32_t rf) { sim.rf = rf; }
void mwx_set(mwx_softc *, int, uint32_t bits) { sim.rf |= bits; }
void mt7921_mac_set_timing(mwx_softc *, uint8_t ch) {
    constexpr auto bits = MT_WF_RFCR_DROP_OTHER_BSS | MT_WF_RFCR_DROP_A3_BSSID |
        MT_WF_RFCR_DROP_A3_MAC | MT_WF_RFCR_DROP_A2_BSSID | MT_WF_RFCR_DROP_MCAST | MT_WF_RFCR_DROP_BCAST |
        MT_WF_RFCR_DROP_MCAST_FILTERED;
    const auto visitBit = sim.expectOpen && ch == 149 ? MT_WF_RFCR_DROP_OTHER_UC : 0;
    assert(sim.rf == (sim.savedFilter & ~(bits | visitBit)));
    sim.timing.push_back(ch);
}
void ifq_set_oactive(int *q) { *q = 1; }
void ifq_clr_oactive(int *q) { *q = 0; }
void mwx_start(If *ifp) { assert(!ifp->if_snd); ++sim.resumes; }
void wakeup(void *) {}
void mtkAwdlChannelChanged(void *sc) {
    auto &s = *static_cast<mwx_softc *>(sc);
    assert(s.sc_ic.ic_if.if_snd == (s.sc_offchan.phase != Phase::Home));
    auto &v = s.sc_offchan;
    assert(v.windowChannel() == (v.phase == Phase::Entering || v.phase == Phase::Away ? v.away : v.home));
    sim.channels.push_back(v.physical());
}
void mwx_offchan_publish(mwx_softc *) {}
struct Mbuf { uint8_t bytes[96]{}; unsigned skip = 0; size_t len = 0; };
using mbuf_t = Mbuf *;
#define mtod(m,t) reinterpret_cast<t>((m)->bytes + (m)->skip)
#define IEEE80211_FC1_ORDER 0x80
size_t mbuf_len(mbuf_t m) { return m->len - m->skip; }
void m_adj(mbuf_t m, unsigned n) { m->skip += n; }
static unsigned delivered, discarded;
void m_freem(mbuf_t) { ++discarded; }
void mwx_awdl_rx_deliver(mwx_softc *, mbuf_t m, uint8_t channel) {
    auto *f = mtod(m, uint8_t *);
    assert(channel == 149 && f[0] == 8 && f[1] == 0 && f[10] == 2 && f[24] == 0xaa);
    ++delivered;
}
#include "radio.inc"
#include "accounting.inc"

static void visitAccounting() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    v.clearManagement();
    Txwi old{};
    for (auto phase : {Phase::Home, Phase::Away}) {
        v.phase = phase;
        v.away = 149;
        for (auto tag : {MwxAwdlTx::Sync, MwxAwdlTx::Service, MwxAwdlTx::VerifiedService,
                         MwxAwdlTx::BaAction, MwxAwdlTx::BaRequest, MwxAwdlTx::Data,
                         MwxAwdlTx::GroupData, MwxAwdlTx::None}) {
            assign(&sc, &old, tag);
            bool data = tag == MwxAwdlTx::Data || tag == MwxAwdlTx::GroupData;
            assert(sc.sc_awdl_completions.dataInFlight == unsigned(data));
            assert(v.awayMgmtInFlight == unsigned(phase == Phase::Away && !data && tag != MwxAwdlTx::None));
            release(&sc, &old);
            assert(!old.mt_awdl_mgmt_visit && !v.awayMgmtInFlight && !sc.sc_awdl_completions.dataInFlight);
        }
    }
    assign(&sc, &old, MwxAwdlTx::BaAction);
    v.clearManagement();
    Txwi current{};
    assign(&sc, &current, MwxAwdlTx::Sync);
    release(&sc, &old);
    assert(v.awayMgmtInFlight == 1);
    release(&sc, &current);
    assert(!v.awayMgmtInFlight);
}

static void schedule() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    MwxOffchannel::Visit visit{};
    auto due = [&] { return mwx_offchan_due(&sc, visit); };
    sim.now = 16 * 65536;
    v.homeSince = sim.now - 99999;
    assert(!due());
    --v.homeSince;
    v.slots[2] = 44;
    assert(due() && visit.channel == 149 && visit.end == sim.now + 2*65536 - 15000);
    v.lastHomeData = sim.now - 499999;
    assert(!due()); --v.lastHomeData;
    assert(due());
    for (auto p : {&sc.sc_detaching,&sc.sc_suspended,&sc.sc_resetting,&sc.sc_ic.ic_wcl_scan_requested,&sc.sc_awdl_peer_busy}) {
        *p = true; assert(!due()); *p = false;
    }
    sc.sc_hwtype = 0; assert(!due()); sc.sc_hwtype = MWX_HW_MT7922;
    sc.sc_awdl_peer_retry_us = sim.now + 1; assert(!due()); sc.sc_awdl_peer_retry_us = 0;
    v.homeSince = sim.now - 250000;
    v.slots[0] = 6; assert(!due());
    v.twoGHz = true; assert(due() && visit.channel == 6);
    v.slots[0] = 44; assert(due() && visit.channel == 44);
    sc.sc_ic.ic_channels[44].ic_flags |= IEEE80211_CHAN_PASSIVE; assert(!due());
    v.slots[0] = 0; assert(!due());
    v.slots[0] = 157; assert(!due());
}
static void visit(mwx_softc &sc, uint8_t target, uint64_t remaining = 150000) {
    MwxVisitRadio radio{&sc};
    const auto resumes = sim.resumes;
    sc.sc_offchan.visit(radio,{157,CMD_CBW_80MHZ,155},{target,sim.now+remaining,60,250,false});
    assert(sc.sc_offchan.phase == Phase::Home && sim.resumes == resumes + 1 && !sc.sc_ic.ic_if.if_snd);
}
static void visitFilter() {
    for (bool open : {false, true}) {
        for (bool initiallySet : {false, true}) {
            for (int error : {0, ETIMEDOUT}) {
                sim = {};
                mwx_softc sc;
                sc.sc_offchan.openUnicast = open;
                if (!initiallySet) sim.savedFilter = sim.rf &= ~MT_WF_RFCR_DROP_OTHER_UC;
                sim.errors = {error, ETIMEDOUT, 0};
                sim.preempt = true;
                sim.expectOpen = open && !error;
                visit(sc,149);
                assert(sim.returnFilters.size() == 2);
                for (uint32_t rf : sim.returnFilters)
                    assert(bool(rf & MT_WF_RFCR_DROP_OTHER_UC) == initiallySet);
                assert(bool(sim.rf & MT_WF_RFCR_DROP_OTHER_UC) == initiallySet);
                assert(!(sc.sc_offchan_filter_bits & MT_WF_RFCR_DROP_OTHER_UC));
            }
        }
    }
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    v.away = 149;
    uint8_t frame[10]{};
    for (auto phase : {Phase::Entering, Phase::Away, Phase::Leaving, Phase::Home}) {
        v.phase = phase;
        memcpy(frame + 4, sc.sc_awdl_mac, 6);
        assert(!v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac));
        frame[9] ^= 1;
        assert(v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac) == (phase != Phase::Home));
        assert(!v.foreignReceiver(157, frame, sizeof(frame), sc.sc_awdl_mac));
        frame[4] |= 1;
        assert(!v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac));
    }
    sim = {};
}
static void adaptivePacing() {
    constexpr uint64_t period = 65536, lead = 10000;
    const auto boundary = 32 * period;
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    memset(v.slots, 0, sizeof(v.slots));
    v.slots[0] = 149;
    MwxOffchannel::Visit request{};
    auto due = [&](uint64_t t) { sim.now = t; return mwx_offchan_due(&sc, request); };
    v.homeSince = boundary - lead - 250000;
    assert(!due(boundary - lead - 1));
    assert(due(boundary - lead));
    assert(request.channel == 149 && request.dwellMs == 60 && request.homeMs == 250);
    assert(request.end == boundary + period - lead - 5000);
    ++v.homeSince;
    assert(!due(boundary - lead));
    v.slots[1] = v.slots[2] = 149;
    v.homeSince = boundary - lead - 100000;
    assert(due(boundary - lead));
    assert(request.dwellMs == 400 && request.homeMs == 100);
    assert(request.end == boundary + 3 * period - lead - 5000);
    assert(due(boundary + 2 * period) && request.dwellMs == 400);
    assert(!due(boundary + 3 * period - lead));
    v.dwellTuned = v.homeTuned = true;
    v.homeMs = 400; v.dwellMs = 35;
    assert(!due(boundary));
    v.homeSince = boundary - 400000;
    assert(due(boundary) && request.dwellMs == 35 && request.homeMs == 400);
    v.dwellTuned = v.homeTuned = false;
    v.dwellMs = 60; v.homeMs = 250;
    memset(v.slots, 0, sizeof(v.slots));
    v.urgentUntil = boundary + 800000; v.urgentChannel = 44;
    assert(due(boundary) && request.channel == 44 && request.dwellMs == 300 && request.homeMs == 100);
    assert(!due(v.urgentUntil));
    v.syncEnabled = false;
    assert(!due(boundary));
    v.syncEnabled = true;
    v.noteAwayData(149, boundary);
    assert(due(boundary + 1999999) && request.channel == 149 && request.dwellMs == 300);
    assert(!due(boundary + 2000000));
    v.lastHomeData = boundary;
    assert(!due(boundary + 499999));
    assert(due(boundary + 500000));
    v.noteAwayData(6, boundary);
    assert(!due(boundary + 800000));
    v.twoGHz = true;
    assert(due(boundary + 800000) && request.channel == 6);
    // At 8.7 ms per move, both switches complete before their destination boundary.
    sim = {}; sim.now = boundary - lead;
    v.slots[0] = v.slots[1] = 149;
    v.lastHomeData = 0;
    assert(due(sim.now));
    sim.moveUS = 8700;
    MwxVisitRadio radio{&sc};
    v.visit(radio, {157,CMD_CBW_80MHZ,155}, request);
    assert(v.enterTime.last == 8700 && v.returnTime.last == 8700);
    assert(sim.now == boundary + 2 * period - lead - 5000 + 8700);
    assert(v.homeSince == sim.now && v.phase == Phase::Home);

    // A first unicast in an isolated discovery slot can sustain the same visit.
    v.slots[1] = 0;
    v.urgentUntil = v.lastAwayData = 0;
    const auto idle = v.plan(boundary);
    assert(!idle.active);
    v.phase = Phase::Away; v.away = 149; v.awaySince = boundary;
    v.latestReturn = boundary + v.maxVisitUS - v.returnMarginUS;
    v.applyPlan(idle);
    assert(v.visitEnd == boundary + period - 15000);
    v.noteAwayData(149, boundary + 1000);
    assert(v.activeVisit && v.visitEnd == boundary + 300000);
    v.noteAwayData(149, boundary + 299999);
    assert(v.visitEnd == boundary + 300000 && v.txUntil() == boundary + 285000);
    v.cancelled = true;
    assert(!v.txUntil());
    v.cancelled = false;
    v.phase = Phase::Leaving;
    assert(!v.txUntil());
}

static void dataRuns() {
    constexpr uint64_t period = 65536, lead = 10000, move = 8700;
    const uint64_t boundary = 32 * period;
    const uint8_t slots[16] = {149,149,149,149,149,149,157,157,6,149,149,149,149,149,157,157};
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    memcpy(v.slots, slots, sizeof(slots));
    MwxVisitRadio radio{&sc};
    MwxOffchannel::Visit request{};
    sim = {};
    sim.moveUS = move;
    for (unsigned first : {0, 9}) {
        const uint64_t start = boundary + first * period;
        const unsigned count = first == 0 ? 6 : 5;
        const auto end = start + count * period;
        sim.now = start - lead;
        assert(mwx_offchan_due(&sc, request) && request.channel == 149 && request.dwellMs == 400);
        assert(request.end == end - v.returnMarginUS);
        v.visit(radio, {157,CMD_CBW_80MHZ,155}, request);
        assert(v.phase == Phase::Home && sim.now == v.homeSince);
        const auto leave = std::min(end, start - lead + 400000) - v.returnMarginUS;
        assert(sim.now == leave + move && sim.now < end);
        assert(v.awaySince == start - lead + move && leave - v.awaySince > (count - 1) * period);
        v.noteAwayData(149, leave);
        v.urgentChannel = 149; v.urgentUntil = sim.now + 800000;
        sim.now = v.homeSince + 100000;
        assert(!mwx_offchan_due(&sc, request));
        sim.now = end + 2 * period - lead - 1;
        assert(!mwx_offchan_due(&sc, request));
    }
}

static void demandBetweenRuns() {
    constexpr uint64_t period = 65536, boundary = 32 * period;
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    memset(v.slots, 0, sizeof(v.slots));
    v.slots[7] = v.slots[8] = 149;
    v.urgentChannel = 44;
    v.urgentUntil = boundary + 800000;
    MwxOffchannel::Visit request{};
    assert(v.due(boundary, request));
    assert(request.channel == 44 && request.dwellMs == 300);
    const auto cutoff = boundary + 7 * period - v.returnMarginUS - 100000 - 10000;
    assert(request.end == cutoff && !v.due(cutoff, request));
    v.slots[3] = v.home;
    assert(v.due(boundary, request) && request.end == boundary + 3 * period - v.returnMarginUS);
    assert(!v.due(boundary + 3 * period, request));
    v.slots[7] = v.slots[8] = 0;
    assert(v.due(boundary, request) && request.end == boundary + 3 * period - v.returnMarginUS);
    assert(!v.due(boundary + 3 * period, request));
}

static void command(unsigned n, int cmd, unsigned primary, unsigned center, unsigned width) {
    auto &c = sim.commands.at(n);
    bool path = cmd == MCU_EXT_CMD_SET_RX_PATH;
    assert(c.cmd == cmd && c.bytes[0] == primary && c.bytes[1] == center && c.bytes[2] == width);
    assert(c.bytes[3] == 2 && c.bytes[4] == (path ? 3 : 2) && c.bytes[5] == (path ? 0 : 9));
    assert(c.bytes[10] == (primary <= 14 ? 0 : 1) && c.bytes[17] == width && c.bytes[18] == center);
}
int main() {
    visitAccounting();
    schedule();
    adaptivePacing();
    dataRuns();
    demandBetweenRuns();
    visitFilter();
    mwx_softc rx; rx.sc_offchan.away = 149;
    for (uint8_t order : {0,0x80}) {
        Mbuf m; m.len = 90; auto *f = m.bytes;
        const uint8_t bssid[] = {0,0x25,0,0xff,0x94,0x73};
        memcpy(f+16,bssid,6); f[0] = 0x88; f[1] = order; f[10] = 2;
        auto *sub = f + 26 + (order ? 4 : 0); sub[0] = 0x33; sub[6] = 2; sub[14] = 0xaa;
        if (order) memcpy(sub, rx.sc_awdl_mac, 6);
        assert(!rx.sc_offchan.lastAwayData);
        assert(!mwx_offchan_split(&rx,&m,157));
        assert(mwx_offchan_split(&rx,&m,149));
    }
    assert(delivered == 2 && !discarded && rx.sc_offchan.rx == 2 && rx.sc_offchan.localDataRx == 1);
    Mbuf foreign; foreign.len = 90;
    foreign.bytes[0] = 0x88; foreign.bytes[17] = 0x25;
    foreign.bytes[19] = 0xff; foreign.bytes[20] = 0x94; foreign.bytes[21] = 0x73;
    foreign.bytes[26] = 4;
    assert(mwx_offchan_split(&rx, &foreign, 149) && discarded == 1 && delivered == 2);
    assert(rx.sc_offchan.lastAwayData == sim.now && rx.sc_offchan.lastAwayChannel == 149);
    for (uint8_t target : {149,44,6}) {
        sim = {}; mwx_softc sc;
        sc.sc_offchan.twoGHz = target == 6;
        visit(sc,target);
        assert(sim.channels == std::vector<int>({0,target,0,157}));
        assert(sim.timing == std::vector<int>({target,157}));
        assert(sim.nulls[0] == 1 && sim.nulls[1] == 1);
        unsigned i = 0;
        if (target == 6) command(i++,MCU_EXT_CMD_SET_RX_PATH,target,target,0);
        command(i++,MCU_EXT_CMD_CHANNEL_SWITCH,target,target,0);
        if (target == 6) command(i++,MCU_EXT_CMD_SET_RX_PATH,157,155,CMD_CBW_80MHZ);
        command(i++,MCU_EXT_CMD_CHANNEL_SWITCH,157,155,CMD_CBW_80MHZ);
        assert(i == sim.waits && sim.now == 1060000 + 457*i);
        assert(sc.sc_offchan.enterTime.last == i/2*457 && sc.sc_offchan.returnTime.minimum == i/2*457);
    }
    for (bool missing : {false,true}) {
        sim = {}; mwx_softc sc; sim.noAck = missing; sim.pmAck = false;
        visit(sc,149);
        assert(sim.commands.empty() && sc.sc_offchan.pmFail == 1 && sim.nulls[0] == 1);
        assert(sim.now == (missing ? 1008000 : 1000000));
        assert(sc.sc_offchan.lastErr == unsigned(missing ? ETIMEDOUT : EIO));
        assert(sc.sc_offchan.retryAfter == sim.now + 100000);
    }
    sim = {}; mwx_softc busy;
    busy.sc_awdl_completions.dataInFlight = 1; visit(busy,149);
    assert(sim.commands.empty() && !sim.nulls[1] && sim.now == 1005000);
    assert(busy.sc_offchan.lastErr == EBUSY && busy.sc_offchan.retryAfter == sim.now + 100000);
    sim = {}; mwx_softc returning;
    MwxVisitRadio drain{&returning};
    returning.sc_offchan.phase = Phase::Leaving;
    --returning.sc_txwi.mt_nfree;
    assert(drain.drain() == 0 && sim.now == 1000000);
    returning.sc_offchan.awayMgmtInFlight = 1;
    assert(drain.drain() == EBUSY && sim.now == 1005000);
    returning.sc_offchan.phase = Phase::Entering;
    assert(drain.drain() == 0);
    returning.sc_offchan.phase = Phase::Leaving;
    returning.sc_offchan.awayMgmtInFlight = 0;
    assert(drain.drain() == 0);

    sim = {}; mwx_softc leaked;
    --leaked.sc_txwi.mt_nfree;
    assert(leaked.sc_txwi.mt_nfree + MT_PACKET_ID_FIRST == leaked.sc_txwi.mt_count - 1);
    sim.savedFilter = sim.rf = UINT32_MAX & ~MT_WF_RFCR_DROP_OTHER_UC;
    visit(leaked,149); sim.now += 250000; visit(leaked,149);
    assert(leaked.sc_offchan.enters == 2 && leaked.sc_offchan.returns == 2 && !leaked.sc_offchan.fails);
    sim = {}; sim.retainPmSlot = true;
    bool sent;
    MwxVisitRadio pm{&leaked};
    assert(!pm.pm1(sent) && sent && sim.now == 1002000);
    leaked.sc_awdl_completions.dataInFlight = 1;
    assert(pm.pm1(sent) == ETIMEDOUT && sim.now == 1010000);
    sim = {}; mwx_softc failed; sim.errors = {ETIMEDOUT,0}; visit(failed,149);
    assert(failed.sc_offchan.enterTime.maximum == 500000 && failed.sc_offchan_late_mask == 2);
    assert(sim.commands.size() == 2 && sim.timing == std::vector<int>({149,157}) && sim.nulls[0]);
    assert(!failed.sc_offchan.paused && failed.sc_offchan.retryAfter == sim.now + 500000);
    for (int retry : {0,ETIMEDOUT}) {
        sim = {}; mwx_softc ret; sim.errors = {0,ETIMEDOUT,retry}; visit(ret,149);
        assert(sim.commands.size() == 3 && ret.sc_offchan.paused && ret.sc_offchan.lastErr == ETIMEDOUT);
        assert(ret.sc_offchan.returns == unsigned(!retry) && sim.nulls[0]);
        assert(sim.timing == std::vector<int>({149,157,157}));
    }
    sim = {}; mwx_softc band; sim.errors = {ETIMEDOUT,0,0};
    visit(band,6);
    assert(sim.commands.size() == 3 && band.sc_offchan.returns == 1 && !band.sc_offchan.enters);
    command(0,MCU_EXT_CMD_SET_RX_PATH,6,6,0);
    command(1,MCU_EXT_CMD_SET_RX_PATH,157,155,CMD_CBW_80MHZ);
    command(2,MCU_EXT_CMD_CHANNEL_SWITCH,157,155,CMD_CBW_80MHZ);
    mwx_offchan_release_filter(&band);
    assert(sim.rf == UINT32_MAX && !band.sc_offchan_filter_bits);
    sim = {}; mwx_softc cancel; sim.preempt = true; visit(cancel,149);
    assert(sim.now == 1001014 && cancel.sc_offchan.returns == 1);
    sim = {}; mwx_softc shortRun; visit(shortRun,149,25000);
    assert(sim.now == 1025457);
}
