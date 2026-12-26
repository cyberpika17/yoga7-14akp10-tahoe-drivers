// hosttest.cpp - checks yogabl_core.h on the build machine, against a simulated AUX engine and panel.
// Not part of the kext. Build: clang++ -std=c++17 -O1 -o hosttest hosttest.cpp ; run: ./hosttest
#include "sim_engine.h"
#include "yogabl_core.h"

static uint32_t s_rd(void *c, uint32_t r) { return ((Sim *)c)->rd(r); }
static void s_wr(void *c, uint32_t r, uint32_t v) { ((Sim *)c)->wr(r, v); }
static void s_delay(void *c, uint32_t us) { ((Sim *)c)->delayUs += us; }
static int fails = 0, checks = 0;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; printf("  FAIL - " __VA_ARGS__); printf("\n"); } } while (0)

static void yoga(Sim &s) {     // the panel of this laptop as read on 2026-12-12
    auto put = [&](uint32_t a, std::initializer_list<int> v) { for (int x : v) s.dpcd[a++] = (uint8_t)x; };
    put(0x000, {0x14, 0x14, 0xc2, 0x01}); put(0x300, {0x00, 0x00, 0x1a, 0x0e, 0x15}); put(0x317, {0x17});
    put(0x400, {0xba, 0x41, 0x59, '4', '0', 'C', 'T', '0', '3'}); put(0x700, {0x05, 0x9b, 0x86, 0x54}); put(0x720, {0x00, 0x01});
}
static uint32_t level(Sim &s) { return s.get(0x320) | (s.get(0x321) << 8) | (s.get(0x322) << 16) | ((uint32_t)s.get(0x323) << 24); }

int main() {
    using namespace ybl;
    const Range R = { 4000, 400000 };
    // ---- scales
    CHECK(R.valid() && !(Range{500, 400000}).valid() && !(Range{4000, 4000}).valid() && !(Range{4000, 3000000}).valid(), "range validation");
    CHECK(levelToMn(R, 0) == 4000 && levelToMn(R, 1024) == 400000 && levelToMn(R, 9999) == 400000, "slider ends: 4 and 400 nits");
    CHECK(levelToMn(R, 512) == 103000, "slider middle = 103 nits (%u)", levelToMn(R, 512));
    bool mono = true, strict = true, round = true; uint32_t prev = 0, worst = 0;
    for (uint32_t l = 0; l <= 1024; l++) {
        uint32_t mn = levelToMn(R, l); if (l && mn < prev) mono = false; if (l >= 2 && mn <= prev) strict = false; prev = mn;
        uint32_t back = mnToLevel(R, mn), d = back > l ? back - l : l - back; if (d > worst) worst = d; if (l >= 2 && back != l) round = false; }
    CHECK(mono && strict, "slider scale never decreases, and every step from position 2 up changes the luminance");
    CHECK(round && worst <= 1, "slider -> luminance -> slider returns the same position from 2 up (below that, 0 and 1 are both 4.000 nits)");
    CHECK(mnToLevel(R, 0) == 0 && mnToLevel(R, 4000) == 0 && mnToLevel(R, 400000) == 1024 && mnToLevel(R, 900000) == 1024, "luminance outside the range clamps");
    CHECK(linearToMn(R, 65535) == 400000 && linearToMn(R, 70000) == 400000 && linearToMn(R, 0) == 4000 && linearToMn(R, 32768) == 200003, "linear scale (%u)", linearToMn(R, 32768));
    CHECK(mnToLinear(R, 400000) == 65535 && mnToLinear(R, 4000) == 655 && mnToLinear(R, 1) == 655 && mnToLinear(R, 999999) == 65535, "luminance -> linear (%u)", mnToLinear(R, 4000));
    bool lmono = true; prev = 0; for (uint32_t l = 0; l <= 65535; l += 5) { uint32_t mn = linearToMn(R, l); if (mn < prev) lmono = false; prev = mn; }
    CHECK(lmono, "linear scale never decreases");
    CHECK(isqrt64(0) == 0 && isqrt64(1) == 1 && isqrt64(1048576) == 1024 && isqrt64(1048575) == 1023 && isqrt64(0xffffffffffffffffull) == 0xffffffffu, "integer square root");

    // ---- one transaction
    {   Sim s; yoga(s); Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[16] = {0};
        CHECK(dpcdRead(io, 0x400, b, 9) == kOk && !memcmp(b, "\xba\x41\x59" "40CT03", 9), "read 9 bytes");
        CHECK(s.transactions == 1 && !s.heldAtEnd() && s.protocolErrors == 0, "one transaction, engine released");
        CHECK(s.log.size() > 4 && s.log[0].k == 'w' && s.log[0].reg == kAuxArb && s.log[0].val == (1u << 16), "starts by requesting the engine");
        CHECK(s.log.back().k == 'w' && s.log.back().reg == kAuxArb && s.log.back().val == (1u << 17), "ends by giving it back");
        const uint8_t w6[6] = {0x90, 0xd0, 0x03, 0x00, 0x32, 0x00};
        CHECK(dpcdWrite(io, 0x320, w6, 6) == kOk && s.writes.size() == 1 && s.writes[0] == "320:90d003003200", "write 6 bytes");
        CHECK(auxXfer(io, 0x90, 0, 0, 0, b) == kBadArg && auxXfer(io, 0x90, 0, 0, 17, b) == kBadArg && auxXfer(io, 0x80, 0, 0, 1, 0) == kBadArg && auxXfer(io, 0x90, 0, 0, 1, 0) == kBadArg, "bad arguments refused");
        CHECK(s.transactions == 2, "and nothing was sent for them");
    }
    {   Sim s; yoga(s); s.readSkipsIndex0 = true; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[16] = {0};
        CHECK(dpcdRead(io, 0x700, b, 4) == kOk && b[0] == 0x05 && b[1] == 0x9b && b[2] == 0x86 && b[3] == 0x54, "read works when the engine does not hand back the reply code");
    }
    {   Sim s; yoga(s); s.replyQueue = {0x20, 0x20, 0x20}; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kOk && b[0] == 0x14 && s.transactions == 4, "three DEFERs, then the answer (%d transactions)", s.transactions);
    }
    {   Sim s; yoga(s); s.replyQueue = {0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20}; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kDefer && s.transactions == 7, "gives up after 7 tries");
    }
    {   Sim s; yoga(s); s.doneAfter = -1; Io io = { &s, s_rd, s_wr, s_delay, 1 }; uint8_t b[4]; const uint8_t w = 1;
        CHECK(dpcdRead(io, 0x000, b, 1) == kNoReply && dpcdWrite(io, 0x32e, &w, 1) == kNoReply && s.transactions == 2, "with tries = 1 a silent panel costs one attempt each (%d)", s.transactions);
        CHECK(s.delayUs < 2 * 21000 + 2000, "and about 20 ms each (%llu us)", (unsigned long long)s.delayUs);
    }
    {   Sim s; yoga(s); s.nackAddr[0x555] = 1; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x555, b, 1) == kNack && s.transactions == 1, "NACK is final, no retry");
    }
    {   Sim s; yoga(s); s.grantAfter = -1; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kNoGrant && s.transactions == 0 && !s.heldAtEnd(), "engine never granted: no request sent, request withdrawn");
        CHECK(s.delayUs >= 7 * 20000 && s.delayUs < 7 * 21000 + 7 * 600, "waits are bounded (%llu us)", (unsigned long long)s.delayUs);
    }
    {   Sim s; yoga(s); s.doneAfter = -1; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kNoReply && !s.heldAtEnd(), "no completion: engine given back");
    }
    {   Sim s; yoga(s); s.errQueue = {1u << 7, 1u << 8}; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kOk && s.transactions == 3, "a timeout flag and a receive error are retried");
    }
    {   Sim s; yoga(s); s.shortBy = 2; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[8] = {9, 9, 9, 9, 9, 9, 9, 9};
        CHECK(dpcdRead(io, 0x400, b, 6) == kRxError && b[0] == 9, "a short answer is an error and the buffer is left alone");
    }
    {   Sim s; yoga(s); s.noReplyBytes = true; Io io = { &s, s_rd, s_wr, s_delay, 0 }; uint8_t b[4];
        CHECK(dpcdRead(io, 0x000, b, 1) == kNoReply, "empty reply = no reply");
    }
    // ---- the panel
    {   Sim s; yoga(s); Io io = { &s, s_rd, s_wr, s_delay, 0 }; Panel p;
        CHECK(probePanel(io, p) && p.usable() && p.oled && p.amdOui && !p.controlOn && p.millinits == 0, "this laptop's panel is recognised");
        CHECK(!strcmp(p.name, "40CT03") && p.dpcdRev == 0x14 && p.edpRev == 5 && p.sinkCaps == 0x17 && p.sinkOui[0] == 0xba, "identity read");
        CHECK(s.writes.empty(), "recognising it writes nothing");
        CHECK(prepareControl(io) == kOk && s.writes.empty(), "nothing to prepare on this panel");
        CHECK(applyMillinits(io, 250000, 50) == kOk && level(s) == 250000 && s.get(0x324) == 50 && s.get(0x32e) == 1, "250 nits applied and verified");
        CHECK(s.writes.size() == 2 && s.writes[0] == "320:90d003003200" && s.writes[1] == "32e:01", "the same two writes as the live test on 2026-12-12");
        Panel q; CHECK(probePanel(io, q) && q.controlOn && q.millinits == 250000, "state read back");
    }
    {   Sim s; yoga(s); s.dpcd[0x721] = 0x81; Io io = { &s, s_rd, s_wr, s_delay, 0 };
        CHECK(prepareControl(io) == kOk && s.get(0x721) == 0x01, "VESA luminance bit cleared, the rest kept");
    }
    {   Sim s; yoga(s); s.dpcd[0x302] = 0; s.needOuiFor3xx = true; Io io = { &s, s_rd, s_wr, s_delay, 0 }; Panel p;
        CHECK(probePanel(io, p) && s.writes.size() == 1 && s.writes[0] == "300:00001a" && p.sinkCaps == 0x17, "missing source id is written, then the caps are readable");
    }
    {   Sim s; yoga(s); s.dpcd[0x317] = 0x02; Io io = { &s, s_rd, s_wr, s_delay, 0 }; Panel p;
        CHECK(!probePanel(io, p) && p.answered && !p.usable(), "a panel without AUX brightness is not taken");
    }
    {   Sim s; Io io = { &s, s_rd, s_wr, s_delay, 0 }; s.doneAfter = -1; Panel p;
        CHECK(!probePanel(io, p) && !p.answered, "a silent panel is not taken");
    }
    {   Sim s; yoga(s); s.nackAddr[0x32e] = 1; Io io = { &s, s_rd, s_wr, s_delay, 0 };
        CHECK(applyMillinits(io, 100000, 50) == kNack, "a refused control write is reported");
    }
    {   Sim s; yoga(s); s.readSkipsIndex0 = true; s.replyQueue = {0x20}; Io io = { &s, s_rd, s_wr, s_delay, 0 };
        CHECK(applyMillinits(io, 100000, 50) == kOk && level(s) == 100000, "a hidden DEFER on the level write is caught by the read-back and repeated");
    }
    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
