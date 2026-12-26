// Runs the driver's hardware sequence and arithmetic (yogamic_core.h) against a simulated controller.
// clang++ -std=c++17 -O1 -fsanitize=address,undefined hosttest.cpp && ./a.out      SPDX-License-Identifier: MIT
#include "yogamic_core.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
using namespace yogamic;

static int checks, fails;
#define CHECK(c, ...) do { checks++; bool ok_ = (c); if (!ok_) fails++; printf("%s ", ok_ ? "ok  " : "FAIL"); printf(__VA_ARGS__); printf("\n"); } while (0)

struct Sim {                                           // time passes only in delays
    std::map<uint32_t, uint32_t> reg;
    double us = 0, dmaSince = 0, ppm = 0;
    uint32_t pg = 2, pgAfter = 3, stepBytes = 64;
    bool dead = false, pgStuck = false, resetStuck = false, noStart = false, noStop = false, lostPte = false, freeze = false;
    bool dma = false;
    uint64_t counter0 = 0, written = 0;
    std::vector<uint8_t> mem = std::vector<uint8_t>(1 << 20, 0xEE);  // "physical" 1 MB at 0x7A000000
    static constexpr uint64_t phys = 0x7A000000;
    unsigned accessBeforePower = 0, badDma = 0;

    void run()
    {
        if (!dma || freeze) return;
        uint64_t want = (uint64_t)((us - dmaSince) * 48000.0 * (1 + ppm * 1e-6) / 1e6) * 8 / stepBytes * stepBytes;
        for (; written < want; written += 4) {
            uint32_t off = (uint32_t)(written % reg[RX_RINGBUFSIZE]), pte = SCRATCH_REG_0 + off / 4096 * 8;
            uint64_t pa = (((uint64_t)(reg[pte + 4] & 0x7fffffff)) << 32) | reg[pte];
            pa += off % 4096;
            if (!(reg[pte + 4] & 0x80000000u) || pa < phys || pa + 4 > phys + mem.size()) { badDma++; continue; }
            uint32_t v = (uint32_t)(written / 4);
            memcpy(&mem[pa - phys], &v, 4);
        }
    }
    uint32_t rd(uint32_t o)
    {
        run();
        if (dead) return 0xffffffffu;
        if (pg && o != PGFSM_STATUS) accessBeforePower++;
        uint64_t c = counter0 + written;
        switch (o) {
        case PGFSM_STATUS: if (pg == 1 && !pgStuck && !--pgAfter) pg = 0; return pg;
        case RX_LINEAR_HIGH: return (uint32_t)(c >> 32);
        case RX_LINEAR_LOW: return (uint32_t)c;
        case PDM_DMA_ENABLE: return dma ? 3 : 0;
        case SOFT_RESET: return resetStuck ? 0x00020002 : reg[o] ? 0x00010001 : 0;
        }
        return reg.count(o) ? reg[o] : 0;
    }
    void wr(uint32_t o, uint32_t v)
    {
        run();
        if (dead) return;
        if (o == PGFSM_CONTROL) { if (v == 0x1f && pg) pg = 1; return; }
        if (pg) accessBeforePower++;
        if (o == SOFT_RESET && v && !resetStuck) { uint32_t pins = reg[PIN_CONFIG]; reg.clear(); reg[PIN_CONFIG] = pins; dma = false; counter0 = written = 0; }
        if (o == PDM_DMA_ENABLE) {
            if ((v & 1) && !dma && !noStart && reg[PDM_ENABLE] == 1 && reg[WOV_CLK_CTRL] == 7) { dma = true; dmaSince = us; written = 0; }
            if (!(v & 1) && !noStop) dma = false;
            return;
        }
        if (lostPte && o == SCRATCH_REG_0 + 24) return;
        reg[o] = v;
    }
};
static uint32_t s_rd(void *c, uint32_t o) { return ((Sim *)c)->rd(o); }
static void s_wr(void *c, uint32_t o, uint32_t v) { ((Sim *)c)->wr(o, v); }
static void s_delay(void *c, uint32_t us) { ((Sim *)c)->us += us; }
static Io ioOf(Sim &s) { return Io{ &s, s_rd, s_wr, s_delay }; }

// Early stamps would make CoreAudio read samples that are not there yet: they must stay within the driver's input
// offset (512 frames). Late ones only add delay; a quarter of the ring keeps far from being overwritten.
static const double kEarlyNs = 512 * 1e9 / kRate, kLateNs = kRingFrames / 4 * 1e9 / kRate;
static void pagesAt(uint64_t p[kPages], uint64_t base) { for (uint32_t i = 0; i < kPages; i++) p[i] = base + i * 4096; }

// run a capture and return the wrap stamps; `late(i)` = extra delay of poll i in us
template <class F> static std::vector<uint64_t> capture(Sim &s, double seconds, F late, Clock &c)
{
    Io io = ioOf(s); uint64_t pg[kPages], base; pagesAt(pg, Sim::phys + 0x10000);
    std::vector<uint64_t> out;
    if (powerUp(io) || startCapture(io, pg, &base)) return out;
    c.begin(base, (uint64_t)(s.us * 1000));
    double end = s.us + seconds * 1e6;
    for (int i = 0; s.us < end; i++) {
        s.us += 10000 + late(i);
        uint64_t st[8]; unsigned n = c.update(byteCount(io), (uint64_t)(s.us * 1000), st, 8);
        for (unsigned k = 0; k < n; k++) out.push_back(st[k]);
    }
    return out;
}

int main()
{
    uint64_t pg[kPages], base;
    pagesAt(pg, Sim::phys + 0x10000);
    // ---- power, start, stop
    {   Sim s; Io io = ioOf(s); s.reg[PIN_CONFIG] = 4;
        CHECK(powerUp(io) == kOk && s.pg == 0 && !s.accessBeforePower, "power-up from gated, no register touched before the power is on");
        CHECK(io.rd(io.ctx, PIN_CONFIG) == 4 && pinsArePdm(4) && !pinsArePdm(0) && !pinsArePdm(2) && !pinsArePdm(3) && !pinsArePdm(16) && !pinsArePdm(15) && !pinsArePdm(9) && !pinsArePdm(0xffffffff), "pin configuration survives the reset; only PDM ones accepted");
        CHECK(startCapture(io, pg, &base) == kOk && s.dma && s.reg[RX_RINGBUFADDR] == 0x4000000 && s.reg[RX_RINGBUFSIZE] == 32768 && s.reg[ATU_BASE_ADDR_GRP1] == 0x83800000u && s.reg[INTR_ENB] == 0 && s.reg[INTR_CNTL] == 0, "capture starts, ring set, no interrupts");
        s.us += 200000; s.run();
        bool outside = false;
        for (size_t i = 0; i < s.mem.size(); i++) if ((i < 0x10000 || i >= 0x10000 + kRingBytes) && s.mem[i] != 0xEE) outside = true;
        CHECK(!outside && !s.badDma && s.written > 2 * kRingBytes, "after two turns the controller has written inside the ring only");
        CHECK(stopCapture(io) == kOk && !s.dma && s.reg[PDM_ENABLE] == 0, "stops");
        CHECK(powerDown(io) == kOk && s.reg[ZSC_DSP_CTRL] == 1, "powers down");
        CHECK(powerUp(io) == kOk && startCapture(io, pg, &base) == kOk && base == 0, "starts again");
        CHECK(stopCapture(io) == kOk && stopCapture(io) == kOk, "stopping twice is harmless");
    }
    {   Sim s; s.dead = true; Io io = ioOf(s);
        CHECK(powerUp(io) == kGone && s.us == 0 && stopCapture(io) == kGone, "a device that is not there is noticed at once");
        CHECK(powerDown(io) == kGone, "and powering it down does not hang");
    }
    {   Sim s; s.pgStuck = true; Io io = ioOf(s); CHECK(powerUp(io) == kPowerTimeout && s.us <= 6000, "power that never comes: given up after %.0f us", s.us); }
    {   Sim s; s.resetStuck = true; Io io = ioOf(s); CHECK(powerUp(io) == kResetTimeout && s.us <= 12000, "reset that never ends: given up after %.0f us", s.us); }
    {   Sim s; s.noStart = true; Io io = ioOf(s); CHECK(powerUp(io) == kOk && startCapture(io, pg, &base) == kDmaStartTimeout && s.us <= 120000, "DMA that never starts: given up after %.0f us", s.us); }
    {   Sim s; s.lostPte = true; Io io = ioOf(s); CHECK(powerUp(io) == kOk && startCapture(io, pg, &base) == kGone && !s.dma, "a page table that does not read back: DMA is not started"); }
    {   Sim s; s.noStop = true; Io io = ioOf(s);
        CHECK(powerUp(io) == kOk && startCapture(io, pg, &base) == kOk && stopCapture(io) == kDmaStopTimeout && powerDown(io) == kOk && !s.dma, "DMA that ignores the stop is ended by the reset");
    }
    // ---- time stamps
    double loop = kRingFrames * 1e9 / kRate;
    struct { const char *name; uint32_t step; double ppm; int jitter; } cases[] = {
        { "fine counter", 64, 0, 0 }, { "fine counter, late timer", 64, 80, 9000 },
        { "counter in quarter-ring steps, late timer", 8192, -100, 9000 } };
    for (auto &k : cases) {
        Sim s; s.stepBytes = k.step; s.ppm = k.ppm; Clock c; unsigned rnd = 1;
        auto st = capture(s, 60, [&](int) { rnd = rnd * 1103515245 + 12345; return k.jitter ? (rnd >> 16) % k.jitter : 0; }, c);
        double real = loop / (1 + k.ppm * 1e-6), worst = 0, lead = 0, lag = 0;
        double t0 = s.dmaSince * 1000;
        bool rising = true;
        for (size_t i = 1; i < st.size(); i++) {
            if (st[i] <= st[i - 1]) rising = false;
            double err = (double)st[i] - (t0 + (i + 1) * real);
            if (i > 60) { worst = std::max(worst, std::fabs((double)(st[i] - st[i - 1]) - real)); lead = std::min(lead, err); lag = std::max(lag, err); }
        }
        uint64_t loops = s.written / kRingBytes;
        CHECK(rising && st.size() >= loops - 1 && st.size() <= loops, "%s: %zu stamps for %llu turns, rising", k.name, st.size(), (unsigned long long)loops);
        CHECK(worst < (k.step > 64 ? 2.5e6 : 0.3e6), "%s: spacing within %.3f ms of the true period", k.name, worst / 1e6);
        CHECK(-lead < kEarlyNs && lag < kLateNs, "%s: stamps between %.2f ms early and %.2f ms late", k.name, -lead / 1e6, lag / 1e6);
        CHECK(c.frame() < kRingFrames, "%s: position inside the ring", k.name);
    }
    {   Sim s; Clock c; auto st = capture(s, 5, [](int i) { return i == 200 ? 300000 : 0; }, c);   // the timer sleeps 0.3 s
        bool rising = true; double worst = 0;
        for (size_t i = 1; i < st.size(); i++) { if (st[i] <= st[i - 1]) rising = false; worst = std::max(worst, std::fabs((double)(st[i] - st[i - 1]) - loop)); }
        CHECK(rising && st.size() == s.written / kRingBytes && worst < 1e6, "a timer 0.3 s late loses no turn (spacing within %.3f ms)", worst / 1e6);
    }
    {   Clock c; uint64_t st[8]; c.begin(1000, 5000);
        CHECK(c.update(900, 6000, st, 8) == 0 && c.update(~0ull, 7000, st, 8) == 0 && c.lastBytes == 0, "a counter that goes back or reads all ones is ignored");
        CHECK(!c.stalled(400000000) && c.stalled(600000000), "and counts as stalled after half a second");
        CHECK(c.update(1000 + 100, 600000000, st, 8) == 0 && !c.stalled(700000000), "movement clears that");
        c.begin((1ull << 32) - 64, 0);
        CHECK(c.update((1ull << 32) + 64, 1000000, st, 8) == 0 && c.frame() == 16, "carry into the high half");
    }
    // ---- samples
    {   bool ok = true; for (int d = 0; d <= kGainMaxDb; d++) if (std::fabs(kGain[d] - 65536 * std::pow(10, d / 20.0)) > 1) ok = false;
        CHECK(ok, "gain table is 10^(dB/20)");
    }
    {   std::vector<int32_t> ring(kRingFrames * 2); std::vector<float> out(kRingFrames * 2);
        const double dc = 0.02, a = 0.01, f = 1000;            // 1 kHz (not a whole number of turns per ring) on an offset
        Converter v; v.begin(); double sum = 0, sq = 0; int n = 0; float jump = 0, last = 0; long frame = 0;
        const uint32_t piece = 471;                                      // pieces that do not divide the ring
        for (int k = 0; k < 400; k++) {
            uint32_t first = (uint32_t)(frame % kRingFrames), left = piece;
            for (uint32_t i = 0; i < piece; i++) { double x = dc + a * std::sin(2 * M_PI * f * (frame + i) / kRate); uint32_t q = (first + i) % kRingFrames; ring[q * 2] = (int32_t)(x * 2147483647); ring[q * 2 + 1] = -ring[q * 2]; }
            for (uint32_t pos = first; left; ) {               // cut at the end of the ring as IOAudioStream does
                uint32_t m = std::min(left, kRingFrames - pos);
                v.run(ring.data(), out.data(), pos, m, kGain[20]);
                for (uint32_t i = 0; i < m; i++) if (frame + (piece - left) + i > 60000) {
                    float y = out[i * 2]; sum += y; sq += y * y; n++;
                    if (n > 1) jump = std::max(jump, std::fabs(y - last)); last = y;
                    if (std::fabs(y + out[i * 2 + 1]) > 1e-6) jump = 9;
                }
                left -= m; pos = 0;
            }
            frame += piece;
        }
        CHECK(std::fabs(sum / n) < 1e-3, "constant offset removed (mean %.6f)", sum / n);
        CHECK(std::fabs(std::sqrt(sq / n) - 0.1 / std::sqrt(2)) < 0.001, "1 kHz tone comes out 20 dB louder (rms %.4f)", std::sqrt(sq / n));
        CHECK(jump < 0.0140, "no clicks at piece or ring borders, channels kept apart (largest step %.4f)", jump);
        CHECK(std::abs((int64_t)v.peak[0] - (int64_t)(0.03 * 2147483647)) < 100000, "raw peak recorded");
    }
    {   std::vector<int32_t> r(kRingFrames * 2); std::vector<float> o(kRingFrames * 2); Converter v; v.begin();
        for (uint32_t i = 0; i < kRingFrames * 2; i++) r[i] = (i / 2) & 1 ? INT32_MAX : INT32_MIN;
        v.run(r.data(), o.data(), 0, kRingFrames, kGain[30]);
        bool ok = true; for (float y : o) if (!(y >= -1.0f && y <= 1.0f)) ok = false;
        CHECK(ok && v.peak[0] == 0x80000000u, "full-scale input at full gain is limited to -1..1");
        v.run(r.data(), o.data(), 0, 0, kGain[0]);
        std::fill(r.begin(), r.end(), 12345678); v.run(r.data(), o.data(), 100, 50, kGain[0]);
        CHECK(o[0] == 0 && o[99] == 0, "a new start begins at silence, not with a thump");
    }
    printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
