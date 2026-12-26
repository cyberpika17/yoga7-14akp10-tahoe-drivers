/*
 * yogamic_core.h - the hardware sequence and the arithmetic of YogaMic, free of IOKit so that it can be run
 * against a simulated controller in user space (hosttest.cpp).
 *
 * Registers and their order follow Linux v6.17: sound/soc/amd/ps/ps-common.c (acp70_*), ps/ps-pdm-dma.c and
 * include/sound/acp63_chip_offset_byte.h, which serve ACP revisions 0x70, 0x71 and 0x72. Independent
 * implementation. SPDX-License-Identifier: MIT
 */
#pragma once
#include <stdint.h>

namespace yogamic {

enum : uint32_t {
    ATU_PAGE_SIZE_GRP1 = 0x0C00, ATU_BASE_ADDR_GRP1 = 0x0C04, ATU_CTRL = 0x0C40,
    SOFT_RESET = 0x1000, CONTROL = 0x1004, ZSC_DSP_CTRL = 0x1014, PGFSM_CONTROL = 0x1024, PGFSM_STATUS = 0x1028,
    PIN_CONFIG = 0x1440,
    INTR_ENB = 0x1A00, INTR_CNTL = 0x1A04, INTR_STAT = 0x1A0C, ERROR_STATUS = 0x1A4C,
    PDM_ENABLE = 0x2C04, PDM_DMA_ENABLE = 0x2C08, RX_RINGBUFADDR = 0x2C0C, RX_RINGBUFSIZE = 0x2C10,
    RX_LINEAR_HIGH = 0x2C18, RX_LINEAR_LOW = 0x2C1C, RX_WATERMARK = 0x2C20, PDM_FIFO_FLUSH = 0x2C24,
    PDM_NO_OF_CHANNELS = 0x2C28, PDM_DECIMATION = 0x2C2C, WOV_MISC_CTRL = 0x2C5C, WOV_CLK_CTRL = 0x2C60,
    SCRATCH_REG_0 = 0x10000,

    PGFSM_ON_MASK = 0x1F, PGFSM_BUSY_MASK = 0xFF, SOFTRESET_DONE = 0x00010001,
    SRAM_PTE_OFFSET = 0x03800000, PAGE_4K = 2, MEM_WINDOW = 0x04000000,
    PDM_CLK_FREQ = 7, PDM_GAIN_MASK = 0x18, PDM_GAIN_MAX = 0x18, PDM_DECIMATION_2 = 2, DMA_RUNNING = 2,
};

/* the ring: the size Linux uses (4 periods of 8 KB); 2 channels of 32-bit samples at 48 kHz */
enum : uint32_t { kPage = 4096, kRingBytes = 32768, kPages = kRingBytes / kPage, kFrameBytes = 8,
                  kRingFrames = kRingBytes / kFrameBytes, kRate = 48000 };

enum Result { kOk = 0, kGone, kPowerTimeout, kResetTimeout, kDmaStartTimeout, kDmaStopTimeout };

static inline const char *resultName(int r)
{
    switch (r) {
    case kOk: return "ok";
    case kGone: return "registers not readable";
    case kPowerTimeout: return "power-up timed out";
    case kResetTimeout: return "reset timed out";
    case kDmaStartTimeout: return "DMA did not start";
    case kDmaStopTimeout: return "DMA did not stop";
    }
    return "?";
}

struct Io {
    void *ctx;
    uint32_t (*rd)(void *ctx, uint32_t off);
    void (*wr)(void *ctx, uint32_t off, uint32_t v);
    void (*delayUs)(void *ctx, uint32_t us);
};

/* poll until ((value & mask) == want); at most `tries` reads, `us` apart */
static inline bool waitFor(const Io &io, uint32_t off, uint32_t mask, uint32_t want, unsigned tries, uint32_t us)
{
    for (unsigned i = 0; i < tries; i++) {
        if ((io.rd(io.ctx, off) & mask) == want) return true;
        io.delayUs(io.ctx, us);
    }
    return false;
}

static inline int reset(const Io &io)
{
    io.wr(io.ctx, SOFT_RESET, 1);
    bool done = false;
    for (int i = 0; i < 1000 && !done; i++) {
        uint32_t v = io.rd(io.ctx, SOFT_RESET);
        if (v == 0xffffffffu) return kGone;
        done = (v & SOFTRESET_DONE) != 0;
        if (!done) io.delayUs(io.ctx, 5);
    }
    if (!done) return kResetTimeout;
    io.wr(io.ctx, SOFT_RESET, 0);
    return waitFor(io, SOFT_RESET, 0xffffffffu, 0, 1000, 5) ? kOk : kResetTimeout;
}

/* acp70_init() without the interrupts (this driver polls) and without PME (a SoundWire wake feature) */
static inline int powerUp(const Io &io)
{
    uint32_t v = io.rd(io.ctx, PGFSM_STATUS);
    if (v == 0xffffffffu) return kGone;
    if (v) {
        if (v & PGFSM_BUSY_MASK) io.wr(io.ctx, PGFSM_CONTROL, PGFSM_ON_MASK);
        if (!waitFor(io, PGFSM_STATUS, 0xffffffffu, 0, 1000, 5)) return kPowerTimeout;
    }
    io.wr(io.ctx, CONTROL, 1);
    int r = reset(io);
    if (r) return r;
    io.wr(io.ctx, ZSC_DSP_CTRL, 0);
    io.wr(io.ctx, INTR_CNTL, 0);
    io.wr(io.ctx, INTR_ENB, 0);
    return kOk;
}

/* acp70_deinit() */
static inline int powerDown(const Io &io)
{
    io.wr(io.ctx, INTR_STAT, 0xffffffffu);
    io.wr(io.ctx, INTR_CNTL, 0);
    io.wr(io.ctx, INTR_ENB, 0);
    int r = reset(io);
    if (r) return r;
    io.wr(io.ctx, ZSC_DSP_CTRL, 1);
    return kOk;
}

/* acp70_get_config(): the pin configurations in which the firmware gave pins to the PDM microphones */
static inline bool pinsArePdm(uint32_t c)
{
    switch (c) {
    case 4: case 5: case 6: case 7: case 8: case 10: case 11: case 12: case 13: case 14: case 17: case 18: case 19: case 20:
        return true;
    }
    return false;
}

static inline uint64_t byteCount(const Io &io)
{
    /* two registers: read the high half again so that a carry in between is not seen as a jump */
    uint32_t hi = io.rd(io.ctx, RX_LINEAR_HIGH), lo = io.rd(io.ctx, RX_LINEAR_LOW), hi2 = io.rd(io.ctx, RX_LINEAR_HIGH);
    if (hi != hi2) lo = io.rd(io.ctx, RX_LINEAR_LOW);
    return ((uint64_t)hi2 << 32) | lo;
}

/* pages[]: bus addresses of the ring's 4 KB pages */
static inline int startCapture(const Io &io, const uint64_t pages[kPages], uint64_t *base)
{
    io.wr(io.ctx, ATU_BASE_ADDR_GRP1, SRAM_PTE_OFFSET | 0x80000000u);
    io.wr(io.ctx, ATU_PAGE_SIZE_GRP1, PAGE_4K);
    for (uint32_t i = 0; i < kPages; i++) {
        io.wr(io.ctx, SCRATCH_REG_0 + i * 8, (uint32_t)pages[i]);
        io.wr(io.ctx, SCRATCH_REG_0 + i * 8 + 4, (uint32_t)(pages[i] >> 32) | 0x80000000u);
    }
    /* the controller will write through this table: see that it holds what was meant */
    for (uint32_t i = 0; i < kPages; i++)
        if (io.rd(io.ctx, SCRATCH_REG_0 + i * 8) != (uint32_t)pages[i] ||
            io.rd(io.ctx, SCRATCH_REG_0 + i * 8 + 4) != ((uint32_t)(pages[i] >> 32) | 0x80000000u)) return kGone;
    io.wr(io.ctx, RX_RINGBUFADDR, MEM_WINDOW);
    io.wr(io.ctx, RX_RINGBUFSIZE, kRingBytes);
    io.wr(io.ctx, RX_WATERMARK, kRingBytes / 4);
    io.wr(io.ctx, ATU_CTRL, 1);

    io.wr(io.ctx, PDM_NO_OF_CHANNELS, 0);              /* 0 = two channels */
    io.wr(io.ctx, PDM_DECIMATION, PDM_DECIMATION_2);
    *base = byteCount(io);
    io.wr(io.ctx, WOV_CLK_CTRL, PDM_CLK_FREQ);
    io.wr(io.ctx, WOV_MISC_CTRL, (io.rd(io.ctx, WOV_MISC_CTRL) & ~(uint32_t)PDM_GAIN_MASK) | PDM_GAIN_MAX);
    io.wr(io.ctx, PDM_ENABLE, 1);
    io.wr(io.ctx, PDM_DMA_ENABLE, 1);
    return waitFor(io, PDM_DMA_ENABLE, DMA_RUNNING, DMA_RUNNING, 100, 1000) ? kOk : kDmaStartTimeout;
}

static inline int stopCapture(const Io &io)
{
    int r = kOk;
    uint32_t dma = io.rd(io.ctx, PDM_DMA_ENABLE);
    if (dma == 0xffffffffu) return kGone;
    if (dma & 3) {                                     /* Linux tests bit 0; bit 1 = still running */
        io.wr(io.ctx, PDM_DMA_ENABLE, 2);              /* bit 0 off; the value Linux writes */
        if (!waitFor(io, PDM_DMA_ENABLE, DMA_RUNNING, 0, 100, 1000)) r = kDmaStopTimeout;
    }
    io.wr(io.ctx, PDM_ENABLE, 0);
    io.wr(io.ctx, PDM_FIFO_FLUSH, 1);
    return r;
}

/* ------------------------------------------------------------------ ring position -> loop time stamps
 * CoreAudio needs the time at which the ring started over. The driver looks at the byte counter from a timer and
 * counts back. How finely the counter moves is not documented, so the measured times are smoothed. */
struct Clock {
    uint64_t base = 0, loops = 0, lastNs = 0, lastBytes = 0, maxStep = 0, lastMoveNs = 0;
    int64_t  periodNs = 0;

    static int64_t nominal() { return (int64_t)kRingFrames * 1000000000ll / kRate; }

    void begin(uint64_t baseBytes, uint64_t nowNs)
    {
        base = baseBytes; loops = 0; lastBytes = 0; maxStep = 0;
        lastNs = lastMoveNs = nowNs; periodNs = nominal();
    }
    /* returns how many times the ring wrapped since the last call; stamps[0..n-1] get their times (n <= max).
     * A counter that goes backwards or jumps by more than 5 s is ignored (the stall check then acts). */
    unsigned update(uint64_t count, uint64_t nowNs, uint64_t *stamps, unsigned max)
    {
        uint64_t bytes = count - base;
        if (bytes == lastBytes || bytes < lastBytes || bytes - lastBytes > 64ull * kRingBytes) return 0;
        if (bytes - lastBytes > maxStep) maxStep = bytes - lastBytes;
        lastBytes = bytes; lastMoveNs = nowNs;
        uint64_t newLoops = bytes / kRingBytes;
        uint64_t n = newLoops - loops;
        if (!n) return 0;
        uint64_t since = (bytes % kRingBytes) / kFrameBytes * 1000000000ull / kRate;
        int64_t meas = (int64_t)(nowNs - since);
        int64_t pred = (int64_t)lastNs + (int64_t)n * periodNs, err = meas - pred, now;
        if (loops < 2 || n > max || err > 20000000 || err < -20000000) {
            now = meas;                                /* starting, or lost the thread: take it as measured */
            if (now <= (int64_t)lastNs) now = (int64_t)lastNs + 1;
        } else {
            now = pred + err / 8;
            periodNs += err / 64 / (int64_t)n;
            int64_t lim = nominal() / 500;             /* no crystal is off by more than 0.2 % */
            if (periodNs > nominal() + lim) periodNs = nominal() + lim;
            if (periodNs < nominal() - lim) periodNs = nominal() - lim;
        }
        unsigned out = n > max ? max : (unsigned)n;
        for (unsigned i = 0; i < out; i++) {
            int64_t t = now - (int64_t)(out - 1 - i) * periodNs;
            stamps[i] = t > (int64_t)lastNs ? (uint64_t)t : lastNs + 1;
            lastNs = stamps[i];
        }
        loops = newLoops;
        return out;
    }
    uint32_t frame() const { return (uint32_t)((lastBytes % kRingBytes) / kFrameBytes); }
    bool stalled(uint64_t nowNs) const { return nowNs > lastMoveNs && nowNs - lastMoveNs > 500000000ull; }
};

/* ------------------------------------------------------------------ samples */

enum { kGainMaxDb = 30 };
/* 10^(dB/20) in 16.16, 0..30 dB */
static const uint32_t kGain[kGainMaxDb + 1] = {
    65536, 73533, 82505, 92572, 103868, 116541, 130762, 146717, 164619, 184706, 207243, 232531, 260904, 292739, 328458,
    368536, 413504, 463959, 520571, 584090, 655360, 735326, 825049, 925721, 1038676, 1165413, 1307615, 1467168, 1646190,
    1847055, 2072430 };

/* 32-bit integers -> float with a DC filter (one pole, about 15 Hz) and gain; integer arithmetic but for the last step */
struct Converter {
    uint32_t next = 0xffffffffu;
    int32_t  x1[2] = {0, 0};
    int64_t  y1[2] = {0, 0};                           /* 8 fraction bits */
    uint32_t peak[2] = {0, 0};                         /* of the raw samples, for diagnosis */

    void begin() { next = 0xffffffffu; peak[0] = peak[1] = 0; }
    void run(const int32_t *ring, float *out, uint32_t first, uint32_t frames, uint32_t gain)
    {
        const int32_t *p = ring + first * 2;
        bool fresh = first != next;                    /* not the continuation of the last piece */
        for (uint32_t c = 0; c < 2; c++) {
            int32_t x0 = x1[c];
            int64_t y = y1[c];
            uint32_t pk = peak[c];
            if (fresh && frames) { x0 = p[c]; y = 0; }
            for (uint32_t i = 0; i < frames; i++) {
                int32_t x = p[i * 2 + c];
                uint32_t a = x < 0 ? 0u - (uint32_t)x : (uint32_t)x;
                if (a > pk) pk = a;
                y += ((int64_t)x - x0) * 256 - y / 512;
                x0 = x;
                int64_t v = ((y / 256) * (int64_t)gain) / 65536;
                if (v > 2147483647ll) v = 2147483647ll;
                if (v < -2147483648ll) v = -2147483648ll;
                out[i * 2 + c] = (float)(int32_t)v * (1.0f / 2147483648.0f);
            }
            x1[c] = x0; y1[c] = y; peak[c] = pk;
        }
        next = (first + frames) % kRingFrames;
    }
};

} // namespace yogamic
