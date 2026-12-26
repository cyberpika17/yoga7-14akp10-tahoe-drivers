/*
 * hosttest.cpp - runs the firmware download logic of rtlbt_core.h against a pretend
 * controller, on an ordinary computer. No hardware is touched.
 *
 * Build and run:  c++ -std=c++14 -O1 -Wall -Wextra -o hosttest hosttest.cpp && ./hosttest
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>
#include <deque>

static int g_quiet = 1;
#define RTLBT_LOG(fmt, ...) do { if (!g_quiet) printf("      core: " fmt, ##__VA_ARGS__); } while (0)

#include "rtlbt_core.h"
#include "fw_rtl8922au.h"
#include "sim_controller.h"

/* Where the one patch of this firmware file sits (found with a separate parser). */
static const uint32_t kPatchOffset = 40;
static const uint32_t kPatchLen    = 71301;
static const uint32_t kFragments   = 283;
static const uint32_t kLastFragLen = 237;

static int g_fail = 0;
#define CHECK(cond, ...) do { \
    if (cond) { printf("  ok   - " __VA_ARGS__); printf("\n"); } \
    else      { printf("  FAIL - " __VA_ARGS__); printf("\n"); g_fail++; } \
} while (0)

static int simRecv(void *ctx, uint8_t *buf, uint32_t cap, uint32_t *len, uint32_t)
{
    Sim *s = (Sim *)ctx;
    if (s->events.empty())
        return 1;                       /* timeout */
    std::vector<uint8_t> e = s->events.front();
    s->events.pop_front();
    uint32_t n = (uint32_t)e.size();
    if (n > cap) n = cap;
    memcpy(buf, e.data(), n);
    *len = n;
    return 0;
}

static void simSleep(void *ctx, uint32_t ms) { ((Sim *)ctx)->sleptMs += ms; }

/* index the controller must see for fragment i, written out separately from the code under test */
static uint8_t wantIndex(uint32_t i, uint32_t total)
{
    uint8_t idx = (i <= 0x7f) ? (uint8_t)i : (uint8_t)(((i - 0x80) % 0x7f) + 1);
    if (i == total - 1) idx |= 0x80;
    return idx;
}

static int run(Sim &s, RtlBtCtx &c, std::vector<uint8_t> &work, int force = 0)
{
    memset(&c, 0, sizeof(c));
    c.forceReload = (uint8_t)force;
    c.t.ctx = &s;
    c.t.send = simSend;
    c.t.recv = simRecv;
    c.t.sleepMs = simSleep;
    work.assign(FW_RTL8922AU_LEN, 0);
    return rtlbtSetup(&c, fw_rtl8922au, FW_RTL8922AU_LEN, work.data(), (uint32_t)work.size());
}

static void checkGoodDownload(const char *name, Sim &s, RtlBtCtx &c, int rc)
{
    CHECK(rc == RTLBT_OK && c.stage == RTLBT_STAGE_DONE, "%s: finished (code %d, stage %d)", name, rc, c.stage);
    CHECK(s.finished && s.indexes.size() == kFragments, "%s: %zu fragments sent, last one marked", name, s.indexes.size());
    bool idxOk = s.indexes.size() == kFragments;
    for (uint32_t i = 0; idxOk && i < kFragments; i++)
        if (s.indexes[i] != wantIndex(i, kFragments)) idxOk = false;
    CHECK(idxOk, "%s: fragment numbers follow the Linux rule", name);
    bool lenOk = s.fragLens.size() == kFragments;
    for (uint32_t i = 0; lenOk && i + 1 < kFragments; i++)
        if (s.fragLens[i] != RTLBT_FRAG_LEN) lenOk = false;
    CHECK(lenOk && s.fragLens.back() == kLastFragLen, "%s: fragment sizes (252 ... %u)", name,
          s.fragLens.empty() ? 0 : s.fragLens.back());
    CHECK(s.received.size() == kPatchLen &&
          memcmp(s.received.data(), fw_rtl8922au + kPatchOffset, kPatchLen) == 0,
          "%s: the controller received exactly the patch (%zu bytes)", name, s.received.size());
    CHECK(c.haveAfter && c.after.hci_rev == 0x41c0 && c.after.lmp_subver == 0xc905,
          "%s: version read back as 0x%04x%04x", name, c.after.hci_rev, c.after.lmp_subver);
    CHECK(c.fragsSent == kFragments && c.fragsTotal == kFragments && c.payloadLen == kPatchLen,
          "%s: counters (%u/%u, %u bytes)", name, c.fragsSent, c.fragsTotal, c.payloadLen);
    CHECK(!s.badPacket && !s.badSecProj && s.events.empty(), "%s: every packet well formed, no event left over", name);
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "-v") == 0) g_quiet = 0;
    RtlBtCtx *c = (RtlBtCtx *)calloc(1, sizeof(RtlBtCtx));
    std::vector<uint8_t> work;
    if (!c) return 2;

    printf("firmware file\n");
    CHECK(FW_RTL8922AU_LEN == 71360 && memcmp(fw_rtl8922au, "RTBTCore", 8) == 0, "71360 bytes, starts with RTBTCore");
    CHECK(rtlFindProjectId(fw_rtl8922au, FW_RTL8922AU_LEN) == 44, "project id 44 (RTL8922A)");
    {
        std::vector<RtlSubsecRef> scratch(RTLBT_MAX_SUBSECS);
        std::vector<uint8_t> out(FW_RTL8922AU_LEN);
        uint32_t withPatch = 0;
        for (int rom = 0; rom < 16; rom++) {
            uint32_t got = rtlParseFirmwareV2(fw_rtl8922au, FW_RTL8922AU_LEN, (uint8_t)rom, 0,
                                              scratch.data(), RTLBT_MAX_SUBSECS, out.data(), (uint32_t)out.size());
            if (got) {
                withPatch |= 1u << rom;
                CHECK(rom == 1 && got == kPatchLen && memcmp(out.data(), fw_rtl8922au + kPatchOffset, kPatchLen) == 0,
                      "rom_version %d has a patch of %u bytes at offset %u", rom, got, kPatchOffset);
            }
        }
        CHECK(withPatch == 2u, "only rom_version 1 has a patch");
    }

    printf("1. controller fresh from power-on\n");
    { Sim s; int rc = run(s, *c, work);
      checkGoodDownload("fresh", s, *c, rc);
      CHECK(s.drops == 0 && c->dropped == 0, "fresh: no drop command sent");
      CHECK(c->romVersion == 1 && c->keyIdRead == 1 && c->keyId == 0, "fresh: rom_version 1, key id 0"); }

    printf("2. controller already runs this patch (after a USB reset or a warm restart)\n");
    { Sim s; s.patched = true; int rc = run(s, *c, work);
      CHECK(rc == RTLBT_OK && c->stage == RTLBT_STAGE_DONE && c->alreadyLoaded == 1, "loaded: accepted as it is (code %d, stage %d)", rc, c->stage);
      CHECK(s.commands == 1 && s.drops == 0 && s.indexes.empty() && c->dropped == 0, "loaded: one question, no drop, nothing downloaded (%d commands)", s.commands);
      CHECK(c->haveAfter && c->after.hci_rev == 0x41c0 && c->after.lmp_subver == 0xc905, "loaded: version 0x%04x%04x reported", c->after.hci_rev, c->after.lmp_subver);
      CHECK(!s.badPacket && s.events.empty(), "loaded: no event left over"); }

    printf("2b. it runs a different patch: dropped and loaded again\n");
    { Sim s; s.patched = true; s.patchedSub = 0xc904; int rc = run(s, *c, work);
      checkGoodDownload("other patch", s, *c, rc);
      CHECK(s.drops == 1 && c->dropped == 1 && c->alreadyLoaded == 0, "other patch: dropped first"); }

    printf("2c. this patch, but -yogabtreload asks for a fresh load\n");
    { Sim s; s.patched = true; int rc = run(s, *c, work, 1);
      checkGoodDownload("warm", s, *c, rc);
      CHECK(s.drops == 1 && c->dropped == 1 && s.sleptMs == 200, "warm: one drop command, then a 200 ms wait");
      CHECK(c->before.lmp_subver == 0xc905 && c->rom.lmp_subver == 0x8922, "warm: versions before and after the drop recorded"); }

    printf("3. same, and the controller also answers the drop command\n");
    { Sim s; s.patched = true; s.dropAnswers = true; int rc = run(s, *c, work, 1);
      checkGoodDownload("warm+answer", s, *c, rc); }

    printf("4. unrelated events before every answer\n");
    { Sim s; s.noise = 5; int rc = run(s, *c, work);
      checkGoodDownload("noise", s, *c, rc); }

    printf("5. a different chip\n");
    { Sim s; s.isOtherChip = true; int rc = run(s, *c, work);
      CHECK(rc == RTLBT_E_UNSUPPORTED && s.indexes.empty() && s.drops == 1, "other chip: refused, nothing downloaded (code %d)", rc); }

    printf("6. ROM versions without a patch\n");
    for (int rom : { 0, 2, 3 }) {
        Sim s; s.rom = (uint8_t)rom; int rc = run(s, *c, work);
        CHECK(rc == RTLBT_E_FW_NO_PATCH && s.indexes.empty(), "rom_version %d: stopped before the download (code %d)", rom, rc);
    }

    printf("7. key id cannot be read\n");
    { Sim s; s.keyFails = true; int rc = run(s, *c, work);
      checkGoodDownload("no key id", s, *c, rc);
      CHECK(c->keyIdRead == 0 && c->keyId == 0, "no key id: went on with 0"); }

    printf("8. key id 1\n");
    { Sim s; s.key = 1; int rc = run(s, *c, work);
      checkGoodDownload("key 1", s, *c, rc); }

    printf("9. a fragment is refused\n");
    { Sim s; s.refuseAtFrag = 100; int rc = run(s, *c, work);
      CHECK(rc == RTLBT_E_DOWNLOAD && c->fragsSent == 100 && c->lastStatus == 0x0c && !s.finished,
            "refused: stopped at fragment %u with status 0x%02x", c->fragsSent, c->lastStatus);
      CHECK(s.commands == 3 + 101, "refused: nothing sent after the failure (%d commands)", s.commands); }

    printf("10. a fragment gets no answer\n");
    { Sim s; s.silentAtFrag = 200; int rc = run(s, *c, work);
      CHECK(rc == RTLBT_E_DOWNLOAD && c->fragsSent == 200 && !s.finished, "silent: stopped at fragment %u", c->fragsSent); }

    printf("11. the controller answers nothing at all\n");
    { Sim s; s.silent = true; int rc = run(s, *c, work);
      CHECK(rc == RTLBT_E_LOCAL_VERSION && s.commands == 1, "dead: gave up after the first command (code %d)", rc); }

    printf("12. damaged firmware\n");
    { Sim s; memset(c, 0, sizeof(*c));
      c->t.ctx = &s; c->t.send = simSend; c->t.recv = simRecv; c->t.sleepMs = simSleep;
      std::vector<uint8_t> bad(fw_rtl8922au, fw_rtl8922au + FW_RTL8922AU_LEN);
      bad[0] = 'X';
      work.assign(FW_RTL8922AU_LEN, 0);
      int rc = rtlbtSetup(c, bad.data(), (uint32_t)bad.size(), work.data(), (uint32_t)work.size());
      CHECK(rc == RTLBT_E_FW_FORMAT && s.indexes.empty(), "bad signature: refused (code %d)", rc);
      Sim s2; memset(c, 0, sizeof(*c));
      c->t.ctx = &s2; c->t.send = simSend; c->t.recv = simRecv; c->t.sleepMs = simSleep;
      int rc2 = rtlbtSetup(c, fw_rtl8922au, FW_RTL8922AU_LEN - 100, work.data(), (uint32_t)work.size());
      CHECK(rc2 == RTLBT_E_FW_FORMAT && s2.indexes.empty(), "cut-off file: refused (code %d)", rc2);
      Sim s3; memset(c, 0, sizeof(*c));
      c->t.ctx = &s3; c->t.send = simSend; c->t.recv = simRecv; c->t.sleepMs = simSleep;
      int rc3 = rtlbtSetup(c, fw_rtl8922au, FW_RTL8922AU_LEN, work.data(), 1000);
      CHECK(rc3 == RTLBT_E_FW_NO_PATCH && s3.indexes.empty(), "work buffer too small: refused (code %d)", rc3); }

    free(c);
    printf("\n%s (%d failed)\n", g_fail ? "HOSTTEST FAILED" : "HOSTTEST PASSED", g_fail);
    return g_fail ? 1 : 0;
}
