/*
 * sim_controller.h - a pretend RTL8922A controller for the tests: it answers the
 * commands the firmware download uses and records what it was sent.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef sim_controller_h
#define sim_controller_h

#include <cstdint>
#include <cstring>
#include <vector>
#include <deque>

struct Sim {
    /* behaviour */
    bool     patched      = false;   /* runs a patch already */
    uint16_t patchedSub   = 0xc905;  /* lmp_subver it reports while patched (another patch: not c905) */
    bool     isOtherChip  = false;   /* reports another chip, whatever is done */
    uint8_t  rom          = 1;
    uint8_t  key          = 0;
    bool     keyFails     = false;
    int      noise        = 0;       /* unrelated events before every answer */
    int      refuseAtFrag = -1;      /* answer this fragment with an error status */
    int      silentAtFrag = -1;      /* do not answer this fragment */
    bool     dropAnswers  = false;   /* send an event for the drop command too */
    bool     silent       = false;   /* never answer anything */

    /* observations */
    std::deque<std::vector<uint8_t>> events;
    std::vector<uint8_t> received;
    std::vector<uint8_t> indexes;
    std::vector<uint32_t> fragLens;
    int      drops        = 0;
    int      commands     = 0;
    bool     finished     = false;
    bool     badSecProj   = false;
    bool     badPacket    = false;
    uint32_t sleptMs      = 0;

    void complete(uint16_t opcode, const std::vector<uint8_t> &ret) {
        for (int i = 0; i < noise; i++) {
            if (i % 3 == 0)      events.push_back({ 0xff, 0x03, 0x57, 0x01, 0x02 });               /* vendor event */
            else if (i % 3 == 1) events.push_back({ 0x0f, 0x04, 0x00, 0x01, 0x03, 0x0c });         /* command status */
            else                 events.push_back({ 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00 });         /* complete for another opcode */
        }
        std::vector<uint8_t> e = { 0x0e, (uint8_t)(3 + ret.size()), 0x01,
                                   (uint8_t)(opcode & 0xff), (uint8_t)(opcode >> 8) };
        e.insert(e.end(), ret.begin(), ret.end());
        events.push_back(e);
    }
};

static inline int simSend(void *ctx, const uint8_t *pkt, uint32_t len, uint32_t)
{
    Sim *s = (Sim *)ctx;
    s->commands++;
    if (len < 3 || len != 3u + pkt[2]) { s->badPacket = true; return 1; }
    uint16_t op = (uint16_t)(pkt[0] | (pkt[1] << 8));
    const uint8_t *par = pkt + 3;
    uint8_t plen = pkt[2];
    if (s->silent)
        return 0;

    switch (op) {
    case 0x1001: {
        uint16_t rev = 0x000a, sub = 0x8922;
        if (s->isOtherChip)  { rev = 0x000b; sub = 0x8852; }
        else if (s->patched) { rev = 0x41c0; sub = s->patchedSub; }
        s->complete(op, { 0x00, 0x0c, (uint8_t)(rev & 0xff), (uint8_t)(rev >> 8), 0x0c, 0x5d, 0x00,
                          (uint8_t)(sub & 0xff), (uint8_t)(sub >> 8) });
        break;
    }
    case 0xfc6d:
        s->complete(op, { 0x00, s->rom });
        break;
    case 0xfc61: {
        static const uint8_t want[5] = { 0x10, 0xA4, 0xAD, 0x00, 0xb0 };
        if (plen != 5 || memcmp(par, want, 5) != 0) s->badSecProj = true;
        if (s->keyFails) s->complete(op, { 0x01 });
        else             s->complete(op, { 0x00, s->key, 0x00 });
        break;
    }
    case 0xfc66:
        s->drops++;
        if (plen != 0) s->badPacket = true;
        s->patched = false;
        if (s->dropAnswers) s->complete(op, { 0x00 });
        break;
    case 0xfc20: {
        if (plen < 1 || s->finished) { s->badPacket = true; break; }
        int i = (int)s->indexes.size();
        if (i == s->silentAtFrag) break;
        if (i == s->refuseAtFrag) { s->complete(op, { 0x0c, par[0] }); break; }
        s->indexes.push_back(par[0]);
        s->fragLens.push_back((uint32_t)plen - 1);
        s->received.insert(s->received.end(), par + 1, par + plen);
        if (par[0] & 0x80) { s->finished = true; s->patched = true; s->patchedSub = 0xc905; }
        s->complete(op, { 0x00, par[0] });
        break;
    }
    default:
        s->badPacket = true;
        break;
    }
    return 0;
}

#endif /* sim_controller_h */
