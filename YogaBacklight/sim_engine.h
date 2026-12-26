// sim_engine.h - a simulated DP_AUX0 engine with a panel behind it, for hosttest.cpp (not part of the kext)
#pragma once
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>
#include <string>

struct Op { char k; uint32_t reg, val; bool operator==(const Op &o) const { return k == o.k && reg == o.reg && val == o.val; } };

struct Sim {
    // behaviour
    int grantAfter = 0;          // ARB polls until granted, -1 never
    int doneAfter = 0;           // SW_STATUS polls until done, -1 never
    uint32_t statusErr = 0;      // error bits reported with done (once per entry of errQueue, else this)
    std::deque<uint32_t> errQueue;      // per transaction error bits (front first); empty -> statusErr
    std::deque<int> replyQueue;         // per transaction reply code; empty -> ACK
    bool readSkipsIndex0 = false;       // the first read after the index write already reports index 1
    int shortBy = 0;                    // reads come back this many data bytes short
    bool noReplyBytes = false;          // reply byte count 0
    bool nackUnknown = false;           // NACK writes to addresses that are not in 'writable'
    std::map<uint32_t, uint8_t> dpcd;
    std::map<uint32_t, int> nackAddr;   // address -> NACK
    bool needOuiFor3xx = false;         // 0x310..0x33f read as 0 / ignore writes without the AMD OUI
    // state
    bool req = false, owned = false; int arbPolls = 0;
    bool go = false, done = false; int stPolls = 0; uint32_t wrBytes = 0, curErr = 0;
    uint8_t tx[40]; uint32_t txPtr = 0; uint8_t rx[40]; uint32_t rxN = 0, rxPtr = 0;
    uint32_t intReg = 0;
    // records
    std::vector<Op> log; bool logging = true;
    int protocolErrors = 0, transactions = 0, delays = 0; uint64_t delayUs = 0;
    std::vector<std::string> writes;    // "addr:hex"
    bool heldAtEnd() const { return req || owned; }

    uint8_t get(uint32_t a) { auto i = dpcd.find(a); return i == dpcd.end() ? 0 : i->second; }
    bool oui() { return get(0x300) == 0 && get(0x301) == 0 && get(0x302) == 0x1a; }

    void execute() {
        transactions++;
        if (!owned) protocolErrors++;
        if (wrBytes < 4 || wrBytes > 20) { protocolErrors++; }
        const uint8_t action = tx[0] & 0xf0; const uint32_t addr = ((uint32_t)(tx[0] & 0xf) << 16) | ((uint32_t)tx[1] << 8) | tx[2]; const uint32_t len = (uint32_t)tx[3] + 1;
        int code = 0; if (!replyQueue.empty()) { code = replyQueue.front(); replyQueue.pop_front(); }
        curErr = statusErr; if (!errQueue.empty()) { curErr = errQueue.front(); errQueue.pop_front(); }
        memset(rx, 0, sizeof rx);
        const bool gated = needOuiFor3xx && addr >= 0x310 && addr < 0x340 && !oui();
        if (code == 0 && nackAddr.count(addr)) code = 0x10;
        rx[0] = (uint8_t)code; rxN = 1;
        if (action == 0x90) {
            if (wrBytes != 4) protocolErrors++;
            if (code == 0) { for (uint32_t i = 0; i < len; i++) rx[1 + i] = gated ? 0 : get(addr + i); rxN = 1 + len; if (shortBy > 0) rxN = rxN > (uint32_t)shortBy ? rxN - shortBy : 1; }
        } else if (action == 0x80) {
            if (wrBytes != 4 + len) protocolErrors++;
            if (code == 0 && !curErr) {
                char hex[80] = ""; for (uint32_t i = 0; i < len && i < 16; i++) snprintf(hex + 2 * i, sizeof hex - 2 * i, "%02x", tx[4 + i]);
                char line[120]; snprintf(line, sizeof line, "%03x:%s", addr, hex); writes.push_back(line);
                if (!gated) for (uint32_t i = 0; i < len; i++) dpcd[addr + i] = tx[4 + i];
            }
        } else protocolErrors++;
        if (noReplyBytes) rxN = 0;
        go = true; done = false; stPolls = 0;
    }
    uint32_t rd(uint32_t reg) {
        uint32_t v = 0;
        switch (reg) {
        case 0x5412: if (req && !owned && grantAfter >= 0 && arbPolls++ >= grantAfter) owned = true; v = owned ? (1u << 2) : 0; break;
        case 0x5413: v = intReg; break;
        case 0x5414: if (go && doneAfter >= 0 && stPolls++ >= doneAfter) { done = true; go = false; }
                     v = done ? (1u | curErr | ((curErr ? 0 : rxN) << 24)) : 0; break;
        case 0x5416: { const uint32_t idx = rxPtr; v = 1u | ((idx & 0x1f) << 16) | ((uint32_t)(idx < 40 ? rx[idx] : 0) << 8); rxPtr++; break; }
        default: protocolErrors++; break;
        }
        if (logging) log.push_back({'r', reg, v});
        return v;
    }
    void wr(uint32_t reg, uint32_t val) {
        if (logging) log.push_back({'w', reg, val});
        switch (reg) {
        case 0x5412: if (val & (1u << 16)) { req = true; arbPolls = 0; } if (val & (1u << 17)) { req = false; owned = false; } break;
        case 0x5413: if (val & 2u) done = false; intReg = val & ~2u; break;
        case 0x5411: wrBytes = (val >> 16) & 0x1f; if (val & 1u) execute(); break;
        case 0x5416: if (val & 1u) { rxPtr = (val >> 16) & 0x1f; if (readSkipsIndex0) rxPtr++; }
                     else { if (val >> 31) txPtr = (val >> 16) & 0x1f; if (txPtr < 40) tx[txPtr] = (uint8_t)(val >> 8); txPtr++; } break;
        default: protocolErrors++; break;
        }
    }
};
