/*
 * rtlbt_core.h - firmware download for the Realtek RTL8922A USB Bluetooth controller.
 * This part does not depend on any operating system: it talks to the controller only
 * through the three functions in RtlBtTransport, so the same code runs in the kernel
 * extension and in the test program (hosttest.cpp).
 *
 * Derived from RealtekBluetoothFirmware 1.0.3, BtRtl.cpp
 *   Copyright (C) 2026 thegwchr, GPL-2.0-or-later,
 * which follows drivers/bluetooth/btrtl.c of the Linux kernel (GPL-2.0-or-later).
 *
 * Changes made on 2026-12-12 for the Lenovo Yoga 7 14AKP10 (Bluetooth on USB 0bda:d922):
 *   - only the RTL8922A is handled
 *   - a controller that still runs a patch (after a warm restart, or left by another
 *     operating system) is asked to drop it and is then loaded again, as Linux does;
 *     the original stopped with "unsupported controller"
 *   - the steps and their results are recorded in RtlBtCtx so they can be shown
 *
 * Changes made on 2026-12-17 (version 1.2.0):
 *   - a controller that already runs exactly the patch in this file (0x41c0c905) is left
 *     as it is. The controller keeps the patch over a USB reset; macOS resets the device
 *     once after the first load, and 1.1.0 then dropped the patch and loaded it again.
 *     c->forceReload (boot argument -yogabtreload) restores the old behaviour.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef rtlbt_core_h
#define rtlbt_core_h

#include <stdint.h>
#include <string.h>
#include "RtlFwParse.h"

#ifndef RTLBT_LOG
#error "define RTLBT_LOG(fmt, ...) before including rtlbt_core.h"
#endif

#define RTLBT_EV_CMD_COMPLETE    0x0e
#define RTLBT_OP_READ_LOCAL_VER  0x1001
#define RTLBT_OP_READ_ROM_VER    0xfc6d
#define RTLBT_OP_READ_REG16      0xfc61
#define RTLBT_OP_DOWNLOAD        0xfc20
#define RTLBT_OP_DROP_FW         0xfc66
#define RTLBT_FRAG_LEN           252
#define RTLBT_TIMEOUT_MS         10000
#define RTLBT_DROP_WAIT_MS       200
#define RTLBT_MAX_SUBSECS        64
#define RTLBT_MAX_EVENTS_PER_CMD 16

/* What the RTL8922A reports while it runs only its ROM (Linux ic_id_table). */
#define RTLBT_8922A_LMP_SUBVER   0x8922
#define RTLBT_8922A_HCI_REV      0x000a
#define RTLBT_8922A_HCI_VER      0x0c

/* What it reports once the patch of rtl8922au_fw.bin (version 0x41C0_C905) runs. */
#define RTLBT_8922A_PATCHED_REV  0x41c0
#define RTLBT_8922A_PATCHED_SUB  0xc905
#define RTLBT_REALTEK_MANUF      0x005d

enum {
    RTLBT_OK              = 0,
    RTLBT_E_LOCAL_VERSION = 1,   /* Read Local Version failed */
    RTLBT_E_DROP          = 2,   /* could not send the drop-patch command */
    RTLBT_E_UNSUPPORTED   = 3,   /* not an RTL8922A in ROM state */
    RTLBT_E_ROM_VERSION   = 4,   /* Read ROM Version failed */
    RTLBT_E_FW_FORMAT     = 5,   /* the embedded firmware is not what is expected */
    RTLBT_E_FW_NO_PATCH   = 6,   /* the firmware has no patch for this ROM version */
    RTLBT_E_DOWNLOAD      = 7    /* a download fragment failed */
};

enum {
    RTLBT_STAGE_NONE = 0,
    RTLBT_STAGE_VERSION,
    RTLBT_STAGE_DROP,
    RTLBT_STAGE_ROM_VERSION,
    RTLBT_STAGE_KEY_ID,
    RTLBT_STAGE_PARSE,
    RTLBT_STAGE_DOWNLOAD,
    RTLBT_STAGE_VERIFY,
    RTLBT_STAGE_DONE
};

typedef struct {
    void *ctx;
    /* send one HCI command packet (3 header bytes + parameters); 0 = sent */
    int  (*send)(void *ctx, const uint8_t *pkt, uint32_t len, uint32_t timeoutMs);
    /* wait for one HCI event; 0 = *len bytes are in buf, anything else = none came */
    int  (*recv)(void *ctx, uint8_t *buf, uint32_t cap, uint32_t *len, uint32_t timeoutMs);
    void (*sleepMs)(void *ctx, uint32_t ms);
} RtlBtTransport;

typedef struct {
    uint8_t  hci_ver;
    uint8_t  lmp_ver;
    uint16_t hci_rev;
    uint16_t manufacturer;
    uint16_t lmp_subver;
} RtlBtVersion;

typedef struct {
    RtlBtTransport t;

    /* what happened */
    int          stage;
    int          error;
    RtlBtVersion before;      /* first answer of the controller */
    RtlBtVersion rom;         /* the answer the decision was made on */
    RtlBtVersion after;       /* answer after the download */
    uint8_t      haveAfter;
    uint8_t      dropped;     /* 1 = it ran a patch and was asked to drop it */
    uint8_t      alreadyLoaded; /* 1 = it already ran our patch; nothing was sent */
    uint8_t      forceReload; /* set by the caller: drop and load even our own patch */
    uint8_t      romVersion;
    uint8_t      keyId;
    uint8_t      keyIdRead;
    uint8_t      lastStatus;
    int          projectId;
    uint32_t     payloadLen;
    uint32_t     fragsTotal;
    uint32_t     fragsSent;

    /* work areas */
    uint8_t      cmd[3 + 255];
    uint8_t      evt[260];
    uint8_t      frag[1 + RTLBT_FRAG_LEN];
    RtlSubsecRef scratch[RTLBT_MAX_SUBSECS];
} RtlBtCtx;

static inline const char *rtlbtErrorText(int e)
{
    switch (e) {
    case RTLBT_OK:              return "ok";
    case RTLBT_E_LOCAL_VERSION: return "the controller did not answer Read Local Version";
    case RTLBT_E_DROP:          return "the drop-patch command could not be sent";
    case RTLBT_E_UNSUPPORTED:   return "not an RTL8922A in ROM state";
    case RTLBT_E_ROM_VERSION:   return "the controller did not answer Read ROM Version";
    case RTLBT_E_FW_FORMAT:     return "the embedded firmware is not the expected RTL8922A file";
    case RTLBT_E_FW_NO_PATCH:   return "the firmware has no patch for this ROM version";
    case RTLBT_E_DOWNLOAD:      return "a firmware fragment was not accepted";
    default:                    return "unknown";
    }
}

static inline int rtlbtRunsOurPatch(const RtlBtVersion *v)
{
    return v->lmp_subver   == RTLBT_8922A_PATCHED_SUB &&
           v->hci_rev      == RTLBT_8922A_PATCHED_REV &&
           v->hci_ver      == RTLBT_8922A_HCI_VER &&
           v->manufacturer == RTLBT_REALTEK_MANUF;
}

static inline int rtlbtIs8922A(const RtlBtVersion *v)
{
    return v->lmp_subver == RTLBT_8922A_LMP_SUBVER &&
           v->hci_rev    == RTLBT_8922A_HCI_REV &&
           v->hci_ver    == RTLBT_8922A_HCI_VER;
}

/*
 * Send a command and wait for its Command Complete event. Other events that arrive
 * in between are skipped. On success *out points at the return parameters (the
 * status byte first) and *outLen is their length.
 */
static inline int rtlbtCmd(RtlBtCtx *c, uint16_t opcode, const void *param, uint8_t plen,
                           const uint8_t **out, uint32_t *outLen)
{
    c->cmd[0] = (uint8_t)(opcode & 0xff);
    c->cmd[1] = (uint8_t)(opcode >> 8);
    c->cmd[2] = plen;
    if (plen && param)
        memcpy(c->cmd + 3, param, plen);

    if (c->t.send(c->t.ctx, c->cmd, 3u + plen, RTLBT_TIMEOUT_MS) != 0) {
        RTLBT_LOG("command 0x%04x could not be sent\n", opcode);
        return 0;
    }

    for (int i = 0; i < RTLBT_MAX_EVENTS_PER_CMD; i++) {
        uint32_t n = 0;
        if (c->t.recv(c->t.ctx, c->evt, sizeof(c->evt), &n, RTLBT_TIMEOUT_MS) != 0) {
            RTLBT_LOG("command 0x%04x: no event\n", opcode);
            return 0;
        }
        if (n > sizeof(c->evt))
            n = sizeof(c->evt);
        if (n < 5)
            continue;
        if (c->evt[0] != RTLBT_EV_CMD_COMPLETE)
            continue;
        if (rtlLe16(c->evt + 3) != opcode)
            continue;

        uint8_t  hlen = c->evt[1];
        uint32_t rlen = (hlen >= 3) ? (uint32_t)(hlen - 3) : 0;
        if (5 + rlen > n)
            rlen = n - 5;
        if (out)    *out = c->evt + 5;
        if (outLen) *outLen = rlen;
        return 1;
    }
    RTLBT_LOG("command 0x%04x: no Command Complete among %d events\n", opcode, RTLBT_MAX_EVENTS_PER_CMD);
    return 0;
}

static inline int rtlbtReadLocalVersion(RtlBtCtx *c, RtlBtVersion *v)
{
    const uint8_t *p = NULL;
    uint32_t n = 0;
    if (!rtlbtCmd(c, RTLBT_OP_READ_LOCAL_VER, NULL, 0, &p, &n))
        return 0;
    if (n < 9) {
        RTLBT_LOG("Read Local Version: short answer (%u bytes)\n", n);
        return 0;
    }
    if (p[0] != 0) {
        RTLBT_LOG("Read Local Version: status 0x%02x\n", p[0]);
        return 0;
    }
    v->hci_ver      = p[1];
    v->hci_rev      = rtlLe16(p + 2);
    v->lmp_ver      = p[4];
    v->manufacturer = rtlLe16(p + 5);
    v->lmp_subver   = rtlLe16(p + 7);
    return 1;
}

static inline int rtlbtDownload(RtlBtCtx *c, const uint8_t *data, uint32_t len)
{
    uint32_t fragNum = len / RTLBT_FRAG_LEN + 1;
    uint32_t fragLen = RTLBT_FRAG_LEN;
    int j = 0;

    c->fragsTotal = fragNum;
    c->fragsSent = 0;
    RTLBT_LOG("downloading %u bytes in %u fragments\n", len, fragNum);

    for (uint32_t i = 0; i < fragNum; i++) {
        c->frag[0] = (uint8_t)(j++);
        if (c->frag[0] == 0x7f)
            j = 1;
        if (i == fragNum - 1) {
            c->frag[0] |= 0x80;                 /* last one */
            fragLen = len % RTLBT_FRAG_LEN;
        }
        if (fragLen)
            memcpy(c->frag + 1, data, fragLen);

        const uint8_t *p = NULL;
        uint32_t n = 0;
        if (!rtlbtCmd(c, RTLBT_OP_DOWNLOAD, c->frag, (uint8_t)(fragLen + 1), &p, &n)) {
            RTLBT_LOG("fragment %u of %u got no answer\n", i, fragNum);
            return RTLBT_E_DOWNLOAD;
        }
        if (n < 2 || p[0] != 0) {
            c->lastStatus = n ? p[0] : 0xff;
            RTLBT_LOG("fragment %u of %u refused, status 0x%02x\n", i, fragNum, c->lastStatus);
            return RTLBT_E_DOWNLOAD;
        }
        c->fragsSent = i + 1;
        data += RTLBT_FRAG_LEN;
    }
    return RTLBT_OK;
}

/*
 * The whole sequence. fw/fwLen is the firmware file as it is; payload is a work
 * buffer of at least fwLen bytes. Returns RTLBT_OK or one of the RTLBT_E_ codes,
 * which is also left in c->error.
 */
static inline int rtlbtSetup(RtlBtCtx *c, const uint8_t *fw, uint32_t fwLen,
                             uint8_t *payload, uint32_t payloadCap)
{
    static const uint8_t secProj[5] = { 0x10, 0xA4, 0xAD, 0x00, 0xb0 };
    const uint8_t *p = NULL;
    uint32_t n = 0;

    c->error = RTLBT_OK;
    c->stage = RTLBT_STAGE_VERSION;
    if (!rtlbtReadLocalVersion(c, &c->before))
        return (c->error = RTLBT_E_LOCAL_VERSION);
    c->rom = c->before;
    RTLBT_LOG("hci_ver=%02x hci_rev=%04x lmp_ver=%02x lmp_subver=%04x manufacturer=%04x\n",
              c->rom.hci_ver, c->rom.hci_rev, c->rom.lmp_ver, c->rom.lmp_subver, c->rom.manufacturer);

    if (!c->forceReload && rtlbtRunsOurPatch(&c->rom)) {
        c->alreadyLoaded = 1;
        c->after = c->rom;
        c->haveAfter = 1;
        RTLBT_LOG("the controller already runs firmware 0x%04x%04x; nothing to load\n",
                  c->rom.hci_rev, c->rom.lmp_subver);
        c->stage = RTLBT_STAGE_DONE;
        return (c->error = RTLBT_OK);
    }

    if (!rtlbtIs8922A(&c->rom)) {
        /* Linux btrtl_initialize(): drop the running patch, wait, look again, once. */
        c->stage = RTLBT_STAGE_DROP;
        RTLBT_LOG("not the ROM values of an RTL8922A; asking the controller to drop its patch\n");
        c->cmd[0] = (uint8_t)(RTLBT_OP_DROP_FW & 0xff);
        c->cmd[1] = (uint8_t)(RTLBT_OP_DROP_FW >> 8);
        c->cmd[2] = 0;
        if (c->t.send(c->t.ctx, c->cmd, 3, RTLBT_TIMEOUT_MS) != 0)
            return (c->error = RTLBT_E_DROP);
        c->dropped = 1;
        c->t.sleepMs(c->t.ctx, RTLBT_DROP_WAIT_MS);
        if (!rtlbtReadLocalVersion(c, &c->rom))
            return (c->error = RTLBT_E_LOCAL_VERSION);
        RTLBT_LOG("after the drop: hci_ver=%02x hci_rev=%04x lmp_ver=%02x lmp_subver=%04x\n",
                  c->rom.hci_ver, c->rom.hci_rev, c->rom.lmp_ver, c->rom.lmp_subver);
        if (!rtlbtIs8922A(&c->rom))
            return (c->error = RTLBT_E_UNSUPPORTED);
    }

    c->stage = RTLBT_STAGE_ROM_VERSION;
    if (!rtlbtCmd(c, RTLBT_OP_READ_ROM_VER, NULL, 0, &p, &n) || n < 2 || p[0] != 0) {
        RTLBT_LOG("Read ROM Version failed\n");
        return (c->error = RTLBT_E_ROM_VERSION);
    }
    c->romVersion = p[1];
    RTLBT_LOG("rom_version %u\n", c->romVersion);

    c->stage = RTLBT_STAGE_KEY_ID;
    c->keyId = 0;
    c->keyIdRead = 0;
    if (rtlbtCmd(c, RTLBT_OP_READ_REG16, secProj, sizeof(secProj), &p, &n) && n >= 3 && p[0] == 0) {
        c->keyId = p[1];
        c->keyIdRead = 1;
        RTLBT_LOG("key id %u\n", c->keyId);
    } else {
        RTLBT_LOG("could not read the key id, assuming 0\n");
    }

    c->stage = RTLBT_STAGE_PARSE;
    if (fwLen <= 8 || memcmp(fw, "RTBTCore", 8) != 0) {
        RTLBT_LOG("the firmware does not start with RTBTCore\n");
        return (c->error = RTLBT_E_FW_FORMAT);
    }
    c->projectId = rtlFindProjectId(fw, fwLen);
    if (c->projectId < 0 || rtlLmpForProjectId(c->projectId) != RTLBT_8922A_LMP_SUBVER) {
        RTLBT_LOG("the firmware is not for the RTL8922A (project id %d)\n", c->projectId);
        return (c->error = RTLBT_E_FW_FORMAT);
    }
    uint32_t len = rtlParseFirmwareV2(fw, fwLen, c->romVersion, c->keyId,
                                      c->scratch, RTLBT_MAX_SUBSECS, payload, payloadCap);
    if (len == 0 || len > payloadCap) {
        RTLBT_LOG("no patch in the firmware for rom_version %u (result %u)\n", c->romVersion, len);
        return (c->error = RTLBT_E_FW_NO_PATCH);
    }
    c->payloadLen = len;
    RTLBT_LOG("patch for rom_version %u: %u bytes\n", c->romVersion, len);

    c->stage = RTLBT_STAGE_DOWNLOAD;
    int e = rtlbtDownload(c, payload, len);
    if (e != RTLBT_OK)
        return (c->error = e);

    c->stage = RTLBT_STAGE_VERIFY;
    if (rtlbtReadLocalVersion(c, &c->after)) {
        c->haveAfter = 1;
        RTLBT_LOG("firmware version now 0x%04x%04x\n", c->after.hci_rev, c->after.lmp_subver);
    } else {
        RTLBT_LOG("the download finished, but the version could not be read back\n");
    }

    c->stage = RTLBT_STAGE_DONE;
    return (c->error = RTLBT_OK);
}

#endif /* rtlbt_core_h */
