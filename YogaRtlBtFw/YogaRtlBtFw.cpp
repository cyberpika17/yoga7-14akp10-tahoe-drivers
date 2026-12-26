/*
 * YogaRtlBtFw.cpp - kernel extension that loads the Realtek patch firmware into the
 * Bluetooth controller of the Lenovo Yoga 7 14AKP10 (RTL8922AE, USB 0bda:d922) when
 * the controller appears, and then lets go of it so that macOS can use it.
 *
 * Derived from RealtekBluetoothFirmware 1.0.3
 *   RealtekBluetoothFirmware.cpp, BtRtl.cpp   Copyright (C) 2026 thegwchr, GPL-2.0-or-later
 *   USBDeviceController.cpp                   Copyright (C) 2021 zxystd (IntelBluetoothFirmware)
 *
 * Changes made on 2026-12-12:
 *   - one file, one device (0bda:d922), one firmware, embedded as it is (no zlib)
 *   - the protocol steps live in rtlbt_core.h and are tested by hosttest.cpp
 *   - waiting for an event no longer misses a wake-up that comes early, and a wait
 *     that times out stops the pending read before it returns
 *   - interface 0 is chosen by its number, not by its position
 *   - the result is published as properties on the USB device
 *
 * Changes made on 2026-12-17 (version 1.2.0):
 *   - the event pipe is read one packet (wMaxPacketSize) at a time and events are put
 *     together here, as Linux btusb does (1.1.0 asked for 4096 bytes per read; on this
 *     laptop every command took 4.096 s, and this is the first suspect)
 *   - the read is queued before each command is sent, not after
 *   - how long requests and answers take is logged and published (YogaRtlBtFw-timing)
 *   - a controller that already runs this firmware is left alone (see rtlbt_core.h);
 *     boot argument -yogabtreload loads it again anyway
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/usb/USB.h>
#include <IOKit/usb/IOUSBHostDevice.h>
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/StandardUSB.h>
#include <libkern/OSByteOrder.h>
#include <libkern/libkern.h>
#include <libkern/version.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>

#define YLog(fmt, x...) IOLog("YogaRtlBtFw: " fmt, ##x)
#define RTLBT_LOG(fmt, x...) IOLog("YogaRtlBtFw: " fmt, ##x)

#include "rtlbt_core.h"
#include "fw_rtl8922au.h"

#define kYogaVendorID   0x0bda
#define kYogaProductID  0xd922

/* ------------------------------------------------------------------------------------
 * USB side: interface 0 of the controller, its interrupt-in pipe for events, and the
 * control request that carries HCI commands.
 * ---------------------------------------------------------------------------------- */

struct YogaIntrResp {
    IOReturn status;
    uint32_t dataLen;
    bool     done;
    uint64_t when;        /* uptime at completion */
};

/* How long each command took, to find out where the time goes (1.1.0: 4.096 s each). */
struct YogaTiming {
    uint32_t count;       /* commands measured */
    uint32_t logged;      /* detail lines written */
    uint64_t reqSum, reqMax;     /* the control request (sending the command), microseconds */
    uint64_t ansSum, ansMax;     /* from sending to the first event packet */
    uint64_t wakeSum, wakeMax;   /* from that packet's completion to this thread running again */
};

class YogaRtlUSB : public OSObject {
    OSDeclareDefaultStructors(YogaRtlUSB)

public:
    bool initWith(IOService *client, IOUSBHostDevice *dev);
    void free() override;

    bool initConfiguration();
    bool findInterface();
    bool findPipes();

    IOReturn readEvent(uint8_t *buf, uint32_t cap, uint32_t *size, uint32_t timeoutMs);
    IOReturn sendHCIRequest(const uint8_t *pkt, uint32_t len, uint32_t timeout);
    void     timingText(char *out, size_t cap);
    uint32_t maxPacket() const { return mMaxPacket; }

    static void interruptHandler(void *owner, void *parameter, IOReturn status, uint32_t bytesTransferred);

private:
    IOReturn queueRead();
    IOReturn waitRead(uint64_t deadline, uint32_t *dataLen, uint64_t *when);

    IOUSBHostDevice           *m_pDevice;
    IOService                 *m_pClient;
    IOUSBHostInterface        *m_pInterface;
    IOUSBHostPipe             *m_pInterruptReadPipe;
    IOLock                    *_hciLock;
    IOBufferMemoryDescriptor  *mReadBuffer;
    bool                       mPrepared;
    bool                       mInterfaceOpen;
    bool                       mReadQueued;   /* a read of the event pipe is outstanding */
    uint32_t                   mMaxPacket;    /* wMaxPacketSize of the event pipe = size of one read */
    YogaIntrResp               m_resp;
    /* timing of the command in flight */
    uint64_t                   mSendStart;
    bool                       mFirstEventPending;
    YogaTiming                 mTiming;
};

OSDefineMetaClassAndStructors(YogaRtlUSB, OSObject)

static uint64_t yogaMicros(uint64_t abs)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(abs, &ns);
    return ns / 1000;
}

static uint64_t yogaNow()
{
    uint64_t t = 0;
    clock_get_uptime(&t);
    return t;
}

bool YogaRtlUSB::initWith(IOService *client, IOUSBHostDevice *dev)
{
    if (!OSObject::init())
        return false;
    m_pDevice = dev;
    m_pClient = client;
    m_pInterface = NULL;
    m_pInterruptReadPipe = NULL;
    mReadBuffer = NULL;
    mPrepared = false;
    mInterfaceOpen = false;
    mReadQueued = false;
    mMaxPacket = 0;
    m_resp.status = kIOReturnSuccess;
    m_resp.dataLen = 0;
    m_resp.done = false;
    m_resp.when = 0;
    mSendStart = 0;
    mFirstEventPending = false;
    memset(&mTiming, 0, sizeof(mTiming));

    _hciLock = IOLockAlloc();
    if (!_hciLock)
        return false;
    return true;
}

void YogaRtlUSB::free()
{
    if (m_pInterruptReadPipe) {
        m_pInterruptReadPipe->abort(IOUSBHostIOSource::kAbortSynchronous);
        mReadQueued = false;
        OSSafeReleaseNULL(m_pInterruptReadPipe);
    }
    if (mReadBuffer) {
        if (mPrepared)
            mReadBuffer->complete(kIODirectionIn);
        OSSafeReleaseNULL(mReadBuffer);
    }
    if (m_pInterface) {
        if (mInterfaceOpen && m_pClient)
            m_pInterface->close(m_pClient);
        mInterfaceOpen = false;
        OSSafeReleaseNULL(m_pInterface);
    }
    if (_hciLock) {
        IOLockFree(_hciLock);
        _hciLock = NULL;
    }
    m_pClient = NULL;
    m_pDevice = NULL;
    OSObject::free();
}

bool YogaRtlUSB::initConfiguration()
{
    const StandardUSB::DeviceDescriptor *dd = m_pDevice->getDeviceDescriptor();
    if (!dd || dd->bNumConfigurations < 1) {
        YLog("the device has no configuration\n");
        return false;
    }
    const StandardUSB::ConfigurationDescriptor *configDescriptor = m_pDevice->getConfigurationDescriptor((uint8_t)0);
    if (!configDescriptor) {
        YLog("getConfigurationDescriptor(0) failed\n");
        return false;
    }
    YLog("set configuration to %d\n", configDescriptor->bConfigurationValue);
    IOReturn ret = m_pDevice->setConfiguration(configDescriptor->bConfigurationValue);
    if (ret != kIOReturnSuccess) {
        YLog("set configuration failed: 0x%x\n", ret);
        return false;
    }
    return true;
}

bool YogaRtlUSB::findInterface()
{
    OSIterator *iterator = m_pDevice->getChildIterator(gIOServicePlane);
    if (iterator == NULL) {
        YLog("cannot list the device's interfaces\n");
        return false;
    }
    IOUSBHostInterface *first = NULL;
    IOUSBHostInterface *zero = NULL;
    OSObject *candidate = NULL;
    while ((candidate = iterator->getNextObject()) != NULL) {
        IOUSBHostInterface *iface = OSDynamicCast(IOUSBHostInterface, candidate);
        if (iface == NULL)
            continue;
        if (first == NULL)
            first = iface;
        const StandardUSB::InterfaceDescriptor *id = iface->getInterfaceDescriptor();
        if (id != NULL && id->bInterfaceNumber == 0) {
            zero = iface;
            break;
        }
    }
    IOUSBHostInterface *chosen = zero ? zero : first;
    if (chosen)
        chosen->retain();
    OSSafeReleaseNULL(iterator);
    if (chosen == NULL) {
        YLog("no interface found\n");
        return false;
    }
    m_pInterface = chosen;
    if (!m_pInterface->open(m_pClient)) {
        YLog("cannot open interface 0 (something else holds it)\n");
        return false;
    }
    mInterfaceOpen = true;
    return true;
}

bool YogaRtlUSB::findPipes()
{
    const StandardUSB::ConfigurationDescriptor *configDescriptor = m_pInterface->getConfigurationDescriptor();
    const StandardUSB::InterfaceDescriptor *interfaceDescriptor = m_pInterface->getInterfaceDescriptor();
    if (configDescriptor == NULL || interfaceDescriptor == NULL) {
        YLog("no descriptors for the interface\n");
        return false;
    }
    const EndpointDescriptor *endpointDescriptor = NULL;
    uint32_t maxPacket = 0, interval = 0;
    while ((endpointDescriptor = StandardUSB::getNextEndpointDescriptor(configDescriptor, interfaceDescriptor, endpointDescriptor))) {
        uint8_t epDirection = StandardUSB::getEndpointDirection(endpointDescriptor);
        uint8_t epType = StandardUSB::getEndpointType(endpointDescriptor);
        if (epDirection == kUSBIn && epType == kUSBInterrupt && m_pInterruptReadPipe == NULL) {
            maxPacket = USBToHost16(endpointDescriptor->wMaxPacketSize) & 0x7ff;
            interval = endpointDescriptor->bInterval;
            m_pInterruptReadPipe = m_pInterface->copyPipe(StandardUSB::getEndpointAddress(endpointDescriptor));
            if (m_pInterruptReadPipe == NULL) {
                YLog("cannot get the event pipe\n");
                return false;
            }
        }
    }
    if (m_pInterruptReadPipe == NULL) {
        YLog("the interface has no interrupt-in endpoint\n");
        return false;
    }
    /* Read one packet at a time, as Linux btusb does, and put events together here. */
    if (maxPacket < 8)
        maxPacket = 16;
    mMaxPacket = maxPacket;
    YLog("event pipe: packets of %u bytes, interval %u\n", maxPacket, interval);

    mReadBuffer = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionIn, mMaxPacket);
    if (!mReadBuffer) {
        YLog("cannot allocate the read buffer\n");
        return false;
    }
    if (mReadBuffer->prepare(kIODirectionIn) != kIOReturnSuccess) {
        YLog("cannot prepare the read buffer\n");
        return false;
    }
    mPrepared = true;
    return true;
}

void YogaRtlUSB::interruptHandler(void *owner, void *parameter, IOReturn status, uint32_t bytesTransferred)
{
    YogaRtlUSB *usb = (YogaRtlUSB *)owner;
    YogaIntrResp *resp = (YogaIntrResp *)parameter;
    if (!usb || !resp || !usb->_hciLock)
        return;
    uint64_t now = yogaNow();
    IOLockLock(usb->_hciLock);
    resp->status = status;
    resp->dataLen = bytesTransferred;
    resp->when = now;
    resp->done = true;
    IOLockWakeup(usb->_hciLock, resp, true);
    IOLockUnlock(usb->_hciLock);
}

/* Start one read of the event pipe, unless one is already outstanding. */
IOReturn YogaRtlUSB::queueRead()
{
    if (mReadQueued)
        return kIOReturnSuccess;

    IOLockLock(_hciLock);
    m_resp.status = kIOReturnSuccess;
    m_resp.dataLen = 0;
    m_resp.done = false;
    m_resp.when = 0;
    IOLockUnlock(_hciLock);

    IOUSBHostCompletion comple;
    comple.owner = this;
    comple.action = interruptHandler;
    comple.parameter = &m_resp;

    IOReturn ret = m_pInterruptReadPipe->io(mReadBuffer, (uint32_t)mReadBuffer->getLength(), &comple, 0);
    if (ret == kIOUSBPipeStalled) {
        m_pInterruptReadPipe->clearStall(true);
        ret = m_pInterruptReadPipe->io(mReadBuffer, (uint32_t)mReadBuffer->getLength(), &comple, 0);
    }
    if (ret != kIOReturnSuccess) {
        YLog("event read could not be queued: 0x%x\n", ret);
        return ret;
    }
    mReadQueued = true;
    return kIOReturnSuccess;
}

/* Wait for the outstanding read; on success the packet is in mReadBuffer. */
IOReturn YogaRtlUSB::waitRead(uint64_t deadline, uint32_t *dataLen, uint64_t *when)
{
    IOReturn ret = queueRead();
    if (ret != kIOReturnSuccess)
        return ret;

    bool timedOut = false;
    IOLockLock(_hciLock);
    while (!m_resp.done) {
        if (IOLockSleepDeadline(_hciLock, &m_resp, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
            timedOut = !m_resp.done;
            break;
        }
    }
    IOReturn status = m_resp.status;
    uint32_t n = m_resp.dataLen;
    uint64_t t = m_resp.when;
    IOLockUnlock(_hciLock);

    if (timedOut) {
        /* stop the pending read and wait until that has happened, so nothing fires later */
        m_pInterruptReadPipe->abort(IOUSBHostIOSource::kAbortSynchronous);
        mReadQueued = false;
        return kIOReturnTimeout;
    }
    mReadQueued = false;
    if (status != kIOReturnSuccess) {
        YLog("event read failed: 0x%x\n", status);
        return status;
    }
    if (n > mMaxPacket)
        n = mMaxPacket;
    *dataLen = n;
    if (when)
        *when = t;
    return kIOReturnSuccess;
}

/* One whole HCI event: code, length, parameters; may span several packets. */
IOReturn YogaRtlUSB::readEvent(uint8_t *buf, uint32_t cap, uint32_t *size, uint32_t timeoutMs)
{
    uint8_t  evt[260];
    uint32_t have = 0;
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);

    for (;;) {
        uint32_t n = 0;
        uint64_t when = 0;
        IOReturn ret = waitRead(deadline, &n, &when);
        if (ret == kIOReturnTimeout) {
            YLog("no event within %u ms (%u bytes of a started event)\n", timeoutMs, have);
            return ret;
        }
        if (ret != kIOReturnSuccess)
            return ret;

        if (mFirstEventPending) {
            /* first packet after a command: where did the time go? */
            mFirstEventPending = false;
            uint64_t woke = yogaNow();
            uint64_t ans  = (when > mSendStart) ? yogaMicros(when - mSendStart) : 0;
            uint64_t wake = (woke > when) ? yogaMicros(woke - when) : 0;
            mTiming.ansSum += ans;  if (ans  > mTiming.ansMax)  mTiming.ansMax  = ans;
            mTiming.wakeSum += wake; if (wake > mTiming.wakeMax) mTiming.wakeMax = wake;
            if (mTiming.logged < 4 || ((ans + wake) > 1000000 && mTiming.logged < 8)) {
                mTiming.logged++;
                YLog("timing: command %u: answer after %llu us, thread back %llu us later\n",
                     mTiming.count, (unsigned long long)ans, (unsigned long long)wake);
            }
        }

        if (n == 0)
            continue;                       /* empty packet: keep reading */
        if (have + n > sizeof(evt))
            n = (uint32_t)sizeof(evt) - have;
        memcpy(evt + have, mReadBuffer->getBytesNoCopy(), n);
        have += n;
        if (have >= 2 && have >= 2u + evt[1])
            break;                          /* the event is complete */
        if (have >= sizeof(evt))
            break;
    }

    uint32_t len = (have >= 2 && have > 2u + evt[1]) ? 2u + evt[1] : have;
    uint32_t out = (len < cap) ? len : cap;
    if (buf)
        memcpy(buf, evt, out);
    if (size)
        *size = out;
    return kIOReturnSuccess;
}

IOReturn YogaRtlUSB::sendHCIRequest(const uint8_t *pkt, uint32_t len, uint32_t timeout)
{
    /* Have the event read waiting before the command goes out (as btusb keeps one
       interrupt read submitted all the time), so the answer can be taken at once. */
    (void)queueRead();

    uint32_t actualLength = 0;
    StandardUSB::DeviceRequest request;
    request.bmRequestType = makeDeviceRequestbmRequestType(kRequestDirectionOut, kRequestTypeClass, kRequestRecipientDevice);
    request.bRequest = 0;
    request.wValue = 0;
    request.wIndex = 0;
    request.wLength = (uint16_t)len;

    mSendStart = yogaNow();
    IOReturn ret = m_pInterface->deviceRequest(request, (void *)pkt, actualLength, timeout);
    uint64_t req = yogaMicros(yogaNow() - mSendStart);
    mTiming.count++;
    mTiming.reqSum += req;
    if (req > mTiming.reqMax)
        mTiming.reqMax = req;
    if (mTiming.count <= 4 || (req > 1000000 && mTiming.logged < 8)) {
        if (mTiming.count > 4) mTiming.logged++;
        YLog("timing: command %u: request took %llu us\n", mTiming.count, (unsigned long long)req);
    }
    mFirstEventPending = true;
    return ret;
}

void YogaRtlUSB::timingText(char *out, size_t cap)
{
    uint32_t n = mTiming.count ? mTiming.count : 1;
    snprintf(out, cap, "commands %u; request avg %llu max %llu us; answer avg %llu max %llu us; wake-up avg %llu max %llu us; packet %u bytes",
             mTiming.count,
             (unsigned long long)(mTiming.reqSum / n), (unsigned long long)mTiming.reqMax,
             (unsigned long long)(mTiming.ansSum / n), (unsigned long long)mTiming.ansMax,
             (unsigned long long)(mTiming.wakeSum / n), (unsigned long long)mTiming.wakeMax,
             mMaxPacket);
}

/* glue between rtlbt_core.h and YogaRtlUSB */

static int yogaSend(void *ctx, const uint8_t *pkt, uint32_t len, uint32_t timeoutMs)
{
    IOReturn ret = ((YogaRtlUSB *)ctx)->sendHCIRequest(pkt, len, timeoutMs);
    if (ret != kIOReturnSuccess)
        YLog("command request failed: 0x%x\n", ret);
    return ret == kIOReturnSuccess ? 0 : 1;
}

static int yogaRecv(void *ctx, uint8_t *buf, uint32_t cap, uint32_t *len, uint32_t timeoutMs)
{
    return ((YogaRtlUSB *)ctx)->readEvent(buf, cap, len, timeoutMs) == kIOReturnSuccess ? 0 : 1;
}

static void yogaSleep(void *ctx, uint32_t ms)
{
    (void)ctx;
    IOSleep(ms);
}

/* ------------------------------------------------------------------------------------
 * The driver
 * ---------------------------------------------------------------------------------- */

class YogaRtlBtFw : public IOService {
    OSDeclareDefaultStructors(YogaRtlBtFw)

public:
    bool init(OSDictionary *dictionary = NULL) override;
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) override;

private:
    bool loadFirmware();
    void publish(const RtlBtCtx *c, const char *note);

    IOUSBHostDevice *m_pDevice;
    bool             m_pmStarted;
};

#define super IOService
OSDefineMetaClassAndStructors(YogaRtlBtFw, IOService)

#define kYogaPowerOff 0

static IOPMPowerState yogaTwoStates[2] =
{
    {1, kYogaPowerOff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {1, kIOPMPowerOn, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0}
};

bool YogaRtlBtFw::init(OSDictionary *dictionary)
{
    m_pDevice = NULL;
    m_pmStarted = false;
    return super::init(dictionary);
}

IOService *YogaRtlBtFw::probe(IOService *provider, SInt32 *score)
{
    if (!super::probe(provider, score))
        return NULL;
    // Off switches. "-probefake" is in the boot arguments of the rescue stick's OpenCore only: a start from the
    // stick must stay exactly as it always was, so that it remains the way back if this loader misbehaves.
    UInt32 flag = 0;
    if (PE_parse_boot_argn("-yogabtoff", &flag, sizeof(flag)) || PE_parse_boot_argn("-probefake", &flag, sizeof(flag)))
        return NULL;
    IOUSBHostDevice *device = OSDynamicCast(IOUSBHostDevice, provider);
    if (!device)
        return NULL;
    const StandardUSB::DeviceDescriptor *dd = device->getDeviceDescriptor();
    if (!dd)
        return NULL;
    UInt16 vendorID  = USBToHost16(dd->idVendor);
    UInt16 productID = USBToHost16(dd->idProduct);
    if (vendorID != kYogaVendorID || productID != kYogaProductID)
        return NULL;
    YLog("probe: %s vendor 0x%04x product 0x%04x\n", device->getName(), vendorID, productID);
    return this;
}

void YogaRtlBtFw::publish(const RtlBtCtx *c, const char *note)
{
    char line[320];
    if (!m_pDevice)
        return;
    if (c) {
        snprintf(line, sizeof(line),
                 "stage %d code %d (%s); before %02x/%04x/%04x; rom %02x/%04x/%04x; already %u; dropped %u; rom_version %u; key %u%s; patch %u bytes; fragments %u/%u; last status 0x%02x",
                 c->stage, c->error, rtlbtErrorText(c->error),
                 c->before.hci_ver, c->before.hci_rev, c->before.lmp_subver,
                 c->rom.hci_ver, c->rom.hci_rev, c->rom.lmp_subver,
                 c->alreadyLoaded, c->dropped, c->romVersion, c->keyId, c->keyIdRead ? "" : " (not read)",
                 c->payloadLen, c->fragsSent, c->fragsTotal, c->lastStatus);
        m_pDevice->setProperty("YogaRtlBtFw-steps", line);
        if (c->haveAfter) {
            snprintf(line, sizeof(line), "0x%04x%04x", c->after.hci_rev, c->after.lmp_subver);
            m_pDevice->setProperty("YogaRtlBtFw-version", line);
        }
    }
    if (note)
        m_pDevice->setProperty("YogaRtlBtFw-result", note);
}

bool YogaRtlBtFw::loadFirmware()
{
    bool ok = false;
    YogaRtlUSB *usb = NULL;
    RtlBtCtx *c = NULL;
    uint8_t *work = NULL;
    const char *note = "failed: out of memory";

    /* one block of memory: the bookkeeping first, then room for the patch */
    IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withCapacity(sizeof(RtlBtCtx) + FW_RTL8922AU_LEN, kIODirectionInOut);
    if (!mem || !mem->getBytesNoCopy())
        goto done;
    c = (RtlBtCtx *)mem->getBytesNoCopy();
    work = (uint8_t *)mem->getBytesNoCopy() + sizeof(RtlBtCtx);
    memset(c, 0, sizeof(RtlBtCtx));

    note = "failed: USB setup";
    usb = new YogaRtlUSB;
    if (!usb || !usb->initWith(this, m_pDevice))
        goto done;
    if (!usb->initConfiguration())
        goto done;
    if (!usb->findInterface())
        goto done;
    if (!usb->findPipes())
        goto done;

    c->t.ctx = usb;
    c->t.send = yogaSend;
    c->t.recv = yogaRecv;
    c->t.sleepMs = yogaSleep;
    {
        UInt32 flag = 0;
        c->forceReload = PE_parse_boot_argn("-yogabtreload", &flag, sizeof(flag)) ? 1 : 0;
    }

    {
        uint64_t t0 = yogaNow();
        int rc = rtlbtSetup(c, fw_rtl8922au, FW_RTL8922AU_LEN, work, FW_RTL8922AU_LEN);
        uint64_t ms = yogaMicros(yogaNow() - t0) / 1000;
        char line[256];
        usb->timingText(line, sizeof(line));
        YLog("took %llu ms; %s\n", (unsigned long long)ms, line);
        char line2[300];
        snprintf(line2, sizeof(line2), "total %llu ms; %s", (unsigned long long)ms, line);
        m_pDevice->setProperty("YogaRtlBtFw-timing", line2);
        if (rc == RTLBT_OK) {
            ok = true;
            if (c->alreadyLoaded) {
                note = "ok: firmware already running";
                YLog("firmware already running, left as it is\n");
            } else {
                note = "ok: firmware loaded";
                YLog("firmware download complete\n");
            }
        } else {
            note = "failed: firmware not loaded";
            YLog("firmware not loaded: %s (stage %d)\n", rtlbtErrorText(c->error), c->stage);
        }
    }

done:
    publish((c && c->stage != RTLBT_STAGE_NONE) ? c : NULL, note);
    OSSafeReleaseNULL(usb);
    OSSafeReleaseNULL(mem);
    return ok;
}

bool YogaRtlBtFw::start(IOService *provider)
{
    YLog("start\n");
    m_pDevice = OSDynamicCast(IOUSBHostDevice, provider);
    if (m_pDevice == NULL)
        return false;

    PMinit();
    registerPowerDriver(this, yogaTwoStates, 2);
    provider->joinPMtree(this);
    makeUsable();
    m_pmStarted = true;

    if (!super::start(provider)) {
        PMstop();
        m_pmStarted = false;
        m_pDevice = NULL;
        return false;
    }

    if (!m_pDevice->open(this)) {
        YLog("cannot open the device\n");
        m_pDevice->setProperty("YogaRtlBtFw-result", "failed: could not open the device");
        m_pDevice = NULL;
        stop(provider);
        return false;
    }

    bool ok = loadFirmware();

    if (ok) {
        m_pDevice->setProperty("FirmwareLoaded", true);
        if (version_major >= 21)
            m_pDevice->setName("Bluetooth USB Host Controller");
    }
    m_pDevice->close(this);
    m_pDevice = NULL;

    if (!ok) {
        stop(provider);
        return false;
    }
    return true;
}

IOReturn YogaRtlBtFw::setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice)
{
    (void)powerStateOrdinal;
    (void)whatDevice;
    return IOPMAckImplied;
}

void YogaRtlBtFw::stop(IOService *provider)
{
    YLog("stop\n");
    if (m_pmStarted) {
        PMstop();
        m_pmStarted = false;
    }
    super::stop(provider);
}
