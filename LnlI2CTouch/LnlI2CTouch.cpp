// SPDX-License-Identifier: MIT
// LnlI2CTouch.cpp — Intel Lunar Lake LPSS I2C4 (8086:a850) Goodix GXTP7386 (0x27C6:0x0121)
// HID-over-I2C Touchscreen + Active Stylus Driver:
// - 1-finger & active stylus: crisp absolute pointer via LnlTouchHidDevice
// - 2..10 fingers: native macOS Magic Trackpad 2 multi-touch gestures via LnlTouchMt2Nub ->
//   VoodooInput -> AppleMultitouchDriver (synced with System Settings -> Trackpad!)
// - Live 4-way screen rotation coordinate sync and S0ix D3hot power management.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <sys/sysctl.h>

#include "LnlHidParse.h"

#define TLOG(fmt, ...) IOLog("LnlI2CTouch: " fmt "\n", ##__VA_ARGS__)

namespace {

// Intel LPSS private registers (BAR0 + 0x200)
constexpr uint32_t kLpssClocks        = 0x200;
constexpr uint32_t kLpssResets        = 0x204;
constexpr uint32_t kLpssCaps          = 0x2FC;
constexpr uint32_t kLpssResetRelease  = 0x00000007u;

// DesignWare APB I2C registers (BAR0 + 0x000)
constexpr uint32_t kDwIcCon           = 0x00;
constexpr uint32_t kDwIcTar           = 0x04;
constexpr uint32_t kDwIcDataCmd       = 0x10;
constexpr uint32_t kDwIcSsSclHcnt     = 0x14;
constexpr uint32_t kDwIcSsSclLcnt     = 0x18;
constexpr uint32_t kDwIcFsSclHcnt     = 0x1C;
constexpr uint32_t kDwIcFsSclLcnt     = 0x20;
constexpr uint32_t kDwIcIntrMask      = 0x30;
constexpr uint32_t kDwIcRawIntrStat   = 0x34;
constexpr uint32_t kDwIcClrIntr       = 0x40;
constexpr uint32_t kDwIcClrTxAbrt     = 0x54;
constexpr uint32_t kDwIcClrStopDet    = 0x60;
constexpr uint32_t kDwIcEnable        = 0x6C;
constexpr uint32_t kDwIcStatus        = 0x70;
constexpr uint32_t kDwIcSdaHold       = 0x7C;
constexpr uint32_t kDwIcTxAbrtSource  = 0x80;
constexpr uint32_t kDwIcEnableStatus  = 0x9C;
constexpr uint32_t kDwIcCompParam1    = 0xF4;
constexpr uint32_t kDwIcCompVersion   = 0xF8;
constexpr uint32_t kDwIcCompType      = 0xFC;

constexpr uint32_t kDwCompTypeMagic   = 0x44570140u;

constexpr uint32_t kDwConMaster       = 1u << 0;
constexpr uint32_t kDwConSpeedStd     = 1u << 1;
constexpr uint32_t kDwConSpeedFast    = 2u << 1;
constexpr uint32_t kDwConRestartEn    = 1u << 5;
constexpr uint32_t kDwConSlaveDisable = 1u << 6;

constexpr uint32_t kDwCmdRead         = 1u << 8;
constexpr uint32_t kDwCmdStop         = 1u << 9;
constexpr uint32_t kDwCmdRestart      = 1u << 10;

constexpr uint32_t kDwStatActivity    = 1u << 0;
constexpr uint32_t kDwStatTfnf        = 1u << 1;
constexpr uint32_t kDwStatTfe         = 1u << 2;
constexpr uint32_t kDwStatRfne        = 1u << 3;
constexpr uint32_t kDwStatMstActivity = 1u << 5;
constexpr uint32_t kDwIntrTxAbrt      = 1u << 6;

// Microsoft HID-over-I2C _DSM UUID: 3cdff6f7-4267-4555-ad05-b30a3d8938de
constexpr uint8_t kHidI2cDsmUuid[16] = {
	0xF7, 0xF6, 0xDF, 0x3C, 0x67, 0x42, 0x55, 0x45,
	0xAD, 0x05, 0xB3, 0x0A, 0x3D, 0x89, 0x38, 0xDE
};

constexpr size_t kMaxReportDesc = 2048;
constexpr size_t kMaxInputPkt   = 256;

// Native macOS Absolute Pointer (0..28800 x 0..18000) + 3 Buttons + Vertical Wheel + Horizontal AC Pan
// Report ID 1, 8 bytes: [id, buttons, xLo, xHi, yLo, yHi, wheel, pan]
constexpr uint8_t kVirtualHidReportDesc[] = {
	0x05, 0x01,        // Usage Page (Generic Desktop)
	0x09, 0x02,        // Usage (Mouse)
	0xA1, 0x01,        // Collection (Application)
	0x85, 0x01,        //   Report ID (1)
	0x09, 0x01,        //   Usage (Pointer)
	0xA1, 0x00,        //   Collection (Physical)
	0x05, 0x09,        //     Usage Page (Button)
	0x19, 0x01,        //     Usage Minimum (Button 1)
	0x29, 0x03,        //     Usage Maximum (Button 3)
	0x15, 0x00,        //     Logical Minimum (0)
	0x25, 0x01,        //     Logical Maximum (1)
	0x95, 0x03,        //     Report Count (3)
	0x75, 0x01,        //     Report Size (1)
	0x81, 0x02,        //     Input (Data, Var, Abs)
	0x95, 0x01,        //     Report Count (1)
	0x75, 0x05,        //     Report Size (5)
	0x81, 0x03,        //     Input (Const, Var, Abs)
	0x05, 0x01,        //     Usage Page (Generic Desktop)
	0x09, 0x30,        //     Usage (X)
	0x15, 0x00,        //     Logical Minimum (0)
	0x26, 0x80, 0x70,  //     Logical Maximum (28800)
	0x35, 0x00,        //     Physical Minimum (0)
	0x46, 0x40, 0x0B,  //     Physical Maximum (2880)
	0x75, 0x10,        //     Report Size (16)
	0x95, 0x01,        //     Report Count (1)
	0x81, 0x02,        //     Input (Data, Var, Abs)
	0x09, 0x31,        //     Usage (Y)
	0x15, 0x00,        //     Logical Minimum (0)
	0x26, 0x50, 0x46,  //     Logical Maximum (18000)
	0x35, 0x00,        //     Physical Minimum (0)
	0x46, 0x08, 0x07,  //     Physical Maximum (1800)
	0x75, 0x10,        //     Report Size (16)
	0x95, 0x01,        //     Report Count (1)
	0x81, 0x02,        //     Input (Data, Var, Abs)
	0x09, 0x38,        //     Usage (Wheel)
	0x15, 0x81,        //     Logical Minimum (-127)
	0x25, 0x7F,        //     Logical Maximum (127)
	0x35, 0x00,        //     Physical Minimum (0)
	0x45, 0x00,        //     Physical Maximum (0)
	0x75, 0x08,        //     Report Size (8)
	0x95, 0x01,        //     Report Count (1)
	0x81, 0x06,        //     Input (Data, Var, Rel)
	0x05, 0x0C,        //     Usage Page (Consumer)
	0x0A, 0x38, 0x02,  //     Usage (AC Pan)
	0x15, 0x81,        //     Logical Minimum (-127)
	0x25, 0x7F,        //     Logical Maximum (127)
	0x75, 0x08,        //     Report Size (8)
	0x95, 0x01,        //     Report Count (1)
	0x81, 0x06,        //     Input (Data, Var, Rel)
	0xC0,              //   End Collection
	0xC0               // End Collection
};

IOPMPowerState kPowerStates[2] = {
	{ kIOPMPowerStateVersion1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
	{ kIOPMPowerStateVersion1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
};

static uint64_t monotonicMs() {
	uint64_t abstime = mach_absolute_time();
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(abstime, &ns);
	return ns / 1000000ull;
}

}   // namespace

// ---- Native macOS IOHIDDevice child exposing absolute pointer + 2-axis scroll ----
class LnlTouchHidDevice : public IOHIDDevice {
	OSDeclareDefaultStructors(LnlTouchHidDevice)

private:
	uint16_t fVid = 0x27C6;
	uint16_t fPid = 0x0121;
	uint16_t fVer = 0x0100;

public:
	void setIds(uint16_t vid, uint16_t pid, uint16_t ver) { fVid = vid; fPid = pid; fVer = ver; }

	bool handleStart(IOService *provider) override {
		if (!IOHIDDevice::handleStart(provider)) return false;
		setProperty("Built-In", kOSBooleanTrue);
		return true;
	}

	OSString *newTransportString() const override { return OSString::withCString("I2C"); }
	OSString *newManufacturerString() const override { return OSString::withCString("Goodix"); }
	OSString *newProductString() const override { return OSString::withCString("MegaBook TouchScreen"); }
	OSNumber *newVendorIDNumber() const override { return OSNumber::withNumber(fVid, 32); }
	OSNumber *newProductIDNumber() const override { return OSNumber::withNumber(fPid, 32); }
	OSNumber *newVersionNumber() const override { return OSNumber::withNumber(fVer, 32); }
	OSNumber *newPrimaryUsagePageNumber() const override { return OSNumber::withNumber(0x01u, 32); }
	OSNumber *newPrimaryUsageNumber() const override { return OSNumber::withNumber(0x02u, 32); }

	IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override {
		if (!descriptor) return kIOReturnBadArgument;
		IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
		    kVirtualHidReportDesc, sizeof(kVirtualHidReportDesc), kIODirectionNone);
		if (!buf) return kIOReturnNoMemory;
		*descriptor = buf;
		return kIOReturnSuccess;
	}

	void postPointerReport(const lnltouch::PointerHidReport &r) {
		uint8_t raw[8];
		lnltouch::encodePointerReport(r, raw);
		if (IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withBytes(raw, sizeof(raw), kIODirectionNone)) {
			(void)handleReport(mem, kIOHIDReportTypeInput, kIOHIDOptionsTypeNone);
			mem->release();
		}
	}
};

OSDefineMetaClassAndStructors(LnlTouchHidDevice, IOHIDDevice)

// ---- Child IOService nub matched by VoodooInput (Magic Trackpad 2 / AppleMultitouchDriver) ----
class LnlTouchMt2Nub : public IOService {
	OSDeclareDefaultStructors(LnlTouchMt2Nub)

private:
	IOLock *fClientLock = nullptr;
	IOService *fVoodooInput = nullptr;

public:
	bool init(OSDictionary *dict = nullptr) override {
		if (!IOService::init(dict)) return false;
		fClientLock = IOLockAlloc();
		return fClientLock != nullptr;
	}

	void free() override {
		if (fClientLock) {
			IOLockFree(fClientLock);
			fClientLock = nullptr;
		}
		IOService::free();
	}

	bool start(IOService *provider) override {
		if (!IOService::start(provider)) return false;
		setProperty("VoodooInputSupported", kOSBooleanTrue);
		setProperty("IOFBTransform", (uint64_t)0, 32);
		setProperty("Logical Max X", (uint64_t)lnltouch::kGoodixMaxX, 32);
		setProperty("Logical Max Y", (uint64_t)lnltouch::kGoodixMaxY, 32);
		// 160.00 mm x 100.00 mm (0.01 mm units, matching VoodooInput / Magic Trackpad 2 16:10 proportions)
		setProperty("Physical Max X", (uint64_t)16000, 32);
		setProperty("Physical Max Y", (uint64_t)10000, 32);
		return true;
	}

	bool handleOpen(IOService *forClient, IOOptionBits options, void *arg) override {
		if (!IOService::handleOpen(forClient, options, arg)) return false;
		if (forClient && forClient->getProperty("VoodooInput Instance") == kOSBooleanTrue) {
			IOLockLock(fClientLock);
			fVoodooInput = forClient;
			IOLockUnlock(fClientLock);
			TLOG("LnlTouchMt2Nub opened by VoodooInput");
		}
		return true;
	}

	void handleClose(IOService *forClient, IOOptionBits options) override {
		if (forClient && fClientLock) {
			IOLockLock(fClientLock);
			if (fVoodooInput == forClient) {
				fVoodooInput = nullptr;
				TLOG("LnlTouchMt2Nub closed by VoodooInput");
			}
			IOLockUnlock(fClientLock);
		}
		IOService::handleClose(forClient, options);
	}

	bool isVoodooConnected() const {
		if (!fClientLock) return false;
		IOLockLock(fClientLock);
		const bool ok = (fVoodooInput != nullptr);
		IOLockUnlock(fClientLock);
		return ok;
	}

	bool sendEvent(lnltouch::VoodooInputEvent &evt) {
		if (!fClientLock) return false;
		IOLockLock(fClientLock);
		IOService *client = fVoodooInput;
		if (client) client->retain();
		IOLockUnlock(fClientLock);
		if (!client) return false;
		(void)messageClient(lnltouch::kIOMessageVoodooInputMessage, client, &evt, sizeof(evt));
		client->release();
		return true;
	}
};

OSDefineMetaClassAndStructors(LnlTouchMt2Nub, IOService)

// ---- Main I2C4 LPSS + Goodix GXTP7386 Driver ----
class LnlI2CTouch : public IOService {
	OSDeclareDefaultStructors(LnlI2CTouch)

private:
	IOPCIDevice *fPCI = nullptr;
	IOACPIPlatformDevice *fAcpiCtrl = nullptr;
	IOACPIPlatformDevice *fTouchAcpi = nullptr;
	bool fTouchAcpiOpened = false;
	IOMemoryMap *fMMIO = nullptr;
	volatile uint8_t *fRegs = nullptr;
	IOWorkLoop *fWL = nullptr;
	IOInterruptEventSource *fIrq = nullptr;
	IOTimerEventSource *fPollTimer = nullptr;
	IOLock *fLock = nullptr;
	LnlTouchHidDevice *fHidDev = nullptr;
	LnlTouchMt2Nub *fMt2Nub = nullptr;

	// Power & lifecycle
	volatile bool fStopping = false;
	volatile bool fSleeping = false;
	bool fHwReady = false;
	uint32_t fPowerState = 1;
	uint32_t fSuspendCount = 0;
	uint32_t fResumeCount = 0;

	// PCI & LPSS diagnostics
	uint8_t  fPmCapOff = 0;
	uint16_t fPmcsrBefore = 0, fPmcsrAfter = 0, fPciCmd = 0;
	uint32_t fRegClk = 0, fRegRst = 0, fRegCaps = 0, fCompType = 0, fCompVer = 0;
	uint32_t fRxFifoDepth = 16;
	bool     fPs0Called = false;

	// DW I2C timings
	bool     fFastMode = true;
	bool     fAcpiTiming = false;
	uint32_t fSsHcnt = 590, fSsLcnt = 690, fSsHold = 40;
	uint32_t fFsHcnt = 120, fFsLcnt = 200, fFsHold = 30;
	uint32_t fLastAbrtSrc = 0;

	// Discovered TPNL ACPI & HID-over-I2C parameters
	char     fTouchName[24] = "";
	uint8_t  fTouchAddr = 0;
	uint32_t fTouchSpeedHz = 400000;
	uint16_t fHidDescReg = 0x0001;
	bool     fHaveDsmReg = false;
	bool     fTouchFound = false;
	lnltouch::HidI2cDesc fHidDesc = {};

	uint8_t  fReportDesc[kMaxReportDesc] = {};
	uint16_t fReportDescLen = 0;
	bool     fHaveReportDesc = false;

	// IRQ, adaptive polling & gesture state
	bool     fIrqAttached = false;
	bool     fIrqLive = false;
	bool     fIrqTripped = false;
	bool     fPollingActive = false;
	int      fIrqType = -1;
	IOReturn fIrqErr = kIOReturnSuccess;
	uint32_t fIrqCount = 0;
	uint32_t fPollCount = 0;
	uint32_t fPktCount = 0;
	uint32_t fHidDispatched = 0;
	uint32_t fMt2Dispatched = 0;
	uint32_t fZeroPktCount = 0;
	uint32_t fErrCount = 0;
	uint32_t fConsecEmptyIrq = 0;
	uint64_t fLastActiveMs = 0;
	uint8_t  fLastPkt[kMaxInputPkt] = {};
	uint16_t fLastPktLen = 0;

	lnltouch::TouchGestureEngine fGestures {};

	uint32_t rd(uint32_t off) const { return *(volatile uint32_t *)(fRegs + off); }
	void wr(uint32_t off, uint32_t v) { *(volatile uint32_t *)(fRegs + off) = v; }

	void pciWakeD0Locked() {
		if (fAcpiCtrl) {
			if (fAcpiCtrl->evaluateObject("_PS0") == kIOReturnSuccess) fPs0Called = true;
		}
		if (!fPCI) return;
		if (!fPmCapOff) {
			UInt8 off = 0;
			if (fPCI->findPCICapability(kIOPCIPowerManagementCapability, &off) && off && off < 0xFC)
				fPmCapOff = off;
		}
		if (fPmCapOff) {
			fPmcsrBefore = fPCI->configRead16(fPmCapOff + 4);
			if ((fPmcsrBefore & 0x3u) != 0) {
				fPCI->configWrite16(fPmCapOff + 4, (uint16_t)(fPmcsrBefore & ~0x3u));
				IOSleep(10);
			}
			fPmcsrAfter = fPCI->configRead16(fPmCapOff + 4);
		}
		fPCI->setMemoryEnable(true);
		fPCI->setBusMasterEnable(true);
		fPciCmd = fPCI->configRead16(kIOPCIConfigCommand);
	}

	bool dwSetEnableLocked(bool on) {
		const uint32_t want = on ? 1u : 0u;
		wr(kDwIcEnable, want);
		for (int i = 0; i < 1000; i++) {
			if ((rd(kDwIcEnableStatus) & 1u) == want) return true;
			IODelay(10);
		}
		if (!on) {
			wr(kDwIcEnable, 0x2u);
			IODelay(100);
			wr(kDwIcEnable, 0u);
			for (int i = 0; i < 500; i++) {
				if ((rd(kDwIcEnableStatus) & 1u) == 0) return true;
				IODelay(10);
			}
		}
		return false;
	}

	bool lpssInitLocked() {
		pciWakeD0Locked();
		if (fTouchAcpi) (void)fTouchAcpi->evaluateObject("_PS0");

		uint32_t rst = rd(kLpssResets);
		if (rst == 0xFFFFFFFFu) {
			TLOG("BAR0 reads 0xFFFFFFFF (pmcsr=0x%x->0x%x cmd=0x%x)", fPmcsrBefore, fPmcsrAfter, fPciCmd);
			return false;
		}
		if ((rst & kLpssResetRelease) != kLpssResetRelease) {
			wr(kLpssResets, kLpssResetRelease);
			IODelay(200);
		}
		fRegRst = rd(kLpssResets);
		fRegClk = rd(kLpssClocks);
		fRegCaps = rd(kLpssCaps);
		fCompType = rd(kDwIcCompType);
		fCompVer = rd(kDwIcCompVersion);
		if (fCompType != kDwCompTypeMagic) return false;

		const uint32_t cp1 = rd(kDwIcCompParam1);
		const uint32_t rxf = ((cp1 >> 8) & 0xFFu) + 1u;
		fRxFifoDepth = (rxf >= 8 && rxf <= 256) ? rxf : 16u;

		if (!dwSetEnableLocked(false)) {
			wr(kLpssResets, 0u);
			IODelay(100);
			wr(kLpssResets, kLpssResetRelease);
			IODelay(200);
			if (!dwSetEnableLocked(false)) return false;
		}

		wr(kDwIcIntrMask, 0u);
		(void)rd(kDwIcClrIntr);
		wr(kDwIcSsSclHcnt, fSsHcnt);
		wr(kDwIcSsSclLcnt, fSsLcnt);
		wr(kDwIcFsSclHcnt, fFsHcnt);
		wr(kDwIcFsSclLcnt, fFsLcnt);
		wr(kDwIcSdaHold, fFastMode ? fFsHold : fSsHold);

		const uint32_t spd = fFastMode ? kDwConSpeedFast : kDwConSpeedStd;
		wr(kDwIcCon, kDwConMaster | spd | kDwConRestartEn | kDwConSlaveDisable);
		return true;
	}

	void lpssSuspendLocked() {
		if (!fRegs) return;
		(void)dwSetEnableLocked(false);
		wr(kDwIcIntrMask, 0u);
		(void)rd(kDwIcClrIntr);
		wr(kLpssResets, 0u);
	}

	bool i2cWaitIdleLocked() {
		for (int i = 0; i < 4000; i++) {
			const uint32_t st = rd(kDwIcStatus);
			if ((st & (kDwStatActivity | kDwStatMstActivity)) == 0 && (st & kDwStatTfe)) return true;
			IODelay(5);
		}
		return false;
	}

	bool i2cXferLocked(uint8_t addr, const uint8_t *wbuf, size_t wlen, uint8_t *rbuf, size_t rlen) {
		if (!fHwReady || (wlen == 0 && rlen == 0)) return false;
		if (!dwSetEnableLocked(false)) return false;
		wr(kDwIcTar, (uint32_t)(addr & 0x7Fu));
		(void)rd(kDwIcClrIntr);
		(void)rd(kDwIcClrTxAbrt);
		if (!dwSetEnableLocked(true)) return false;

		for (size_t i = 0; i < wlen; i++) {
			bool ready = false;
			for (int t = 0; t < 4000; t++) {
				if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
					fLastAbrtSrc = rd(kDwIcTxAbrtSource);
					(void)rd(kDwIcClrTxAbrt);
					dwSetEnableLocked(false);
					return false;
				}
				if (rd(kDwIcStatus) & kDwStatTfnf) { ready = true; break; }
				IODelay(5);
			}
			if (!ready) { dwSetEnableLocked(false); return false; }
			uint32_t cmd = wbuf[i];
			if (rlen == 0 && i + 1 == wlen) cmd |= kDwCmdStop;
			wr(kDwIcDataCmd, cmd);
		}

		const size_t maxInFlight = (fRxFifoDepth > 4) ? ((fRxFifoDepth - 2 < 12) ? (fRxFifoDepth - 2) : 12) : 4;
		size_t rIssued = 0, rGot = 0;
		int idleSpins = 0;
		while (rGot < rlen) {
			if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
				fLastAbrtSrc = rd(kDwIcTxAbrtSource);
				(void)rd(kDwIcClrTxAbrt);
				dwSetEnableLocked(false);
				return false;
			}
			bool progress = false;
			while (rIssued < rlen && (rIssued - rGot) < maxInFlight && (rd(kDwIcStatus) & kDwStatTfnf)) {
				uint32_t cmd = kDwCmdRead;
				if (wlen > 0 && rIssued == 0) cmd |= kDwCmdRestart;
				if (rIssued + 1 == rlen) cmd |= kDwCmdStop;
				wr(kDwIcDataCmd, cmd);
				rIssued++;
				progress = true;
			}
			while (rGot < rlen && (rd(kDwIcStatus) & kDwStatRfne)) {
				rbuf[rGot++] = (uint8_t)(rd(kDwIcDataCmd) & 0xFFu);
				progress = true;
			}
			if (progress) idleSpins = 0;
			else {
				if (++idleSpins > 12000) { dwSetEnableLocked(false); return false; }
				IODelay(5);
			}
		}

		bool ok = i2cWaitIdleLocked();
		if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
			fLastAbrtSrc = rd(kDwIcTxAbrtSource);
			(void)rd(kDwIcClrTxAbrt);
			ok = false;
		}
		(void)rd(kDwIcClrStopDet);
		dwSetEnableLocked(false);
		return ok;
	}

	// Ultra-fast HID-over-I2C dynamic-length read:
	// Peeks 2-byte length header first (no STOP); if empty (0x0000/0xFFFF), terminates with 1 dummy STOP byte (~85 us!).
	// If non-empty (3..maxLen), seamlessly streams the exact remaining (pktLen-2) bytes in the same I2C transaction!
	int hidReadDynamicPacketLocked(uint8_t *buf, size_t maxLen) {
		if (!fHwReady || !fTouchFound || maxLen < 3) return -1;
		if (!dwSetEnableLocked(false)) return -1;
		wr(kDwIcTar, (uint32_t)(fTouchAddr & 0x7Fu));
		(void)rd(kDwIcClrIntr);
		(void)rd(kDwIcClrTxAbrt);
		if (!dwSetEnableLocked(true)) return -1;

		// Issue 2-byte length header read without STOP
		wr(kDwIcDataCmd, kDwCmdRead);
		wr(kDwIcDataCmd, kDwCmdRead);

		size_t got = 0;
		for (int spin = 0; spin < 4000 && got < 2; spin++) {
			if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
				fLastAbrtSrc = rd(kDwIcTxAbrtSource);
				(void)rd(kDwIcClrTxAbrt);
				dwSetEnableLocked(false);
				return -1;
			}
			while (got < 2 && (rd(kDwIcStatus) & kDwStatRfne)) {
				buf[got++] = (uint8_t)(rd(kDwIcDataCmd) & 0xFFu);
			}
			if (got < 2) IODelay(5);
		}
		if (got < 2) { dwSetEnableLocked(false); return -1; }

		const uint16_t pktLen = lnltouch::rdLe16(buf);
		if (pktLen == 0x0000u || pktLen == 0xFFFFu || pktLen < 3) {
			// Empty/idle packet: close transaction with 1 final STOP byte (~85 us total!)
			wr(kDwIcDataCmd, kDwCmdRead | kDwCmdStop);
			for (int spin = 0; spin < 2000; spin++) {
				if (rd(kDwIcStatus) & kDwStatRfne) { (void)rd(kDwIcDataCmd); break; }
				IODelay(5);
			}
			(void)i2cWaitIdleLocked();
			(void)rd(kDwIcClrStopDet);
			dwSetEnableLocked(false);
			return 0;
		}

		const size_t total = (pktLen <= maxLen) ? (size_t)pktLen : maxLen;
		const size_t maxInFlight = (fRxFifoDepth > 4) ? ((fRxFifoDepth - 2 < 12) ? (fRxFifoDepth - 2) : 12) : 4;
		size_t rIssued = 2;
		int idleSpins = 0;
		while (got < total) {
			if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
				fLastAbrtSrc = rd(kDwIcTxAbrtSource);
				(void)rd(kDwIcClrTxAbrt);
				dwSetEnableLocked(false);
				return -1;
			}
			bool progress = false;
			while (rIssued < total && (rIssued - got) < maxInFlight && (rd(kDwIcStatus) & kDwStatTfnf)) {
				uint32_t cmd = kDwCmdRead;
				if (rIssued + 1 == total) cmd |= kDwCmdStop;
				wr(kDwIcDataCmd, cmd);
				rIssued++;
				progress = true;
			}
			while (got < total && (rd(kDwIcStatus) & kDwStatRfne)) {
				buf[got++] = (uint8_t)(rd(kDwIcDataCmd) & 0xFFu);
				progress = true;
			}
			if (progress) idleSpins = 0;
			else {
				if (++idleSpins > 8000) { dwSetEnableLocked(false); return -1; }
				IODelay(5);
			}
		}

		bool ok = i2cWaitIdleLocked();
		if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) {
			fLastAbrtSrc = rd(kDwIcTxAbrtSource);
			(void)rd(kDwIcClrTxAbrt);
			ok = false;
		}
		(void)rd(kDwIcClrStopDet);
		dwSetEnableLocked(false);
		return ok ? (int)total : -1;
	}

	bool i2cReadReg16Locked(uint8_t addr, uint16_t reg16, uint8_t *buf, size_t len) {
		uint8_t r[2] = { (uint8_t)(reg16 & 0xFFu), (uint8_t)(reg16 >> 8) };
		return i2cXferLocked(addr, r, 2, buf, len);
	}

	// ---- ACPI discovery ----
	static bool acpiHasId(IOACPIPlatformDevice *dev, const char *target) {
		if (!dev || !target) return false;
		const char *nm = dev->getName();
		if (nm && strcmp(nm, target) == 0) return true;
		const char *props[2] = { "name", "compatible" };
		for (int p = 0; p < 2; p++) {
			OSObject *o = dev->copyProperty(props[p]);
			if (!o) continue;
			bool match = false;
			if (OSData *d = OSDynamicCast(OSData, o)) {
				const char *s = (const char *)d->getBytesNoCopy();
				const size_t n = d->getLength();
				size_t off = 0;
				while (off < n) {
					size_t slen = 0;
					while (off + slen < n && s[off + slen] != '\0') slen++;
					if (slen == strlen(target) && memcmp(s + off, target, slen) == 0) { match = true; break; }
					off += slen + 1;
				}
			} else if (OSString *str = OSDynamicCast(OSString, o)) {
				if (strcmp(str->getCStringNoCopy(), target) == 0) match = true;
			}
			o->release();
			if (match) return true;
		}
		return false;
	}

	void readAcpiTimingMethod(const char *method, uint32_t *hcnt, uint32_t *lcnt, uint32_t *hold) {
		if (!fAcpiCtrl) return;
		OSObject *res = nullptr;
		if (fAcpiCtrl->evaluateObject(method, &res) != kIOReturnSuccess || !res) return;
		if (OSArray *arr = OSDynamicCast(OSArray, res)) {
			if (arr->getCount() >= 3) {
				OSNumber *n0 = OSDynamicCast(OSNumber, arr->getObject(0));
				OSNumber *n1 = OSDynamicCast(OSNumber, arr->getObject(1));
				OSNumber *n2 = OSDynamicCast(OSNumber, arr->getObject(2));
				if (n0 && n1 && n2 && n0->unsigned32BitValue() > 0 && n1->unsigned32BitValue() > 0) {
					*hcnt = n0->unsigned32BitValue();
					*lcnt = n1->unsigned32BitValue();
					*hold = n2->unsigned32BitValue();
					fAcpiTiming = true;
				}
			}
		}
		res->release();
	}

	void readTouchDsmHidDescReg(IOACPIPlatformDevice *dev) {
		if (!dev) return;
		OSData *uuid = OSData::withBytes(kHidI2cDsmUuid, sizeof(kHidI2cDsmUuid));
		OSNumber *rev = OSNumber::withNumber(1u, 32);
		OSNumber *fn  = OSNumber::withNumber(1u, 32);
		OSArray *pkg  = OSArray::withCapacity(0);
		if (uuid && rev && fn && pkg) {
			OSObject *params[4] = { uuid, rev, fn, pkg };
			OSObject *ret = nullptr;
			if (dev->evaluateObject("_DSM", &ret, params, 4) == kIOReturnSuccess && ret) {
				if (OSNumber *num = OSDynamicCast(OSNumber, ret)) {
					fHidDescReg = (uint16_t)num->unsigned32BitValue();
					fHaveDsmReg = true;
				}
				ret->release();
			}
		}
		OSSafeReleaseNULL(uuid);
		OSSafeReleaseNULL(rev);
		OSSafeReleaseNULL(fn);
		OSSafeReleaseNULL(pkg);
	}

	void discoverAcpiChildren() {
		OSObject *prop = fPCI ? fPCI->copyProperty("acpi-device") : nullptr;
		fAcpiCtrl = OSDynamicCast(IOACPIPlatformDevice, prop);
		if (!fAcpiCtrl) { OSSafeReleaseNULL(prop); return; }

		readAcpiTimingMethod("SSCN", &fSsHcnt, &fSsLcnt, &fSsHold);
		readAcpiTimingMethod("FMCN", &fFsHcnt, &fFsLcnt, &fFsHold);

		if (OSIterator *it = fAcpiCtrl->getChildIterator(gIOACPIPlane)) {
			while (IORegistryEntry *e = OSDynamicCast(IORegistryEntry, it->getNextObject())) {
				IOACPIPlatformDevice *child = OSDynamicCast(IOACPIPlatformDevice, e);
				if (!child) continue;
				if (acpiHasId(child, "PNP0C50") || acpiHasId(child, "GXTP7386") || acpiHasId(child, "TPNL")) {
					fTouchAcpi = child;
					fTouchAcpi->retain();
					const char *nm = child->getName();
					snprintf(fTouchName, sizeof(fTouchName), "%s", nm ? nm : "TPNL");
					OSObject *crs = nullptr;
					if (child->evaluateObject("_CRS", &crs) == kIOReturnSuccess && crs) {
						if (OSData *d = OSDynamicCast(OSData, crs)) {
							lnltouch::I2cBusDesc descs[4] = {};
							unsigned n = lnltouch::parseCrsI2c((const uint8_t *)d->getBytesNoCopy(), d->getLength(), descs, 4);
							if (n > 0 && !descs[0].addr10Bit && descs[0].addr >= 0x08 && descs[0].addr <= 0x77) {
								fTouchAddr = (uint8_t)descs[0].addr;
								fTouchSpeedHz = descs[0].speedHz;
								fFastMode = (fTouchSpeedHz >= 200000u);
							}
						}
						crs->release();
					}
					readTouchDsmHidDescReg(child);
					break;
				}
			}
			it->release();
		}
	}

	// ---- HID-over-I2C bring-up ----
	bool hidSendPowerLocked(bool on) {
		if (!fTouchFound) return false;
		uint8_t cmd[4];
		lnltouch::encodeHidI2cCmd(fHidDesc.wCommandRegister, 0x08u, on ? 0x00u : 0x01u, cmd);
		return i2cXferLocked(fTouchAddr, cmd, 4, nullptr, 0);
	}

	bool hidResetLocked() {
		if (!fTouchFound) return false;
		if (!hidSendPowerLocked(true)) return false;
		IOSleep(5);
		uint8_t cmd[4];
		lnltouch::encodeHidI2cCmd(fHidDesc.wCommandRegister, 0x01u, 0x00u, cmd);
		if (!i2cXferLocked(fTouchAddr, cmd, 4, nullptr, 0)) return false;
		for (int i = 0; i < 15; i++) {
			IOSleep(10);
			uint8_t z[2] = { 0xFF, 0xFF };
			if (i2cXferLocked(fTouchAddr, nullptr, 0, z, 2) && z[0] == 0 && z[1] == 0) break;
		}
		return true;
	}

	void probeTouchLocked() {
		uint8_t cands[4];
		unsigned nc = 0;
		if (fTouchAddr >= 0x08 && fTouchAddr <= 0x77) cands[nc++] = fTouchAddr;
		const uint8_t defaults[2] = { 0x5Du, 0x14u };
		for (int i = 0; i < 2; i++) {
			bool dup = false;
			for (unsigned j = 0; j < nc; j++) if (cands[j] == defaults[i]) dup = true;
			if (!dup) cands[nc++] = defaults[i];
		}

		for (unsigned i = 0; i < nc; i++) {
			uint8_t raw[30] = {};
			if (i2cReadReg16Locked(cands[i], fHidDescReg, raw, 30)) {
				lnltouch::HidI2cDesc d = {};
				if (lnltouch::parseHidI2cDesc(raw, &d)) {
					fTouchAddr = cands[i];
					fHidDesc = d;
					fTouchFound = true;
					break;
				}
			}
		}

		if (!fTouchFound) return;

		(void)hidResetLocked();

		const uint16_t rlen = fHidDesc.wReportDescLength;
		if (rlen > 0 && rlen <= kMaxReportDesc) {
			if (i2cReadReg16Locked(fTouchAddr, fHidDesc.wReportDescRegister, fReportDesc, rlen)) {
				fReportDescLen = rlen;
				fHaveReportDesc = true;
			}
		}
	}

	// Read and dispatch one HID-over-I2C input packet (returns true if real touch/stylus report arrived)
	bool pollOnePacketAndDispatch(bool fromIrq);
	void schedulePollTimer();

	static void onInterrupt(OSObject *owner, IOInterruptEventSource *src, int count);
	static void onPollTimer(OSObject *owner, IOTimerEventSource *sender);
	void handleIrq();
	void handlePollTick();

	static IOReturn suspendSourcesAction(OSObject *o, void *, void *, void *, void *) {
		LnlI2CTouch *me = (LnlI2CTouch *)o;
		if (me->fIrq) me->fIrq->disable();
		if (me->fPollTimer) me->fPollTimer->cancelTimeout();
		return kIOReturnSuccess;
	}
	static IOReturn resumeSourcesAction(OSObject *o, void *, void *, void *, void *) {
		LnlI2CTouch *me = (LnlI2CTouch *)o;
		if (me->fIrq && !me->fIrqTripped) me->fIrq->enable();
		me->schedulePollTimer();
		return kIOReturnSuccess;
	}

public:
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	IOReturn setPowerState(unsigned long ordinal, IOService *whatDevice) override;

	int formatInfo(char *buf, size_t len);
	int formatReportDesc(char *buf, size_t len);
	int formatLastPkt(char *buf, size_t len);
	void pokePoll();
};

OSDefineMetaClassAndStructors(LnlI2CTouch, IOService)

static LnlI2CTouch *gTouchInst = nullptr;
static int gTouchEnabled = 1;
static int gMt2Enabled = 1;
static int gOneFingerScroll = 1;
static int gRotation = 0;
static int gSwap90_270 = 0;
static int gNaturalScroll = 1;
static int gPollMs = -1;   // -1 = auto (IRQ if live, else 16ms idle / 8ms active); 0 = off; 4..200 = forced ms

static int sysctlTouchInfo(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	char buf[700] = "not attached";
	if (gTouchInst) gTouchInst->formatInfo(buf, sizeof(buf));
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int sysctlTouchRdesc(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	constexpr size_t kBufLen = 4200;
	char *buf = (char *)IOMalloc(kBufLen);
	if (!buf) return ENOMEM;
	buf[0] = '\0';
	if (gTouchInst) gTouchInst->formatReportDesc(buf, kBufLen);
	else snprintf(buf, kBufLen, "not attached");
	int err = sysctl_handle_string(oidp, buf, kBufLen, req);
	IOFree(buf, kBufLen);
	return err;
}

static int sysctlTouchLast(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	char buf[640] = "none";
	if (gTouchInst) gTouchInst->formatLastPkt(buf, sizeof(buf));
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int sysctlTouchRot(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gRotation;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && v != 90 && v != 180 && v != 270) return EINVAL;
	gRotation = v;
	return 0;
}

static int sysctlTouchSwap(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gSwap90_270;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gSwap90_270 = v ? 1 : 0;
	return 0;
}

static int sysctlTouchNatScroll(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gNaturalScroll;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gNaturalScroll = v ? 1 : 0;
	return 0;
}

static int sysctlTouchEnabled(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gTouchEnabled;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gTouchEnabled = v ? 1 : 0;
	return 0;
}

static int sysctlTouchMt2(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gMt2Enabled;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gMt2Enabled = v ? 1 : 0;
	return 0;
}

static int sysctlTouchOneFingerScroll(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gOneFingerScroll;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gOneFingerScroll = v ? 1 : 0;
	return 0;
}

static int sysctlTouchPollMs(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gPollMs;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v < -1 || v > 200) return EINVAL;
	gPollMs = v;
	if (gTouchInst) gTouchInst->pokePoll();
	return 0;
}

SYSCTL_NODE(_debug, OID_AUTO, lnltouch, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "Lunar Lake I2C4 Goodix touchscreen");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, info, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchInfo, "A", "I2C4 touchscreen hardware status");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, rdesc, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchRdesc, "A", "HID Report Descriptor hex dump");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, last, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchLast, "A", "Last received HID-over-I2C input packet");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, rotation, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchRot, "I", "Display rotation angle (0/90/180/270)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, swap_90_270, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchSwap, "I", "Swap 90/270 touch rotation mapping (0/1)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, natural_scroll, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchNatScroll, "I", "Natural two-finger scroll direction (0/1)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, enabled, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchEnabled, "I", "Enable HID touch dispatch (0/1)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, mt2, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchMt2, "I", "Enable native VoodooInput MT2 multi-finger gestures (0/1)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, one_finger_scroll, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchOneFingerScroll, "I", "iPad-style 1-finger inertial scroll mode (1=iPad scroll, 0=mouse drag)");
SYSCTL_PROC(_debug_lnltouch, OID_AUTO, poll_ms, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, sysctlTouchPollMs, "I", "Poll mode (-1=auto, 0=off, 4..200=ms)");

int LnlI2CTouch::formatInfo(char *buf, size_t len)
{
	const int mt2Connected = (fMt2Nub && fMt2Nub->isVoodooConnected()) ? 1 : 0;
	IOLockLock(fLock);
	const int n = snprintf(buf, len,
	    "hw=%d comp=0x%08x rxf=%u pmcsr=0x%x->0x%x rst=0x%x spd=%s pwr=%u susp=%u/%u abrt=0x%x | "
	    "touch=%d addr=0x%02x vid=0x%04x pid=0x%04x rdesc=%d(%uB) hid=%d mt2=%d(voodoo=%d cnt=%u) 1fscroll=%d | "
	    "irq=%d(open=%d type=%d rc=0x%x live=%d trip=%d cnt=%u) poll=%d(cnt=%u) "
	    "pkt=%u disp=%u zero=%u err=%u rot=%d swap=%d",
	    fHwReady ? 1 : 0, fCompType, fRxFifoDepth, fPmcsrBefore, fPmcsrAfter, fRegRst,
	    fFastMode ? "400k" : "100k", fPowerState, fSuspendCount, fResumeCount, fLastAbrtSrc,
	    fTouchFound ? 1 : 0, fTouchAddr, fHidDesc.wVendorID, fHidDesc.wProductID,
	    fHaveReportDesc ? 1 : 0, fReportDescLen, fHidDev ? 1 : 0,
	    gMt2Enabled, mt2Connected, fMt2Dispatched, gOneFingerScroll,
	    fIrqAttached ? 1 : 0, fTouchAcpiOpened ? 1 : 0, fIrqType, (unsigned)fIrqErr,
	    fIrqLive ? 1 : 0, fIrqTripped ? 1 : 0, fIrqCount, fPollingActive ? 1 : 0, fPollCount,
	    fPktCount, fHidDispatched, fZeroPktCount, fErrCount, gRotation, gSwap90_270);
	IOLockUnlock(fLock);
	return n;
}

int LnlI2CTouch::formatReportDesc(char *buf, size_t len)
{
	IOLockLock(fLock);
	size_t pos = 0;
	if (!fHaveReportDesc || fReportDescLen == 0) {
		pos = (size_t)snprintf(buf, len, "none");
	} else {
		for (uint16_t i = 0; i < fReportDescLen && pos + 3 < len; i++) {
			int n = snprintf(buf + pos, len - pos, "%02x", fReportDesc[i]);
			if (n > 0) pos += (size_t)n;
		}
	}
	IOLockUnlock(fLock);
	return (int)pos;
}

int LnlI2CTouch::formatLastPkt(char *buf, size_t len)
{
	IOLockLock(fLock);
	size_t pos = 0;
	if (fLastPktLen == 0) {
		pos = (size_t)snprintf(buf, len, "pkt=0");
	} else {
		int h = snprintf(buf, len, "pkt=%u disp=%u len=%u data=", fPktCount, fHidDispatched, fLastPktLen);
		if (h > 0) pos = (size_t)h;
		for (uint16_t i = 0; i < fLastPktLen && pos + 3 < len; i++) {
			int n = snprintf(buf + pos, len - pos, "%02x", fLastPkt[i]);
			if (n > 0) pos += (size_t)n;
		}
	}
	IOLockUnlock(fLock);
	return (int)pos;
}

bool LnlI2CTouch::pollOnePacketAndDispatch(bool fromIrq)
{
	uint8_t buf[kMaxInputPkt] = {};
	lnltouch::PointerHidReport outReps[3] = {};
	lnltouch::VoodooInputEvent mt2Evt = {};
	bool hasMt2Evt = false;
	unsigned nOut = 0;
	bool gotPkt = false;
	const bool mt2Active = (gMt2Enabled != 0) && fMt2Nub && fMt2Nub->isVoodooConnected();

	IOLockLock(fLock);
	if (fStopping || fSleeping || !fHwReady || !fTouchFound) {
		IOLockUnlock(fLock);
		return false;
	}
	const size_t maxLen = (fHidDesc.wMaxInputLength <= kMaxInputPkt) ? fHidDesc.wMaxInputLength : kMaxInputPkt;
	const int rlen = hidReadDynamicPacketLocked(buf, maxLen);
	if (rlen < 0) {
		fErrCount++;
	} else if (rlen == 0) {
		fZeroPktCount++;
		if (fromIrq && ++fConsecEmptyIrq >= 256) {
			fIrqTripped = true;
			if (fIrq) fIrq->disable();
			TLOG("IRQ storm guard tripped after %u empty reads", fConsecEmptyIrq);
		}
	} else {
		gotPkt = true;
		fConsecEmptyIrq = 0;
		const uint64_t nowAbs = mach_absolute_time();
		fLastActiveMs = monotonicMs();
		memcpy(fLastPkt, buf, (size_t)rlen);
		fLastPktLen = (uint16_t)rlen;
		fPktCount++;

		if (gTouchEnabled && rlen >= 3) {
			const uint8_t *payload = buf + 2;
			const size_t plen = (size_t)(rlen - 2);
			lnltouch::TouchFrame tf = {};
			lnltouch::StylusFrame sf = {};
			if (lnltouch::parseGoodixTouchReport(payload, plen, &tf)) {
				nOut = fGestures.processTouch(tf, fLastActiveMs, nowAbs, gRotation, gSwap90_270 != 0,
				                              gNaturalScroll != 0, mt2Active, gOneFingerScroll != 0,
				                              outReps, 3, &mt2Evt, &hasMt2Evt);
			} else if (lnltouch::parseGoodixStylusReport(payload, plen, &sf)) {
				nOut = fGestures.processStylus(sf, gRotation, gSwap90_270 != 0, outReps, 3);
			}
		} else if (fGestures.hasActiveMt2()) {
			hasMt2Evt = fGestures.buildMt2LiftOff(nowAbs, &mt2Evt);
			fGestures.reset();
		}
	}
	IOLockUnlock(fLock);

	if (fHidDev && nOut > 0) {
		for (unsigned i = 0; i < nOut; i++) {
			// Give synthetic tap/right-click button-down -> button-up a realistic 6 ms press duration
			// so macOS WindowServer & Electron apps (e.g. titlebar double-click) never coalesce 0-us clicks.
			if (i > 0 && outReps[i - 1].buttons != 0 && outReps[i].buttons == 0) {
				IOSleep(6);
			}
			fHidDev->postPointerReport(outReps[i]);
			fHidDispatched++;
		}
	}
	if (hasMt2Evt && fMt2Nub) {
		if (fMt2Nub->sendEvent(mt2Evt)) {
			fMt2Dispatched++;
		}
	}
	return gotPkt;
}

void LnlI2CTouch::schedulePollTimer()
{
	if (!fPollTimer || fStopping || fSleeping || !fHwReady || !fTouchFound) return;
	if (gPollMs == 0 || (gPollMs < 0 && fIrqAttached && fIrqLive && !fIrqTripped)) {
		fPollingActive = false;
		fPollTimer->cancelTimeout();
		return;
	}
	fPollingActive = true;
	uint32_t ms = 16;
	if (gPollMs > 0) {
		ms = (uint32_t)gPollMs;
	} else {
		// Adaptive: 8 ms (125 Hz) while fingers active or within 1.5s of last touch; 16 ms (60 Hz) idle (~85 us/tick)
		const uint64_t now = monotonicMs();
		ms = (fLastActiveMs && (now - fLastActiveMs) < 1500ull) ? 8u : 16u;
	}
	fPollTimer->setTimeoutMS(ms);
}

void LnlI2CTouch::pokePoll()
{
	if (!fWL || !fPollTimer || fStopping || fSleeping) return;
	fWL->runAction(&LnlI2CTouch::resumeSourcesAction, this);
}

void LnlI2CTouch::onInterrupt(OSObject *owner, IOInterruptEventSource *, int)
{
	LnlI2CTouch *me = OSDynamicCast(LnlI2CTouch, owner);
	if (me) me->handleIrq();
}

void LnlI2CTouch::handleIrq()
{
	fIrqCount++;
	fIrqLive = true;
	(void)pollOnePacketAndDispatch(true);
}

void LnlI2CTouch::onPollTimer(OSObject *owner, IOTimerEventSource *)
{
	LnlI2CTouch *me = OSDynamicCast(LnlI2CTouch, owner);
	if (me) me->handlePollTick();
}

void LnlI2CTouch::handlePollTick()
{
	if (fStopping || fSleeping || !fHwReady || !fTouchFound) return;
	fPollCount++;
	// Drain up to 4 queued packets per tick when actively touching
	for (int i = 0; i < 4; i++) {
		if (!pollOnePacketAndDispatch(false)) break;
	}
	schedulePollTimer();
}

bool LnlI2CTouch::start(IOService *provider)
{
	char dummy[16];
	if (PE_parse_boot_argn("-lnltouch_off", dummy, sizeof(dummy))) {
		TLOG("disabled by -lnltouch_off boot-arg");
		return false;
	}
	if (!IOService::start(provider)) return false;

	fPCI = OSDynamicCast(IOPCIDevice, provider);
	if (!fPCI) return false;
	if (!fPCI->open(this)) return false;

	fLock = IOLockAlloc();
	if (!fLock) { fPCI->close(this); return false; }

	fMMIO = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
	if (!fMMIO || fMMIO->getLength() < 0x300) {
		TLOG("failed to map I2C4 BAR0");
		OSSafeReleaseNULL(fMMIO);
		IOLockFree(fLock); fLock = nullptr;
		fPCI->close(this);
		return false;
	}
	fRegs = (volatile uint8_t *)fMMIO->getVirtualAddress();

	discoverAcpiChildren();

	IOLockLock(fLock);
	fHwReady = lpssInitLocked();
	if (fHwReady) {
		probeTouchLocked();
	}
	IOLockUnlock(fLock);

	fWL = IOWorkLoop::workLoop();
	if (fWL && fTouchFound) {
		// 1. Try attaching APIC IRQ 0 on TPNL (open TPNL first so IOACPIPlatformDevice registers IRQ)
		if (fTouchAcpi) {
			fTouchAcpiOpened = fTouchAcpi->open(this);
			int itype = -1;
			fIrqErr = fTouchAcpi->getInterruptType(0, &itype);
			fIrqType = itype;
			fIrq = IOInterruptEventSource::interruptEventSource(this, &LnlI2CTouch::onInterrupt, fTouchAcpi, 0);
			if (fIrq) {
				fIrqErr = fWL->addEventSource(fIrq);
				if (fIrqErr == kIOReturnSuccess) {
					fIrqAttached = true;
					fIrq->enable();
				} else {
					OSSafeReleaseNULL(fIrq);
				}
			}
		}

		// 2. Always prepare adaptive polling timer (auto-disables itself the instant APIC IRQ proves live!)
		fPollTimer = IOTimerEventSource::timerEventSource(this, &LnlI2CTouch::onPollTimer);
		if (fPollTimer && fWL->addEventSource(fPollTimer) != kIOReturnSuccess) {
			OSSafeReleaseNULL(fPollTimer);
		}

		// 3. Publish native macOS IOHIDDevice child for absolute touchscreen + stylus + 2-finger scroll
		LnlTouchHidDevice *hid = new LnlTouchHidDevice;
		if (hid && hid->init()) {
			hid->setIds(fHidDesc.wVendorID, fHidDesc.wProductID, fHidDesc.wVersionID);
			if (hid->attach(this)) {
				if (hid->start(this)) {
					fHidDev = hid;
				} else {
					hid->detach(this);
					hid->release();
				}
			} else {
				hid->release();
			}
		} else {
			OSSafeReleaseNULL(hid);
		}
		// 4. Publish LnlTouchMt2Nub so VoodooInput -> AppleMultitouchDriver handles native 2..5 finger gestures
		if (!PE_parse_boot_argn("-lnltouch_no_mt2", dummy, sizeof(dummy))) {
			LnlTouchMt2Nub *nub = new LnlTouchMt2Nub;
			if (nub && nub->init()) {
				if (nub->attach(this)) {
					if (nub->start(this)) {
						fMt2Nub = nub;
						fMt2Nub->registerService();
					} else {
						nub->detach(this);
						nub->release();
					}
				} else {
					nub->release();
				}
			} else {
				OSSafeReleaseNULL(nub);
			}
		}
	}

	// Enable PCI D3hot power management so 00:19.0 enters D3hot cleanly during S0ix sleep!
	fPCI->enablePCIPowerManagement(kPCIPMCSPowerStateD3);
	PMinit();
	provider->joinPMtree(this);
	registerPowerDriver(this, kPowerStates, 2);

	gTouchInst = this;
	sysctl_register_oid(&sysctl__debug_lnltouch);
	sysctl_register_oid(&sysctl__debug_lnltouch_info);
	sysctl_register_oid(&sysctl__debug_lnltouch_rdesc);
	sysctl_register_oid(&sysctl__debug_lnltouch_last);
	sysctl_register_oid(&sysctl__debug_lnltouch_rotation);
	sysctl_register_oid(&sysctl__debug_lnltouch_swap_90_270);
	sysctl_register_oid(&sysctl__debug_lnltouch_natural_scroll);
	sysctl_register_oid(&sysctl__debug_lnltouch_enabled);
	sysctl_register_oid(&sysctl__debug_lnltouch_mt2);
	sysctl_register_oid(&sysctl__debug_lnltouch_one_finger_scroll);
	sysctl_register_oid(&sysctl__debug_lnltouch_poll_ms);

	schedulePollTimer();
	registerService();
	TLOG("started hw=%d touch=%d addr=0x%02x vid=0x%04x pid=0x%04x hid=%d mt2nub=%d irq=%d(rc=0x%x) poll=%d",
	     fHwReady ? 1 : 0, fTouchFound ? 1 : 0, fTouchAddr,
	     fHidDesc.wVendorID, fHidDesc.wProductID, fHidDev ? 1 : 0, fMt2Nub ? 1 : 0,
	     fIrqAttached ? 1 : 0, (unsigned)fIrqErr, fPollingActive ? 1 : 0);
	return true;
}

IOReturn LnlI2CTouch::setPowerState(unsigned long ordinal, IOService *)
{
	const uint32_t target = ordinal ? 1u : 0u;
	if (target == fPowerState) return kIOPMAckImplied;

	if (target == 0) {
		fSleeping = true;
		if (fWL) fWL->runAction(&LnlI2CTouch::suspendSourcesAction, this);
		lnltouch::VoodooInputEvent liftEvt = {};
		bool needLift = false;
		IOLockLock(fLock);
		if (fGestures.hasActiveMt2()) {
			needLift = fGestures.buildMt2LiftOff(mach_absolute_time(), &liftEvt);
		}
		fGestures.reset();
		if (fHwReady && fTouchFound) {
			(void)hidSendPowerLocked(false);
		}
		lpssSuspendLocked();
		fPowerState = 0;
		fSuspendCount++;
		IOLockUnlock(fLock);
		if (needLift && fMt2Nub) {
			(void)fMt2Nub->sendEvent(liftEvt);
		}
		TLOG("suspended for S0ix (D3hot ready, count=%u)", fSuspendCount);
	} else {
		IOLockLock(fLock);
		fHwReady = lpssInitLocked();
		if (fHwReady) {
			if (!fTouchFound) probeTouchLocked();
			else (void)hidSendPowerLocked(true);
		}
		fGestures.reset();
		fConsecEmptyIrq = 0;
		fIrqTripped = false;
		fPowerState = 1;
		fResumeCount++;
		fSleeping = false;
		IOLockUnlock(fLock);
		if (fWL && fHwReady && fTouchFound) fWL->runAction(&LnlI2CTouch::resumeSourcesAction, this);
		TLOG("resumed from S0ix (hw=%d, count=%u)", fHwReady ? 1 : 0, fResumeCount);
	}
	return kIOPMAckImplied;
}

void LnlI2CTouch::stop(IOService *provider)
{
	fStopping = true;
	if (gTouchInst == this) {
		sysctl_unregister_oid(&sysctl__debug_lnltouch_poll_ms);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_one_finger_scroll);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_mt2);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_enabled);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_natural_scroll);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_swap_90_270);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_rotation);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_last);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_rdesc);
		sysctl_unregister_oid(&sysctl__debug_lnltouch_info);
		sysctl_unregister_oid(&sysctl__debug_lnltouch);
		gTouchInst = nullptr;
	}
	if (fWL) {
		fWL->runAction(&LnlI2CTouch::suspendSourcesAction, this);
		if (fIrq) fWL->removeEventSource(fIrq);
		if (fPollTimer) fWL->removeEventSource(fPollTimer);
	}
	OSSafeReleaseNULL(fIrq);
	OSSafeReleaseNULL(fPollTimer);
	OSSafeReleaseNULL(fWL);

	if (fMt2Nub) {
		fMt2Nub->terminate(kIOServiceSynchronous);
		fMt2Nub->stop(this);
		fMt2Nub->detach(this);
		OSSafeReleaseNULL(fMt2Nub);
	}
	if (fHidDev) {
		fHidDev->stop(this);
		fHidDev->detach(this);
		OSSafeReleaseNULL(fHidDev);
	}

	PMstop();

	if (fLock) {
		IOLockLock(fLock);
		if (fHwReady && !fSleeping) {
			if (fTouchFound) (void)hidSendPowerLocked(false);
			lpssSuspendLocked();
		}
		IOLockUnlock(fLock);
		IOLockFree(fLock);
		fLock = nullptr;
	}
	OSSafeReleaseNULL(fMMIO);
	if (fTouchAcpi && fTouchAcpiOpened) {
		fTouchAcpi->close(this);
		fTouchAcpiOpened = false;
	}
	OSSafeReleaseNULL(fTouchAcpi);
	OSSafeReleaseNULL(fAcpiCtrl);
	fRegs = nullptr;
	if (fPCI) {
		fPCI->close(this);
		fPCI = nullptr;
	}
	IOService::stop(provider);
}

extern "C" {
kern_return_t LnlI2CTouch_start(kmod_info_t *, void *) { return KERN_SUCCESS; }
kern_return_t LnlI2CTouch_stop(kmod_info_t *, void *)  { return KERN_SUCCESS; }
}
