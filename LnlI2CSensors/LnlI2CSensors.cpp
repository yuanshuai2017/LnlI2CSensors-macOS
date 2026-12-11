// SPDX-License-Identifier: MIT
// LnlI2CSensors.cpp — Lightweight Intel Lunar Lake LPSS I2C2 (8086:a87a) sensor driver
// for H3C MegaBook 14: Bosch BOSC0200 3-axis accelerometer + Capella/Vishay CPLM3218 ALS.
//
// Design goals:
//  - Clean ACPI _PS0 + PCI D3hot->D0 wake + LPSS reset/clock bring-up
//  - Polled DesignWare I2C master (100 kHz, zero IRQ storm risk, 100% SMBus/CM3218 spec compliant)
//  - Dynamic ACPI _CRS (I2cSerialBusV2) address & ROTM matrix discovery
//  - Auto-detection of Bosch accel chip family via CHIP_ID (0x00)
//  - Clean S0ix D3hot power management (suspends sensors + LPSS reset + allows PCI D3hot)
//  - Live readings & full hardware diagnostics exposed via debug.lnlsensors.* sysctls

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <libkern/OSAtomic.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <sys/sysctl.h>

#include "LnlSensorParse.h"
#include "LnlVsmcApi.h"

// VirtualSMC custom value handlers for AL! (force bits) and ALV0 (live CM3218 lux)
class LnlForceBits final : public VirtualSMCValue {
public:
	SMC_RESULT readAccess() override { return 0; }
	SMC_RESULT writeAccess() override { return 0; }
};

class LnlAlv0Value final : public VirtualSMCValue {
	volatile uint32_t *fMilliLuxPtr = nullptr;
	VirtualSMCValue *fForceBits = nullptr;
public:
	void bind(volatile uint32_t *mluxPtr, VirtualSMCValue *forceBits) {
		fMilliLuxPtr = mluxPtr;
		fForceBits = forceBits;
	}
	SMC_RESULT readAccess() override {
		const uint32_t mlux = fMilliLuxPtr ? *fMilliLuxPtr : 0xFFFFFFFFu;
		if (mlux == 0xFFFFFFFFu) {
			data[0] = 0;   // valid = false
			return 0;
		}
		const uint8_t fb = fForceBits ? fForceBits->data[0] : 0;
		data[0] = 1;       // valid = true
		if (!(fb & 0x08u)) {
			data[1] = 1;   // highGain = true
		}
		if (!(fb & 0x02u)) {
			uint32_t lux = (mlux + 500u) / 1000u;
			if (lux > 65535u) lux = 65535u;
			data[2] = (uint8_t)(lux >> 8);
			data[3] = (uint8_t)(lux & 0xFFu);
		}
		if (!(fb & 0x04u)) {
			// 18.14 fixed-point lux: (mlux * 16384) / 1000
			uint64_t fp = ((uint64_t)mlux * 16384ull) / 1000ull;
			if (fp > 0xFFFFFFFFull) fp = 0xFFFFFFFFull;
			const uint32_t v = (uint32_t)fp;
			data[6] = (uint8_t)(v >> 24);
			data[7] = (uint8_t)(v >> 16);
			data[8] = (uint8_t)(v >> 8);
			data[9] = (uint8_t)(v & 0xFFu);
		}
		return 0;
	}
};

#define SLOG(fmt, ...) IOLog("LnlI2CSensors: " fmt "\n", ##__VA_ARGS__)

namespace {

// Intel LPSS private registers (BAR0 + 0x200)
constexpr uint32_t kLpssClocks        = 0x200;
constexpr uint32_t kLpssResets        = 0x204;
constexpr uint32_t kLpssCaps          = 0x2FC;
constexpr uint32_t kLpssResetRelease  = 0x00000007u;   // FUNC | APB | IDMA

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
constexpr uint32_t kDwIcCompVersion   = 0xF8;
constexpr uint32_t kDwIcCompType      = 0xFC;

constexpr uint32_t kDwCompTypeMagic   = 0x44570140u;

// DW_IC_CON bits
constexpr uint32_t kDwConMaster       = 1u << 0;
constexpr uint32_t kDwConSpeedStd     = 1u << 1;   // 100 kHz
constexpr uint32_t kDwConRestartEn    = 1u << 5;
constexpr uint32_t kDwConSlaveDisable = 1u << 6;

// DW_IC_DATA_CMD bits
constexpr uint32_t kDwCmdRead         = 1u << 8;
constexpr uint32_t kDwCmdStop         = 1u << 9;
constexpr uint32_t kDwCmdRestart      = 1u << 10;

// DW_IC_STATUS / RAW_INTR_STAT bits
constexpr uint32_t kDwStatActivity    = 1u << 0;
constexpr uint32_t kDwStatTfnf        = 1u << 1;
constexpr uint32_t kDwStatTfe         = 1u << 2;
constexpr uint32_t kDwStatRfne        = 1u << 3;
constexpr uint32_t kDwStatMstActivity = 1u << 5;
constexpr uint32_t kDwIntrTxAbrt      = 1u << 6;

// CM3218 / CM32181 registers & SMBus ARA
constexpr uint8_t  kCm3218AraAddr     = 0x0C;
constexpr uint8_t  kCm3218RegConf     = 0x00;
constexpr uint8_t  kCm3218RegPsm      = 0x03;
constexpr uint8_t  kCm3218RegData     = 0x04;
constexpr uint8_t  kCm3218RegStatus   = 0x06;
constexpr uint16_t kCm3218Conf1x      = 0x0040u;   // SM=1x (00), IT=200ms (01), INT=0, SD=0
constexpr uint16_t kCm3218ConfLow     = 0x1040u;   // SM=1/8x (10), IT=200ms (01), INT=0, SD=0
constexpr uint16_t kCm3218ConfShut    = 0x0001u;   // ALS_SD=1 (shutdown)

IOPMPowerState kPowerStates[2] = {
	{ kIOPMPowerStateVersion1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
	{ kIOPMPowerStateVersion1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
};

}   // namespace

class LnlI2CSensors : public IOService {
	OSDeclareDefaultStructors(LnlI2CSensors)

private:
	IOPCIDevice *fPCI = nullptr;
	IOACPIPlatformDevice *fAcpiCtrl = nullptr;
	IOMemoryMap *fMMIO = nullptr;
	volatile uint8_t *fRegs = nullptr;
	IOWorkLoop *fWL = nullptr;
	IOTimerEventSource *fTimer = nullptr;
	IOLock *fLock = nullptr;

	// Power & lifecycle state
	volatile bool fStopping = false;
	volatile bool fSleeping = false;
	bool fHwReady = false;
	uint32_t fPowerState = 1;
	uint32_t fSuspendCount = 0;
	uint32_t fResumeCount = 0;

	// PCI & LPSS diagnostics
	uint8_t  fPmCapOff = 0;
	uint16_t fPmcsrBefore = 0, fPmcsrAfter = 0, fPciCmd = 0;
	uint32_t fRegClk = 0, fRegRst = 0, fRegCaps = 0, fRegCompVer = 0;
	bool     fPs0Called = false;

	// DW I2C timing parameters (100 kHz Standard Speed)
	uint32_t fSsHcnt = 590;
	uint32_t fSsLcnt = 690;
	uint32_t fSdaHold = 40;
	uint32_t fCompType = 0;
	bool fAcpiTiming = false;

	// Discovered ACPI _CRS candidates
	lnlsensors::I2cBusDesc fAccelCrs[4] = {};
	unsigned fAccelCrsCount = 0;
	lnlsensors::I2cBusDesc fAlsCrs[4] = {};
	unsigned fAlsCrsCount = 0;

	// Accelerometer (BOSC0200) state
	bool fAccelFound = false;
	uint8_t fAccelAddr = 0;
	uint8_t fAccelChipId = 0;
	uint8_t fProbeId4[4] = {};
	uint8_t fProbeR0f = 0, fProbeR75 = 0;
	lnlsensors::BoschFamily fAccelFam = lnlsensors::kBoschUnknown;
	bool fHaveRotm = false;
	int fRotm[3][3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
	int32_t fAccRawX = 0, fAccRawY = 0, fAccRawZ = 0;   // sensor-frame milli-g
	int32_t fAccX = 0, fAccY = 0, fAccZ = 0;            // ROTM-transformed milli-g
	bool fAccelValid = false;
	uint32_t fAccelSeq = 0;
	uint32_t fAccelErrs = 0;

	// ALS (CPLM3218) state
	bool fAlsFound = false;
	uint8_t fAlsAddr = 0;
	uint16_t fAlsConf = kCm3218Conf1x;
	uint16_t fAlsRaw = 0;
	uint64_t fAlsMilliLux = 0;
	bool fAlsValid = false;
	uint32_t fAlsSeq = 0;
	uint32_t fAlsErrs = 0;

	// VirtualSMC native ALS bridge + ACPI0008 nub for AppleSMCLMU
	volatile uint32_t fSmcMilliLux = 0xFFFFFFFFu;
	VirtualSMCAPI::Plugin fVsmcPlugin { "LnlI2CSensors", 0x0100, VirtualSMCAPI::Version, {}, {} };
	LnlForceBits fVsmcForceBits {};
	LnlAlv0Value fVsmcAlv0 {};
	IONotifier *fVsmcNotifier = nullptr;
	IOService *fAlsNub = nullptr;
	bool fVsmcSubmitted = false;
	bool fVsmcKeysAdded = false;

	// Optional bus scan summary if a sensor wasn't found via _CRS
	char fScanBuf[64] = "";

	uint32_t fTickCount = 0;
	uint32_t fLastAbrtSrc = 0;

	uint32_t rd(uint32_t off) const { return *(volatile uint32_t *)(fRegs + off); }
	void wr(uint32_t off, uint32_t v) { *(volatile uint32_t *)(fRegs + off) = v; }

	// ---- PCI D0 + ACPI _PS0 wake ----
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
				IOSleep(10);   // PCI PM T_D3toD0 = 10 ms
			}
			fPmcsrAfter = fPCI->configRead16(fPmCapOff + 4);
		}
		fPCI->setMemoryEnable(true);
		fPCI->setBusMasterEnable(true);
		fPciCmd = fPCI->configRead16(kIOPCIConfigCommand);
	}

	// ---- LPSS + DesignWare I2C master ----
	bool dwSetEnableLocked(bool on) {
		const uint32_t want = on ? 1u : 0u;
		wr(kDwIcEnable, want);
		for (int i = 0; i < 1000; i++) {
			if ((rd(kDwIcEnableStatus) & 1u) == want) return true;
			IODelay(10);
		}
		if (!on) {
			wr(kDwIcEnable, 0x2u);   // ABORT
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
		// Release Lunar Lake LPSS functional + APB + IDMA resets
		uint32_t r = rd(kLpssResets);
		if (r != 0xFFFFFFFFu && (r & kLpssResetRelease) != kLpssResetRelease) {
			wr(kLpssResets, r | kLpssResetRelease);
			(void)rd(kLpssResets);
			IODelay(250);
		}
		fRegRst = rd(kLpssResets);
		fRegClk = rd(kLpssClocks);
		fRegCaps = rd(kLpssCaps);
		// Ensure LPSS M/N clock is enabled if firmware left CLK_EN=0 (while keeping non-zero dividers)
		if (fRegClk != 0xFFFFFFFFu && (fRegClk & 1u) == 0) {
			uint32_t c = fRegClk;
			if (((c >> 1) & 0x7FFFu) == 0 || ((c >> 16) & 0x7FFFu) == 0)
				c = (1u << 16) | (1u << 1);   // 1:1 divider
			wr(kLpssClocks, c | 1u | (1u << 31));
			(void)rd(kLpssClocks);
			IODelay(100);
			fRegClk = rd(kLpssClocks);
		}
		fCompType = rd(kDwIcCompType);
		fRegCompVer = rd(kDwIcCompVersion);
		if (fCompType != kDwCompTypeMagic) {
			SLOG("unexpected DW_IC_COMP_TYPE 0x%08x (pmcsr=0x%04x->0x%04x cmd=0x%04x rst=0x%08x clk=0x%08x caps=0x%08x)",
			     fCompType, fPmcsrBefore, fPmcsrAfter, fPciCmd, fRegRst, fRegClk, fRegCaps);
			return false;
		}
		if (!dwSetEnableLocked(false)) {
			SLOG("failed to disable DW I2C during init");
			return false;
		}
		wr(kDwIcIntrMask, 0);
		(void)rd(kDwIcClrIntr);
		// Standard speed 100 kHz, master mode, restart enabled, slave disabled
		wr(kDwIcCon, kDwConMaster | kDwConSpeedStd | kDwConRestartEn | kDwConSlaveDisable);
		wr(kDwIcSsSclHcnt, fSsHcnt);
		wr(kDwIcSsSclLcnt, fSsLcnt);
		wr(kDwIcFsSclHcnt, fSsHcnt / 4);
		wr(kDwIcFsSclLcnt, fSsLcnt / 4);
		wr(kDwIcSdaHold, fSdaHold);
		return true;
	}

	void lpssSuspendLocked() {
		if (!fRegs || !fHwReady) return;
		(void)dwSetEnableLocked(false);
		wr(kDwIcIntrMask, 0);
		(void)rd(kDwIcClrIntr);
		wr(kLpssResets, 0u);
		(void)rd(kLpssResets);
	}

	// Polled I2C transaction: optional write phase followed by optional repeated-START read phase.
	bool i2cXferLocked(uint8_t addr, const uint8_t *tx, unsigned txLen, uint8_t *rx, unsigned rxLen) {
		if (!fRegs || (txLen == 0 && rxLen == 0)) return false;
		if (!dwSetEnableLocked(false)) return false;
		wr(kDwIcTar, (uint32_t)(addr & 0x7Fu));
		(void)rd(kDwIcClrIntr);
		if (!dwSetEnableLocked(true)) return false;

		bool ok = true;
		for (unsigned i = 0; i < txLen && ok; i++) {
			uint32_t cmd = tx[i];
			if (i + 1 == txLen && rxLen == 0) cmd |= kDwCmdStop;
			int wait = 0;
			while ((rd(kDwIcStatus) & kDwStatTfnf) == 0) {
				if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) { ok = false; break; }
				if (++wait > 1500) { ok = false; break; }
				IODelay(10);
			}
			if (ok) wr(kDwIcDataCmd, cmd);
		}

		unsigned rxIssued = 0, rxGot = 0;
		int idleUs = 0;
		while (ok && rxGot < rxLen) {
			if (rd(kDwIcRawIntrStat) & kDwIntrTxAbrt) { ok = false; break; }
			while (rxIssued < rxLen && (rxIssued - rxGot) < 8 && (rd(kDwIcStatus) & kDwStatTfnf)) {
				uint32_t cmd = kDwCmdRead;
				if (rxIssued == 0 && txLen > 0) cmd |= kDwCmdRestart;
				if (rxIssued + 1 == rxLen) cmd |= kDwCmdStop;
				wr(kDwIcDataCmd, cmd);
				rxIssued++;
			}
			bool progress = false;
			while (rxGot < rxLen && (rd(kDwIcStatus) & kDwStatRfne)) {
				rx[rxGot++] = (uint8_t)(rd(kDwIcDataCmd) & 0xFFu);
				progress = true;
			}
			if (progress) {
				idleUs = 0;
			} else {
				if ((idleUs += 10) > 15000) { ok = false; break; }
				IODelay(10);
			}
		}

		if (ok) {
			int wait = 0;
			while (wait++ < 1500) {
				const uint32_t raw = rd(kDwIcRawIntrStat);
				if (raw & kDwIntrTxAbrt) { ok = false; break; }
				const uint32_t st = rd(kDwIcStatus);
				if ((st & kDwStatTfe) && !(st & (kDwStatActivity | kDwStatMstActivity))) break;
				IODelay(10);
			}
			if (wait >= 1500) ok = false;
		}

		if (!ok) {
			fLastAbrtSrc = rd(kDwIcTxAbrtSource);
			(void)rd(kDwIcClrTxAbrt);
		}
		(void)rd(kDwIcClrStopDet);
		(void)dwSetEnableLocked(false);
		return ok;
	}

	bool i2cReadRegLocked(uint8_t addr, uint8_t reg, uint8_t *buf, unsigned len) {
		return i2cXferLocked(addr, &reg, 1, buf, len);
	}

	bool i2cWriteReg8Locked(uint8_t addr, uint8_t reg, uint8_t val) {
		uint8_t tx[2] = { reg, val };
		return i2cXferLocked(addr, tx, 2, nullptr, 0);
	}

	bool i2cWriteWordLocked(uint8_t addr, uint8_t reg, uint16_t val) {
		uint8_t tx[3] = { reg, (uint8_t)(val & 0xFFu), (uint8_t)(val >> 8) };
		return i2cXferLocked(addr, tx, 3, nullptr, 0);
	}

	bool i2cReadWordLocked(uint8_t addr, uint8_t reg, uint16_t *out) {
		uint8_t rx[2] = {};
		if (!i2cXferLocked(addr, &reg, 1, rx, 2)) return false;
		*out = (uint16_t)((uint32_t)rx[0] | ((uint32_t)rx[1] << 8));
		return true;
	}

	// ---- ACPI discovery ----
	static bool acpiHasId(IOACPIPlatformDevice *dev, const char *want) {
		const char *keys[2] = { "name", "compatible" };
		for (int k = 0; k < 2; k++) {
			OSObject *obj = dev->copyProperty(keys[k]);
			if (!obj) continue;
			bool match = false;
			if (OSData *d = OSDynamicCast(OSData, obj)) {
				const char *p = (const char *)d->getBytesNoCopy();
				const size_t n = d->getLength();
				size_t off = 0;
				while (off < n) {
					size_t slen = 0;
					while (off + slen < n && p[off + slen] != '\0') slen++;
					if (slen == strlen(want) && strncmp(p + off, want, slen) == 0) { match = true; break; }
					off += slen + 1;
				}
			} else if (OSString *s = OSDynamicCast(OSString, obj)) {
				if (strcmp(s->getCStringNoCopy(), want) == 0) match = true;
			}
			obj->release();
			if (match) return true;
		}
		return false;
	}

	void parseAcpiTimings(IOACPIPlatformDevice *ctrl) {
		OSObject *res = nullptr;
		if (ctrl->evaluateObject("SSCN", &res) == kIOReturnSuccess && res) {
			if (OSArray *arr = OSDynamicCast(OSArray, res)) {
				if (arr->getCount() >= 3) {
					OSNumber *n0 = OSDynamicCast(OSNumber, arr->getObject(0));
					OSNumber *n1 = OSDynamicCast(OSNumber, arr->getObject(1));
					OSNumber *n2 = OSDynamicCast(OSNumber, arr->getObject(2));
					if (n0 && n1 && n2) {
						const uint32_t h = n0->unsigned32BitValue();
						const uint32_t l = n1->unsigned32BitValue();
						const uint32_t sda = n2->unsigned32BitValue();
						if (h >= 16 && l >= 16) {
							fSsHcnt = h; fSsLcnt = l;
							if (sda > 0 && sda < l) fSdaHold = sda;
							fAcpiTiming = true;
							SLOG("ACPI SSCN: HCNT=%u LCNT=%u SDA_HOLD=%u", fSsHcnt, fSsLcnt, fSdaHold);
						}
					}
				}
			}
			res->release();
		}
	}

	void parseChildCrs(IOACPIPlatformDevice *child, const char *label,
	                   lnlsensors::I2cBusDesc *out, unsigned *outCount, unsigned maxOut) {
		OSObject *res = nullptr;
		if (child->evaluateObject("_CRS", &res) != kIOReturnSuccess || !res) {
			SLOG("ACPI %s: _CRS evaluation failed", label);
			return;
		}
		if (OSData *d = OSDynamicCast(OSData, res)) {
			*outCount = lnlsensors::parseAcpiI2cCrs((const uint8_t *)d->getBytesNoCopy(), d->getLength(), out, maxOut);
			for (unsigned i = 0; i < *outCount; i++)
				SLOG("ACPI %s _CRS[%u]: addr=0x%02x speed=%u Hz%s", label, i, out[i].addr, out[i].speedHz,
				     out[i].addr10Bit ? " (10-bit)" : "");
		}
		res->release();
	}

	void parseAccelRotm(IOACPIPlatformDevice *child) {
		OSObject *res = nullptr;
		if (child->evaluateObject("ROTM", &res) != kIOReturnSuccess || !res) return;
		if (OSArray *arr = OSDynamicCast(OSArray, res)) {
			if (arr->getCount() >= 3) {
				int m[3][3] = {};
				bool ok = true;
				for (int r = 0; r < 3; r++) {
					OSString *s = OSDynamicCast(OSString, arr->getObject((unsigned)r));
					if (!s || !lnlsensors::parseRotmRow(s->getCStringNoCopy(), m[r])) { ok = false; break; }
				}
				if (ok) {
					for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) fRotm[r][c] = m[r][c];
					fHaveRotm = true;
				}
			}
		}
		res->release();
	}

	void discoverAcpiChildren() {
		OSObject *prop = fPCI->copyProperty("acpi-device");
		fAcpiCtrl = OSDynamicCast(IOACPIPlatformDevice, prop);
		if (!fAcpiCtrl) {
			if (prop) prop->release();
			SLOG("no acpi-device property on I2C2");
			return;
		}
		parseAcpiTimings(fAcpiCtrl);
		if (OSIterator *it = fAcpiCtrl->getChildIterator(gIOACPIPlane)) {
			while (OSObject *obj = it->getNextObject()) {
				IOACPIPlatformDevice *child = OSDynamicCast(IOACPIPlatformDevice, obj);
				if (!child) continue;
				if (acpiHasId(child, "BOSC0200")) {
					parseChildCrs(child, "BOSC0200", fAccelCrs, &fAccelCrsCount, 4);
					parseAccelRotm(child);
				} else if (acpiHasId(child, "CPLM3218")) {
					parseChildCrs(child, "CPLM3218", fAlsCrs, &fAlsCrsCount, 4);
				}
			}
			it->release();
		}
	}

	// ---- Bosch BOSC0200 accelerometer ----
	bool accelConfigureLocked(bool wake) {
		if (!fAccelFound) return false;
		switch (fAccelFam) {
		case lnlsensors::kBoschBmc150_12bit:
		case lnlsensors::kBoschBma250e_10bit:
		case lnlsensors::kBoschBma222e_8bit:
		case lnlsensors::kBoschBma280_14bit:
			if (!wake) return i2cWriteReg8Locked(fAccelAddr, 0x11, 0x80);   // PMU_LPW suspend
			if (!i2cWriteReg8Locked(fAccelAddr, 0x11, 0x00)) return false; // PMU_LPW normal
			IOSleep(2);
			(void)i2cWriteReg8Locked(fAccelAddr, 0x0F, 0x03);              // PMU_RANGE +-2g
			(void)i2cWriteReg8Locked(fAccelAddr, 0x10, 0x0A);              // PMU_BW 31.25 Hz
			return true;

		case lnlsensors::kBoschBmi160_16bit:
			if (!wake) return i2cWriteReg8Locked(fAccelAddr, 0x7E, 0x10);   // ACC suspend
			if (!i2cWriteReg8Locked(fAccelAddr, 0x7E, 0x11)) return false; // ACC normal
			IOSleep(5);
			(void)i2cWriteReg8Locked(fAccelAddr, 0x40, 0x26);              // ACC_CONF 25 Hz
			(void)i2cWriteReg8Locked(fAccelAddr, 0x41, 0x03);              // ACC_RANGE +-2g
			return true;

		case lnlsensors::kBoschBma400_12bit:
			if (!wake) return i2cWriteReg8Locked(fAccelAddr, 0x19, 0x00);   // sleep mode
			if (!i2cWriteReg8Locked(fAccelAddr, 0x19, 0x02)) return false; // normal mode
			IOSleep(2);
			(void)i2cWriteReg8Locked(fAccelAddr, 0x1A, 0x06);              // +-2g, 25 Hz
			return true;

		case lnlsensors::kBoschBma4xx_16bit:
		case lnlsensors::kBoschBmi260_16bit:
			if (!wake) {
				(void)i2cWriteReg8Locked(fAccelAddr, 0x7D, 0x00);          // PWR_CTRL off
				return i2cWriteReg8Locked(fAccelAddr, 0x7C, 0x01);         // PWR_CONF aps
			}
			if (!i2cWriteReg8Locked(fAccelAddr, 0x7C, 0x00)) return false; // PWR_CONF active
			IOSleep(2);
			(void)i2cWriteReg8Locked(fAccelAddr, 0x40, 0xA6);              // ACC_CONF 25 Hz
			(void)i2cWriteReg8Locked(fAccelAddr, 0x41, 0x00);              // ACC_RANGE +-2g
			return i2cWriteReg8Locked(fAccelAddr, 0x7D, 0x04);             // PWR_CTRL acc_en

		case lnlsensors::kBoschBmi323_16bit:
			if (!wake) {
				(void)i2cWriteWordLocked(fAccelAddr, 0x21, 0x0000u);       // GYR_CONF off
				return i2cWriteWordLocked(fAccelAddr, 0x20, 0x0000u);      // ACC_CONF off (suspend)
			}
			// ACC_CONF (0x20): mode=4 (normal continuous, bits 14:12), avg=2 (4-sample, bits 10:8),
			// bwp=0 (OSR2, bit 7), range=0 (+-2g, 16384 LSB/g, bits 6:4), odr=6 (25 Hz, bits 3:0) => 0x4206
			(void)i2cWriteWordLocked(fAccelAddr, 0x21, 0x0000u);           // keep gyro off to save power
			if (!i2cWriteWordLocked(fAccelAddr, 0x20, 0x4206u)) return false;
			IOSleep(5);
			return true;

		default:
			return false;
		}
	}

	void probeAccelLocked() {
		uint8_t cand[10];
		unsigned n = 0;
		for (unsigned i = 0; i < fAccelCrsCount && n < 10; i++) {
			if (!fAccelCrs[i].addr10Bit && fAccelCrs[i].addr >= 0x08 && fAccelCrs[i].addr <= 0x77)
				cand[n++] = (uint8_t)fAccelCrs[i].addr;
		}
		if (n == 0) {
			const uint8_t fb[] = { 0x69, 0x68, 0x18, 0x19, 0x10, 0x11 };
			for (unsigned i = 0; i < sizeof(fb) && n < 10; i++) cand[n++] = fb[i];
		}
		for (unsigned i = 0; i < n; i++) {
			uint8_t id4[4] = {};
			if (!i2cReadRegLocked(cand[i], 0x00, id4, 4)) continue;
			for (int k = 0; k < 4; k++) fProbeId4[k] = id4[k];
			(void)i2cReadRegLocked(cand[i], 0x0F, &fProbeR0f, 1);
			(void)i2cReadRegLocked(cand[i], 0x75, &fProbeR75, 1);
			uint8_t id = 0;
			const lnlsensors::BoschFamily fam = lnlsensors::identifyBoschChip4(id4, &id);
			SLOG("BOSC0200 probe addr=0x%02x id4=%02x,%02x,%02x,%02x r0f=0x%02x r75=0x%02x -> %s",
			     cand[i], id4[0], id4[1], id4[2], id4[3], fProbeR0f, fProbeR75, lnlsensors::boschFamilyName(fam));
			if (fam != lnlsensors::kBoschUnknown) {
				fAccelFound = true;
				fAccelAddr = cand[i];
				fAccelChipId = id;
				fAccelFam = fam;
				(void)accelConfigureLocked(true);
				return;
			}
		}
	}

	void pollAccelLocked() {
		if (!fAccelFound) return;
		uint8_t raw[6] = {};
		if (fAccelFam == lnlsensors::kBoschBmi323_16bit) {
			// BMI323: 2 dummy bytes precede 6 data bytes starting at ACC_DATA_X (0x03)
			uint8_t buf[8] = {};
			if (!i2cReadRegLocked(fAccelAddr, 0x03, buf, 8)) {
				fAccelErrs++;
				return;
			}
			for (int k = 0; k < 6; k++) raw[k] = buf[k + 2];
		} else {
			uint8_t dataReg = 0x02;
			if (fAccelFam == lnlsensors::kBoschBmi160_16bit || fAccelFam == lnlsensors::kBoschBma4xx_16bit) dataReg = 0x12;
			else if (fAccelFam == lnlsensors::kBoschBmi260_16bit) dataReg = 0x0C;
			else if (fAccelFam == lnlsensors::kBoschBma400_12bit) dataReg = 0x04;
			if (!i2cReadRegLocked(fAccelAddr, dataReg, raw, 6)) {
				fAccelErrs++;
				return;
			}
		}
		int32_t rx = 0, ry = 0, rz = 0;
		lnlsensors::decodeBoschAccelMg(fAccelFam, raw, &rx, &ry, &rz);
		fAccRawX = rx; fAccRawY = ry; fAccRawZ = rz;
		lnlsensors::applyRotm(fRotm, rx, ry, rz, &fAccX, &fAccY, &fAccZ);
		fAccelValid = true;
		fAccelSeq++;
	}

	// ---- Capella/Vishay CPLM3218 ALS ----
	void cm3218ClearAraLocked() {
		for (int i = 0; i < 2; i++) {
			uint8_t dummy = 0;
			if (!i2cXferLocked(kCm3218AraAddr, nullptr, 0, &dummy, 1)) break;
		}
	}

	bool alsConfigureLocked(bool wake) {
		if (!fAlsFound) return false;
		if (!wake) return i2cWriteWordLocked(fAlsAddr, kCm3218RegConf, kCm3218ConfShut);
		cm3218ClearAraLocked();
		if (!i2cWriteWordLocked(fAlsAddr, kCm3218RegConf, fAlsConf)) return false;
		(void)i2cWriteWordLocked(fAlsAddr, kCm3218RegPsm, 0x0000u);
		uint16_t st = 0;
		(void)i2cReadWordLocked(fAlsAddr, kCm3218RegStatus, &st);
		return true;
	}

	void probeAlsLocked() {
		cm3218ClearAraLocked();
		uint8_t cand[8];
		unsigned n = 0;
		for (unsigned i = 0; i < fAlsCrsCount && n < 8; i++) {
			const uint16_t a = fAlsCrs[i].addr;
			if (!fAlsCrs[i].addr10Bit && a >= 0x08 && a <= 0x77 && a != kCm3218AraAddr)
				cand[n++] = (uint8_t)a;
		}
		if (n == 0) {
			cand[n++] = 0x10;
			cand[n++] = 0x48;
		}
		for (unsigned i = 0; i < n; i++) {
			if (fAccelFound && cand[i] == fAccelAddr) continue;
			fAlsConf = kCm3218Conf1x;
			if (!i2cWriteWordLocked(cand[i], kCm3218RegConf, fAlsConf)) continue;
			(void)i2cWriteWordLocked(cand[i], kCm3218RegPsm, 0x0000u);
			uint16_t sample = 0;
			if (i2cReadWordLocked(cand[i], kCm3218RegData, &sample)) {
				fAlsFound = true;
				fAlsAddr = cand[i];
				fAlsRaw = sample;
				fAlsMilliLux = lnlsensors::decodeCm3218MilliLux(sample, fAlsConf);
				return;
			}
		}
	}

	void pollAlsLocked() {
		if (!fAlsFound) return;
		uint16_t sample = 0;
		if (!i2cReadWordLocked(fAlsAddr, kCm3218RegData, &sample)) {
			fAlsErrs++;
			cm3218ClearAraLocked();
			return;
		}
		fAlsRaw = sample;
		fAlsMilliLux = lnlsensors::decodeCm3218MilliLux(sample, fAlsConf);
		fAlsValid = true;
		fAlsSeq++;
		updateSmcLuxLocked();

		if (fAlsConf == kCm3218Conf1x && sample > 55000u) {
			fAlsConf = kCm3218ConfLow;
			(void)i2cWriteWordLocked(fAlsAddr, kCm3218RegConf, fAlsConf);
		} else if (fAlsConf == kCm3218ConfLow && sample < 3000u) {
			fAlsConf = kCm3218Conf1x;
			(void)i2cWriteWordLocked(fAlsAddr, kCm3218RegConf, fAlsConf);
		}
	}

	void scanBusLocked() {
		size_t pos = 0;
		fScanBuf[0] = '\0';
		for (uint8_t a = 0x08; a <= 0x77; a++) {
			if (a == kCm3218AraAddr) continue;
			uint8_t b = 0;
			if (i2cReadRegLocked(a, 0x00, &b, 1)) {
				if (pos + 12 < sizeof(fScanBuf)) {
					int n = snprintf(fScanBuf + pos, sizeof(fScanBuf) - pos, "%s%02x:%02x", pos ? "," : "", a, b);
					if (n > 0) pos += (size_t)n;
				}
			}
		}
		if (pos == 0) snprintf(fScanBuf, sizeof(fScanBuf), "none");
	}

	// ---- VirtualSMC ALS plugin & ACPI0008 nub ----
	void updateSmcLuxLocked();
	void registerVsmcAls();
	void publishAlsNub();
	static bool vsmcNotificationHandler(void *sensors, void *refCon, IOService *vsmc, IONotifier *notifier);

	// ---- Polling timer ----
	void scheduleTimer();
	static IOReturn scheduleAction(OSObject *o, void *, void *, void *, void *) {
		((LnlI2CSensors *)o)->scheduleTimer();
		return kIOReturnSuccess;
	}
	static IOReturn cancelAction(OSObject *o, void *, void *, void *, void *) {
		((LnlI2CSensors *)o)->fTimer->cancelTimeout();
		return kIOReturnSuccess;
	}
	static void onTimer(OSObject *owner, IOTimerEventSource *sender);
	void pollTick();

public:
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	IOReturn setPowerState(unsigned long ordinal, IOService *whatDevice) override;

	int formatInfo(char *buf, size_t len);
	int formatAccel(char *buf, size_t len);
	int formatAls(char *buf, size_t len);
	void pokeTimer();
};

OSDefineMetaClassAndStructors(LnlI2CSensors, IOService)

static LnlI2CSensors *gInst = nullptr;
static int gEnabled = 1;
static int gPollMs = 200;    // 5 Hz accel, 1 Hz ALS
static int gAlsScale = 8;    // Multiplier for behind-tinted-glass CM3218 -> native macOS ALS lux (1..100)
static int gAlsMinLux = 2;   // Floor lux reported to VirtualSMC ALV0 so covering sensor never drops screen to 0% (0..100)

static int sysctlInfo(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	char buf[512] = "not attached";
	if (gInst) gInst->formatInfo(buf, sizeof(buf));
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int sysctlAccel(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	char buf[160] = "0 0 0 0 0 0 0 0";
	if (gInst) gInst->formatAccel(buf, sizeof(buf));
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int sysctlAls(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	char buf[128] = "0 0 0x0000 0 0";
	if (gInst) gInst->formatAls(buf, sizeof(buf));
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int sysctlPollMs(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gPollMs;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && (v < 50 || v > 10000)) return EINVAL;
	gPollMs = v;
	if (gInst) gInst->pokeTimer();
	return 0;
}

static int sysctlEnabled(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gEnabled;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	gEnabled = v ? 1 : 0;
	if (gInst) gInst->pokeTimer();
	return 0;
}

static int sysctlAlsScale(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gAlsScale;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v < 1 || v > 100) return EINVAL;
	gAlsScale = v;
	return 0;
}

static int sysctlAlsMinLux(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
{
	int v = gAlsMinLux;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v < 0 || v > 100) return EINVAL;
	gAlsMinLux = v;
	return 0;
}

SYSCTL_NODE(_debug, OID_AUTO, lnlsensors, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "Lunar Lake I2C2 sensors");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, info, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlInfo, "A", "Hardware discovery and status");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, accel, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlAccel, "A", "x_mg y_mg z_mg raw_x raw_y raw_z valid seq");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, als, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            nullptr, 0, sysctlAls, "A", "millilux raw conf valid seq");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, poll_ms, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, sysctlPollMs, "I", "Accel poll interval in ms (0=paused, 50..10000)");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, enabled, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, sysctlEnabled, "I", "Enable sensor polling (0/1)");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, als_scale, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            nullptr, 0, sysctlAlsScale, "I", "Native VirtualSMC ALS lux multiplier (1..100, default 8)");
SYSCTL_PROC(_debug_lnlsensors, OID_AUTO, als_min_lux, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
            nullptr, 0, sysctlAlsMinLux, "I", "Minimum lux reported to VirtualSMC ALV0 (0..100, default 2)");

int LnlI2CSensors::formatInfo(char *buf, size_t len)
{
	IOLockLock(fLock);
	const uint16_t aCrs0 = fAccelCrsCount > 0 ? fAccelCrs[0].addr : 0;
	const uint16_t lCrs0 = fAlsCrsCount > 0 ? fAlsCrs[0].addr : 0;
	const int n = snprintf(buf, len,
	    "hw=%d comp=0x%08x ver=0x%08x ps0=%d pmcsr=0x%x->0x%x cmd=0x%x rst=0x%x clk=0x%x caps=0x%x "
	    "timing=%s(%u/%u/%u) pwr=%u susp=%u/%u abrt=0x%x | "
	    "accel=%d(crs=%u:0x%02x id4=%02x%02x%02x%02x r0f=%02x r75=%02x) addr=0x%02x id=0x%02x(%s) rotm=%d[%d,%d,%d;%d,%d,%d;%d,%d,%d] seq=%u err=%u | "
	    "als=%d(crs=%u:0x%02x) addr=0x%02x conf=0x%04x seq=%u err=%u vsmc=%d nub=%d scale=%d min=%d | scan=%s",
	    fHwReady ? 1 : 0, fCompType, fRegCompVer, fPs0Called ? 1 : 0,
	    fPmcsrBefore, fPmcsrAfter, fPciCmd, fRegRst, fRegClk, fRegCaps,
	    fAcpiTiming ? "SSCN" : "default", fSsHcnt, fSsLcnt, fSdaHold,
	    fPowerState, fSuspendCount, fResumeCount, fLastAbrtSrc,
	    fAccelFound ? 1 : 0, fAccelCrsCount, aCrs0,
	    fProbeId4[0], fProbeId4[1], fProbeId4[2], fProbeId4[3], fProbeR0f, fProbeR75,
	    fAccelAddr, fAccelChipId, lnlsensors::boschFamilyName(fAccelFam),
	    fHaveRotm ? 1 : 0,
	    fRotm[0][0], fRotm[0][1], fRotm[0][2],
	    fRotm[1][0], fRotm[1][1], fRotm[1][2],
	    fRotm[2][0], fRotm[2][1], fRotm[2][2],
	    fAccelSeq, fAccelErrs,
	    fAlsFound ? 1 : 0, fAlsCrsCount, lCrs0, fAlsAddr, fAlsConf, fAlsSeq, fAlsErrs,
	    fVsmcSubmitted ? 1 : 0, fAlsNub ? 1 : 0, gAlsScale, gAlsMinLux,
	    fScanBuf[0] ? fScanBuf : "-");
	IOLockUnlock(fLock);
	return n;
}

int LnlI2CSensors::formatAccel(char *buf, size_t len)
{
	IOLockLock(fLock);
	const int n = snprintf(buf, len, "%d %d %d %d %d %d %d %u",
	    fAccX, fAccY, fAccZ, fAccRawX, fAccRawY, fAccRawZ, fAccelValid ? 1 : 0, fAccelSeq);
	IOLockUnlock(fLock);
	return n;
}

int LnlI2CSensors::formatAls(char *buf, size_t len)
{
	IOLockLock(fLock);
	const int n = snprintf(buf, len, "%llu %u 0x%04x %d %u",
	    (unsigned long long)fAlsMilliLux, (unsigned)fAlsRaw, (unsigned)fAlsConf,
	    fAlsValid ? 1 : 0, fAlsSeq);
	IOLockUnlock(fLock);
	return n;
}

void LnlI2CSensors::scheduleTimer()
{
	if (!fTimer || !fHwReady || fStopping || fSleeping) return;
	if (!gEnabled || gPollMs <= 0 || (!fAccelFound && !fAlsFound)) {
		fTimer->cancelTimeout();
		return;
	}
	fTimer->setTimeoutMS((UInt32)gPollMs);
}

void LnlI2CSensors::pokeTimer()
{
	if (!fWL || !fTimer || fStopping || fSleeping) return;
	fWL->runAction(&LnlI2CSensors::scheduleAction, this);
}

void LnlI2CSensors::onTimer(OSObject *owner, IOTimerEventSource *)
{
	LnlI2CSensors *me = OSDynamicCast(LnlI2CSensors, owner);
	if (me) me->pollTick();
}

void LnlI2CSensors::updateSmcLuxLocked()
{
	if (!fAlsValid) {
		fSmcMilliLux = 0xFFFFFFFFu;
		return;
	}
	const uint64_t scaled = fAlsMilliLux * (uint64_t)(gAlsScale > 0 ? gAlsScale : 1);
	const uint64_t floorMlux = (gAlsMinLux > 0) ? ((uint64_t)gAlsMinLux * 1000ull) : 0ull;
	const uint64_t clamped = (scaled < floorMlux) ? floorMlux : scaled;
	fSmcMilliLux = (clamped >= 0xFFFFFFFEull) ? 0xFFFFFFFEu : (uint32_t)clamped;
}

void LnlI2CSensors::publishAlsNub()
{
	if (fAlsNub) return;
	IOService *nub = new IOService;
	if (!nub) return;
	if (!nub->init()) {
		nub->release();
		return;
	}
	nub->setName("ACPI0008");
	if (OSData *compat = OSData::withBytes("ACPI0008", 9)) {
		nub->setProperty("compatible", compat);
		compat->release();
	}
	if (nub->attach(this)) {
		fAlsNub = nub;
		nub->registerService();
		SLOG("published ACPI0008 child nub for AppleSMCLMU");
	} else {
		nub->release();
	}
}

bool LnlI2CSensors::vsmcNotificationHandler(void *sensors, void *, IOService *vsmc, IONotifier *)
{
	LnlI2CSensors *me = static_cast<LnlI2CSensors *>(sensors);
	if (!me || !vsmc) return false;
	const IOReturn rr = vsmc->callPlatformFunction(VirtualSMCAPI::SubmitPlugin, true,
	                                               me, &me->fVsmcPlugin, nullptr, nullptr);
	if (rr == kIOReturnSuccess) {
		me->fVsmcSubmitted = true;
		SLOG("submitted ALS keys to VirtualSMC");
		me->publishAlsNub();
		return true;
	}
	if (rr != kIOReturnUnsupported) {
		SLOG("VirtualSMC plugin submission failed: 0x%x", (unsigned)rr);
	}
	return false;
}

void LnlI2CSensors::registerVsmcAls()
{
	char dummy[16];
	if (PE_parse_boot_argn("-lnlsensors_no_vsmc", dummy, sizeof(dummy))) {
		SLOG("VirtualSMC ALS bridge disabled by -lnlsensors_no_vsmc");
		return;
	}
	if (!fAlsFound || fVsmcKeysAdded) return;

	fVsmcAlv0.bind(&fSmcMilliLux, &fVsmcForceBits);

	const uint8_t forceZero[2] = { 0x00, 0x00 };
	const uint8_t ali0[4]      = { 0x07, 0x01, 0x06, 0x00 };   // SensorType=7, valid=1, room=6
	const uint8_t ali1[4]      = { 0x00, 0x00, 0x00, 0x00 };
	const uint8_t alrv[2]      = { 0x00, 0x01 };               // Revision 1 (BE)
	const uint8_t alvInit[10]  = { 0x00, 0x01, 0, 0, 0, 0, 0, 0, 0, 0 };
	const uint8_t lksb[2]      = { 0x00, 0x01 };
	const uint8_t lkss[2]      = { 0x00, 0x01 };
	const uint8_t msld[1]      = { 0x00 };                     // Lid open

	constexpr SMC_KEY_TYPE kTypeUi16 = vsmcMakeId('u', 'i', '1', '6');
	constexpr SMC_KEY_TYPE kTypeUi8  = vsmcMakeId('u', 'i', '8', ' ');
	constexpr SMC_KEY_TYPE kTypeAli  = vsmcMakeId('{', 'a', 'l', 'i');
	constexpr SMC_KEY_TYPE kTypeAlv  = vsmcMakeId('{', 'a', 'l', 'v');
	constexpr SMC_KEY_TYPE kTypeLkb  = vsmcMakeId('{', 'l', 'k', 'b');
	constexpr SMC_KEY_TYPE kTypeLks  = vsmcMakeId('{', 'l', 'k', 's');

	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', '!', ' '), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(forceZero, 2, kTypeUi16, &fVsmcForceBits, 0xC0));
	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', 'I', '0'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(ali0, 4, kTypeAli, nullptr, 0x88));
	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', 'I', '1'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(ali1, 4, kTypeAli, nullptr, 0x88));
	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', 'R', 'V'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(alrv, 2, kTypeUi16, nullptr, 0x88));
	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', 'V', '0'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(alvInit, 10, kTypeAlv, &fVsmcAlv0, 0xC0));
	VirtualSMCAPI::addKey(vsmcMakeId('A', 'L', 'V', '1'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(alvInit, 10, kTypeAlv, nullptr, 0xC0));
	VirtualSMCAPI::addKey(vsmcMakeId('L', 'K', 'S', 'B'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(lksb, 2, kTypeLkb, nullptr, 0xC0));
	VirtualSMCAPI::addKey(vsmcMakeId('L', 'K', 'S', 'S'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(lkss, 2, kTypeLks, nullptr, 0xC0));
	VirtualSMCAPI::addKey(vsmcMakeId('M', 'S', 'L', 'D'), fVsmcPlugin.data,
	    VirtualSMCAPI::valueWithData(msld, 1, kTypeUi8, nullptr, 0x80));

	fVsmcKeysAdded = true;
	fVsmcNotifier = VirtualSMCAPI::registerHandler(&LnlI2CSensors::vsmcNotificationHandler, this);
}

void LnlI2CSensors::pollTick()
{
	if (!fHwReady || fStopping || fSleeping || !gEnabled || gPollMs <= 0) return;
	bool alsUpdated = false;
	IOLockLock(fLock);
	if (fHwReady && !fStopping && !fSleeping) {
		pollAccelLocked();
		const uint32_t alsDiv = (gPollMs > 0 && gPollMs < 1000) ? (uint32_t)(1000 / gPollMs) : 1u;
		if ((fTickCount % alsDiv) == 0) {
			const uint32_t prevSeq = fAlsSeq;
			pollAlsLocked();
			alsUpdated = (fAlsSeq != prevSeq);
		}
		fTickCount++;
	}
	IOLockUnlock(fLock);
	if (alsUpdated && fVsmcSubmitted) {
		VirtualSMCAPI::postInterrupt(VirtualSMCAPI::SmcEventALSChange, nullptr, 0);
	}
	scheduleTimer();
}

bool LnlI2CSensors::start(IOService *provider)
{
	char dummy[16];
	if (PE_parse_boot_argn("-lnlsensors_off", dummy, sizeof(dummy))) {
		SLOG("disabled by -lnlsensors_off boot-arg");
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
		SLOG("failed to map I2C2 BAR0 (len=%llu)", fMMIO ? (unsigned long long)fMMIO->getLength() : 0ull);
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
		probeAccelLocked();
		probeAlsLocked();
		if (!fAccelFound || !fAlsFound) scanBusLocked();
		pollAccelLocked();
		pollAlsLocked();
	}
	IOLockUnlock(fLock);

	fWL = IOWorkLoop::workLoop();
	fTimer = IOTimerEventSource::timerEventSource(this, &LnlI2CSensors::onTimer);
	if (!fWL || !fTimer || fWL->addEventSource(fTimer) != kIOReturnSuccess) {
		SLOG("failed to create polling timer/workloop");
		if (fWL && fTimer) fWL->removeEventSource(fTimer);
		OSSafeReleaseNULL(fTimer);
		OSSafeReleaseNULL(fWL);
		OSSafeReleaseNULL(fMMIO); fRegs = nullptr;
		OSSafeReleaseNULL(fAcpiCtrl);
		IOLockFree(fLock); fLock = nullptr;
		fPCI->close(this);
		return false;
	}

	// Enable PCI D3hot power management so 00:15.2 enters D3hot during S0ix sleep!
	fPCI->enablePCIPowerManagement(kPCIPMCSPowerStateD3);
	PMinit();
	provider->joinPMtree(this);
	registerPowerDriver(this, kPowerStates, 2);

	gInst = this;
	sysctl_register_oid(&sysctl__debug_lnlsensors);
	sysctl_register_oid(&sysctl__debug_lnlsensors_info);
	sysctl_register_oid(&sysctl__debug_lnlsensors_accel);
	sysctl_register_oid(&sysctl__debug_lnlsensors_als);
	sysctl_register_oid(&sysctl__debug_lnlsensors_poll_ms);
	sysctl_register_oid(&sysctl__debug_lnlsensors_enabled);
	sysctl_register_oid(&sysctl__debug_lnlsensors_als_scale);
	sysctl_register_oid(&sysctl__debug_lnlsensors_als_min_lux);

	registerVsmcAls();
	scheduleTimer();
	registerService();
	SLOG("started hw=%d accel=%s@0x%02x als=%d@0x%02x",
	     fHwReady ? 1 : 0, lnlsensors::boschFamilyName(fAccelFam), fAccelAddr, fAlsFound ? 1 : 0, fAlsAddr);
	return true;
}

IOReturn LnlI2CSensors::setPowerState(unsigned long ordinal, IOService *)
{
	const uint32_t target = ordinal ? 1u : 0u;
	if (target == fPowerState) return kIOPMAckImplied;

	if (target == 0) {
		fSleeping = true;
		fSmcMilliLux = 0xFFFFFFFFu;
		if (fWL && fTimer) fWL->runAction(&LnlI2CSensors::cancelAction, this);
		IOLockLock(fLock);
		if (fHwReady) {
			(void)accelConfigureLocked(false);
			(void)alsConfigureLocked(false);
			lpssSuspendLocked();
		}
		fPowerState = 0;
		fSuspendCount++;
		IOLockUnlock(fLock);
		SLOG("suspended for S0ix (D3hot ready, count=%u)", fSuspendCount);
	} else {
		IOLockLock(fLock);
		fHwReady = lpssInitLocked();
		if (fHwReady) {
			if (!fAccelFound) probeAccelLocked(); else (void)accelConfigureLocked(true);
			if (!fAlsFound)   probeAlsLocked();   else (void)alsConfigureLocked(true);
		}
		fPowerState = 1;
		fResumeCount++;
		fSleeping = false;
		IOLockUnlock(fLock);
		if (fHwReady) pokeTimer();
		SLOG("resumed from S0ix (hw=%d, count=%u)", fHwReady ? 1 : 0, fResumeCount);
	}
	return kIOPMAckImplied;
}

void LnlI2CSensors::stop(IOService *provider)
{
	fStopping = true;
	fSmcMilliLux = 0xFFFFFFFFu;
	if (fVsmcNotifier) {
		fVsmcNotifier->remove();
		fVsmcNotifier = nullptr;
	}
	if (fAlsNub) {
		fAlsNub->terminate();
		fAlsNub->detach(this);
		OSSafeReleaseNULL(fAlsNub);
	}
	if (gInst == this) {
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_als_min_lux);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_als_scale);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_enabled);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_poll_ms);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_als);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_accel);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors_info);
		sysctl_unregister_oid(&sysctl__debug_lnlsensors);
		gInst = nullptr;
	}
	if (fWL && fTimer) {
		fWL->runAction(&LnlI2CSensors::cancelAction, this);
		fWL->removeEventSource(fTimer);
	}
	OSSafeReleaseNULL(fTimer);
	OSSafeReleaseNULL(fWL);

	PMstop();

	if (fLock) {
		IOLockLock(fLock);
		if (fHwReady && !fSleeping) {
			(void)accelConfigureLocked(false);
			(void)alsConfigureLocked(false);
			lpssSuspendLocked();
		}
		IOLockUnlock(fLock);
		IOLockFree(fLock);
		fLock = nullptr;
	}
	OSSafeReleaseNULL(fMMIO);
	OSSafeReleaseNULL(fAcpiCtrl);
	fRegs = nullptr;
	if (fPCI) {
		fPCI->close(this);
		fPCI = nullptr;
	}
	IOService::stop(provider);
}

extern "C" {
kern_return_t LnlI2CSensors_start(kmod_info_t *, void *) { return KERN_SUCCESS; }
kern_return_t LnlI2CSensors_stop(kmod_info_t *, void *)  { return KERN_SUCCESS; }
}
