// SPDX-License-Identifier: MIT
// LnlHidParse.h — Pure C++ helpers for ACPI I2cSerialBusV2, HID-over-I2C v1.0,
// Goodix GXTP7386 (0x27C6:0x0121) 10-finger + 4096-level stylus report parsing,
// 4-way coordinate rotation, and multi-touch gesture engine (host-testable).

#ifndef LNL_HID_PARSE_H
#define LNL_HID_PARSE_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "LnlVoodooInputApi.h"

namespace lnltouch {

constexpr uint16_t kGoodixMaxX = 28800;
constexpr uint16_t kGoodixMaxY = 18000;

struct I2cBusDesc {
	uint16_t addr;
	uint32_t speedHz;
	bool addr10Bit;
};

static inline uint16_t rdLe16(const uint8_t *p) {
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rdLe32(const uint8_t *p) {
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline unsigned parseCrsI2c(const uint8_t *buf, size_t len, I2cBusDesc *out, unsigned maxOut) {
	unsigned found = 0;
	size_t i = 0;
	while (i < len) {
		const uint8_t tag = buf[i];
		if ((tag & 0x80u) == 0) {
			const uint8_t itemName = (tag >> 3) & 0x0Fu;
			const size_t itemLen = (size_t)(tag & 0x07u);
			if (itemName == 0x0Fu) break;   // End Tag
			i += 1 + itemLen;
		} else {
			if (i + 3 > len) break;
			const uint16_t dlen = rdLe16(buf + i + 1);
			if (i + 3 + dlen > len) break;
			if (tag == 0x8Eu && dlen >= 16) {
				const uint8_t *d = buf + i + 3;
				const uint8_t busType = d[1];
				const uint16_t typeFlags = rdLe16(d + 3);
				if (busType == 0x01u) {
					const uint32_t speed = rdLe32(d + 9);
					const uint16_t addr = rdLe16(d + 13);
					if (found < maxOut) {
						out[found].addr = addr;
						out[found].speedHz = speed;
						out[found].addr10Bit = (typeFlags & 0x0001u) != 0;
						found++;
					}
				}
			}
			i += 3 + dlen;
		}
	}
	return found;
}

// Microsoft HID-over-I2C v1.0 30-byte HID Descriptor
struct HidI2cDesc {
	uint16_t wHIDDescLength;
	uint16_t bcdVersion;
	uint16_t wReportDescLength;
	uint16_t wReportDescRegister;
	uint16_t wInputRegister;
	uint16_t wMaxInputLength;
	uint16_t wOutputRegister;
	uint16_t wMaxOutputLength;
	uint16_t wCommandRegister;
	uint16_t wDataRegister;
	uint16_t wVendorID;
	uint16_t wProductID;
	uint16_t wVersionID;
	uint32_t reserved;
};

static inline bool parseHidI2cDesc(const uint8_t raw[30], HidI2cDesc *out) {
	if (!raw || !out) return false;
	out->wHIDDescLength      = rdLe16(raw + 0);
	out->bcdVersion          = rdLe16(raw + 2);
	out->wReportDescLength   = rdLe16(raw + 4);
	out->wReportDescRegister = rdLe16(raw + 6);
	out->wInputRegister      = rdLe16(raw + 8);
	out->wMaxInputLength     = rdLe16(raw + 10);
	out->wOutputRegister     = rdLe16(raw + 12);
	out->wMaxOutputLength    = rdLe16(raw + 14);
	out->wCommandRegister    = rdLe16(raw + 16);
	out->wDataRegister       = rdLe16(raw + 18);
	out->wVendorID           = rdLe16(raw + 20);
	out->wProductID          = rdLe16(raw + 22);
	out->wVersionID          = rdLe16(raw + 24);
	out->reserved            = rdLe32(raw + 26);
	if (out->wHIDDescLength != 0x001Eu) return false;
	if (out->bcdVersion != 0x0100u) return false;
	if (out->wReportDescLength == 0 || out->wReportDescLength > 4096) return false;
	if (out->wMaxInputLength < 3 || out->wMaxInputLength > 1024) return false;
	return true;
}

static inline void encodeHidI2cCmd(uint16_t cmdReg, uint8_t opcode, uint8_t lowParam, uint8_t out[4]) {
	out[0] = (uint8_t)(cmdReg & 0xFFu);
	out[1] = (uint8_t)(cmdReg >> 8);
	out[2] = lowParam;
	out[3] = (uint8_t)(opcode & 0x0Fu);
}

// 4-way normalized [0 .. maxX] x [0 .. maxY] touchscreen coordinate rotation
static inline void rotateTouchCoord(int deg, bool swap90_270, uint32_t x, uint32_t y,
                                    uint32_t maxX, uint32_t maxY, uint32_t *outX, uint32_t *outY) {
	if (!maxX || !maxY) { *outX = x; *outY = y; return; }
	if (x > maxX) x = maxX;
	if (y > maxY) y = maxY;
	int eff = deg;
	if (swap90_270) {
		if (eff == 90) eff = 270;
		else if (eff == 270) eff = 90;
	}
	switch (eff) {
	case 90:
		// macOS 90 deg (verified on H3C MegaBook 14): physical bottom-left becomes logical top-left
		*outX = (uint32_t)(((uint64_t)(maxY - y) * maxX + maxY / 2) / maxY);
		*outY = (uint32_t)(((uint64_t)x * maxY + maxX / 2) / maxX);
		break;
	case 180:
		*outX = maxX - x;
		*outY = maxY - y;
		break;
	case 270:
		// macOS 270 deg (verified on H3C MegaBook 14): physical top-right becomes logical top-left
		*outX = (uint32_t)(((uint64_t)y * maxX + maxY / 2) / maxY);
		*outY = (uint32_t)(((uint64_t)(maxX - x) * maxY + maxX / 2) / maxX);
		break;
	default:
		*outX = x;
		*outY = y;
		break;
	}
}

// Decoded touch frame from Goodix GXTP7386 Report ID 0x01
struct TouchContact {
	bool tip;
	bool confidence;
	uint8_t pressure;
	uint8_t id;
	uint16_t x;
	uint16_t y;
};

struct TouchFrame {
	TouchContact contacts[10];
	uint8_t activeCount;
	uint8_t reportedCount;
	uint16_t scanTime;
};

// Parse Goodix Report ID 0x01 payload (starting at Report ID byte, length >= 64)
static inline bool parseGoodixTouchReport(const uint8_t *payload, size_t len, TouchFrame *out) {
	if (!payload || !out || len < 64 || payload[0] != 0x01u) return false;
	out->activeCount = 0;
	out->scanTime = rdLe16(payload + 61);
	out->reportedCount = payload[63];
	for (unsigned i = 0; i < 10; i++) {
		const uint8_t *s = payload + 1 + i * 6;
		const uint8_t flags = s[0];
		const bool tip = (flags & 0x01u) != 0;
		const bool conf = (flags & 0x02u) != 0;
		// Enforce Goodix hardware Confidence bit for palm/bezel rejection
		if (tip && conf) {
			TouchContact &c = out->contacts[out->activeCount++];
			c.tip = true;
			c.confidence = true;
			c.pressure = (uint8_t)(flags >> 2);
			c.id = s[1];
			c.x = rdLe16(s + 2);
			c.y = rdLe16(s + 4);
		}
	}
	return true;
}

// Decoded stylus frame from Goodix GXTP7386 Report ID 0x08
struct StylusFrame {
	bool tip;
	bool barrel;
	bool invert;
	bool eraser;
	bool inRange;
	uint8_t id;
	uint16_t scanTime;
	uint16_t x;
	uint16_t y;
	uint16_t pressure;   // 0 .. 4095
	int16_t xTilt;
	int16_t yTilt;
};

static inline bool parseGoodixStylusReport(const uint8_t *payload, size_t len, StylusFrame *out) {
	if (!payload || !out || len < 15 || payload[0] != 0x08u) return false;
	const uint8_t fl = payload[1];
	out->tip      = (fl & 0x01u) != 0;
	out->barrel   = (fl & 0x02u) != 0;
	out->invert   = (fl & 0x04u) != 0;
	out->eraser   = (fl & 0x08u) != 0;
	out->inRange  = (fl & 0x20u) != 0;
	out->id       = payload[2];
	out->scanTime = rdLe16(payload + 3);
	out->x        = rdLe16(payload + 5);
	out->y        = rdLe16(payload + 7);
	out->pressure = rdLe16(payload + 9);
	out->xTilt    = (int16_t)rdLe16(payload + 11);
	out->yTilt    = (int16_t)rdLe16(payload + 13);
	return true;
}

// Output HID report for our virtual macOS Absolute Pointer + 2-Axis Scroll IOHIDDevice (8 bytes)
struct PointerHidReport {
	uint8_t reportId;   // 0x01
	uint8_t buttons;    // bit0=Left, bit1=Right, bit2=Middle
	uint16_t x;         // 0 .. 28800 (absolute)
	uint16_t y;         // 0 .. 18000 (absolute)
	int8_t wheel;       // vertical scroll (-127..127)
	int8_t pan;         // horizontal AC Pan (-127..127)
};

static inline void encodePointerReport(const PointerHidReport &r, uint8_t out[8]) {
	out[0] = r.reportId;
	out[1] = r.buttons;
	out[2] = (uint8_t)(r.x & 0xFFu);
	out[3] = (uint8_t)(r.x >> 8);
	out[4] = (uint8_t)(r.y & 0xFFu);
	out[5] = (uint8_t)(r.y >> 8);
	out[6] = (uint8_t)r.wheel;
	out[7] = (uint8_t)r.pan;
}

// Multi-touch -> macOS hybrid pointer + native MT2 gesture state machine (host-testable, zero allocations)
// - 1 finger (iPad mode, default):
//     * Quick tap -> crisp left-click (double-tap -> double-click)
//     * Immediate swipe -> native VoodooInput 2-finger inertial rubber-band scroll!
//     * Pause >= 230 ms then drag, OR Tap-and-Drag (second tap held within 300 ms) -> left-button drag
//     * Hold still >= 650 ms -> clean right-click
// - 1 finger (Mouse mode, oneFingerScroll == false): immediate swipe -> left-button drag
// - 2..10 fingers (when mt2Enabled): native VoodooInputEvent -> VoodooInput -> AppleMultitouchDriver
//   (4-finger Mission Control / Spaces, 3-finger swipe/drag, 2-finger pinch/scroll/right-click,
//    all synced automatically with System Settings -> Trackpad and 4-way display rotation!)
// - Stylus: always crisp absolute left/right-button drawing & dragging.
class TouchGestureEngine {
public:
	enum Mode : uint8_t {
		kIdle = 0,
		kSinglePending,      // finger touched down: cursor moves without premature click
		kSingleDrag,         // active left-button drag
		kSingleScroll,       // iPad-style 1-finger inertial scroll (synthetic 2-finger MT2 or wheel fallback)
		kSingleLongPressed,  // held still >= 650 ms -> fired right-click
		kTwoFinger,          // fallback 2+ fingers -> smooth 2-axis scroll / 2-finger tap right-click
		kMt2Gesture,         // native VoodooInput MT2 multi-finger gesture (2..10 fingers)
		kSuppressUntilLift,
	};

	struct TrackedMt2Finger {
		uint8_t id;
		uint32_t fingerType;
		uint32_t x;
		uint32_t y;
	};

	static constexpr uint8_t kSynthScrollId0 = 13;
	static constexpr uint8_t kSynthScrollId1 = 14;
	static constexpr uint32_t kSynthHalfGap  = 1400;   // 2800 units (~15.5 mm on virtual MT2)
	static constexpr uint32_t kSynthMarginX  = 2200;
	static constexpr uint32_t kSynthMarginY  = 1200;

	Mode mode = kIdle;
	uint64_t downTimeMs = 0;
	uint32_t anchorX = 0, anchorY = 0;
	uint32_t lastX = kGoodixMaxX / 2, lastY = kGoodixMaxY / 2;
	int32_t scrollAccX = 0, scrollAccY = 0;
	int32_t totalTwoFingerMove = 0;
	uint8_t primaryId = 0xFF;

	// Tap-and-Drag memory (persists across lift -> next touch-down within 300 ms)
	uint64_t lastTapUpMs = 0;
	uint32_t lastTapX = 0, lastTapY = 0;
	bool tapDragArmed = false;

	TrackedMt2Finger mt2Prev[kVoodooInputMaxTransducers] = {};
	uint8_t mt2PrevCount = 0;

	void reset() {
		mode = kIdle;
		downTimeMs = 0;
		scrollAccX = scrollAccY = 0;
		totalTwoFingerMove = 0;
		primaryId = 0xFF;
		tapDragArmed = false;
		mt2PrevCount = 0;
	}

	bool hasActiveMt2() const { return mt2PrevCount > 0; }

	static uint32_t clampU32(uint32_t v, uint32_t lo, uint32_t hi) {
		return v < lo ? lo : (v > hi ? hi : v);
	}

	void emitSynthTwoFingerMt2(uint32_t rx, uint32_t ry, uint64_t nowAbs, VoodooInputEvent *mt2Out) {
		const uint32_t cx = clampU32(rx, kSynthMarginX, kGoodixMaxX - kSynthMarginX);
		const uint32_t cy = clampU32(ry, kSynthMarginY, kGoodixMaxY - kSynthMarginY);
		const uint32_t x0 = cx - kSynthHalfGap;
		const uint32_t x1 = cx + kSynthHalfGap;

		uint32_t prevX0 = x0, prevY0 = cy, prevX1 = x1, prevY1 = cy;
		for (uint8_t p = 0; p < mt2PrevCount; p++) {
			if (mt2Prev[p].id == kSynthScrollId0) { prevX0 = mt2Prev[p].x; prevY0 = mt2Prev[p].y; }
			else if (mt2Prev[p].id == kSynthScrollId1) { prevX1 = mt2Prev[p].x; prevY1 = mt2Prev[p].y; }
		}

		memset(mt2Out, 0, sizeof(*mt2Out));
		mt2Out->timestamp = nowAbs;
		mt2Out->contact_count = 2;

		VoodooInputTransducer &t0 = mt2Out->transducers[0];
		t0.timestamp = nowAbs;
		t0.fingerType = kMt2FingerIndex;
		t0.secondaryId = kSynthScrollId0;
		t0.type = kVoodooTransducerFinger;
		t0.isValid = true;
		t0.isTransducerActive = true;
		t0.currentCoordinates.x = x0;
		t0.currentCoordinates.y = cy;
		t0.previousCoordinates.x = prevX0;
		t0.previousCoordinates.y = prevY0;

		VoodooInputTransducer &t1 = mt2Out->transducers[1];
		t1.timestamp = nowAbs;
		t1.fingerType = kMt2FingerMiddle;
		t1.secondaryId = kSynthScrollId1;
		t1.type = kVoodooTransducerFinger;
		t1.isValid = true;
		t1.isTransducerActive = true;
		t1.currentCoordinates.x = x1;
		t1.currentCoordinates.y = cy;
		t1.previousCoordinates.x = prevX1;
		t1.previousCoordinates.y = prevY1;

		mt2Prev[0] = { kSynthScrollId0, kMt2FingerIndex, x0, cy };
		mt2Prev[1] = { kSynthScrollId1, kMt2FingerMiddle, x1, cy };
		mt2PrevCount = 2;
	}

	// Build a clean MT2 lift-off event for any active gesture (e.g. on sleep, disable, or drop < 2 fingers).
	bool buildMt2LiftOff(uint64_t nowAbs, VoodooInputEvent *mt2Out) {
		if (!mt2Out || mt2PrevCount == 0) return false;
		memset(mt2Out, 0, sizeof(*mt2Out));
		mt2Out->timestamp = nowAbs;
		const uint8_t cnt = (mt2PrevCount <= kVoodooInputMaxTransducers) ? mt2PrevCount : kVoodooInputMaxTransducers;
		mt2Out->contact_count = cnt;
		for (uint8_t i = 0; i < cnt; i++) {
			VoodooInputTransducer &t = mt2Out->transducers[i];
			t.timestamp = nowAbs;
			t.fingerType = mt2Prev[i].fingerType;
			t.secondaryId = mt2Prev[i].id;
			t.type = kVoodooTransducerFinger;
			t.isValid = true;
			t.isPhysicalButtonDown = false;
			t.isTransducerActive = false;
			t.supportsPressure = false;
			t.currentCoordinates.x = mt2Prev[i].x;
			t.currentCoordinates.y = mt2Prev[i].y;
			t.previousCoordinates = t.currentCoordinates;
		}
		mt2PrevCount = 0;
		return true;
	}

	static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

	// Returns number of output HID pointer reports written to out[0..maxOut-1] (0..3).
	// If mt2Out != nullptr and hasMt2Out != nullptr, sets *hasMt2Out = true whenever a VoodooInputEvent should be sent.
	unsigned processTouch(const TouchFrame &f, uint64_t nowMs, uint64_t nowAbs, int rotDeg, bool swap90_270,
	                      bool naturalScroll, bool mt2Enabled, bool oneFingerScroll,
	                      PointerHidReport *out, unsigned maxOut,
	                      VoodooInputEvent *mt2Out, bool *hasMt2Out) {
		if (hasMt2Out) *hasMt2Out = false;
		if (!out || maxOut == 0) return 0;
		unsigned nOut = 0;

		if (f.activeCount == 0) {
			if (mode == kMt2Gesture || mode == kSingleScroll) {
				if (mt2Out && hasMt2Out && buildMt2LiftOff(nowAbs, mt2Out)) {
					*hasMt2Out = true;
				}
				lastTapUpMs = 0;
			} else if (mode == kSinglePending) {
				// Intentional tap -> crisp left-click!
				// Allow 0 ms min dwell on 2nd/3rd tap (brisk double-tap) and 8 ms on 1st tap.
				const uint64_t dwell = (nowMs >= downTimeMs) ? (nowMs - downTimeMs) : 0;
				const uint64_t minDwell = tapDragArmed ? 0u : 8u;
				if (dwell >= minDwell && dwell <= 450 && maxOut >= 2) {
					out[nOut++] = { 1, 0x01, (uint16_t)anchorX, (uint16_t)anchorY, 0, 0 };
					out[nOut++] = { 1, 0x00, (uint16_t)anchorX, (uint16_t)anchorY, 0, 0 };
					lastTapUpMs = nowMs;
					lastTapX = anchorX;
					lastTapY = anchorY;
				}
			} else if (mode == kSingleDrag) {
				out[nOut++] = { 1, 0x00, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
				lastTapUpMs = 0;
			} else if (mode == kTwoFinger) {
				// Quick 2-finger tap -> right-click!
				if (nowMs >= downTimeMs && (nowMs - downTimeMs) <= 280 && totalTwoFingerMove < 350 && maxOut >= 2) {
					out[nOut++] = { 1, 0x02, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
					out[nOut++] = { 1, 0x00, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
				}
				lastTapUpMs = 0;
			}
			reset();
			return nOut;
		}

		if (f.activeCount == 1) {
			if (mode == kMt2Gesture) {
				// Staggered lift-off (e.g. 4->1 or 2->1): lift all MT2 contacts immediately and
				// suppress the trailing single finger until full lift so cursor never jumps or clicks!
				if (mt2Out && hasMt2Out && buildMt2LiftOff(nowAbs, mt2Out)) {
					*hasMt2Out = true;
				}
				mode = kSuppressUntilLift;
				lastTapUpMs = 0;
				return 0;
			}

			uint32_t rx = 0, ry = 0;
			rotateTouchCoord(rotDeg, swap90_270, f.contacts[0].x, f.contacts[0].y,
			                 kGoodixMaxX, kGoodixMaxY, &rx, &ry);

			if (mode == kIdle) {
				mode = kSinglePending;
				downTimeMs = nowMs;
				primaryId = f.contacts[0].id;
				// Double-tap coordinate snap & Tap-and-Drag window (450 ms, <= 700 units / ~7.4 mm Manhattan):
				// Snapping 2nd/3rd tap to the exact pixel of 1st tap guarantees macOS & Electron register clickCount == 2/3!
				const int32_t tapDist = iabs32((int32_t)rx - (int32_t)lastTapX) + iabs32((int32_t)ry - (int32_t)lastTapY);
				tapDragArmed = (lastTapUpMs != 0 && nowMs >= lastTapUpMs && (nowMs - lastTapUpMs) <= 450 && tapDist <= 700);
				if (tapDragArmed) {
					rx = lastTapX;
					ry = lastTapY;
				}
				anchorX = lastX = rx;
				anchorY = lastY = ry;
				// Position cursor without clicking yet (routes scroll to the window under finger, prevents premature clicks)
				out[nOut++] = { 1, 0x00, (uint16_t)rx, (uint16_t)ry, 0, 0 };
				return nOut;
			}
			if (mode == kSinglePending) {
				lastX = rx; lastY = ry;
				const int32_t dist = iabs32((int32_t)rx - (int32_t)anchorX) + iabs32((int32_t)ry - (int32_t)anchorY);
				const uint64_t dwell = (nowMs >= downTimeMs) ? (nowMs - downTimeMs) : 0;
				const int32_t moveThresh = tapDragArmed ? 420 : 340;
				if (dist > moveThresh) {
					const bool wantDrag = (!oneFingerScroll) || tapDragArmed || (dwell >= 230);
					if (wantDrag && dwell >= 30) {
						// Intentional left-button drag (mouse mode, tap-and-drag, or pause-then-drag)
						mode = kSingleDrag;
						lastTapUpMs = 0;
						out[nOut++] = { 1, 0x01, (uint16_t)anchorX, (uint16_t)anchorY, 0, 0 };
						if (maxOut >= 2) out[nOut++] = { 1, 0x01, (uint16_t)rx, (uint16_t)ry, 0, 0 };
						return nOut;
					}
					if (!wantDrag && dwell >= 16) {
						// iPad-style immediate single-finger swipe -> smooth inertial scroll!
						mode = kSingleScroll;
						lastTapUpMs = 0;
						scrollAccX = scrollAccY = 0;
						if (mt2Enabled && mt2Out && hasMt2Out) {
							emitSynthTwoFingerMt2(rx, ry, nowAbs, mt2Out);
							*hasMt2Out = true;
						}
						return 0;
					}
				}
				if (dwell >= 650 && maxOut >= 2) {
					// Long-press right-click (with ZERO premature left-click!)
					mode = kSingleLongPressed;
					lastTapUpMs = 0;
					out[nOut++] = { 1, 0x02, (uint16_t)anchorX, (uint16_t)anchorY, 0, 0 };
					out[nOut++] = { 1, 0x00, (uint16_t)anchorX, (uint16_t)anchorY, 0, 0 };
					return nOut;
				}
				return 0;
			}
			if (mode == kSingleScroll) {
				const int32_t dx = (int32_t)rx - (int32_t)lastX;
				const int32_t dy = (int32_t)ry - (int32_t)lastY;
				lastX = rx; lastY = ry;
				if (mt2Enabled && mt2Out && hasMt2Out) {
					emitSynthTwoFingerMt2(rx, ry, nowAbs, mt2Out);
					*hasMt2Out = true;
					return 0;
				}
				// Wheel/pan fallback when VoodooInput MT2 is disabled
				constexpr int32_t kScrollStep = 180;
				scrollAccX += dx;
				scrollAccY += dy;
				int32_t vTicks = scrollAccY / kScrollStep;
				int32_t hTicks = scrollAccX / kScrollStep;
				scrollAccY -= vTicks * kScrollStep;
				scrollAccX -= hTicks * kScrollStep;
				if (!naturalScroll) { vTicks = -vTicks; hTicks = -hTicks; }
				if (vTicks > 15) vTicks = 15; else if (vTicks < -15) vTicks = -15;
				if (hTicks > 15) hTicks = 15; else if (hTicks < -15) hTicks = -15;
				if ((vTicks != 0 || hTicks != 0) && nOut < maxOut) {
					out[nOut++] = { 1, 0x00, (uint16_t)anchorX, (uint16_t)anchorY, (int8_t)vTicks, (int8_t)hTicks };
				}
				return nOut;
			}
			if (mode == kSingleDrag) {
				lastX = rx; lastY = ry;
				out[nOut++] = { 1, 0x01, (uint16_t)rx, (uint16_t)ry, 0, 0 };
				return nOut;
			}
			// Coming from kTwoFinger / kSingleLongPressed / kSuppressUntilLift: ignore until all fingers lift
			return 0;
		}

		// 2+ fingers: route natively to VoodooInput -> AppleMultitouchDriver when enabled!
		if (mt2Enabled && mt2Out && hasMt2Out) {
			if (mode == kSingleDrag) {
				// Release drag button cleanly if extra fingers land mid-drag
				out[nOut++] = { 1, 0x00, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
			}
			const bool hadMt2 = (mode == kMt2Gesture || mode == kSingleScroll);
			mode = kMt2Gesture;
			lastTapUpMs = 0;
			if (!hadMt2) {
				downTimeMs = nowMs;
				mt2PrevCount = 0;
			}

			memset(mt2Out, 0, sizeof(*mt2Out));
			mt2Out->timestamp = nowAbs;

			const uint8_t curCount = (f.activeCount <= kVoodooInputMaxTransducers)
			                         ? f.activeCount : kVoodooInputMaxTransducers;
			TrackedMt2Finger nextPrev[kVoodooInputMaxTransducers] = {};
			uint8_t nextPrevCount = 0;
			uint8_t outIdx = 0;

			// 1. Add all currently active contacts (preserving previous coordinates & fingerType by Goodix contact ID)
			for (uint8_t i = 0; i < curCount; i++) {
				uint32_t rx = 0, ry = 0;
				rotateTouchCoord(rotDeg, swap90_270, f.contacts[i].x, f.contacts[i].y,
				                 kGoodixMaxX, kGoodixMaxY, &rx, &ry);

				uint32_t prevX = rx, prevY = ry;
				uint32_t ftype = defaultMt2FingerType(i);
				for (uint8_t p = 0; p < mt2PrevCount; p++) {
					if (mt2Prev[p].id == f.contacts[i].id) {
						prevX = mt2Prev[p].x;
						prevY = mt2Prev[p].y;
						ftype = mt2Prev[p].fingerType;
						break;
					}
				}

				VoodooInputTransducer &t = mt2Out->transducers[outIdx++];
				t.timestamp = nowAbs;
				t.fingerType = ftype;
				t.secondaryId = f.contacts[i].id;
				t.type = kVoodooTransducerFinger;
				t.isValid = true;
				t.isPhysicalButtonDown = false;
				t.isTransducerActive = true;
				t.supportsPressure = false;
				t.currentCoordinates.x = rx;
				t.currentCoordinates.y = ry;
				t.previousCoordinates.x = prevX;
				t.previousCoordinates.y = prevY;

				nextPrev[nextPrevCount++] = { f.contacts[i].id, ftype, rx, ry };
			}

			// 2. Append any previously active finger that just lifted (e.g. 4->3) so MT2 sees a clean finger-up
			for (uint8_t p = 0; p < mt2PrevCount && outIdx < kVoodooInputMaxTransducers; p++) {
				bool stillDown = false;
				for (uint8_t i = 0; i < curCount; i++) {
					if (f.contacts[i].id == mt2Prev[p].id) { stillDown = true; break; }
				}
				if (!stillDown) {
					VoodooInputTransducer &t = mt2Out->transducers[outIdx++];
					t.timestamp = nowAbs;
					t.fingerType = mt2Prev[p].fingerType;
					t.secondaryId = mt2Prev[p].id;
					t.type = kVoodooTransducerFinger;
					t.isValid = true;
					t.isPhysicalButtonDown = false;
					t.isTransducerActive = false;
					t.supportsPressure = false;
					t.currentCoordinates.x = mt2Prev[p].x;
					t.currentCoordinates.y = mt2Prev[p].y;
					t.previousCoordinates = t.currentCoordinates;
				}
			}

			mt2Out->contact_count = outIdx;
			for (uint8_t i = 0; i < nextPrevCount; i++) mt2Prev[i] = nextPrev[i];
			mt2PrevCount = nextPrevCount;
			*hasMt2Out = (outIdx > 0);
			return nOut;
		}

		// Fallback when MT2 bridge is disabled/unavailable: built-in 2-axis scroll & 2-finger tap right-click
		uint32_t rx0 = 0, ry0 = 0, rx1 = 0, ry1 = 0;
		rotateTouchCoord(rotDeg, swap90_270, f.contacts[0].x, f.contacts[0].y,
		                 kGoodixMaxX, kGoodixMaxY, &rx0, &ry0);
		rotateTouchCoord(rotDeg, swap90_270, f.contacts[1].x, f.contacts[1].y,
		                 kGoodixMaxX, kGoodixMaxY, &rx1, &ry1);
		const uint32_t cx = (rx0 + rx1) / 2;
		const uint32_t cy = (ry0 + ry1) / 2;

		if (mode != kTwoFinger) {
			if (mode == kSingleDrag) {
				// Release drag button cleanly if second finger lands mid-drag
				out[nOut++] = { 1, 0x00, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
			}
			mode = kTwoFinger;
			downTimeMs = nowMs;
			anchorX = lastX = cx;
			anchorY = lastY = cy;
			scrollAccX = scrollAccY = 0;
			totalTwoFingerMove = 0;
			return nOut;
		}

		const int32_t dx = (int32_t)cx - (int32_t)lastX;
		const int32_t dy = (int32_t)cy - (int32_t)lastY;
		lastX = cx; lastY = cy;
		totalTwoFingerMove += iabs32(dx) + iabs32(dy);

		constexpr int32_t kScrollStep = 200;
		scrollAccX += dx;
		scrollAccY += dy;
		int32_t vTicks = scrollAccY / kScrollStep;
		int32_t hTicks = scrollAccX / kScrollStep;
		scrollAccY -= vTicks * kScrollStep;
		scrollAccX -= hTicks * kScrollStep;

		if (!naturalScroll) {
			vTicks = -vTicks;
			hTicks = -hTicks;
		}
		if (vTicks > 15) vTicks = 15;
		if (vTicks < -15) vTicks = -15;
		if (hTicks > 15) hTicks = 15;
		if (hTicks < -15) hTicks = -15;

		if ((vTicks != 0 || hTicks != 0) && nOut < maxOut) {
			out[nOut++] = { 1, 0x00, (uint16_t)cx, (uint16_t)cy, (int8_t)vTicks, (int8_t)hTicks };
		}
		return nOut;
	}

	// Backward-compatible overloads for host tests
	unsigned processTouch(const TouchFrame &f, uint64_t nowMs, uint64_t nowAbs, int rotDeg, bool swap90_270,
	                      bool naturalScroll, bool mt2Enabled,
	                      PointerHidReport *out, unsigned maxOut,
	                      VoodooInputEvent *mt2Out, bool *hasMt2Out) {
		return processTouch(f, nowMs, nowAbs, rotDeg, swap90_270, naturalScroll, mt2Enabled,
		                    false, out, maxOut, mt2Out, hasMt2Out);
	}

	unsigned processTouch(const TouchFrame &f, uint64_t nowMs, int rotDeg, bool swap90_270,
	                      bool naturalScroll, PointerHidReport *out, unsigned maxOut) {
		return processTouch(f, nowMs, nowMs * 1000000ull, rotDeg, swap90_270, naturalScroll,
		                    false, false, out, maxOut, nullptr, nullptr);
	}

	unsigned processStylus(const StylusFrame &s, int rotDeg, bool swap90_270,
	                       PointerHidReport *out, unsigned maxOut) {
		if (!out || maxOut == 0) return 0;
		if (!s.inRange && !s.tip) {
			out[0] = { 1, 0x00, (uint16_t)lastX, (uint16_t)lastY, 0, 0 };
			return 1;
		}
		uint32_t rx = 0, ry = 0;
		rotateTouchCoord(rotDeg, swap90_270, s.x, s.y, kGoodixMaxX, kGoodixMaxY, &rx, &ry);
		lastX = rx; lastY = ry;
		uint8_t btns = 0;
		if (s.tip) btns |= 0x01u;
		if (s.barrel || s.eraser) btns |= 0x02u;
		out[0] = { 1, btns, (uint16_t)rx, (uint16_t)ry, 0, 0 };
		return 1;
	}
};

}   // namespace lnltouch

#endif   // LNL_HID_PARSE_H
