// SPDX-License-Identifier: MIT
#include <stdio.h>
#include <string.h>
#include "LnlHidParse.h"

static int gChecks = 0, gFails = 0;
#define CHECK(cond, msg) do { gChecks++; if (!(cond)) { printf("FAIL: %s\n", msg); gFails++; } } while (0)

static void setFinger(uint8_t payload[64], int slot, bool tip, bool conf, uint8_t id, uint16_t x, uint16_t y) {
	uint8_t *s = payload + 1 + slot * 6;
	s[0] = (uint8_t)((tip ? 1u : 0u) | (conf ? 2u : 0u) | (20u << 2));
	s[1] = id;
	s[2] = (uint8_t)(x & 0xFFu); s[3] = (uint8_t)(x >> 8);
	s[4] = (uint8_t)(y & 0xFFu); s[5] = (uint8_t)(y >> 8);
}

int main() {
	// 1. HID-over-I2C 30-byte descriptor parsing
	uint8_t raw[30] = {
		0x1E, 0x00, 0x00, 0x01, 0x67, 0x03, 0x1E, 0x00, 0x25, 0x02,
		0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x87, 0x02, 0x00, 0x00,
		0xC6, 0x27, 0x21, 0x01, 0x65, 0x08, 0, 0, 0, 0
	};
	lnltouch::HidI2cDesc d = {};
	CHECK(lnltouch::parseHidI2cDesc(raw, &d), "real MegaBook Goodix HID desc parses");
	CHECK(d.wVendorID == 0x27C6 && d.wProductID == 0x0121, "VID=0x27c6 PID=0x0121");

	// 2. 4-way rotation coordinates (verified on MegaBook 14)
	uint32_t ox = 0, oy = 0;
	lnltouch::rotateTouchCoord(0, false, 14400, 9000, 28800, 18000, &ox, &oy);
	CHECK(ox == 14400 && oy == 9000, "0 deg center");
	lnltouch::rotateTouchCoord(180, false, 2880, 1800, 28800, 18000, &ox, &oy);
	CHECK(ox == 25920 && oy == 16200, "180 deg invert");
	lnltouch::rotateTouchCoord(90, false, 0, 18000, 28800, 18000, &ox, &oy);
	CHECK(ox == 0 && oy == 0, "90 deg physical bottom-left -> logical top-left");
	lnltouch::rotateTouchCoord(270, false, 28800, 0, 28800, 18000, &ox, &oy);
	CHECK(ox == 0 && oy == 0, "270 deg physical top-right -> logical top-left");

	// 3. Hardware Confidence palm rejection
	uint8_t p[64] = {};
	p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, false, 1, 5000, 5000);   // palm (conf=0)
	lnltouch::TouchFrame tf = {};
	CHECK(lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf) && tf.activeCount == 0, "palm (conf=0) rejected");

	// 4. Deferred tap (no premature click on touch-down, clean click on release)
	lnltouch::TouchGestureEngine eng;
	lnltouch::PointerHidReport out[3] = {};
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 3, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	unsigned n = eng.processTouch(tf, 1000, 0, false, true, out, 3);
	CHECK(n == 1 && out[0].buttons == 0x00 && out[0].x == 10000, "touch-down moves cursor without premature click");
	// Lift at +80ms -> crisp left-click!
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 1080, 0, false, true, out, 3);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[1].buttons == 0x00, "clean tap emits down+up click");

	// 5. Ultra-brief <8ms accidental brush -> ignored!
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 3, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 1700, 0, false, true, out, 3);
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 1704, 0, false, true, out, 3);
	CHECK(n == 0, "4ms accidental brush emits zero click");

	// 6. Long-press right-click (no premature left-click!)
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 3, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 2000, 0, false, true, out, 3);
	n = eng.processTouch(tf, 2700, 0, false, true, out, 3);
	CHECK(n == 2 && out[0].buttons == 0x02 && out[1].buttons == 0x00, "long-press emits clean right-click only");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 2800, 0, false, true, out, 3);

	// 7. 1-finger drag past threshold
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 4, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 3000, 0, false, true, out, 3);
	setFinger(p, 0, true, true, 4, 10500, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 3050, 0, false, true, out, 3);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[1].buttons == 0x01 && out[1].x == 10500, "drag engages cleanly");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 3100, 0, false, true, out, 3);
	CHECK(n == 1 && out[0].buttons == 0x00, "drag lift releases left button");

	// 8. 2-finger scroll after 1-finger lands first (ZERO accidental click!)
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 9000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 4000, 0, false, true, out, 3);
	CHECK(n == 1 && out[0].buttons == 0x00, "1st finger down: no click");
	p[63] = 2;
	setFinger(p, 1, true, true, 2, 12000, 9000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 4020, 0, false, true, out, 3);
	CHECK(n == 0 && eng.mode == lnltouch::TouchGestureEngine::kTwoFinger, "2nd finger lands: zero click, scroll mode");
	setFinger(p, 0, true, true, 1, 10000, 9500);
	setFinger(p, 1, true, true, 2, 12000, 9500);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 4040, 0, false, true, out, 3);
	CHECK(n == 1 && out[0].wheel > 0 && out[0].buttons == 0, "2-finger drag scrolls smoothly");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 4080, 0, false, true, out, 3);

	// 9. Hybrid MT2 mode: 1-finger stays absolute (0 MT2 events), 4-finger routes natively to VoodooInput
	lnltouch::VoodooInputEvent mt2 = {};
	bool hasMt2 = false;
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 12000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5000, 5000000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 1 && out[0].buttons == 0 && !hasMt2, "MT2 enabled: 1st finger stays absolute, no MT2 event");

	// Staggered landing: 4 fingers land at +16ms -> zero click, enters kMt2Gesture with 4 active contacts
	p[63] = 4;
	setFinger(p, 0, true, true, 1, 10000, 12000);
	setFinger(p, 1, true, true, 2, 12000, 12000);
	setFinger(p, 2, true, true, 3, 14000, 12000);
	setFinger(p, 3, true, true, 4, 16000, 12000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5016, 5016000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kMt2Gesture, "4-finger enters kMt2Gesture");
	CHECK(mt2.contact_count == 4 && mt2.timestamp == 5016000000ull, "4-finger MT2 contact_count & timestamp");
	CHECK(mt2.transducers[0].isValid && mt2.transducers[0].isTransducerActive && mt2.transducers[0].secondaryId == 1, "finger 0 active");
	CHECK(mt2.transducers[3].currentCoordinates.x == 16000 && mt2.transducers[3].currentCoordinates.y == 12000, "finger 3 coords");

	// 4 fingers swipe UP (y decreases from 12000 -> 9000) -> previousCoordinates preserved per ID
	setFinger(p, 0, true, true, 1, 10000, 9000);
	setFinger(p, 1, true, true, 2, 12000, 9000);
	setFinger(p, 2, true, true, 3, 14000, 9000);
	setFinger(p, 3, true, true, 4, 16000, 9000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5032, 5032000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && mt2.contact_count == 4, "4-finger swipe emits MT2 frame");
	CHECK(mt2.transducers[2].previousCoordinates.y == 12000 && mt2.transducers[2].currentCoordinates.y == 9000, "prev Y preserved by ID");

	// Staggered lift 4 -> 3: finger ID 4 lifted -> included as inactive in same frame
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 3;
	setFinger(p, 0, true, true, 1, 10000, 8500);
	setFinger(p, 1, true, true, 2, 12000, 8500);
	setFinger(p, 2, true, true, 3, 14000, 8500);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5048, 5048000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(hasMt2 && mt2.contact_count == 4 && mt2.transducers[2].isTransducerActive && !mt2.transducers[3].isTransducerActive && mt2.transducers[3].secondaryId == 4,
	      "4->3 staggered lift reports lifted finger ID 4 cleanly");

	// Staggered lift 3 -> 1: immediately lifts all 3 remaining MT2 fingers & suppresses trailing finger
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 8400);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5060, 5060000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kSuppressUntilLift, "3->1 emits MT2 lift-off and suppresses 1-finger");
	CHECK(mt2.contact_count == 3 && !mt2.transducers[0].isTransducerActive && !mt2.transducers[2].isTransducerActive, "all 3 remaining fingers lifted");

	// Trailing 1-finger still resting -> zero pointer events, zero MT2 events
	n = eng.processTouch(tf, 5072, 5072000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && !hasMt2, "trailing 1-finger suppressed until full lift");

	// Full lift 1 -> 0 -> back to kIdle cleanly
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 5084, 5084000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && !hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kIdle, "full lift returns cleanly to kIdle");

	// 10. 90-degree rotated 2-finger MT2 coordinates
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 2;
	setFinger(p, 0, true, true, 1, 0, 18000);       // physical bottom-left -> logical (0, 0) at 90 deg
	setFinger(p, 1, true, true, 2, 28800, 0);       // physical top-right -> logical (28800, 18000) at 90 deg
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 6000, 6000000000ull, 90, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(hasMt2 && mt2.contact_count == 2 && mt2.transducers[0].currentCoordinates.x == 0 && mt2.transducers[0].currentCoordinates.y == 0
	      && mt2.transducers[1].currentCoordinates.x == 28800 && mt2.transducers[1].currentCoordinates.y == 18000,
	      "90 deg rotated MT2 coordinates");

	// 11. Mid-drag 2nd finger releases left mouse button cleanly while entering MT2
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 6050, 6050000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	p[63] = 1; setFinger(p, 0, true, true, 1, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 7000, 7000000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	setFinger(p, 0, true, true, 1, 10500, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 7050, 7050000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(eng.mode == lnltouch::TouchGestureEngine::kSingleDrag, "entered kSingleDrag");
	p[63] = 2; setFinger(p, 1, true, true, 2, 12000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 7070, 7070000000ull, 0, false, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 1 && out[0].buttons == 0x00 && hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kMt2Gesture,
	      "2nd finger mid-drag releases left button and enters MT2");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 7100, 7100000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);

	// 12. iPad mode (oneFingerScroll=true): immediate 1-finger swipe -> synthetic 2-finger inertial MT2 scroll
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 12000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 8000, 8000000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 1 && out[0].buttons == 0 && !hasMt2, "iPad touch-down positions cursor without clicking");

	// Slide up 400 units in 24ms -> enters kSingleScroll, emits 2 synthetic MT2 contacts spaced 2800 apart
	setFinger(p, 0, true, true, 1, 10000, 11600);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 8024, 8024000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kSingleScroll, "iPad immediate swipe enters kSingleScroll");
	CHECK(mt2.contact_count == 2 && mt2.transducers[0].secondaryId == 13 && mt2.transducers[1].secondaryId == 14, "synthetic MT2 IDs 13 & 14");
	CHECK(mt2.transducers[1].currentCoordinates.x - mt2.transducers[0].currentCoordinates.x == 2800, "constant 2800 finger gap (zero pinch)");

	// Continue swipe near left edge (x=100, y=10600) -> still constant 2800 gap & tracks Y smoothly
	setFinger(p, 0, true, true, 1, 100, 10600);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 8040, 8040000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && mt2.transducers[0].previousCoordinates.y == 11600 && mt2.transducers[0].currentCoordinates.y == 10600, "iPad scroll tracks Y");
	CHECK(mt2.transducers[1].currentCoordinates.x - mt2.transducers[0].currentCoordinates.x == 2800, "edge clamp keeps exact 2800 gap");

	// Lift after flick -> emits clean 2-finger MT2 lift-off (triggers native inertia!)
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 8056, 8056000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 0 && hasMt2 && mt2.contact_count == 2 && !mt2.transducers[0].isTransducerActive && !mt2.transducers[1].isTransducerActive,
	      "iPad scroll lift emits clean MT2 lift-off for inertia");

	// 13. iPad mode: 4 fingers land mid-1-finger-scroll -> lifts synthetic 13/14 while activating real fingers
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 12000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 9000, 9000000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	setFinger(p, 0, true, true, 1, 10000, 11600);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 9024, 9024000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	p[63] = 3;
	setFinger(p, 1, true, true, 2, 12000, 11600);
	setFinger(p, 2, true, true, 3, 14000, 11600);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 9040, 9040000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kMt2Gesture && mt2.contact_count == 5
	      && !mt2.transducers[3].isTransducerActive && mt2.transducers[3].secondaryId == 13
	      && !mt2.transducers[4].isTransducerActive && mt2.transducers[4].secondaryId == 14,
	      "mid-scroll multi-finger cleanly lifts synthetic 13/14 and activates real contacts");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 9080, 9080000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);

	// 14. iPad mode: Pause >= 230ms then slide -> left-button drag (sliders/windows/text selection!)
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 10000, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 10000, 10000000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	setFinger(p, 0, true, true, 1, 10500, 5000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 10260, 10260000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[1].buttons == 0x01 && !hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kSingleDrag,
	      "iPad pause-then-drag engages left-button drag");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 10300, 10300000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);

	// 15. iPad mode: Tap-and-Drag (tap -> lift -> down within 300ms -> immediate slide -> left-button drag!)
	memset(p, 0, sizeof(p)); p[0] = 0x01; p[63] = 1;
	setFinger(p, 0, true, true, 1, 12000, 6000);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 11000, 11000000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 11060, 11060000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[1].buttons == 0x00, "1st tap clicks cleanly");
	// 2nd finger down 100ms later at same spot -> immediate slide -> enters kSingleDrag!
	p[63] = 1; setFinger(p, 0, true, true, 1, 12050, 6020);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 11160, 11160000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	setFinger(p, 0, true, true, 1, 12600, 6020);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 11200, 11200000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[1].buttons == 0x01 && !hasMt2 && eng.mode == lnltouch::TouchGestureEngine::kSingleDrag,
	      "iPad tap-and-drag engages left-button drag immediately");

	// 16. Brisk double-tap with realistic fingertip scatter (350 units / ~3.7mm) snaps to exact pixel!
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 11300, 11300000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	// Tap 1 at (14400, 400)
	p[63] = 1; setFinger(p, 0, true, true, 1, 14400, 400);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	eng.processTouch(tf, 12000, 12000000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 12040, 12040000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 2 && out[0].x == 14400 && out[0].y == 400, "double-tap #1 clicks at (14400, 400)");
	// Tap 2 lands 120ms later at (14650, 500) (350 units away) and lifts quickly after 4ms -> snapped to (14400, 400)!
	p[63] = 1; setFinger(p, 0, true, true, 1, 14650, 500);
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 12160, 12160000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 1 && out[0].x == 14400 && out[0].y == 400, "double-tap #2 cursor snapped to exact 1st-tap pixel");
	memset(p, 0, sizeof(p)); p[0] = 0x01;
	lnltouch::parseGoodixTouchReport(p, sizeof(p), &tf);
	n = eng.processTouch(tf, 12164, 12164000000ull, 0, false, true, true, true, out, 3, &mt2, &hasMt2);
	CHECK(n == 2 && out[0].buttons == 0x01 && out[0].x == 14400 && out[0].y == 400 && out[1].buttons == 0x00,
	      "brisk double-tap #2 fires crisp click at exact snapped pixel (0px delta)");

	printf("touch_parse_test: %d checks, %d failed\n", gChecks, gFails);
	return gFails ? 1 : 0;
}
