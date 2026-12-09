// SPDX-License-Identifier: MIT
// LnlVoodooInputApi.h — Binary-verified VoodooInput 1.1.6 message & struct ABI.
// Verified directly against /Volumes/OC/EFI/OC/Kexts/VoodooInput.kext (me.kishorprins.VoodooInput 1.1.6)
// so LnlI2CTouch needs zero link-time OSBundleLibraries dependency on VoodooInput.

#ifndef LNL_VOODOO_INPUT_API_H
#define LNL_VOODOO_INPUT_API_H

#include <stddef.h>
#include <stdint.h>

namespace lnltouch {

// IOKit provider -> VoodooInput message codes (VoodooInput::message)
constexpr uint32_t kIOMessageVoodooInputMessage                 = 0x3039u;
constexpr uint32_t kIOMessageVoodooInputUpdateDimensionsMessage = 0x303Bu;

// Maximum simultaneous transducers in VoodooInputEvent
constexpr uint8_t kVoodooInputMaxTransducers = 10;

// Magic Trackpad 2 finger type enum (bits 26..28 of MT2 touch dword)
enum VoodooMt2FingerType : uint32_t {
	kMt2FingerUndef  = 0,
	kMt2FingerThumb  = 1,
	kMt2FingerIndex  = 2,
	kMt2FingerMiddle = 3,
	kMt2FingerRing   = 4,
	kMt2FingerLittle = 5,
};

enum VoodooTransducerType : uint32_t {
	kVoodooTransducerNone   = 0,
	kVoodooTransducerFinger = 1,
	kVoodooTransducerStylus = 2,
};

struct VoodooInputCoordinates {
	uint32_t x;
	uint32_t y;
	uint8_t pressure;
	uint8_t width;
	uint8_t pad[2];
};

struct VoodooInputTransducer {
	uint64_t timestamp;
	uint32_t fingerType;           // VoodooMt2FingerType
	uint32_t secondaryId;          // mod 15 -> MT2 touch ID
	uint32_t type;                 // VoodooTransducerType (0 skipped, 1=finger)
	bool isValid;
	bool isPhysicalButtonDown;
	bool isTransducerActive;
	bool supportsPressure;
	VoodooInputCoordinates currentCoordinates;
	VoodooInputCoordinates previousCoordinates;
	uint64_t reserved;             // keeps sizeof == 0x38 (56 bytes) matching VoodooInput 1.1.6
};

struct VoodooInputEvent {
	uint8_t contact_count;
	uint8_t pad[7];
	uint64_t timestamp;            // mach_absolute_time() AbsoluteTime
	VoodooInputTransducer transducers[kVoodooInputMaxTransducers];
};

// Compile-time ABI verification against VoodooInput 1.1.6 constructReportGated disassembly
static_assert(sizeof(VoodooInputCoordinates) == 12, "VoodooInputCoordinates size mismatch");
static_assert(sizeof(VoodooInputTransducer) == 0x38, "VoodooInputTransducer size mismatch");
static_assert(offsetof(VoodooInputTransducer, timestamp) == 0x00, "timestamp offset");
static_assert(offsetof(VoodooInputTransducer, fingerType) == 0x08, "fingerType offset");
static_assert(offsetof(VoodooInputTransducer, secondaryId) == 0x0C, "secondaryId offset");
static_assert(offsetof(VoodooInputTransducer, type) == 0x10, "type offset");
static_assert(offsetof(VoodooInputTransducer, isValid) == 0x14, "isValid offset");
static_assert(offsetof(VoodooInputTransducer, isPhysicalButtonDown) == 0x15, "isPhysicalButtonDown offset");
static_assert(offsetof(VoodooInputTransducer, isTransducerActive) == 0x16, "isTransducerActive offset");
static_assert(offsetof(VoodooInputTransducer, supportsPressure) == 0x17, "supportsPressure offset");
static_assert(offsetof(VoodooInputTransducer, currentCoordinates) == 0x18, "currentCoordinates offset");
static_assert(offsetof(VoodooInputTransducer, previousCoordinates) == 0x24, "previousCoordinates offset");
static_assert(offsetof(VoodooInputEvent, contact_count) == 0x00, "contact_count offset");
static_assert(offsetof(VoodooInputEvent, timestamp) == 0x08, "event timestamp offset");
static_assert(offsetof(VoodooInputEvent, transducers) == 0x10, "transducers offset");

static inline uint32_t defaultMt2FingerType(unsigned index) {
	static constexpr uint32_t kCycle[5] = {
		kMt2FingerIndex, kMt2FingerMiddle, kMt2FingerRing, kMt2FingerLittle, kMt2FingerThumb
	};
	return kCycle[index % 5u];
}

}   // namespace lnltouch

#endif   // LNL_VOODOO_INPUT_API_H
