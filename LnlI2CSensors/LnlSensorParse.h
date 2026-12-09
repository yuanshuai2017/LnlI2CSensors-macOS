// SPDX-License-Identifier: MIT
// LnlSensorParse.h — Pure C++ helpers for ACPI _CRS I2cSerialBusV2 parsing,
// ROTM orientation matrix parsing, Bosch accelerometer decoding, and CM3218 ALS scaling.
// Kept free of kernel headers so it can be unit-tested on the host.

#pragma once
#include <stddef.h>
#include <stdint.h>

namespace lnlsensors {

struct I2cBusDesc {
	uint16_t addr;       // 7-bit (or 10-bit) I2C target address
	uint32_t speedHz;    // ConnectionSpeed from I2cSerialBusV2
	bool addr10Bit;      // AddressingMode bit 0
};

// Parse all ACPI GenericSerialBus (0x8E) I2C (busType == 0x01) descriptors from a _CRS buffer.
// Returns number of I2C descriptors written to `out` (up to `maxOut`).
static inline unsigned parseAcpiI2cCrs(const uint8_t *buf, size_t len, I2cBusDesc *out, unsigned maxOut)
{
	unsigned count = 0;
	size_t i = 0;
	while (i < len) {
		const uint8_t tag = buf[i];
		if ((tag & 0x80u) == 0) {
			// Small resource item: bits [2:0] = length, 0x79 = EndTag
			const size_t slen = (size_t)(tag & 0x07u);
			if (tag == 0x79u) break;
			if (i + 1u + slen > len) break;
			i += 1u + slen;
			continue;
		}
		// Large resource item: [0]=tag, [1..2]=LE16 length
		if (i + 3u > len) break;
		const size_t rlen = (size_t)buf[i + 1] | ((size_t)buf[i + 2] << 8);
		if (i + 3u + rlen > len) break;
		// 0x8E = Generic Serial Bus Connection Descriptor (ACPI 5.0+ Table 6-192)
		// Layout relative to buf[i]:
		//   +0: 0x8E, +1..2: len, +3: RevId, +4: ResSrcIdx, +5: SerialBusType (1=I2C),
		//   +6: GeneralFlags, +7..8: TypeSpecificFlags (bit 0 = 10-bit addr),
		//   +9: TypeSpecificRevId, +10..11: TypeDataLength (>= 6 for I2C),
		//   +12..15: ConnectionSpeed (LE32), +16..17: SlaveAddress (LE16)
		if (tag == 0x8Eu && rlen >= 15u && buf[i + 5] == 0x01u) {
			const uint16_t typeFlags = (uint16_t)((uint32_t)buf[i + 7] | ((uint32_t)buf[i + 8] << 8));
			const uint16_t typeLen   = (uint16_t)((uint32_t)buf[i + 10] | ((uint32_t)buf[i + 11] << 8));
			if (typeLen >= 6u && 18u <= 3u + rlen) {
				const uint32_t speed = (uint32_t)buf[i + 12] |
				                       ((uint32_t)buf[i + 13] << 8) |
				                       ((uint32_t)buf[i + 14] << 16) |
				                       ((uint32_t)buf[i + 15] << 24);
				const uint16_t addr = (uint16_t)((uint32_t)buf[i + 16] | ((uint32_t)buf[i + 17] << 8));
				if (count < maxOut) {
					out[count].addr = addr;
					out[count].speedHz = speed;
					out[count].addr10Bit = (typeFlags & 1u) != 0;
				}
				count++;
			}
		}
		i += 3u + rlen;
	}
	return count < maxOut ? count : maxOut;
}

// Parse one row of an ACPI ROTM 3x3 integer matrix string like "0 -1 0" into 3 ints.
static inline bool parseRotmRow(const char *s, int row[3])
{
	if (!s) return false;
	const char *p = s;
	for (int k = 0; k < 3; k++) {
		while (*p == ' ' || *p == '\t') p++;
		int sign = 1;
		if (*p == '-') { sign = -1; p++; }
		else if (*p == '+') { p++; }
		if (*p < '0' || *p > '9') return false;
		int v = 0;
		while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; }
		v *= sign;
		if (v < -1 || v > 1) return false;
		row[k] = v;
	}
	return true;
}

static inline void applyRotm(const int m[3][3], int32_t ix, int32_t iy, int32_t iz,
                             int32_t *ox, int32_t *oy, int32_t *oz)
{
	*ox = m[0][0] * ix + m[0][1] * iy + m[0][2] * iz;
	*oy = m[1][0] * ix + m[1][1] * iy + m[1][2] * iz;
	*oz = m[2][0] * ix + m[2][1] * iy + m[2][2] * iz;
}

enum BoschFamily : uint8_t {
	kBoschUnknown = 0,
	kBoschBmc150_12bit,   // CHIP_ID 0xFA (BMA253/BMA255/BMC150/BMI055): 12-bit left-aligned, 1024 LSB/g @ +-2g
	kBoschBma250e_10bit,  // CHIP_ID 0xF9 (BMA250E): 10-bit left-aligned, 256 LSB/g @ +-2g
	kBoschBma222e_8bit,   // CHIP_ID 0xF8 (BMA222E): 8-bit in MSB, 64 LSB/g @ +-2g
	kBoschBma280_14bit,   // CHIP_ID 0xFB (BMA280): 14-bit left-aligned, 4096 LSB/g @ +-2g
	kBoschBmi160_16bit,   // CHIP_ID 0xD1/0xD3/0xD8 (BMI160/BMI120): 16-bit LE, 16384 LSB/g @ +-2g
	kBoschBma400_12bit,   // CHIP_ID 0x90 (BMA400): 12-bit right-aligned LE, 1024 LSB/g @ +-2g
	kBoschBma4xx_16bit,   // CHIP_ID 0x11/0x13/0x16 (BMA421/BMA423/BMA456): 16-bit LE, 16384 LSB/g @ +-2g
	kBoschBmi260_16bit,   // CHIP_ID 0x24/0x27 (BMI270/BMI260): 16-bit LE @ 0x0C, 16384 LSB/g @ +-2g
	kBoschBmi323_16bit,   // CHIP_ID 0x43/0x41 after 2 dummy bytes (BMI323/BMI320): 16-bit LE @ 0x03, 16384 LSB/g @ +-2g
};

static inline BoschFamily identifyBoschChip(uint8_t chipId)
{
	switch (chipId) {
	case 0xFA: return kBoschBmc150_12bit;
	case 0xF9: return kBoschBma250e_10bit;
	case 0xF8: return kBoschBma222e_8bit;
	case 0xFB: return kBoschBma280_14bit;
	case 0xD1: case 0xD3: case 0xD8: return kBoschBmi160_16bit;
	case 0x90: return kBoschBma400_12bit;
	case 0x11: case 0x13: case 0x16: return kBoschBma4xx_16bit;
	case 0x24: case 0x27: return kBoschBmi260_16bit;
	default:   return kBoschUnknown;
	}
}

// Identify Bosch chip from a 4-byte read starting at reg 0x00.
// BMI323/BMI320 prepend 2 dummy bytes (0x00, 0x00) before the 16-bit LE CHIP_ID (0x43/0x41 in byte 2).
static inline BoschFamily identifyBoschChip4(const uint8_t id4[4], uint8_t *outId)
{
	if (id4[0] == 0x00 && id4[1] == 0x00 && (id4[2] == 0x43 || id4[2] == 0x41)) {
		if (outId) *outId = id4[2];
		return kBoschBmi323_16bit;
	}
	if (outId) *outId = id4[0];
	return identifyBoschChip(id4[0]);
}

static inline const char *boschFamilyName(BoschFamily fam)
{
	switch (fam) {
	case kBoschBmc150_12bit:  return "BMC150/BMA253(12b)";
	case kBoschBma250e_10bit: return "BMA250E(10b)";
	case kBoschBma222e_8bit:  return "BMA222E(8b)";
	case kBoschBma280_14bit:  return "BMA280(14b)";
	case kBoschBmi160_16bit:  return "BMI160(16b)";
	case kBoschBma400_12bit:  return "BMA400(12b)";
	case kBoschBma4xx_16bit:  return "BMA4xx(16b)";
	case kBoschBmi260_16bit:  return "BMI260/270(16b)";
	case kBoschBmi323_16bit:  return "BMI323(16b)";
	default:                  return "unknown";
	}
}

// Convert 6 raw bytes (X_L, X_H, Y_L, Y_H, Z_L, Z_H) at +-2g range into milli-g (1000 mg = 1g).
static inline void decodeBoschAccelMg(BoschFamily fam, const uint8_t raw[6],
                                      int32_t *xMg, int32_t *yMg, int32_t *zMg)
{
	int32_t vals[3] = {0, 0, 0};
	for (int axis = 0; axis < 3; axis++) {
		const uint16_t u = (uint16_t)((uint32_t)raw[axis * 2] | ((uint32_t)raw[axis * 2 + 1] << 8));
		const int16_t s = (int16_t)u;
		switch (fam) {
		case kBoschBmc150_12bit: {
			const int32_t c = (int32_t)(s >> 4);   // +-2048 -> 1024 LSB/g
			vals[axis] = (c * 1000) / 1024;
			break;
		}
		case kBoschBma250e_10bit: {
			const int32_t c = (int32_t)(s >> 6);   // 256 LSB/g
			vals[axis] = (c * 1000) / 256;
			break;
		}
		case kBoschBma222e_8bit: {
			const int32_t c = (int32_t)(int8_t)raw[axis * 2 + 1];   // 64 LSB/g
			vals[axis] = (c * 1000) / 64;
			break;
		}
		case kBoschBma280_14bit: {
			const int32_t c = (int32_t)(s >> 2);   // 4096 LSB/g
			vals[axis] = (c * 1000) / 4096;
			break;
		}
		case kBoschBma400_12bit: {
			// BMA400: 12-bit right-aligned unsigned-extended, sign bit at bit 11
			int32_t c = (int32_t)(u & 0x0FFFu);
			if (c > 2047) c -= 4096;
			vals[axis] = (c * 1000) / 1024;
			break;
		}
		case kBoschBmi160_16bit:
		case kBoschBma4xx_16bit:
		case kBoschBmi260_16bit:
		case kBoschBmi323_16bit: {
			vals[axis] = ((int32_t)s * 1000) / 16384;
			break;
		}
		default:
			vals[axis] = 0;
			break;
		}
	}
	*xMg = vals[0];
	*yMg = vals[1];
	*zMg = vals[2];
}

// Vishay CM3218 / CM32181 ALS raw-to-millilux conversion (from Linux drivers/iio/light/cm32181.c).
// CM32181 base scale at ALS_SM = 1x (00), ALS_IT = 100ms (00) is 0.0572 lux/count (= 57.2 mlux/count).
// ALS_SM bits [12:11]: 00 = 1x (1000), 01 = 2x (2000), 10 = 1/8x (125), 11 = 1/4x (250).
// ALS_IT bits [9:6]:
//   0xC (1100)=25ms, 0x8 (1000)=50ms, 0x0 (0000)=100ms, 0x1 (0001)=200ms, 0x2 (0010)=400ms, 0x3 (0011)=800ms.
static inline uint64_t decodeCm3218MilliLux(uint16_t raw, uint16_t alsConf)
{
	// Base: 57200 micro-lux/count at SM=1x, IT=100ms
	uint64_t num = (uint64_t)raw * 57200ull;   // micro-lux numerator
	uint64_t den = 1000ull;                    // divide by 1000 to get milli-lux

	const uint32_t sm = (alsConf >> 11) & 0x3u;
	switch (sm) {
	case 0: break;                     // 1x
	case 1: den *= 2ull; break;        // 2x sensitivity -> half lux per count
	case 2: num *= 8ull; break;        // 1/8x sensitivity -> 8x lux per count
	case 3: num *= 4ull; break;        // 1/4x sensitivity -> 4x lux per count
	}

	const uint32_t it = (alsConf >> 6) & 0xFu;
	switch (it) {
	case 0xC: num *= 4ull; break;      // 25 ms
	case 0x8: num *= 2ull; break;      // 50 ms
	case 0x0: break;                   // 100 ms
	case 0x1: den *= 2ull; break;      // 200 ms
	case 0x2: den *= 4ull; break;      // 400 ms
	case 0x3: den *= 8ull; break;      // 800 ms
	default:  break;
	}
	return num / den;
}

}   // namespace lnlsensors
