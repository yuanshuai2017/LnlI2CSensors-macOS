// Host unit tests for LnlSensorParse.h
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "LnlSensorParse.h"

using namespace lnlsensors;

int main() {
	int checks = 0;

	// 1. ACPI _CRS I2cSerialBusV2 parser (multi-descriptor + EndTag)
	const uint8_t crs[] = {
		// Small IRQ item (tag 0x22, len 2) to verify skipping small items
		0x22, 0x00, 0x01,
		// Large GenericSerialBus (0x8E): len=0x1E (30 bytes), I2C @ 400000 Hz, addr 0x18
		0x8E, 0x1E, 0x00,
		0x01, 0x00, 0x01, 0x02, 0x00, 0x00, 0x01, 0x06, 0x00,
		0x80, 0x1A, 0x06, 0x00, // 400000 Hz LE32
		0x18, 0x00,             // addr 0x18 LE16
		'\\', '_', 'S', 'B', '.', 'P', 'C', '0', '0', '.', 'I', '2', 'C', '2', 0x00,
		// Second I2cSerialBusV2: len=0x1E, I2C @ 100000 Hz, addr 0x0C (ARA)
		0x8E, 0x1E, 0x00,
		0x01, 0x00, 0x01, 0x02, 0x00, 0x00, 0x01, 0x06, 0x00,
		0xA0, 0x86, 0x01, 0x00, // 100000 Hz LE32
		0x0C, 0x00,             // addr 0x0C LE16
		'\\', '_', 'S', 'B', '.', 'P', 'C', '0', '0', '.', 'I', '2', 'C', '2', 0x00,
		// EndTag
		0x79, 0x00
	};
	I2cBusDesc descs[4] = {};
	unsigned n = parseAcpiI2cCrs(crs, sizeof(crs), descs, 4);
	assert(n == 2); checks++;
	assert(descs[0].addr == 0x18 && descs[0].speedHz == 400000 && !descs[0].addr10Bit); checks++;
	assert(descs[1].addr == 0x0C && descs[1].speedHz == 100000 && !descs[1].addr10Bit); checks++;

	// 2. ROTM parsing & matrix apply
	int m[3][3] = {};
	assert(parseRotmRow("0 -1 0", m[0])); checks++;
	assert(parseRotmRow("1 0 0", m[1])); checks++;
	assert(parseRotmRow("0 0 -1", m[2])); checks++;
	assert(!parseRotmRow("2 0 0", m[0])); checks++;
	int32_t ox, oy, oz;
	applyRotm(m, 100, 200, -980, &ox, &oy, &oz);
	assert(ox == -200 && oy == 100 && oz == 980); checks++;

	// 3. Bosch CHIP_ID & accel decoding
	assert(identifyBoschChip(0xFA) == kBoschBmc150_12bit); checks++;
	assert(identifyBoschChip(0xD1) == kBoschBmi160_16bit); checks++;
	assert(identifyBoschChip(0x90) == kBoschBma400_12bit); checks++;
	assert(identifyBoschChip(0x13) == kBoschBma4xx_16bit); checks++;
	assert(identifyBoschChip(0xFF) == kBoschUnknown); checks++;

	// BMC150 12-bit: +1g = +1024 << 4 = 0x4000; -1g = -1024 << 4 = 0xC000
	const uint8_t bmcRaw[6] = { 0x00, 0x40, 0x00, 0x00, 0x00, 0xC0 };
	int32_t x, y, z;
	decodeBoschAccelMg(kBoschBmc150_12bit, bmcRaw, &x, &y, &z);
	assert(x == 1000 && y == 0 && z == -1000); checks++;

	// BMI160 16-bit: +1g = 16384 = 0x4000; -1g = -16384 = 0xC000
	decodeBoschAccelMg(kBoschBmi160_16bit, bmcRaw, &x, &y, &z);
	assert(x == 1000 && y == 0 && z == -1000); checks++;

	// BMA400 12-bit right-aligned: +1g = 0x0400, -1g = 0x0C00 (sign-extended -1024)
	const uint8_t bma400Raw[6] = { 0x00, 0x04, 0x00, 0x00, 0x00, 0x0C };
	decodeBoschAccelMg(kBoschBma400_12bit, bma400Raw, &x, &y, &z);
	assert(x == 1000 && y == 0 && z == -1000); checks++;

	// BMI323 4-byte CHIP_ID with 2 dummy bytes
	const uint8_t bmi323Id4[4] = { 0x00, 0x00, 0x43, 0x00 };
	uint8_t cid = 0;
	assert(identifyBoschChip4(bmi323Id4, &cid) == kBoschBmi323_16bit && cid == 0x43); checks++;
	decodeBoschAccelMg(kBoschBmi323_16bit, bmcRaw, &x, &y, &z);
	assert(x == 1000 && y == 0 && z == -1000); checks++;

	// 4. CM3218 millilux scaling
	// SM=1x (00), IT=100ms (00): 1000 counts -> 57200 mlux (57.2 lux)
	assert(decodeCm3218MilliLux(1000, 0x0000) == 57200); checks++;
	// SM=1x (00), IT=200ms (01 -> 0x0040): 1000 counts -> 28600 mlux (28.6 lux)
	assert(decodeCm3218MilliLux(1000, 0x0040) == 28600); checks++;
	// SM=1/8x (10 -> 0x1000), IT=200ms (0x0040): 1000 counts -> 228800 mlux (228.8 lux)
	assert(decodeCm3218MilliLux(1000, 0x1040) == 228800); checks++;

	printf("sensor_parse_test: %d checks, 0 failed\n", checks);
	return 0;
}
