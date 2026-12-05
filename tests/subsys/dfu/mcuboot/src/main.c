/*
 * Copyright (c) 2017 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/storage/flash_map.h>
#include <bootutil/bootutil_public.h>
#include <zephyr/dfu/mcuboot.h>

#define SLOT0_PARTITION		slot0_partition
#define SLOT1_PARTITION		slot1_partition

#define SLOT0_PARTITION_ID	PARTITION_ID(SLOT0_PARTITION)
#define SLOT1_PARTITION_ID	PARTITION_ID(SLOT1_PARTITION)

/*
 * The trailer magic MCUboot's bootutil_public.c writes: the legacy value for
 * 8-byte alignment, otherwise the alignment as a native uint16_t followed by
 * the 14-byte magic.
 */
static void test_boot_magic(uint8_t magic[BOOT_MAGIC_SZ])
{
#if BOOT_MAX_ALIGN == 8
	static const uint8_t legacy[BOOT_MAGIC_SZ] = {
		0x77, 0xc2, 0x95, 0xf3, 0x60, 0xd2, 0xef, 0x7f,
		0x35, 0x52, 0x50, 0x0f, 0x2c, 0xb6, 0x79, 0x80
	};

	memcpy(magic, legacy, BOOT_MAGIC_SZ);
#else
	static const uint8_t aligned[BOOT_MAGIC_SZ - sizeof(uint16_t)] = {
		0x2d, 0xe1, 0x5d, 0x29, 0x41, 0x0b, 0x8d, 0x77,
		0x67, 0x9c, 0x11, 0x0f, 0x1f, 0x8a
	};
	const uint16_t align = BOOT_MAX_ALIGN;

	memcpy(magic, &align, sizeof(align));
	memcpy(magic + sizeof(align), aligned, sizeof(aligned));
#endif
}

static off_t test_image_ok_offset(const struct flash_area *fa)
{
	return fa->fa_size - BOOT_MAGIC_ALIGN_SIZE - BOOT_MAX_ALIGN;
}

static off_t test_copy_done_offset(const struct flash_area *fa)
{
	return test_image_ok_offset(fa) - BOOT_MAX_ALIGN;
}

ZTEST(mcuboot_interface, test_bank_erase)
{
	const struct flash_area *fa;
	uint32_t temp;
	uint32_t temp2 = 0x5a5a5a5a;
	off_t offs;
	int ret;

	ret = flash_area_open(SLOT1_PARTITION_ID, &fa);
	if (ret) {
		printf("Flash driver was not found!\n");
		return;
	}

	for (offs = 0; offs < fa->fa_size; offs += sizeof(temp)) {
		ret = flash_area_read(fa, offs, &temp, sizeof(temp));
		zassert_true(ret == 0, "Reading from flash");
		if (temp == 0xFFFFFFFF) {
			ret = flash_area_write(fa, offs, &temp2, sizeof(temp));
			zassert_true(ret == 0, "Writing to flash");
		}
	}

	zassert(boot_erase_img_bank(SLOT1_PARTITION_ID) == 0,
		"pass", "fail");

	for (offs = 0; offs < fa->fa_size; offs += sizeof(temp)) {
		ret = flash_area_read(fa, offs, &temp, sizeof(temp));
		zassert_true(ret == 0, "Reading from flash");
		zassert(temp == 0xFFFFFFFF, "pass", "fail");
	}
}

ZTEST(mcuboot_interface, test_request_upgrade)
{
	const struct flash_area *fa;
	uint8_t magic[BOOT_MAGIC_SZ];
	uint8_t readout[BOOT_MAGIC_SZ];
	uint8_t flag[BOOT_MAX_ALIGN];
	int ret;

	test_boot_magic(magic);

	ret = flash_area_open(SLOT1_PARTITION_ID, &fa);
	if (ret) {
		printf("Flash driver was not found!\n");
		return;
	}

	zassert(boot_request_upgrade(false) == 0, "pass", "fail");

	ret = flash_area_read(fa, fa->fa_size - BOOT_MAGIC_SZ, readout, sizeof(readout));
	zassert_true(ret == 0, "Read from flash");
	zassert(memcmp(magic, readout, sizeof(magic)) == 0, "pass", "fail");
	ret = flash_area_read(fa, test_image_ok_offset(fa), flag, sizeof(flag));
	zassert_true(ret == 0, "Read image-ok flag from flash");
	zassert_equal(flag[0], flash_area_erased_val(fa), "image-ok flag should be unset");

	zassert(boot_erase_img_bank(SLOT1_PARTITION_ID) == 0,
				    "pass", "fail");

	zassert(boot_request_upgrade(true) == 0, "pass", "fail");

	ret = flash_area_read(fa, fa->fa_size - BOOT_MAGIC_SZ, readout, sizeof(readout));
	zassert_true(ret == 0, "Read from flash");
	zassert(memcmp(magic, readout, sizeof(magic)) == 0, "pass", "fail");
	ret = flash_area_read(fa, test_image_ok_offset(fa), flag, sizeof(flag));
	zassert_true(ret == 0, "Read image-ok flag from flash");
	zassert_equal(flag[0], 1, "confirmation error");
}

ZTEST(mcuboot_interface, test_write_confirm)
{
	uint8_t img_magic[BOOT_MAGIC_SZ];
	uint8_t readout[BOOT_MAGIC_SZ];
	uint8_t flag[BOOT_MAX_ALIGN];
	const struct flash_area *fa;
	int ret;

	test_boot_magic(img_magic);
	flag[0] = 0x01;
	memset(&flag[1], 0xff, sizeof(flag) - 1);

	ret = flash_area_open(SLOT0_PARTITION_ID, &fa);
	if (ret) {
		printf("Flash driver was not found!\n");
		return;
	}

	/*
	 * Under normal circumstances, it is not allowed to erase the active
	 * slot. However, since the USE_DT_CODE_PARTITION Kconfig option is
	 * not set, the code will in fact use the boot_partition.
	 * As a result, it is possible to erase the slot0_partition, which
	 * leads to more repeatable test results.
	 */
	zassert(boot_erase_img_bank(SLOT0_PARTITION_ID) == 0,
		"pass", "fail");

	ret = flash_area_read(fa, fa->fa_size - sizeof(img_magic),
			      &readout, sizeof(img_magic));
	zassert_true(ret == 0, "Read from flash");

	if (memcmp(img_magic, readout, sizeof(img_magic)) != 0) {
		uint8_t magic_row[BOOT_MAGIC_ALIGN_SIZE];

		memset(magic_row, flash_area_erased_val(fa), sizeof(magic_row));
		memcpy(magic_row + sizeof(magic_row) - BOOT_MAGIC_SZ, img_magic,
		       sizeof(img_magic));
		ret = flash_area_write(fa, fa->fa_size - sizeof(magic_row),
				       magic_row, sizeof(magic_row));
		zassert_true(ret == 0, "Write to flash");
	}

	/* set copy-done flag */
	ret = flash_area_write(fa, test_copy_done_offset(fa), &flag, sizeof(flag));
	zassert_true(ret == 0, "Write to flash");

	/*
	 * Set the confirmed flag on the active slot.
	 * This will mark the slot0_partition as confirmed, even though
	 * the code uses the boot_partition, because whenever MCUboot is used,
	 * the USE_DT_CODE_PARTITION Kconfig option is set.
	 */
	ret = boot_write_img_confirmed();
	zassert(ret == 0, "pass", "fail (%d)", ret);

	ret = flash_area_read(fa, test_image_ok_offset(fa), readout, 1);
	zassert_true(ret == 0, "Read from flash");

	zassert_equal(1, readout[0], "confirmation error");
}

ZTEST(mcuboot_interface, test_trailer_status_offset_uses_aligned_magic)
{
	const size_t area_size = 0x200000;
	const ssize_t expected = area_size - BOOT_MAGIC_ALIGN_SIZE - BOOT_MAX_ALIGN * 2;

	zassert_equal(boot_get_trailer_status_offset(area_size), expected);
}

ZTEST_SUITE(mcuboot_interface, NULL, NULL, NULL, NULL, NULL);
