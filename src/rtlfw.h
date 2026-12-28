/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Firmware for Realtek's RTL8761B/BU Bluetooth controllers. The ROM of these
 * answers HCI commands but finds no devices until its firmware patch is
 * loaded, which has to be done again whenever the dongle lost its power.
 *
 * Written from the protocol notes in the README of
 * https://github.com/sl0wz3r/blueboot and from the layout of the firmware
 * files themselves. No system calls here: test/rtlfwtest.c runs it on a host.
 *
 * The file ("Realtech" container), all numbers little-endian:
 *    0  "Realtech"
 *    8  u32 version; the loaded patch reports it as HCI revision (high half)
 *       and LMP subversion (low half)
 *   12  u16 n, the number of patches
 *   14  u16 chip[n], u16 length[n], u32 offset[n]
 *  end  records, read backwards from the signature 51 04 FD 77: type,
 *       length, data; type 0 has the project (14: RTL8761B), FF ends them
 * The patch for a chip is the one for its ROM version + 1. Its last four
 * bytes are replaced by the version.
 */
#ifndef RTLFW_H
#define RTLFW_H

#include <stdint.h>

#define RTL_MANUFACTURER	93
#define RTL_ROM_8761B		0x8761	/* LMP subversion without a patch */
#define RTL_PROJECT_8761B	14
#define RTL_OP_ROM_VERSION	0xFC6D	/* -> status, version */
#define RTL_OP_DOWNLOAD		0xFC20	/* index, up to 252 bytes -> status, index */
#define RTL_FRAGMENT		252
#define RTL_LAST		0x80	/* in the index of the last fragment */

enum rtl_result {
	RTL_OK,
	RTL_BAD_FILE,		/* not a "Realtech" file, or damaged */
	RTL_NEW_FORMAT,		/* an "RTBTCore" file */
	RTL_OTHER_CHIP,		/* for another Realtek chip */
	RTL_NO_PATCH,		/* none for this ROM version */
	RTL_COMMAND		/* the controller refused or did not answer */
};

struct rtl_patch {
	const uint8_t *data;	/* length - 4 bytes to send, then the version */
	uint32_t length;
	uint8_t version[4];
};

/* Sends a command (opcode and length included) and gets the parameters of
   its Command Complete event after the opcode. 0: at least want bytes came. */
typedef int (*rtl_command)(void *context, const uint8_t *cmd, uint32_t len,
    uint8_t *reply, uint32_t want);

static uint32_t rtl_le16(const uint8_t *p) { return p[0] | ((uint32_t)p[1] << 8); }
static uint32_t rtl_le32(const uint8_t *p) { return rtl_le16(p) | (rtl_le16(p + 2) << 16); }

static int rtl_same(const uint8_t *p, const char *s, uint32_t n)
{
	uint32_t i;

	for (i = 0; i < n; i++)
		if (p[i] != (uint8_t)s[i])
			return 0;
	return 1;
}

/* The project the file is for, -1 if it doesn't say. */
static int rtl_project(const uint8_t *file, uint32_t size, uint32_t start)
{
	uint32_t end = size - 4;

	while (end >= start + 2) {
		uint32_t type = file[end - 1], len = file[end - 2];

		if (type == 0xFF || len > end - start - 2)
			break;
		if (type == 0 && len == 1)
			return file[end - 3];
		end -= 2 + len;
	}
	return -1;
}

static enum rtl_result rtl_find_patch(const uint8_t *file, uint32_t size,
    uint32_t rom_version, struct rtl_patch *patch)
{
	uint32_t n, i, table;

	if (size >= 8 && rtl_same(file, "RTBTCore", 8))
		return RTL_NEW_FORMAT;
	if (size < 14 + 4 || !rtl_same(file, "Realtech", 8) ||
	    !rtl_same(file + size - 4, "\x51\x04\xFD\x77", 4))
		return RTL_BAD_FILE;
	n = rtl_le16(file + 12);
	table = 14 + 8 * n;
	if (n == 0 || table > size - 4)
		return RTL_BAD_FILE;
	if (rtl_project(file, size, table) != RTL_PROJECT_8761B)
		return RTL_OTHER_CHIP;
	for (i = 0; i < n; i++) {
		uint32_t length, offset;

		if (rtl_le16(file + 14 + 2 * i) != rom_version + 1)
			continue;
		length = rtl_le16(file + 14 + 2 * n + 2 * i);
		offset = rtl_le32(file + 14 + 4 * n + 4 * i);
		if (length <= 4 || offset < table || offset > size - 4 || length > size - 4 - offset)
			return RTL_BAD_FILE;
		patch->data = file + offset;
		patch->length = length;
		for (i = 0; i < 4; i++)
			patch->version[i] = file[8 + i];
		return RTL_OK;
	}
	return RTL_NO_PATCH;
}

static int rtl_rom_version(rtl_command command, void *context, uint32_t *version)
{
	static const uint8_t cmd[3] = { RTL_OP_ROM_VERSION & 0xFF, RTL_OP_ROM_VERSION >> 8, 0 };
	uint8_t reply[2];

	if (command(context, cmd, sizeof(cmd), reply, 2) || reply[0])
		return RTL_COMMAND;
	*version = reply[1];
	return RTL_OK;
}

/* Fragments are numbered 0..7F, then 1..7F again. The last one is always
   shorter than the others: empty if the patch ends with the one before.
   *sent counts the bytes the controller took. */
static enum rtl_result rtl_download(rtl_command command, void *context,
    const struct rtl_patch *patch, uint32_t *sent)
{
	uint8_t cmd[3 + 1 + RTL_FRAGMENT], reply[2];
	uint32_t index = 0, pos = 0;
	int last;

	*sent = 0;
	do {
		uint32_t n = patch->length - pos, i;

		last = n < RTL_FRAGMENT;
		if (!last)
			n = RTL_FRAGMENT;
		cmd[0] = RTL_OP_DOWNLOAD & 0xFF;
		cmd[1] = RTL_OP_DOWNLOAD >> 8;
		cmd[2] = 1 + n;
		cmd[3] = index | (last ? RTL_LAST : 0);
		for (i = 0; i < n; i++, pos++)
			cmd[4 + i] = pos < patch->length - 4 ? patch->data[pos] :
			    patch->version[pos - (patch->length - 4)];
		if (command(context, cmd, 4 + n, reply, 2) || reply[0] || (reply[1] & 0x7F) != index)
			return RTL_COMMAND;
		*sent = pos;
		index = index == 0x7F ? 1 : index + 1;
	} while (!last);
	return RTL_OK;
}

#endif
