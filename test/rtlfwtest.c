/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Host test of src/rtlfw.h: cc -Wall -fsanitize=address,undefined -o rtlfwtest test/rtlfwtest.c
   rtlfwtest [rtl8761bu_fw.bin] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/rtlfw.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* a controller that takes a patch */
struct sim { uint8_t mem[70000]; uint32_t n, frags, refuse_at, wrong_index_at; int next, done, rom; };

static int sim_command(void *c, const uint8_t *cmd, uint32_t len, uint8_t *reply, uint32_t want)
{
	struct sim *s = c;
	uint32_t op = cmd[0] | cmd[1] << 8;

	CHECK(len == 3u + cmd[2] && want == 2);
	reply[0] = 0;
	if (op == RTL_OP_ROM_VERSION) { CHECK(len == 3); reply[1] = s->rom; return 0; }
	CHECK(op == RTL_OP_DOWNLOAD && !s->done && len >= 4);
	CHECK((cmd[3] & 0x7F) == s->next);
	s->frags++;
	if (s->refuse_at == s->frags) { reply[0] = 0x0C; return 0; }
	s->done = cmd[3] >> 7;
	CHECK(s->done ? len < 256 : len == 256);
	memcpy(s->mem + s->n, cmd + 4, len - 4);
	s->n += len - 4;
	reply[1] = s->wrong_index_at == s->frags ? 0x55 : cmd[3];
	s->next = s->next == 0x7F ? 1 : s->next + 1;
	return 0;
}

static uint32_t make(uint8_t *f, uint32_t len1, uint32_t len2, int project)
{
	static const uint8_t head[] = { 'R','e','a','l','t','e','c','h', 0x22,0xD9,0xC6,0xDF, 2,0, 1,0, 2,0 };
	uint32_t o1 = 0x30, o2 = o1 + len1 + 5, end = o2 + len2 + 9, i;

	for (i = 0; i < end; i++) f[i] = i * 7 + (i >> 8);
	memcpy(f, head, sizeof(head));
	f[18] = len1; f[19] = len1 >> 8; f[20] = len2; f[21] = len2 >> 8;
	for (i = 0; i < 4; i++) { f[22 + i] = o1 >> 8 * i; f[26 + i] = o2 >> 8 * i; }
	f[end++] = 0xFF; f[end++] = project; f[end++] = 1; f[end++] = 0;
	memcpy(f + end, "\x51\x04\xFD\x77", 4);
	return end + 4;
}

static void load(const uint8_t *file, uint32_t size, int rom)
{
	static struct sim s;
	struct rtl_patch p;
	uint32_t sent, v = 99;

	memset(&s, 0, sizeof(s)); s.rom = rom;
	CHECK(rtl_rom_version(sim_command, &s, &v) == RTL_OK && v == (uint32_t)rom);
	CHECK(rtl_find_patch(file, size, v, &p) == RTL_OK);
	CHECK(rtl_download(sim_command, &s, &p, &sent) == RTL_OK);
	CHECK(s.done && s.n == p.length && sent == p.length && s.frags == p.length / RTL_FRAGMENT + 1);
	CHECK(!memcmp(s.mem, p.data, p.length - 4) && !memcmp(s.mem + p.length - 4, file + 8, 4));
	printf("ROM %d: %u bytes in %u fragments\n", rom, s.n, s.frags);
}

int main(int argc, char **argv)
{
	static const uint32_t lens[] = { 5, 251, 252, 253, 504, 127 * 252, 128 * 252, 129 * 252 + 3, 260 * 252 - 1 };
	static uint8_t f[200000];
	static struct sim s;
	struct rtl_patch p;
	uint32_t size, i, j, sent;

	for (i = 0; i < sizeof(lens) / sizeof(*lens); i++) {
		size = make(f, 300, lens[i], 14);
		load(f, size, 1);
		load(f, size, 0);
	}
	size = make(f, 300, 1000, 14);
	CHECK(rtl_find_patch(f, size, 2, &p) == RTL_NO_PATCH);
	CHECK(rtl_find_patch(f, size, 1, &p) == RTL_OK);
	memset(&s, 0, sizeof(s)); s.refuse_at = 2;
	CHECK(rtl_download(sim_command, &s, &p, &sent) == RTL_COMMAND && sent == 252 && s.frags == 2);
	memset(&s, 0, sizeof(s)); s.wrong_index_at = 3;
	CHECK(rtl_download(sim_command, &s, &p, &sent) == RTL_COMMAND && s.frags == 3);
	size = make(f, 300, 1000, 9);
	CHECK(rtl_find_patch(f, size, 1, &p) == RTL_OTHER_CHIP);
	memcpy(f, "RTBTCore", 8);
	CHECK(rtl_find_patch(f, size, 1, &p) == RTL_NEW_FORMAT);
	/* cut short and damaged files, in blocks of their exact size */
	for (i = 0; i < 1400; i++) {
		uint8_t *g;
		size = make(f, 300, 1000, 14);
		if (i > size) break;
		g = malloc(i ? i : 1); memcpy(g, f, i);
		CHECK(rtl_find_patch(g, i, 1, &p) == RTL_BAD_FILE || i == size);
		if (i >= 18) { memcpy(g + i - 4, "\x51\x04\xFD\x77", 4); if (rtl_find_patch(g, i, 1, &p) == RTL_OK) CHECK(p.data + p.length <= g + i); }
		free(g);
	}
	srand(1);
	for (i = 0; i < 300000; i++) {
		uint8_t *g = malloc(size);
		make(f, 300, 1000, 14); memcpy(g, f, size);
		for (j = 0; j < 3; j++) { int r = rand(); g[r & 1 ? 8 + r / 2 % 24 : size - 1 - r / 2 % 12] = rand(); }
		if (rtl_find_patch(g, size, 1, &p) == RTL_OK) CHECK(p.length > 4 && p.data >= g && p.data + p.length <= g + size);
		free(g);
	}
	for (i = 1; i < (uint32_t)argc; i++) {
		FILE *h = fopen(argv[i], "rb");
		CHECK(h != NULL);
		if (!h) continue;
		size = fread(f, 1, sizeof(f), h); fclose(h);
		printf("%s: ", argv[i]); load(f, size, 1);
		printf("%s: ", argv[i]); load(f, size, 0);
	}
	printf(fails ? "%d FAILED\n" : "all passed\n", fails);
	return fails != 0;
}
