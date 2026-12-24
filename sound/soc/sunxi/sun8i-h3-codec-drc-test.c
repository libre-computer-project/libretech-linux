// SPDX-License-Identifier: GPL-2.0-or-later
//
// KUnit test for sun8i_h3_drc_words(): each word within one LSB of its
// double-precision value (CT = -T / 20 log10(2), KC = 1 / ratio,
// OPC = -CT, c0 = 1 - 9^(-1 / (t fs)), all times 2^24), and input outside
// the format's limits refused.

#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/kernel.h>

#include "sun8i-h3-codec-drc.h"

struct h3_drc_vector {
	u32 rate;
	struct audiopp_drc drc;
	struct sun8i_h3_drc_words want;
};

static const struct h3_drc_vector h3_drc_vectors[] = {
	/* the datasheet's defaults: -40 dB 2:1, 5 ms attack, 200 ms release */
	{ 48000, { -40000, 2000, 5000, 200000 },
	  { 0x00012b4f, 0x06a4d3c2, 0x00800000, 0xf95b2c3e,
	    0x00025540, 0x00000eff } },
	{ 44100, { -20000, 4000, 1000, 10000000 },
	  { 0x000145b6, 0x035269e1, 0x00400000, 0xfcad961f,
	    0x000c713c, 0x00000054 } },
	{ 8000, { -90000, 100000, 100, 10000 },
	  { 0x0006ef79, 0x0ef2dc75, 0x00028f5c, 0xf10d238b,
	    0x00ef93dd, 0x0006ef79 } },
	{ 192000, { 0, 1500, 10000000, 100 },
	  { 0x00004af5, 0x00000000, 0x00aaaaab, 0x00000000,
	    0x00000013, 0x001baea2 } },
};

static void h3_drc_expect(struct kunit *test, unsigned int i, const char *name,
			  u32 got, u32 want)
{
	KUNIT_EXPECT_LE_MSG(test, abs((s32)(got - want)), 1,
			    "vector %u %s: got %08x want %08x",
			    i, name, got, want);
}

static void h3_drc_test_vectors(struct kunit *test)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(h3_drc_vectors); i++) {
		const struct h3_drc_vector *v = &h3_drc_vectors[i];
		struct sun8i_h3_drc_words got;

		KUNIT_ASSERT_EQ_MSG(test, 0,
				    sun8i_h3_drc_words(v->rate, &v->drc, &got),
				    "vector %u", i);
		h3_drc_expect(test, i, "rms", got.rms, v->want.rms);
		h3_drc_expect(test, i, "ct", got.ct, v->want.ct);
		h3_drc_expect(test, i, "kc", got.kc, v->want.kc);
		h3_drc_expect(test, i, "opc", got.opc, v->want.opc);
		h3_drc_expect(test, i, "attack", got.attack, v->want.attack);
		h3_drc_expect(test, i, "release", got.release, v->want.release);
		/* no make-up gain: the output at the threshold is the threshold */
		KUNIT_EXPECT_EQ(test, got.opc, (u32)-got.ct);
	}
}

static void h3_drc_test_einval(struct kunit *test)
{
	static const struct audiopp_drc ok = { -40000, 2000, 5000, 200000 };
	struct sun8i_h3_drc_words w;
	struct audiopp_drc d;

	KUNIT_EXPECT_EQ(test, 0, sun8i_h3_drc_words(48000, &ok, &w));
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(7999, &ok, &w));
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(192001, &ok, &w));
	d = ok;
	d.threshold_mdb = AUDIOPP_DRC_THD_MAX + 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(48000, &d, &w));
	d = ok;
	d.threshold_mdb = AUDIOPP_DRC_THD_MIN - 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(48000, &d, &w));
	d = ok;
	d.ratio_milli = AUDIOPP_DRC_RATIO_MIN - 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(48000, &d, &w));
	d = ok;
	d.attack_us = AUDIOPP_DRC_TIME_MIN - 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(48000, &d, &w));
	d = ok;
	d.release_us = AUDIOPP_DRC_TIME_MAX + 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, sun8i_h3_drc_words(48000, &d, &w));
}

static struct kunit_case h3_drc_cases[] = {
	KUNIT_CASE(h3_drc_test_vectors),
	KUNIT_CASE(h3_drc_test_einval),
	{}
};

static struct kunit_suite h3_drc_suite = {
	.name = "sun8i-h3-codec-drc",
	.test_cases = h3_drc_cases,
};
kunit_test_suite(h3_drc_suite);

MODULE_DESCRIPTION("KUnit test for the H3/H5 codec DRC words");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
