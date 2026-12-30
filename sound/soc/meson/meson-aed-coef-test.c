// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
//
// KUnit test for meson-aed-coef.c: every word within one Q23 step of the
// double-precision cookbook value, and out-of-limit input refused.

#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/kernel.h>

#include "meson-aed-coef.h"

struct aed_coef_vector {
	u32 rate;
	struct audiopp_biquad bq;
	s32 want[5];
};

static const struct aed_coef_vector aed_coef_vectors[] = {
#include "meson-aed-coef-test-vectors.h"
};

static void aed_coef_test_vectors(struct kunit *test)
{
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(aed_coef_vectors); i++) {
		const struct aed_coef_vector *v = &aed_coef_vectors[i];
		s32 got[5];

		KUNIT_ASSERT_EQ_MSG(test, 0,
				    meson_aed_biquad_coefs(v->rate, &v->bq, got),
				    "vector %u", i);
		for (j = 0; j < 5; j++)
			KUNIT_EXPECT_LE_MSG(test, abs(got[j] - v->want[j]), 1,
					    "vector %u word %u: got %d want %d",
					    i, j, got[j], v->want[j]);
	}
}

static void aed_coef_test_einval(struct kunit *test)
{
	static const struct audiopp_biquad ok = {
		AUDIOPP_BQ_PEAK, 1000000, 1000, 0
	};
	struct audiopp_biquad bq;
	s32 got[5];

	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(7999, &ok, got));
	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(192001, &ok, got));

	bq = ok;
	bq.f0_mhz = 24000000;		/* Nyquist at 48 kHz */
	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(48000, &bq, got));
	bq = ok;
	bq.q_milli = AUDIOPP_Q_MIN - 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(48000, &bq, got));
	bq = ok;
	bq.gain_mdb = AUDIOPP_GAIN_MAX + 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(48000, &bq, got));
	bq = ok;
	bq.kind = AUDIOPP_BQ_NOTCH + 1;
	KUNIT_EXPECT_EQ(test, -EINVAL, meson_aed_biquad_coefs(48000, &bq, got));
}

static void aed_coef_test_identity(struct kunit *test)
{
	/* a 0 dB peak is the identity filter: b0 = 1, b1 = a1, b2 = a2 */
	static const struct audiopp_biquad bq = {
		AUDIOPP_BQ_PEAK, 1000000, 1000, 0
	};
	s32 got[5];

	KUNIT_ASSERT_EQ(test, 0, meson_aed_biquad_coefs(48000, &bq, got));
	KUNIT_EXPECT_EQ(test, got[0], 1 << MESON_AED_COEF_FRAC);
	KUNIT_EXPECT_EQ(test, got[1], got[3]);
	KUNIT_EXPECT_EQ(test, got[2], got[4]);
}

/* "AECH" v1, 2 stages, 48 kHz, 2 channels: a 1 kHz peak on both, -6 dB on 1 */
static const u8 aed_chain_ok[] = {
	0x41, 0x45, 0x43, 0x48, 0x01, 0x00, 0x02, 0x00,
	0x80, 0xbb, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x03, 0x00, 0x10, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00, 0x40, 0x42, 0x0f, 0x00,
	0xc3, 0x02, 0x00, 0x00, 0x70, 0x17, 0x00, 0x00,
	0x05, 0x00, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00,
	0x90, 0xe8, 0xff, 0xff,
};

static void aed_coef_test_chain(struct kunit *test)
{
	struct audiopp_biquad bq = { AUDIOPP_BQ_PEAK, 1000000, 707, 6000 };
	struct meson_aed_chain *out;
	s32 want[5];
	size_t n;

	out = kunit_kzalloc(test, sizeof(*out), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, out);
	KUNIT_ASSERT_EQ(test, 0, meson_aed_biquad_coefs(48000, &bq, want));

	KUNIT_ASSERT_EQ(test, 0, meson_aed_chain_parse(aed_chain_ok,
				sizeof(aed_chain_ok), out));
	KUNIT_EXPECT_EQ(test, out->n_biquads[0], 1);
	KUNIT_EXPECT_EQ(test, out->n_biquads[1], 2);
	KUNIT_EXPECT_MEMEQ(test, out->coef[0][0], want, sizeof(want));
	KUNIT_EXPECT_MEMEQ(test, out->coef[1][0], want, sizeof(want));
	/* 10^(-6/20) in Q23 */
	KUNIT_EXPECT_LE(test, abs(out->coef[1][1][0] - 4204263), 1);
	KUNIT_EXPECT_EQ(test, out->coef[0][1][0], 1 << MESON_AED_COEF_FRAC);

	for (n = 0; n < sizeof(aed_chain_ok); n++)
		KUNIT_EXPECT_EQ_MSG(test, -EINVAL,
				    meson_aed_chain_parse(aed_chain_ok, n, out),
				    "prefix of %zu bytes", n);
}

static struct kunit_case aed_coef_cases[] = {
	KUNIT_CASE(aed_coef_test_vectors),
	KUNIT_CASE(aed_coef_test_einval),
	KUNIT_CASE(aed_coef_test_identity),
	KUNIT_CASE(aed_coef_test_chain),
	{}
};

static struct kunit_suite aed_coef_suite = {
	.name = "meson-aed-coef",
	.test_cases = aed_coef_cases,
};
kunit_test_suite(aed_coef_suite);

MODULE_DESCRIPTION("KUnit test for the Amlogic AED coefficient library");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
