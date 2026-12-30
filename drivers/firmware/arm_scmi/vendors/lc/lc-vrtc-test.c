// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for lc-vrtc's probe retry (lc_vrtc_retry()). Included at the end
 * of lc-vrtc.c under CONFIG_LC_SCMI_VRTC_KUNIT_TEST, so the static helpers are
 * in scope. Each try is a function returning the next scripted result.
 */
#include <kunit/test.h>

struct lc_vrtc_script {
	const int *res;		/* the result of each try, in order */
	unsigned int n;		/* how many results there are */
	unsigned int calls;	/* how many tries ran */
};

static int lc_vrtc_script_try(void *data)
{
	struct lc_vrtc_script *s = data;
	int r = s->res[s->calls < s->n ? s->calls : s->n - 1];

	s->calls++;
	return r;
}

static void lc_vrtc_retry_run(struct kunit *test, const int *res, unsigned int n,
			      unsigned int tries, int want_ret, unsigned int want_calls)
{
	struct lc_vrtc_script s = { .res = res, .n = n };
	int ret;

	ret = lc_vrtc_retry(lc_vrtc_script_try, &s, NULL, tries, 0);
	KUNIT_EXPECT_EQ(test, ret, want_ret);
	KUNIT_EXPECT_EQ(test, s.calls, want_calls);
}

/* An answer at the first try: asked once. */
static void lc_vrtc_test_retry_first(struct kunit *test)
{
	static const int res[] = { 0 };

	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, 0, 1);
}

/* One lost reply, then the answer: asked twice, and the answer wins. */
static void lc_vrtc_test_retry_timeout_then_ok(struct kunit *test)
{
	static const int res[] = { -ETIMEDOUT, 0 };

	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, 0, 2);
}

/* Every transient kind is asked again. */
static void lc_vrtc_test_retry_each_transient(struct kunit *test)
{
	static const int kinds[] = { -ETIMEDOUT, -EBUSY, -EAGAIN };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(kinds); i++) {
		int res[] = { kinds[i], 0 };

		lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, 0, 2);
	}
}

/* An SC that never answers: asked exactly @tries times, its error returned. */
static void lc_vrtc_test_retry_gives_up(struct kunit *test)
{
	static const int res[] = { -ETIMEDOUT };

	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, -ETIMEDOUT, 5);
}

/* A refusal is an answer, the SC's own error status too: asked once, never again. */
static void lc_vrtc_test_retry_answers_not_retried(struct kunit *test)
{
	static const int kinds[] = { -ENODEV, -EOPNOTSUPP, -EINVAL, -EPROTO, -ENOMEM,
				     -EIO, -ECOMM };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(kinds); i++) {
		int res[] = { kinds[i], 0 };

		lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, kinds[i], 1);
	}
}

/* A transient error, then a refusal: the refusal stops the retry. */
static void lc_vrtc_test_retry_transient_then_refusal(struct kunit *test)
{
	static const int res[] = { -EBUSY, -ENODEV, 0 };

	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 5, -ENODEV, 2);
}

/* One try allowed: no retry at all. */
static void lc_vrtc_test_retry_one_try(struct kunit *test)
{
	static const int res[] = { -ETIMEDOUT, 0 };

	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), 1, -ETIMEDOUT, 1);
}

/* The probe's own bounds: a wedged SC is asked LC_VRTC_PROBE_TRIES times. */
static void lc_vrtc_test_retry_probe_bounds(struct kunit *test)
{
	static const int res[] = { -ETIMEDOUT };

	KUNIT_EXPECT_GE(test, LC_VRTC_PROBE_TRIES, 2);
	lc_vrtc_retry_run(test, res, ARRAY_SIZE(res), LC_VRTC_PROBE_TRIES, -ETIMEDOUT,
			  LC_VRTC_PROBE_TRIES);
}

static struct kunit_case lc_vrtc_test_cases[] = {
	KUNIT_CASE(lc_vrtc_test_retry_first),
	KUNIT_CASE(lc_vrtc_test_retry_timeout_then_ok),
	KUNIT_CASE(lc_vrtc_test_retry_each_transient),
	KUNIT_CASE(lc_vrtc_test_retry_gives_up),
	KUNIT_CASE(lc_vrtc_test_retry_answers_not_retried),
	KUNIT_CASE(lc_vrtc_test_retry_transient_then_refusal),
	KUNIT_CASE(lc_vrtc_test_retry_one_try),
	KUNIT_CASE(lc_vrtc_test_retry_probe_bounds),
	{}
};

static struct kunit_suite lc_vrtc_test_suite = {
	.name = "lc-vrtc",
	.test_cases = lc_vrtc_test_cases,
};
kunit_test_suite(lc_vrtc_test_suite);
