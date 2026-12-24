// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for drm_display_info_freesync_range(): the AMD FreeSync range a
 * sink declares. The HDMI Forum VRR capability is set in some cases only to
 * show that it never changes the answer.
 */

#include <kunit/test.h>

#include <drm/drm_connector.h>
#include <drm/drm_edid.h>

struct freesync_range_case {
	const char *name;
	u16 hf_min, hf_max;
	bool amd_supported;
	u8 amd_version;
	u16 amd_min, amd_max;
	bool expect;
	u16 expect_min, expect_max;
};

static const struct freesync_range_case freesync_range_cases[] = {
	{ .name = "no VRR block",
	  .expect = false },
	{ .name = "FreeSync v1",
	  .amd_supported = true, .amd_version = 1, .amd_min = 40, .amd_max = 75,
	  .expect = true, .expect_min = 40, .expect_max = 75 },
	{ .name = "FreeSync v2",
	  .amd_supported = true, .amd_version = 2, .amd_min = 48, .amd_max = 120,
	  .expect = true, .expect_min = 48, .expect_max = 120 },
	{ .name = "FreeSync v3",
	  .amd_supported = true, .amd_version = 3, .amd_min = 48, .amd_max = 144,
	  .expect = true, .expect_min = 48, .expect_max = 144 },
	{ .name = "HDMI 2.1 VRR only is not FreeSync",
	  .hf_min = 48, .hf_max = 120,
	  .expect = false },
	{ .name = "HDMI 2.1 VRR max 0 only is not FreeSync",
	  .hf_min = 40, .hf_max = 0,
	  .expect = false },
	{ .name = "both: the FreeSync range, HDMI 2.1 narrower",
	  .hf_min = 60, .hf_max = 100,
	  .amd_supported = true, .amd_version = 2, .amd_min = 48, .amd_max = 144,
	  .expect = true, .expect_min = 48, .expect_max = 144 },
	{ .name = "both disjoint: the FreeSync range",
	  .hf_min = 24, .hf_max = 40,
	  .amd_supported = true, .amd_version = 2, .amd_min = 90, .amd_max = 144,
	  .expect = true, .expect_min = 90, .expect_max = 144 },
	{ .name = "FreeSync version 4 is not trusted",
	  .amd_supported = true, .amd_version = 4, .amd_min = 40, .amd_max = 144,
	  .expect = false },
	{ .name = "FreeSync version 0 is not trusted",
	  .amd_supported = true, .amd_version = 0, .amd_min = 40, .amd_max = 144,
	  .expect = false },
	{ .name = "AMD block without FreeSync",
	  .amd_supported = false, .amd_version = 2, .amd_min = 40, .amd_max = 144,
	  .expect = false },
	{ .name = "FreeSync zero min",
	  .amd_supported = true, .amd_version = 2, .amd_min = 0, .amd_max = 144,
	  .expect = false },
	{ .name = "FreeSync equal min and max",
	  .amd_supported = true, .amd_version = 2, .amd_min = 60, .amd_max = 60,
	  .expect = false },
	{ .name = "FreeSync inverted range",
	  .amd_supported = true, .amd_version = 2, .amd_min = 144, .amd_max = 40,
	  .expect = false },
};

static void freesync_range_case_desc(const struct freesync_range_case *c,
				     char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(drm_freesync_range, freesync_range_cases,
		  freesync_range_case_desc);

static void drm_test_display_info_freesync_range(struct kunit *test)
{
	const struct freesync_range_case *c = test->param_value;
	struct drm_display_info info = {};
	/* A sentinel: a false return must leave the range untouched. */
	struct drm_monitor_range_info range = { .min_vfreq = 7, .max_vfreq = 7 };
	bool ret;

	info.hdmi.vrr_cap.vrr_min = c->hf_min;
	info.hdmi.vrr_cap.vrr_max = c->hf_max;
	info.hdmi.vrr_cap.supported = c->hf_min > 0 && c->hf_min <= 48 &&
				      (c->hf_max == 0 || c->hf_max >= 100);
	info.amd_vsdb.freesync_supported = c->amd_supported;
	info.amd_vsdb.version = c->amd_version;
	info.amd_vsdb.min_frame_rate = c->amd_min;
	info.amd_vsdb.max_frame_rate = c->amd_max;

	ret = drm_display_info_freesync_range(&info, &range);

	KUNIT_EXPECT_EQ(test, ret, c->expect);
	if (c->expect) {
		KUNIT_EXPECT_EQ(test, range.min_vfreq, c->expect_min);
		KUNIT_EXPECT_EQ(test, range.max_vfreq, c->expect_max);
	} else {
		KUNIT_EXPECT_EQ(test, range.min_vfreq, 7);
		KUNIT_EXPECT_EQ(test, range.max_vfreq, 7);
	}
}

static struct kunit_case drm_freesync_range_tests[] = {
	KUNIT_CASE_PARAM(drm_test_display_info_freesync_range,
			 drm_freesync_range_gen_params),
	{ }
};

static struct kunit_suite drm_freesync_range_test_suite = {
	.name = "drm_freesync_range",
	.test_cases = drm_freesync_range_tests,
};

kunit_test_suite(drm_freesync_range_test_suite);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("KUnit tests for drm_display_info_freesync_range()");
