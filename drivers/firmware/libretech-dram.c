// SPDX-License-Identifier: GPL-2.0
/*
 * The DRAM training result the bootloader left in /chosen (Libre Computer
 * bootloader policy, "DRAM acceptance and tuning" rule 9): a board that
 * stepped down to a lower DRAM clock, or needed a retrain, says so here,
 * since nothing else in a running system shows it.
 *
 *   libretech,dram-clock-mhz	  the clock achieved, read back
 *   libretech,dram-clock-max-mhz  the board's first (highest) rung
 *   libretech,dram-attempts	  trainings run, 1 on a clean boot, less those
 *				  that only showed a smaller size the board is
 *				  sold with
 *   libretech,dram-fallback	  present when the board stepped down
 *   libretech,dram-failed	  channels/ranks that failed the training's
 *				  test and were handed on anyway, bit
 *				  (2 * channel + rank); absent on a clean boot
 *   libretech,dram-size-mb	  the size found, and
 *   libretech,dram-sold-min-mb	  the smallest size the board is sold with;
 *				  both present only when the first is less
 *
 * The warning keys on the events, not on the clock: a PLL lands near its
 * rung, not on it. It does not taint the kernel, as the bad-DRAM warning
 * (drivers/of/of_reserved_mem.c) does not. A failed channel or rank is a
 * board-level fault (policy "Bad DRAM"): nothing maps it out, so the memory
 * the kernel was given still covers it.
 */

#define pr_fmt(fmt) "DRAM: " fmt

#include <linux/bits.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/printk.h>

static int __init libretech_dram_report(void)
{
	struct device_node *chosen;
	u32 mhz, max_mhz, attempts, failed, size, sold;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return 0;

	if (!of_property_read_u32(chosen, "libretech,dram-failed", &failed) &&
	    failed) {
		unsigned int b;

		pr_warn("training test failed on channel/rank mask %#x:", failed);
		for (b = 0; b < 32; b++)
			if (failed & BIT(b))
				pr_cont(" CH%u RK%u", b / 2, b % 2);
		pr_cont(" -- a board-level fault, not mapped out\n");
	}

	if (!of_property_read_u32(chosen, "libretech,dram-size-mb", &size) &&
	    !of_property_read_u32(chosen, "libretech,dram-sold-min-mb", &sold) &&
	    size < sold)
		pr_err("%u MB found, this board has at least %u MB: memory is lost, the board may be damaged\n",
		       size, sold);

	if (of_property_read_u32(chosen, "libretech,dram-clock-mhz", &mhz) ||
	    of_property_read_u32(chosen, "libretech,dram-clock-max-mhz",
				 &max_mhz) ||
	    of_property_read_u32(chosen, "libretech,dram-attempts", &attempts))
		goto out;

	if (of_property_read_bool(chosen, "libretech,dram-fallback"))
		pr_warn("stepped down to %u MHz from the board's %u MHz (%u trainings)\n",
			mhz, max_mhz, attempts);
	else if (attempts > 1)
		pr_warn("%u trainings to reach %u MHz\n", attempts, mhz);
	else
		pr_info("%u MHz, the board's %u MHz rung, trained once\n",
			mhz, max_mhz);
out:
	of_node_put(chosen);
	return 0;
}
core_initcall(libretech_dram_report);
