// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic G12A / G12B / SM1: the DRAM write-DQS eye, read through BL31.
 *
 * The DDR PHY is secure, so the kernel reads the trained write-DQS delays
 * (TxDqsDly, per DBYTE and nibble, both timing groups) and runs the quick
 * check of them through our TF-A's SiP call AML_SM_DRAM_EYE (BL31 built
 * with AML_DRAM_EYE=1, plat/amlogic/g12a/g12a_dram_eye.c). U-Boot's
 * `lc dram eye` makes the same calls.
 *
 * /sys/kernel/debug/meson-dram-eye/
 *   delays  the trained delays, decoded, in `lc dram eye dump`'s format
 *   check   the +-6 step check: bad words at +0, +6 and -6, delays restored
 *   far     the +-40 probe; BL31 refuses it while another CPU is on, so here
 *           it is the must-refuse arm, never a probe
 *
 * The check stays inside the margin the boot's centring measured, so it may
 * run while the kernel and its devices use the DRAM; the +-40 probe may not,
 * which is why BL31 runs it only on the last CPU on. Nothing loads this
 * module on its own.
 */

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/seq_file.h>

/* TF-A plat/amlogic/common/include/aml_dram_eye.h */
#define AML_SM_DRAM_EYE			0xC20000D8
#define AML_DRAM_EYE_PROTOCOL		1
#define AML_DRAM_EYE_OP_VERSION		0
#define AML_DRAM_EYE_OP_READ		1
#define AML_DRAM_EYE_OP_CHECK		2
#define AML_DRAM_EYE_OP_FAR		3

#define EYE_CHECK_T			6

static struct dentry *eye_dir;

static long eye_call(unsigned long op, unsigned long arg,
		     struct arm_smccc_res *res)
{
	arm_smccc_smc(AML_SM_DRAM_EYE, op, arg, 0, 0, 0, 0, 0, res);
	return (long)res->a0;
}

static int delays_show(struct seq_file *s, void *unused)
{
	struct arm_smccc_res res;
	unsigned long tg;
	int i;

	for (tg = 0; tg < 2; tg++) {
		long rc = eye_call(AML_DRAM_EYE_OP_READ, tg, &res);

		if (rc) {
			seq_printf(s, "TxDqsDly tg%lu: error %ld\n", tg, rc);
			continue;
		}
		seq_printf(s, "TxDqsDly tg%lu:", tg);
		/* a1: DBYTE 0-1, a2: DBYTE 2-3; 16 bits a nibble, nibble 0 low */
		for (i = 0; i < 8; i++) {
			unsigned long w = i < 4 ? res.a1 : res.a2;

			seq_printf(s, " %lu", (w >> ((i % 4) * 16)) & 0xffff);
		}
		seq_puts(s, "  (DBYTE 0-3, nibble 0/1)\n");
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(delays);

static int check_show(struct seq_file *s, void *unused)
{
	struct arm_smccc_res res;
	long rc = eye_call(AML_DRAM_EYE_OP_CHECK, EYE_CHECK_T, &res);

	if (rc) {
		seq_printf(s, "check T=%d: error %ld\n", EYE_CHECK_T, rc);
		return 0;
	}
	seq_printf(s, "check T=%d: bad words +0 %lu, +T %lu, -T %lu: %s\n",
		   EYE_CHECK_T, res.a1, res.a2, res.a3,
		   (res.a1 | res.a2 | res.a3) ? "FAIL" : "pass");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(check);

static int far_show(struct seq_file *s, void *unused)
{
	struct arm_smccc_res res;
	long rc = eye_call(AML_DRAM_EYE_OP_FAR, 0, &res);

	if (rc)
		seq_printf(s, "far: refused, rc %ld\n", rc);
	else
		seq_printf(s, "far: RAN, bad words +40 %lu, -40 %lu\n",
			   res.a1, res.a2);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(far);

static int __init meson_dram_eye_init(void)
{
	struct arm_smccc_res res;

	if (!of_machine_is_compatible("amlogic,g12a") &&
	    !of_machine_is_compatible("amlogic,g12b") &&
	    !of_machine_is_compatible("amlogic,sm1"))
		return -ENODEV;
	if (arm_smccc_1_1_get_conduit() != SMCCC_CONDUIT_SMC)
		return -ENODEV;
	if (eye_call(AML_DRAM_EYE_OP_VERSION, 0, &res) != 0 ||
	    res.a1 != AML_DRAM_EYE_PROTOCOL) {
		pr_info("meson-dram-eye: BL31 has no DRAM eye service\n");
		return -ENODEV;
	}

	eye_dir = debugfs_create_dir("meson-dram-eye", NULL);
	debugfs_create_file("delays", 0400, eye_dir, NULL, &delays_fops);
	debugfs_create_file("check", 0400, eye_dir, NULL, &check_fops);
	debugfs_create_file("far", 0400, eye_dir, NULL, &far_fops);
	pr_info("meson-dram-eye: BL31 DRAM eye service, protocol %lu\n", res.a1);
	return 0;
}
module_init(meson_dram_eye_init);

static void __exit meson_dram_eye_exit(void)
{
	debugfs_remove(eye_dir);
}
module_exit(meson_dram_eye_exit);

MODULE_DESCRIPTION("Amlogic G12 DRAM write-DQS eye readout through BL31");
MODULE_LICENSE("GPL");
