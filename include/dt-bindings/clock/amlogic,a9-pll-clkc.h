/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
#ifndef _DT_BINDINGS_CLOCK_AMLOGIC_A9_PLL_CLKC_H
#define _DT_BINDINGS_CLOCK_AMLOGIC_A9_PLL_CLKC_H

/* GP0, HIFI0 and HIFI1 */
#define CLKID_A9_PLL_REF	0
#define CLKID_A9_PLL_N		1
#define CLKID_A9_PLL_DCO	2
#define CLKID_A9_PLL		3

/* MCLK0 and MCLK1: REF, N and DCO as above, DCO is the PLL output, then */
#define CLKID_A9_MCLK_0_OD	3
#define CLKID_A9_MCLK_0_PRE	4
#define CLKID_A9_MCLK_0_SEL	5
#define CLKID_A9_MCLK_0_DIV	6
#define CLKID_A9_MCLK_0		7
#define CLKID_A9_MCLK_1_OD	8
#define CLKID_A9_MCLK_1_PRE	9
#define CLKID_A9_MCLK_1_SEL	10
#define CLKID_A9_MCLK_1_DIV	11
#define CLKID_A9_MCLK_1		12

#endif
