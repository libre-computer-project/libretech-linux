/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) */
/*
 * Reset lines inside the Amlogic A9 audio subsystem.
 *
 * Up to 33 the numbers equal those of SM1. The eARC lines do not.
 */

#ifndef _DT_BINDINGS_AMLOGIC_A9_AUDIO_RESET_H
#define _DT_BINDINGS_AMLOGIC_A9_AUDIO_RESET_H

/* Lines of amlogic,a9-audio-clkc */
#define A9_AUD_RESET_PDM		0
#define A9_AUD_RESET_TDMIN_A		1
#define A9_AUD_RESET_TDMIN_B		2
#define A9_AUD_RESET_TDMIN_C		3
#define A9_AUD_RESET_TDMIN_LB		4
#define A9_AUD_RESET_LOOPBACK		5
#define A9_AUD_RESET_TODDR_A		6
#define A9_AUD_RESET_TODDR_B		7
#define A9_AUD_RESET_TODDR_C		8
#define A9_AUD_RESET_FRDDR_A		9
#define A9_AUD_RESET_FRDDR_B		10
#define A9_AUD_RESET_FRDDR_C		11
#define A9_AUD_RESET_TDMOUT_A		12
#define A9_AUD_RESET_TDMOUT_B		13
#define A9_AUD_RESET_TDMOUT_C		14
#define A9_AUD_RESET_SPDIFOUT		15
#define A9_AUD_RESET_SPDIFOUT_B		16
#define A9_AUD_RESET_SPDIFIN		17
#define A9_AUD_RESET_RESAMPLE		19
#define A9_AUD_RESET_POWDET		21
#define A9_AUD_RESET_TORAM		22
#define A9_AUD_RESET_CLKTREE		25
#define A9_AUD_RESET_RESAMPLE_B		26
#define A9_AUD_RESET_LOCKER		28
#define A9_AUD_RESET_FRDDR_D		32
#define A9_AUD_RESET_TODDR_D		33
#define A9_AUD_RESET_EARCTX		37
#define A9_AUD_RESET_EARCRX		38
#define A9_AUD_RESET_PCPD_MON		47
#define A9_AUD_RESET_MIXER		51

/* Lines of amlogic,a9-audio-ao-clkc */
#define A9_AUD_AO_RESET_DDRARB		0
#define A9_AUD_AO_RESET_PDM		1
#define A9_AUD_AO_RESET_TODDR_C		3
#define A9_AUD_AO_RESET_TOVAD		4
#define A9_AUD_AO_RESET_CLKTREE		5
#define A9_AUD_AO_RESET_LRQFIFOCNT1	6
#define A9_AUD_AO_RESET_LRQFIFOCNT2	7
#define A9_AUD_AO_RESET_SED		8

#endif
