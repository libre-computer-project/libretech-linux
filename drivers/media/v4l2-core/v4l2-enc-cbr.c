// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * V4L2 stateless encoder constant bitrate rate control
 *
 * One QP state is kept for the stream: it is the QP of the P (and B)
 * pictures, and I pictures are coded a fixed number of steps below it, so
 * that the quality of the reference pictures stays even across GOPs. The
 * I pictures take the mean of the state now and at the previous I picture,
 * so that a drift of the state over a GOP moves the size of the next I
 * picture by half as much. Two things bound that: an I picture is not coded
 * larger than what the P pictures of the GOP leave to it (at most a second of
 * the bitrate), and where the P pictures cannot use their share (static
 * content), the I picture gets it.
 *
 * Each picture gets a size target from a GOP plan. An I picture is planned at
 * "ratio" times the size of a P picture, with the ratio and the IDR period
 * measured on the stream, and the P pictures make up for the size that the I
 * picture came out at. The difference between the coded size so far and the
 * size the plan expects at this point of the GOP is spread over the next
 * third of a second. No more than a tenth of a second of the bitrate is
 * carried that way: what a scene saved or overspent is not paid for in the
 * next one, or the bitrate over a few seconds would leave the target to meet
 * it over the whole stream.
 *
 * A picture far above its size target can be coded a second time with a higher
 * QP, calculated from its size: I pictures above 1.5 times their target,
 * P pictures above 3 times (a scene change), if that is a matter of more than
 * a small part of a second of the bitrate.
 *
 * After each picture the QP state moves by a fraction of the QP error, the QP
 * steps between its size and the target: slowly for small errors, so that the
 * QP does not follow the size noise from picture to picture, and quickly for
 * errors of several QP steps (a scene change, a poor start), more so when the
 * picture before was too large as well.
 *
 * Six QP steps halve the size. At high rates, where every coefficient is
 * coded, they take a bit off each instead, about 1.4 bits per luma sample with
 * the chroma. This is the same for H.264 and HEVC, so the model does not
 * depend on the codec. Only the QP delta of the I pictures is a parameter.
 *
 * With a peak bitrate (v4l2_enc_cbr_set_peak()), the same model gives a
 * variable bitrate: the bitrate is the average over the stream and the
 * peak bitrate a bound over any second of it. The deviation from the plan
 * is spread over two seconds instead of a few pictures, so that the size of
 * the pictures can follow the content, and a picture that would take the
 * last second over the peak gets a lower size target and a higher QP.
 */

#include <linux/export.h>
#include <linux/int_log.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <media/v4l2-enc-cbr.h>

/* The deviation from the plan is spread over 1/3 second of pictures, */
#define CBR_WINDOW_DIV		3
#define CBR_WINDOW_MIN		4U
/* and is limited to 1/10 second of the bitrate, but at least one picture. */
#define CBR_CARRY_DIV		10
/* With a peak bitrate, over this many seconds of pictures */
#define VBR_WINDOW_SECONDS	2
/* With a peak bitrate, the limit of the deviation, in seconds of the bitrate */
#define VBR_BUFFER_SECONDS	3
/* I/P size ratio, 1/16 units: initial value (10x) and limits (1.5x .. 30x) */
#define CBR_RATIO_INIT		160
#define CBR_RATIO_MIN		24
#define CBR_RATIO_MAX		480
/* Lowest planned size of a P picture: 1/4 of the nominal size */
#define CBR_INTER_MIN_DIV	4
/* Largest QP decrease from one I picture to the next where bits are left over */
#define CBR_INTRA_DOWN_MAX	6
/* P pictures after an I picture when the I/P size ratio is measured */
#define CBR_RATIO_PICS		4
/* QP errors up to this are corrected by 1/8 per picture, 1/256 units */
#define CBR_ERR_SLOW		(3 * 256)
/*
 * Largest QP increase per picture, after a picture that was not too large and
 * after one that was, and largest decrease, 1/256 units
 */
#define CBR_STEP_UP_MAX		(8 * 256)
#define CBR_STEP_UP_MAX_AGAIN	(20 * 256)
#define CBR_STEP_DOWN_MAX	(6 * 256)
/*
 * Re-encode: size thresholds in halves of the target (I 1.5x, P 3x) and the
 * size that a scene change may have: 1/12 second of the bitrate.
 */
#define CBR_REENC_THR_INTRA	3
#define CBR_REENC_THR_INTER	6
#define CBR_REENC_ALLOW_DIV	12
/*
 * A second pass of a P picture below 1/4 of its target shows that the content
 * is coded already at the quality of its reference, and that all of it would
 * be coded anew at a slightly lower QP. The QP does not go below that of the
 * second pass for half a second, so that not every picture is coded twice.
 */
#define CBR_CLIFF_DIV		4
#define CBR_HOLD_DIV		2
/* From this size on, in bits per luma sample, the size is linear in the QP: */
#define CBR_KNEE_BPS		2
/* this many QP steps per bit per sample, in thirds (6 / ln(2) / 2 = 4.33) */
#define CBR_LINEAR_STEPS_3	13
#define CBR_LINEAR_STEPS_MAX	64

/* log2(x) in 8.8 fixed point */
static int cbr_log2_q8(u64 x)
{
	unsigned int shift = 0;

	if (!x)
		return 0;

	while (x > U32_MAX) {
		x >>= 1;
		shift++;
	}

	return (int)(intlog2(x) >> 16) + shift * 256;
}

/*
 * A size as a number of QP steps, in 1/256 units: the difference of two sizes
 * is the QP difference between them.
 */
static int cbr_steps(const struct v4l2_enc_cbr *cbr, u64 bits)
{
	u64 knee = (u64)CBR_KNEE_BPS * cbr->samples;
	u64 linear;

	if (!knee || bits <= knee)
		return 6 * cbr_log2_q8(bits);

	linear = div_u64((bits - knee) * CBR_LINEAR_STEPS_3 * 256,
			 3 * cbr->samples);

	return 6 * cbr_log2_q8(knee) +
	       (int)min_t(u64, linear, CBR_LINEAR_STEPS_MAX * 256);
}

static unsigned int cbr_fps(const struct v4l2_fract *timeperframe)
{
	if (!timeperframe->numerator || !timeperframe->denominator)
		return 30;

	return max(DIV_ROUND_CLOSEST(timeperframe->denominator,
				     timeperframe->numerator), 1U);
}

static u64 cbr_nominal(u32 bitrate, const struct v4l2_fract *timeperframe)
{
	if (!timeperframe->numerator || !timeperframe->denominator)
		return max(bitrate / 30, 1U);

	return max_t(u64, div_u64((u64)bitrate * timeperframe->numerator,
				  timeperframe->denominator), 1);
}

/* Planned size of an I picture: "ratio" times that of the P pictures */
static u64 cbr_plan_intra(const struct v4l2_enc_cbr *cbr, unsigned int fps)
{
	/* Until the second I picture, assume two seconds. */
	unsigned int gop = cbr->gop ? cbr->gop : 2 * fps;

	if (gop <= 1)
		return cbr->nominal;

	return max_t(u64, div_u64(cbr->nominal * gop * cbr->ratio,
				  cbr->ratio + 16 * (gop - 1)), 1);
}

/*
 * What the P pictures make up for: the excess of the I picture, over the GOP.
 * While the length of the GOP is not known, half of it over two seconds.
 */
static s64 cbr_excess(const struct v4l2_enc_cbr *cbr)
{
	s64 excess = (s64)cbr->i_coded - (s64)cbr->nominal;

	return cbr->gop ? excess : excess / 2;
}

static unsigned int cbr_repay_pics(const struct v4l2_enc_cbr *cbr,
				   unsigned int fps)
{
	return max(cbr->gop ? cbr->gop : 2 * fps, 2U) - 1;
}

/* Planned size of a P picture */
static u64 cbr_plan_inter(const struct v4l2_enc_cbr *cbr, unsigned int fps)
{
	unsigned int pics = cbr_repay_pics(cbr, fps);
	s64 nominal = cbr->nominal;

	if (!cbr->seen_i || cbr->since_i >= pics)
		return nominal;

	return max_t(s64, nominal - div_s64(cbr_excess(cbr), pics),
		     max_t(s64, nominal / CBR_INTER_MIN_DIV, 1));
}

/* Where the plan expects the buffer before the next P picture */
static s64 cbr_expected(const struct v4l2_enc_cbr *cbr, unsigned int fps)
{
	unsigned int pics = cbr_repay_pics(cbr, fps);

	if (!cbr->seen_i || cbr->since_i >= pics)
		return 0;

	return div_s64(cbr_excess(cbr) * (pics - cbr->since_i), pics);
}

/* Limit of the deviation from the plan */
static s64 cbr_carry(const struct v4l2_enc_cbr *cbr, unsigned int fps)
{
	if (cbr->bitrate_peak)
		return cbr->nominal * VBR_BUFFER_SECONDS * fps;

	return max_t(u64, div_u64(cbr->nominal * fps, CBR_CARRY_DIV),
		     cbr->nominal);
}

/*
 * The lowest QP of an I picture: the last one, corrected for the size that the
 * P pictures leave to it, which is at most a second of the bitrate.
 */
static int cbr_qp_intra_floor(const struct v4l2_enc_cbr *cbr)
{
	u64 all = cbr->nominal * cbr->gop, p = cbr->p_bits * (cbr->gop - 1);
	u64 room;

	if (cbr->gop <= 1 || !cbr->i_bits)
		return 0;
	room = max3(all > p ? all - p : 0, div_u64(all, 8), 1ULL);
	room = min_t(u64, room, cbr->bitrate);

	return cbr->i_qp + DIV_ROUND_CLOSEST(cbr_steps(cbr, cbr->i_bits) -
					     cbr_steps(cbr, room), 256);
}

/*
 * QP of an I picture: the mean of the QP state now and the state at the
 * previous I picture (the current state weighs 70% when it rose from 33 or
 * below to 35 or above: content that got much harder), less the I QP delta,
 * and not below cbr_qp_intra_floor(). All-intra streams use the state alone,
 * which then follows the I pictures fully.
 */
static int cbr_qp_intra(const struct v4l2_enc_cbr *cbr)
{
	int cur = cbr->qp_q8, ref = cbr->qp_intra_ref_q8;
	int q8, qp, floor;

	if (cbr->gop == 1 || ref < 0) {
		q8 = cur;
	} else {
		if (cur >= 35 * 256 && ref <= 33 * 256)
			q8 = (3 * ref + 7 * cur) / 10;
		else
			q8 = (ref + cur) / 2;
	}

	qp = DIV_ROUND_CLOSEST(q8, 256) - cbr->qp_delta_intra;
	floor = cbr_qp_intra_floor(cbr);
	/* The P pictures leave bits that they cannot use. */
	if (cbr->saving && cbr->gop > 1)
		qp = min(qp, cbr->i_qp - CBR_INTRA_DOWN_MAX);

	return max(qp, floor);
}

/*
 * Start QP of an I picture from its size in bits per luma sample:
 * 20.3 - 6 * log2(bits per sample), clipped to 15..45. This is the relation
 * the Rockchip MPP library uses for its first picture at 1080p, for H.264
 * and HEVC alike.
 */
static int cbr_qp_initial(u64 bits, unsigned int samples)
{
	int qp_q8 = 20 * 256 + 77 +
		    6 * (cbr_log2_q8(samples) - cbr_log2_q8(max_t(u64, bits, 1)));

	return clamp(DIV_ROUND_CLOSEST(qp_q8, 256), 15, 45);
}

/* Sum of the sizes of the last @count pictures */
static u64 vbr_window_sum(const struct v4l2_enc_cbr *cbr, unsigned int count)
{
	unsigned int i, index = cbr->peak_index;
	u64 sum = 0;

	count = min(count, cbr->peak_count);
	for (i = 0; i < count; i++) {
		index = (index + V4L2_ENC_CBR_PEAK_PICS - 1) %
			V4L2_ENC_CBR_PEAK_PICS;
		sum += cbr->peak_bits[index];
	}

	return sum;
}

/*
 * QP steps (1/256 units) that bring a picture of @bits at @qp, coded at
 * @qp_pic instead, down to @room.
 */
static int vbr_qp_add(const struct v4l2_enc_cbr *cbr, u64 bits, int qp,
		      int qp_pic, u64 room)
{
	if (!bits)
		return 0;

	return cbr_steps(cbr, bits) - cbr_steps(cbr, room) -
	       (qp_pic - qp) * 256;
}

/*
 * Keep the last second (at most V4L2_ENC_CBR_PEAK_PICS pictures) within the
 * peak bitrate: limit the size target of the picture to what is left of the
 * peak, and raise its QP by the QP steps between its expected size and
 * that. A P picture is expected at the size of the last one, an I picture
 * at the larger of the last I picture and the last P picture times the I/P
 * size ratio (which follows a change of the content sooner), each at the
 * QP difference.
 */
static void vbr_bound(struct v4l2_enc_cbr *cbr,
		      const struct v4l2_fract *timeperframe, unsigned int fps,
		      int qp_max)
{
	unsigned int pics = clamp(fps, 1U, V4L2_ENC_CBR_PEAK_PICS);
	u64 peak = cbr_nominal(max(cbr->bitrate_peak, cbr->bitrate),
			       timeperframe) * pics;
	u64 used = vbr_window_sum(cbr, pics - 1);
	u64 room = max_t(u64, peak > used ? peak - used : 0, 8);
	int add;

	cbr->target_bits = min(cbr->target_bits, room);

	if (cbr->intra)
		add = max(vbr_qp_add(cbr, cbr->i_bits, cbr->i_qp, cbr->qp_pic,
				     room),
			  vbr_qp_add(cbr, div_u64(cbr->p_last_bits *
						  cbr->ratio, 16),
				     cbr->p_qp - cbr->qp_delta_intra,
				     cbr->qp_pic, room));
	else
		add = vbr_qp_add(cbr, cbr->p_last_bits, cbr->p_qp, cbr->qp_pic,
				 room);

	add = min(DIV_ROUND_UP(add, 256), qp_max - cbr->qp_pic);
	if (add <= 0)
		return;

	cbr->qp_pic += add;
	cbr->qp_peak_add = add;

	pr_debug("  peak: %llu bits left of %llu, QP +%d", room, peak, add);
}

/**
 * v4l2_enc_cbr_reset() - reset the rate control state
 * @cbr: the rate control state
 * @qp_delta_intra: QP of the I pictures below the QP of the P pictures
 *
 * The next picture starts the rate control afresh.
 */
void v4l2_enc_cbr_reset(struct v4l2_enc_cbr *cbr, int qp_delta_intra)
{
	memset(cbr, 0, sizeof(*cbr));
	cbr->qp_delta_intra = qp_delta_intra;
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_reset);

/**
 * v4l2_enc_cbr_set_peak() - set the peak bitrate
 * @cbr: the rate control state
 * @bitrate_peak: peak bitrate in bits per second, 0 for a constant bitrate
 *
 * A non-zero peak bitrate makes the rate control a variable bitrate one:
 * the bitrate of v4l2_enc_cbr_begin() is met on average, and no second of
 * the stream goes over the peak bitrate (a peak below the bitrate counts as
 * the bitrate). Takes effect from the next v4l2_enc_cbr_begin().
 */
void v4l2_enc_cbr_set_peak(struct v4l2_enc_cbr *cbr, u32 bitrate_peak)
{
	cbr->bitrate_peak = bitrate_peak;
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_set_peak);

/**
 * v4l2_enc_cbr_begin() - set up the size target of the next picture
 * @cbr: the rate control state
 * @bitrate: target bitrate in bits per second
 * @timeperframe: frame interval
 * @samples: number of luma samples of a picture
 * @intra: the picture is an I picture
 * @qp_min: lowest QP
 * @qp_max: highest QP
 *
 * Sets @cbr->target_bits. The QP of the picture is then given by
 * v4l2_enc_cbr_qp(). A change of the bitrate keeps the QP state and the
 * measured statistics.
 *
 * Return: 0, or -EINVAL if @bitrate is 0.
 */
int v4l2_enc_cbr_begin(struct v4l2_enc_cbr *cbr, u32 bitrate,
		       const struct v4l2_fract *timeperframe,
		       unsigned int samples, bool intra, int qp_min,
		       int qp_max)
{
	unsigned int fps = cbr_fps(timeperframe);
	u64 nominal = cbr_nominal(bitrate, timeperframe);
	s64 target, carry, expected = 0;
	int qp;

	if (!bitrate)
		return -EINVAL;

	if (!cbr->bitrate) {
		cbr->ratio = CBR_RATIO_INIT;
		cbr->qp_q8 = -1;
		cbr->qp_intra_ref_q8 = -1;
	}

	cbr->samples = samples;
	if (cbr->bitrate != bitrate || cbr->nominal != nominal) {
		cbr->bitrate = bitrate;
		cbr->nominal = nominal;
		cbr->buffer_bits = 0;
	}

	if (intra) {
		/* An I picture closes the GOP: its length is the IDR period. */
		if (cbr->seen_i) {
			/*
			 * The second picture of an all-intra stream: the size
			 * of the first one at its QP tells the QP of the
			 * nominal size better than the start estimate, which
			 * assumed a GOP with P pictures.
			 */
			if (!cbr->gop && !cbr->since_i)
				cbr->qp_q8 = clamp_t(int, (cbr->qp_pic +
						 cbr->qp_delta_intra) * 256 +
						 cbr_steps(cbr, cbr->i_bits) -
						 cbr_steps(cbr, nominal),
						 (qp_min + cbr->qp_delta_intra) * 256,
						 (qp_max + cbr->qp_delta_intra) * 256);
			cbr->gop = cbr->since_i + 1;
		}
		cbr->since_i = 0;
		cbr->seen_i = true;
	}

	cbr->plan_bits = intra ? cbr_plan_intra(cbr, fps) :
				 cbr_plan_inter(cbr, fps);

	if (cbr->qp_q8 < 0) {
		/* First picture: start QP from the bits per sample. */
		qp = cbr_qp_initial(cbr_plan_intra(cbr, fps), samples) +
		     cbr->qp_delta_intra;
		cbr->qp_q8 = clamp_t(int, qp, qp_min, qp_max) * 256;
	}

	/*
	 * The buffer holds the coded minus the nominal sizes. Within a GOP the
	 * plan expects it to go up by the excess of the I picture and back
	 * down to zero by the savings of the P pictures until the next I
	 * picture. Spread the difference to that over the next pictures.
	 */
	if (!intra)
		expected = cbr_expected(cbr, fps);

	carry = cbr_carry(cbr, fps);
	cbr->saving = !cbr->bitrate_peak &&
		      cbr->buffer_bits <= expected - carry;
	cbr->buffer_bits = clamp_t(s64, cbr->buffer_bits, expected - carry,
				   expected + carry);

	cbr->qp_pic = intra ? cbr_qp_intra(cbr) :
			      DIV_ROUND_CLOSEST(cbr->qp_q8, 256);

	target = (s64)cbr->plan_bits -
		 div_s64(cbr->buffer_bits - expected,
			 cbr->bitrate_peak ? VBR_WINDOW_SECONDS * fps :
			 max(fps / CBR_WINDOW_DIV, CBR_WINDOW_MIN));
	cbr->target_bits = clamp_t(s64, target,
				   max_t(u64, cbr->plan_bits / 4, 8),
				   cbr->plan_bits * 2);
	cbr->intra = intra;
	cbr->qp_reenc = 0;
	cbr->qp_peak_add = 0;

	if (cbr->bitrate_peak)
		vbr_bound(cbr, timeperframe, fps, qp_max);

	pr_debug("+ v4l2-enc-cbr: begin");
	pr_debug("  nominal: %llu bits, plan: %llu bits, target: %llu bits",
		 cbr->nominal, cbr->plan_bits, cbr->target_bits);
	pr_debug("  buffer: %lld bits, expected: %lld bits, gop: %u, ratio: %u",
		 cbr->buffer_bits, expected, cbr->gop, cbr->ratio);
	pr_debug("  intra: %d, picture QP %d, I state ref %d/256",
		 intra, cbr->qp_pic, cbr->qp_intra_ref_q8);

	return 0;
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_begin);

/**
 * v4l2_enc_cbr_qp() - QP of the picture set up by v4l2_enc_cbr_begin()
 * @cbr: the rate control state
 *
 * Return: the QP, not limited to the QP range of the codec.
 */
int v4l2_enc_cbr_qp(const struct v4l2_enc_cbr *cbr)
{
	return cbr->qp_pic;
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_qp);

/**
 * v4l2_enc_cbr_reencode() - decide on coding the picture a second time
 * @cbr: the rate control state
 * @bits: size of the coded picture in bits
 * @timeperframe: frame interval
 * @qp: QP the picture was coded with, within the QP limits of the codec
 * @qp_max: highest QP of the picture
 *
 * Called after a picture was coded and before v4l2_enc_cbr_end(), by
 * drivers that can code the same picture again. A picture is coded at most
 * twice. When it returns true, v4l2_enc_cbr_qp() gives the higher QP of the
 * second pass, calculated from the size of the first; v4l2_enc_cbr_end() is
 * then called with the size of the second pass only.
 *
 * Return: true if the picture should be coded again.
 */
bool v4l2_enc_cbr_reencode(struct v4l2_enc_cbr *cbr, u64 bits,
			   const struct v4l2_fract *timeperframe, int qp,
			   int qp_max)
{
	unsigned int fps = cbr_fps(timeperframe);
	u64 aim, allow;
	int add;

	if (!cbr->bitrate || !cbr->target_bits || cbr->qp_reenc)
		return false;

	if (bits <= div_u64(cbr->target_bits * (cbr->intra ?
			    CBR_REENC_THR_INTRA : CBR_REENC_THR_INTER), 2))
		return false;

	/*
	 * The size to code it at. A P picture of a new scene has no use for the
	 * target of a P picture, which it would meet at a very poor quality.
	 */
	allow = max_t(u64, div_u64(cbr->nominal * fps, CBR_REENC_ALLOW_DIV),
		      cbr->nominal);
	aim = cbr->intra ? cbr->target_bits + allow / 2 :
			   max(cbr->target_bits, allow);
	if (bits <= aim + allow / 2)
		return false;

	add = DIV_ROUND_UP(cbr_steps(cbr, bits) - cbr_steps(cbr, aim), 256);
	add = min(add, qp_max - qp);
	if (add <= 0)
		return false;

	cbr->qp_pic = qp + add;
	cbr->qp_reenc = add;

	pr_debug("+ v4l2-enc-cbr: re-encode");
	pr_debug("  size: %llu bits, target: %llu bits, picture QP %d",
		 bits, cbr->target_bits, cbr->qp_pic);

	return true;
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_reencode);

/**
 * v4l2_enc_cbr_end() - account for a coded picture
 * @cbr: the rate control state
 * @bits: size of the coded picture in bits
 * @timeperframe: frame interval
 * @qp_min: lowest QP
 * @qp_max: highest QP
 */
void v4l2_enc_cbr_end(struct v4l2_enc_cbr *cbr, u64 bits,
		      const struct v4l2_fract *timeperframe, int qp_min,
		      int qp_max)
{
	unsigned int fps = cbr_fps(timeperframe);
	unsigned int ratio;
	int err, step, shift;

	if (!cbr->bitrate || !cbr->target_bits)
		return;

	/* Limited in v4l2_enc_cbr_begin(), where the plan is known */
	cbr->buffer_bits += (s64)bits - (s64)cbr->nominal;

	cbr->peak_bits[cbr->peak_index] = min_t(u64, bits, U32_MAX);
	cbr->peak_index = (cbr->peak_index + 1) % V4L2_ENC_CBR_PEAK_PICS;
	cbr->peak_count = min(cbr->peak_count + 1, V4L2_ENC_CBR_PEAK_PICS);

	/*
	 * QP error of the picture, 1/256 units. A picture coded above the QP
	 * of the state (re-encoded, or raised for the peak bitrate) counts
	 * that too: the state would have given a picture that much larger.
	 */
	err = cbr_steps(cbr, bits) - cbr_steps(cbr, cbr->target_bits) +
	      (cbr->qp_reenc + cbr->qp_peak_add) * 256;

	step = err / 8;
	if (err > CBR_ERR_SLOW)
		step += (err - CBR_ERR_SLOW) / 2;
	else if (err < -CBR_ERR_SLOW)
		step += (err + CBR_ERR_SLOW) / 2;
	if (cbr->qp_reenc && !cbr->intra) {
		if (bits < div_u64(cbr->target_bits, CBR_CLIFF_DIV)) {
			cbr->hold = max(fps / CBR_HOLD_DIV, 1U);
			cbr->hold_qp = cbr->qp_pic;
		} else if (err - cbr->qp_reenc * 256 > 2 * CBR_ERR_SLOW) {
			/* Both passes were too large. */
			cbr->seen_big = true;
			step += cbr->qp_reenc * 256 / 2;
		}
	}
	step = clamp(step, -CBR_STEP_DOWN_MAX, cbr->seen_big ?
		     CBR_STEP_UP_MAX_AGAIN : CBR_STEP_UP_MAX);
	cbr->seen_big = err > CBR_ERR_SLOW;

	if (!cbr->intra) {
		cbr->qp_q8 += step;
		if (cbr->hold) {
			cbr->hold--;
			cbr->qp_q8 = max(cbr->qp_q8, cbr->hold_qp * 256);
		}
		cbr->p_bits = cbr->p_bits ? (7 * cbr->p_bits + bits) / 8 : bits;
		cbr->p_last_bits = bits;
		cbr->p_qp = clamp(cbr->qp_pic, qp_min, qp_max);
		/* Larger than an I picture: the I picture of a new scene */
		if (cbr->i_bits && cbr_steps(cbr, bits) -
				    cbr_steps(cbr, cbr->i_bits) >
				   (cbr->i_qp - cbr->p_qp) * 256) {
			cbr->i_bits = bits;
			cbr->i_qp = cbr->p_qp;
			cbr->ratio = min(cbr->ratio, CBR_RATIO_INIT);
			cbr->qp_intra_ref_q8 = -1;
		}
		cbr->since_i++;

		/* I/P size ratio, once a few P pictures were coded */
		if (cbr->since_i == CBR_RATIO_PICS && cbr->i_bits) {
			ratio = div64_u64(cbr->i_bits * 16, cbr->p_bits);
			ratio = clamp(ratio, CBR_RATIO_MIN, CBR_RATIO_MAX);
			cbr->ratio = (cbr->ratio + ratio + 1) / 2;
		}
	} else {
		/*
		 * The size of an I picture mostly reflects the I/P ratio
		 * estimate: only all-intra streams steer the QP fully with it.
		 */
		cbr->i_bits = bits;
		cbr->i_qp = clamp(cbr->qp_pic, qp_min, qp_max);

		/*
		 * The P pictures make up for this. Half of what is above the
		 * plan is forgotten, so that the seconds with the I picture and
		 * those after it are off by as much.
		 */
		cbr->i_coded = bits;
		if (!cbr->gop) {
			cbr->buffer_bits -= cbr_excess(cbr);
		} else if (bits > cbr->plan_bits && cbr->gop > 1) {
			cbr->i_coded -= (bits - cbr->plan_bits) / 2;
			cbr->buffer_bits -= (bits - cbr->plan_bits) / 2;
		}

		/* The state the next I picture takes the mean with */
		cbr->qp_intra_ref_q8 = cbr->qp_q8;
		cbr->qp_q8 += cbr->gop == 1 ? step : step / 4;
		/*
		 * A P picture finer than the I picture it refers to would code
		 * all of the picture again.
		 */
		if (cbr->gop != 1)
			cbr->qp_q8 = max(cbr->qp_q8, cbr->i_qp * 256);
	}

	/*
	 * The state is the QP of the P pictures. All-intra streams code their
	 * pictures at the state less the I QP delta, so they need the QP range
	 * shifted up by it to reach the highest QP.
	 */
	shift = cbr->gop == 1 ? cbr->qp_delta_intra : 0;
	cbr->qp_q8 = clamp_t(int, cbr->qp_q8, (qp_min + shift) * 256,
			     (qp_max + shift) * 256);

	pr_debug("+ v4l2-enc-cbr: end");
	pr_debug("  size: %llu bits, target: %llu bits, qp error: %d/256, qp: %d/256",
		 bits, cbr->target_bits, err, cbr->qp_q8);
}
EXPORT_SYMBOL_GPL(v4l2_enc_cbr_end);

MODULE_DESCRIPTION("V4L2 stateless encoder constant bitrate rate control");
MODULE_LICENSE("GPL");
