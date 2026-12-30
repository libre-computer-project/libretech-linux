// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_graph.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_probe_helper.h>

#include "meson_drv.h"
#include "meson_encoder_dsi.h"
#include "meson_registers.h"
#include "meson_venc.h"
#include "meson_vclk.h"
#include "meson_viu.h"

struct meson_encoder_dsi {
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct meson_drm *priv;
};

#define bridge_to_meson_encoder_dsi(x) \
	container_of(x, struct meson_encoder_dsi, bridge)

static int meson_encoder_dsi_attach(struct drm_bridge *bridge,
				    struct drm_encoder *encoder,
				    enum drm_bridge_attach_flags flags)
{
	struct meson_encoder_dsi *encoder_dsi = bridge_to_meson_encoder_dsi(bridge);

	return drm_bridge_attach(encoder, encoder_dsi->bridge.next_bridge,
				 &encoder_dsi->bridge, flags);
}

/*
 * The VPP blends in YUV: the OSD planes' RGB->YUV709 (limited) matrices stay
 * on, and the video planes are YUV already.  The DSI encoder takes RGB, so
 * the post-blend matrix converts the blended picture back, as the vendor
 * does for an LCD output on G12A and later (amvecm amcsc_pip.c: POST2_MTX,
 * MATRIX_YUV709_RGB; coefficients from set_hdr2_v0.c).  Switching the OSD
 * matrices off instead, as this encoder used to, blended in RGB and showed
 * every YUV video plane as YCbCr read as RGB.
 */
static void meson_encoder_dsi_post_matrix(struct meson_drm *priv, bool on)
{
	if (on) {
		writel_relaxed(0x04ac0000, priv->io_base + _REG(VPP_POST2_MATRIX_COEF00_01));
		writel_relaxed(0x073104ac, priv->io_base + _REG(VPP_POST2_MATRIX_COEF02_10));
		writel_relaxed(0x1f251ddd, priv->io_base + _REG(VPP_POST2_MATRIX_COEF11_12));
		writel_relaxed(0x04ac0879, priv->io_base + _REG(VPP_POST2_MATRIX_COEF20_21));
		writel_relaxed(0x00000000, priv->io_base + _REG(VPP_POST2_MATRIX_COEF22));
		writel_relaxed(0x00000000, priv->io_base + _REG(VPP_POST2_MATRIX_OFFSET0_1));
		writel_relaxed(0x00000000, priv->io_base + _REG(VPP_POST2_MATRIX_OFFSET2));
		/* pre-offsets -64, -512, -512 (10-bit): limited-range Y and centred CbCr */
		writel_relaxed(0x07c00600, priv->io_base + _REG(VPP_POST2_MATRIX_PRE_OFFSET0_1));
		writel_relaxed(0x00000600, priv->io_base + _REG(VPP_POST2_MATRIX_PRE_OFFSET2));
	}
	writel_bits_relaxed(BIT(0), on ? BIT(0) : 0,
			    priv->io_base + _REG(VPP_POST2_MATRIX_EN_CTRL));
}

static void meson_encoder_dsi_atomic_enable(struct drm_bridge *bridge,
					    struct drm_atomic_commit *state)
{
	struct meson_encoder_dsi *encoder_dsi = bridge_to_meson_encoder_dsi(bridge);
	struct meson_drm *priv = encoder_dsi->priv;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (WARN_ON(!conn_state))
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (WARN_ON(!crtc_state))
		return;

	/* ENCL clock setup is handled by CCF */

	meson_venc_mipi_dsi_mode_set(priv, &crtc_state->adjusted_mode);

	writel_relaxed(0, priv->io_base + _REG(ENCL_VIDEO_EN));

	writel_bits_relaxed(ENCL_VIDEO_MODE_ADV_VFIFO_EN, ENCL_VIDEO_MODE_ADV_VFIFO_EN,
			    priv->io_base + _REG(ENCL_VIDEO_MODE_ADV));
	writel_relaxed(0, priv->io_base + _REG(ENCL_TST_EN));

	meson_encoder_dsi_post_matrix(priv, true);

	writel_relaxed(1, priv->io_base + _REG(ENCL_VIDEO_EN));

	/*
	 * The user's CTM acts on RGB from here (the post matrix above) and the
	 * gamma RAM takes writes only while this encoder runs: have the next
	 * vsync write both again.
	 */
	meson_viu_reapply_color_mgmt(priv);
}

static void meson_encoder_dsi_atomic_disable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct meson_encoder_dsi *meson_encoder_dsi =
					bridge_to_meson_encoder_dsi(bridge);
	struct meson_drm *priv = meson_encoder_dsi->priv;

	writel_relaxed(0, priv->io_base + _REG(ENCL_VIDEO_EN));

	meson_encoder_dsi_post_matrix(priv, false);

	/* The next output takes YCbCr: the CTM has to be converted again */
	meson_viu_reapply_color_mgmt(priv);
}

static const struct drm_bridge_funcs meson_encoder_dsi_bridge_funcs = {
	.attach	= meson_encoder_dsi_attach,
	.atomic_enable = meson_encoder_dsi_atomic_enable,
	.atomic_disable	= meson_encoder_dsi_atomic_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

static const struct drm_encoder_funcs meson_encoder_dsi_funcs = {
	.destroy = drm_encoder_cleanup,
};

/*
 * True when the VPU's DSI output has a host with a device under it whose
 * bridge has not registered yet.  The VPU waits for it in its own probe:
 * finding it missing in meson_encoder_dsi_probe() instead unbinds HDMI
 * and every other component, and binds them all again on each retry.
 */
bool meson_encoder_dsi_pending(struct device_node *vpu)
{
	struct device_node *remote, *sink;
	bool pending = false;

	remote = of_graph_get_remote_node(vpu, 2, 0);
	if (!remote)
		return false;

	sink = of_graph_get_remote_node(remote, 1, 0);
	if (sink) {
		struct drm_bridge *bridge = of_drm_find_and_get_bridge(remote);

		pending = !bridge;
		drm_bridge_put(bridge);
		of_node_put(sink);
	}
	of_node_put(remote);

	return pending;
}

int meson_encoder_dsi_probe(struct meson_drm *priv)
{
	struct meson_encoder_dsi *meson_encoder_dsi;
	struct device_node *remote, *sink;
	int ret;

	meson_encoder_dsi = devm_drm_bridge_alloc(priv->dev,
						  struct meson_encoder_dsi,
						  bridge,
						  &meson_encoder_dsi_bridge_funcs);
	if (IS_ERR(meson_encoder_dsi))
		return PTR_ERR(meson_encoder_dsi);

	/* DSI Transceiver Bridge */
	remote = of_graph_get_remote_node(priv->dev->of_node, 2, 0);
	if (!remote) {
		dev_err(priv->dev, "DSI transceiver device is disabled");
		return 0;
	}

	/*
	 * A DSI host with no device on its output port (a connector with
	 * nothing plugged in) never registers its bridge, and waiting for it
	 * would hold back every other encoder, HDMI included.  Leave the DSI
	 * encoder out instead.
	 */
	sink = of_graph_get_remote_node(remote, 1, 0);
	if (!sink) {
		dev_info(priv->dev, "no device on the DSI output: DSI encoder not used\n");
		of_node_put(remote);
		return 0;
	}
	of_node_put(sink);

	meson_encoder_dsi->bridge.next_bridge = of_drm_find_and_get_bridge(remote);
	if (!meson_encoder_dsi->bridge.next_bridge)
		return dev_err_probe(priv->dev, -EPROBE_DEFER,
				     "Failed to find DSI transceiver bridge\n");

	/* DSI Encoder Bridge */
	meson_encoder_dsi->bridge.of_node = priv->dev->of_node;
	meson_encoder_dsi->bridge.type = DRM_MODE_CONNECTOR_DSI;

	drm_bridge_add(&meson_encoder_dsi->bridge);

	meson_encoder_dsi->priv = priv;

	/* Encoder */
	ret = drm_encoder_init(priv->drm, &meson_encoder_dsi->encoder,
			       &meson_encoder_dsi_funcs, DRM_MODE_ENCODER_DSI,
			       NULL);
	if (ret)
		return dev_err_probe(priv->dev, ret,
				     "Failed to init DSI encoder\n");

	meson_encoder_dsi->encoder.possible_crtcs = BIT(0);

	/* Attach DSI Encoder Bridge to Encoder */
	ret = drm_bridge_attach(&meson_encoder_dsi->encoder, &meson_encoder_dsi->bridge, NULL, 0);
	if (ret)
		return dev_err_probe(priv->dev, ret,
				     "Failed to attach bridge\n");

	/*
	 * We should have now in place:
	 * encoder->[dsi encoder bridge]->[dw-mipi-dsi bridge]->[panel bridge]->[panel]
	 */

	priv->encoders[MESON_ENC_DSI] = meson_encoder_dsi;

	dev_dbg(priv->dev, "DSI encoder initialized\n");

	return 0;
}

void meson_encoder_dsi_remove(struct meson_drm *priv)
{
	struct meson_encoder_dsi *meson_encoder_dsi;

	if (priv->encoders[MESON_ENC_DSI]) {
		meson_encoder_dsi = priv->encoders[MESON_ENC_DSI];
		drm_bridge_remove(&meson_encoder_dsi->bridge);
	}
}
