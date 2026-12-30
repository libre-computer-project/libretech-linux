// SPDX-License-Identifier: GPL-2.0
/*
 * amlogic-gxl-hash.c - hardware SHA-1/SHA-224/SHA-256 and HMAC offloader for Amlogic SoCs
 *
 * Copyright (C) 2026 Libre Computer
 */

#include <crypto/internal/hash.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/crypto.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "amlogic-gxl.h"

#define AML_DIGEST_BUFSZ	(SHA256_DIGEST_SIZE + 16)
#define AML_HMAC_BLOCK_SIZE	SHA256_BLOCK_SIZE

static int get_hash_engine_number(struct meson_dev *mc)
{
	return (unsigned int)atomic_inc_return(&mc->flow) % mc->flow_cnt;
}

static const char *meson_hash_base_alg(u32 blockmode)
{
	switch (blockmode) {
	case MODE_SHA1:
		return "sha1";
	case MODE_SHA224:
		return "sha224";
	case MODE_SHA256:
		return "sha256";
	default:
		return NULL;
	}
}

static bool meson_hash_need_fallback(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	struct meson_alg_template *algt =
		container_of(alg, struct meson_alg_template, alg.ahash.base);
	struct scatterlist *sg = req->src;
	unsigned int len = req->nbytes;
	int nents, max_desc = algt->is_hmac ? (MAXDESC - 1) : MAXDESC;

	if (algt->is_hmac && !op->key_set)
		return true;

	if (!len)
		return !algt->is_hmac;

	if (!sg)
		return true;

	nents = sg_nents_for_len(sg, len);
	if (nents <= 0 || nents > max_desc)
		return true;

	while (sg && len) {
		unsigned int todo = min(len, sg->length);

		if (!todo || todo > DESC_MAXLEN)
			return true;
		len -= todo;
		/* Non-final hardware SHA descriptors must be block-size aligned */
		if (len && !IS_ALIGNED(todo, SHA256_BLOCK_SIZE))
			return true;
		sg = sg_next(sg);
	}

	return len != 0;
}

static int meson_hash_do_fallback_digest(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);
#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	struct meson_alg_template *algt =
		container_of(alg, struct meson_alg_template, alg.ahash.base);

	algt->stat_fb++;
#endif
	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	ahash_request_set_crypt(&rctx->fallback_req, req->src, req->result,
				req->nbytes);
	return crypto_ahash_digest(&rctx->fallback_req);
}

static int meson_hash_run_dma(struct meson_dev *mc, int flow)
{
	reinit_completion(&mc->chanlist[flow].complete);
	mc->chanlist[flow].status = 0;
	writel(mc->chanlist[flow].t_phy | 2,
	       mc->base + ((mc->pdata->descs_reg + flow) << 2));
	wait_for_completion_interruptible_timeout(&mc->chanlist[flow].complete,
						  msecs_to_jiffies(500));

	if (mc->chanlist[flow].status == 0) {
		dev_err(mc->dev, "SHA DMA timeout for flow %d\n", flow);
		return -ETIMEDOUT;
	}
	if (mc->chanlist[flow].status & mc->pdata->status_err) {
		dev_err_ratelimited(mc->dev, "SHA DMA error for flow %d, status 0x%x\n",
				    flow, mc->chanlist[flow].status);
		return -EIO;
	}
	return 0;
}

static int meson_hash_hw_digest(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);
	struct meson_dev *mc = op->mc;
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	struct meson_alg_template *algt =
		container_of(alg, struct meson_alg_template, alg.ahash.base);
	unsigned int ds = crypto_ahash_digestsize(tfm);
	int flow = rctx->flow;
	struct scatterlist *sg;
	struct meson_desc *desc;
	int nents = 0, nr_sgs = 0, tloffset = 0;
	unsigned int len = req->nbytes, todo;
	dma_addr_t phydigest, phypads = 0;
	u8 *digest, *pads = NULL;
	int err = 0;
	u32 v;

#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
	algt->stat_req++;
	mc->chanlist[flow].stat_req++;
#endif

	digest = kzalloc(AML_DIGEST_BUFSZ, GFP_KERNEL | GFP_DMA);
	if (!digest)
		return -ENOMEM;

	phydigest = dma_map_single(mc->dev, digest, AML_DIGEST_BUFSZ,
				   DMA_FROM_DEVICE);
	err = dma_mapping_error(mc->dev, phydigest);
	if (err) {
		dev_err(mc->dev, "Cannot DMA map SHA digest buffer\n");
		goto err_free;
	}

	if (algt->is_hmac) {
		/* [0..63]: ipad (pass 1), [64..159]: opad || inner_digest (pass 2) */
		pads = kzalloc(2 * AML_HMAC_BLOCK_SIZE + SHA256_DIGEST_SIZE,
			       GFP_KERNEL | GFP_DMA);
		if (!pads) {
			err = -ENOMEM;
			goto err_unmap_digest;
		}
		memcpy(pads, op->ipad, AML_HMAC_BLOCK_SIZE);
		memcpy(pads + AML_HMAC_BLOCK_SIZE, op->opad, AML_HMAC_BLOCK_SIZE);
		phypads = dma_map_single(mc->dev, pads,
					 2 * AML_HMAC_BLOCK_SIZE + SHA256_DIGEST_SIZE,
					 DMA_TO_DEVICE);
		err = dma_mapping_error(mc->dev, phypads);
		if (err) {
			dev_err(mc->dev, "Cannot DMA map HMAC pads\n");
			goto err_free_pads;
		}

		desc = &mc->chanlist[flow].tl[tloffset++];
		memset(desc, 0, sizeof(*desc));
		desc->t_src = cpu_to_le32(phypads);
		desc->t_dst = cpu_to_le32(phydigest);
		v = (algt->blockmode << 20) | DESC_ENCRYPTION | DESC_OWN |
		    DESC_BEGIN | AML_HMAC_BLOCK_SIZE;
		if (!len)
			v |= DESC_END | DESC_LAST;
		desc->t_status = cpu_to_le32(v);
	}

	if (len) {
		int max_desc = algt->is_hmac ? (MAXDESC - 1) : MAXDESC;

		nents = sg_nents_for_len(req->src, len);
		if (nents <= 0 || nents > max_desc) {
			err = -EINVAL;
			goto err_unmap_pads;
		}

		nr_sgs = dma_map_sg(mc->dev, req->src, nents, DMA_TO_DEVICE);
		if (!nr_sgs || nr_sgs > max_desc) {
			dev_err(mc->dev, "Invalid SHA SG count %d\n", nr_sgs);
			err = -EINVAL;
			if (nr_sgs)
				dma_unmap_sg(mc->dev, req->src, nents,
					     DMA_TO_DEVICE);
			goto err_unmap_pads;
		}

		sg = req->src;
		while (sg && len) {
			todo = min(len, sg_dma_len(sg));
			if (todo > DESC_MAXLEN) {
				err = -EINVAL;
				dma_unmap_sg(mc->dev, req->src, nents,
					     DMA_TO_DEVICE);
				goto err_unmap_pads;
			}
			desc = &mc->chanlist[flow].tl[tloffset];
			memset(desc, 0, sizeof(*desc));
			desc->t_src = cpu_to_le32(sg_dma_address(sg));
			desc->t_dst = cpu_to_le32(phydigest);
			v = (algt->blockmode << 20) | DESC_ENCRYPTION |
			    DESC_OWN | todo;
			if (tloffset == 0)
				v |= DESC_BEGIN;
			len -= todo;
			if (!len)
				v |= DESC_END | DESC_LAST;
			desc->t_status = cpu_to_le32(v);
			tloffset++;
			sg = sg_next(sg);
		}
	}

	err = meson_hash_run_dma(mc, flow);
	if (nr_sgs)
		dma_unmap_sg(mc->dev, req->src, nents, DMA_TO_DEVICE);

	if (!err && algt->is_hmac) {
		/* Outer HMAC pass: H(opad || inner_digest) in one non-aliasing buffer */
		dma_sync_single_for_cpu(mc->dev, phydigest, AML_DIGEST_BUFSZ,
					DMA_FROM_DEVICE);
		dma_sync_single_for_cpu(mc->dev, phypads,
					2 * AML_HMAC_BLOCK_SIZE + SHA256_DIGEST_SIZE,
					DMA_TO_DEVICE);
		memcpy(pads + 2 * AML_HMAC_BLOCK_SIZE, digest, ds);
		dma_sync_single_for_device(mc->dev, phypads,
					   2 * AML_HMAC_BLOCK_SIZE + SHA256_DIGEST_SIZE,
					   DMA_TO_DEVICE);
		dma_sync_single_for_device(mc->dev, phydigest, AML_DIGEST_BUFSZ,
					   DMA_FROM_DEVICE);

		desc = &mc->chanlist[flow].tl[0];
		memset(desc, 0, sizeof(*desc));
		desc->t_src = cpu_to_le32(phypads + AML_HMAC_BLOCK_SIZE);
		desc->t_dst = cpu_to_le32(phydigest);
		desc->t_status = cpu_to_le32((algt->blockmode << 20) |
					     DESC_ENCRYPTION | DESC_OWN |
					     DESC_BEGIN | DESC_END | DESC_LAST |
					     (AML_HMAC_BLOCK_SIZE + ds));

		err = meson_hash_run_dma(mc, flow);
	}

err_unmap_pads:
	if (pads && !dma_mapping_error(mc->dev, phypads))
		dma_unmap_single(mc->dev, phypads,
				 2 * AML_HMAC_BLOCK_SIZE + SHA256_DIGEST_SIZE,
				 DMA_TO_DEVICE);
err_free_pads:
	kfree_sensitive(pads);
err_unmap_digest:
	dma_unmap_single(mc->dev, phydigest, AML_DIGEST_BUFSZ, DMA_FROM_DEVICE);
	if (!err && req->result)
		memcpy(req->result, digest, ds);
err_free:
	kfree_sensitive(digest);
	return err;
}

int meson_handle_hash_request(struct crypto_engine *engine, void *areq)
{
	struct ahash_request *req = container_of(areq, struct ahash_request, base);
	int err;

	err = meson_hash_hw_digest(req);
	local_bh_disable();
	crypto_finalize_hash_request(engine, req, err);
	local_bh_enable();

	return 0;
}

int meson_hash_setkey(struct crypto_ahash *tfm, const u8 *key,
		      unsigned int keylen)
{
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	struct meson_alg_template *algt =
		container_of(alg, struct meson_alg_template, alg.ahash.base);
	u8 kbuf[AML_HMAC_BLOCK_SIZE];
	int err, i;

	err = crypto_ahash_setkey(op->fallback_tfm, key, keylen);
	if (err)
		return err;

	memset(kbuf, 0, sizeof(kbuf));
	if (keylen <= AML_HMAC_BLOCK_SIZE) {
		memcpy(kbuf, key, keylen);
	} else {
		const char *base_alg = meson_hash_base_alg(algt->blockmode);
		struct crypto_shash *shash;

		if (!base_alg)
			return -EINVAL;
		shash = crypto_alloc_shash(base_alg, 0, 0);
		if (IS_ERR(shash))
			return PTR_ERR(shash);
		err = crypto_shash_tfm_digest(shash, key, keylen, kbuf);
		crypto_free_shash(shash);
		if (err)
			return err;
	}

	for (i = 0; i < AML_HMAC_BLOCK_SIZE; i++) {
		op->ipad[i] = kbuf[i] ^ 0x36;
		op->opad[i] = kbuf[i] ^ 0x5c;
	}
	memzero_explicit(kbuf, sizeof(kbuf));
	op->key_set = true;

	return 0;
}

int meson_hash_init(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	rctx->streaming = false;
	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	return crypto_ahash_init(&rctx->fallback_req);
}

int meson_hash_update(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	rctx->streaming = true;
	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	ahash_request_set_crypt(&rctx->fallback_req, req->src, NULL, req->nbytes);
	return crypto_ahash_update(&rctx->fallback_req);
}

int meson_hash_final(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	ahash_request_set_crypt(&rctx->fallback_req, NULL, req->result, 0);
	return crypto_ahash_final(&rctx->fallback_req);
}

int meson_hash_finup(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	if (!rctx->streaming && !meson_hash_need_fallback(req)) {
		int e = get_hash_engine_number(op->mc);

		rctx->flow = e;
		return crypto_transfer_hash_request_to_engine(op->mc->chanlist[e].engine,
							      req);
	}

	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	ahash_request_set_crypt(&rctx->fallback_req, req->src, req->result,
				req->nbytes);
	return crypto_ahash_finup(&rctx->fallback_req);
}

int meson_hash_digest(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);
	int e;

	if (meson_hash_need_fallback(req))
		return meson_hash_do_fallback_digest(req);

	e = get_hash_engine_number(op->mc);
	rctx->flow = e;
	return crypto_transfer_hash_request_to_engine(op->mc->chanlist[e].engine,
						      req);
}

int meson_hash_export(struct ahash_request *req, void *out)
{
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	return crypto_ahash_export(&rctx->fallback_req, out);
}

int meson_hash_import(struct ahash_request *req, const void *in)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct meson_hash_req_ctx *rctx = ahash_request_ctx(req);

	rctx->streaming = true;
	ahash_request_set_tfm(&rctx->fallback_req, op->fallback_tfm);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);
	return crypto_ahash_import(&rctx->fallback_req, in);
}

int meson_hash_init_tfm(struct crypto_ahash *tfm)
{
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	struct meson_alg_template *algt =
		container_of(alg, struct meson_alg_template, alg.ahash.base);
	const char *name = crypto_tfm_alg_name(crypto_ahash_tfm(tfm));

	memset(op, 0, sizeof(*op));
	op->mc = algt->mc;
	op->fallback_tfm = crypto_alloc_ahash(name, 0, CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(op->fallback_tfm)) {
		dev_err(op->mc->dev, "ERROR: Cannot allocate hash fallback for %s %ld\n",
			name, PTR_ERR(op->fallback_tfm));
		return PTR_ERR(op->fallback_tfm);
	}

	crypto_ahash_set_reqsize(tfm, sizeof(struct meson_hash_req_ctx) +
				 crypto_ahash_reqsize(op->fallback_tfm));
	return 0;
}

void meson_hash_exit_tfm(struct crypto_ahash *tfm)
{
	struct meson_hash_tfm_ctx *op = crypto_ahash_ctx(tfm);

	memzero_explicit(op->ipad, sizeof(op->ipad));
	memzero_explicit(op->opad, sizeof(op->opad));
	crypto_free_ahash(op->fallback_tfm);
}
