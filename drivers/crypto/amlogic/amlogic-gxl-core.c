// SPDX-License-Identifier: GPL-2.0
/*
 * amlgoic-core.c - hardware cryptographic offloader for Amlogic GXL SoC
 *
 * Copyright (C) 2018-2019 Corentin Labbe <clabbe@baylibre.com>
 *
 * Core file which registers crypto algorithms supported by the hardware.
 */

#include <crypto/engine.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>

#include "amlogic-gxl.h"

static irqreturn_t meson_irq_handler(int irq, void *data)
{
	struct meson_dev *mc = (struct meson_dev *)data;
	int flow;
	u32 p;

	for (flow = 0; flow < mc->flow_cnt; flow++) {
		if (mc->chanlist[flow].irq == irq) {
			p = readl(mc->base + ((mc->pdata->status_reg + flow) << 2));
			if (p) {
				writel_relaxed(mc->pdata->status_ack,
					       mc->base + ((mc->pdata->status_reg + flow) << 2));
				mc->chanlist[flow].status = p;
				complete(&mc->chanlist[flow].complete);
				return IRQ_HANDLED;
			}
			dev_err_ratelimited(mc->dev, "%s %d Got irq for flow %d but ctrl is empty\n", __func__, irq, flow);
			return IRQ_NONE;
		}
	}

	dev_err_ratelimited(mc->dev, "%s %d from unknown irq\n", __func__, irq);
	return IRQ_NONE;
}

static struct meson_alg_template mc_algs[] = {
{
	.type = CRYPTO_ALG_TYPE_SKCIPHER,
	.blockmode = MESON_OPMODE_CBC,
	.alg.skcipher.base = {
		.base = {
			.cra_name = "cbc(aes)",
			.cra_driver_name = "cbc-aes-gxl",
			.cra_blocksize = AES_BLOCK_SIZE,
			.cra_flags = CRYPTO_ALG_TYPE_SKCIPHER |
				CRYPTO_ALG_ASYNC | CRYPTO_ALG_ALLOCATES_MEMORY |
				CRYPTO_ALG_NEED_FALLBACK,
			.cra_ctxsize = sizeof(struct meson_cipher_tfm_ctx),
			.cra_module = THIS_MODULE,
			.cra_alignmask = 0xf,
			.cra_init = meson_cipher_init,
			.cra_exit = meson_cipher_exit,
		},
		.min_keysize	= AES_MIN_KEY_SIZE,
		.max_keysize	= AES_MAX_KEY_SIZE,
		.ivsize		= AES_BLOCK_SIZE,
		.setkey		= meson_aes_setkey,
		.encrypt	= meson_skencrypt,
		.decrypt	= meson_skdecrypt,
	},
	.alg.skcipher.op = {
		.do_one_request = meson_handle_cipher_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_SKCIPHER,
	.blockmode = MESON_OPMODE_ECB,
	.alg.skcipher.base = {
		.base = {
			.cra_name = "ecb(aes)",
			.cra_driver_name = "ecb-aes-gxl",
			.cra_blocksize = AES_BLOCK_SIZE,
			.cra_flags = CRYPTO_ALG_TYPE_SKCIPHER |
				CRYPTO_ALG_ASYNC | CRYPTO_ALG_ALLOCATES_MEMORY |
				CRYPTO_ALG_NEED_FALLBACK,
			.cra_ctxsize = sizeof(struct meson_cipher_tfm_ctx),
			.cra_module = THIS_MODULE,
			.cra_alignmask = 0xf,
			.cra_init = meson_cipher_init,
			.cra_exit = meson_cipher_exit,
		},
		.min_keysize	= AES_MIN_KEY_SIZE,
		.max_keysize	= AES_MAX_KEY_SIZE,
		.setkey		= meson_aes_setkey,
		.encrypt	= meson_skencrypt,
		.decrypt	= meson_skdecrypt,
	},
	.alg.skcipher.op = {
		.do_one_request = meson_handle_cipher_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_SKCIPHER,
	.blockmode = MESON_OPMODE_CTR,
	.alg.skcipher.base = {
		.base = {
			.cra_name = "ctr(aes)",
			.cra_driver_name = "ctr-aes-gxl",
			.cra_blocksize = 1,
			.cra_flags = CRYPTO_ALG_TYPE_SKCIPHER |
				CRYPTO_ALG_ASYNC | CRYPTO_ALG_ALLOCATES_MEMORY |
				CRYPTO_ALG_NEED_FALLBACK,
			.cra_ctxsize = sizeof(struct meson_cipher_tfm_ctx),
			.cra_module = THIS_MODULE,
			.cra_alignmask = 0xf,
			.cra_init = meson_cipher_init,
			.cra_exit = meson_cipher_exit,
		},
		.min_keysize	= AES_MIN_KEY_SIZE,
		.max_keysize	= AES_MAX_KEY_SIZE,
		.ivsize		= AES_BLOCK_SIZE,
		.chunksize	= AES_BLOCK_SIZE,
		.setkey		= meson_aes_setkey,
		.encrypt	= meson_skencrypt,
		.decrypt	= meson_skdecrypt,
	},
	.alg.skcipher.op = {
		.do_one_request = meson_handle_cipher_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_SKCIPHER,
	.blockmode = MESON_OPMODE_CBC,
	.alg.skcipher.base = {
		.base = {
			.cra_name = "cbc(des3_ede)",
			.cra_driver_name = "cbc-des3_ede-gxl",
			.cra_blocksize = DES3_EDE_BLOCK_SIZE,
			.cra_flags = CRYPTO_ALG_TYPE_SKCIPHER |
				CRYPTO_ALG_ASYNC | CRYPTO_ALG_ALLOCATES_MEMORY |
				CRYPTO_ALG_NEED_FALLBACK,
			.cra_ctxsize = sizeof(struct meson_cipher_tfm_ctx),
			.cra_module = THIS_MODULE,
			.cra_alignmask = 0x7,
			.cra_init = meson_cipher_init,
			.cra_exit = meson_cipher_exit,
		},
		.min_keysize	= DES3_EDE_KEY_SIZE,
		.max_keysize	= DES3_EDE_KEY_SIZE,
		.ivsize		= DES3_EDE_BLOCK_SIZE,
		.setkey		= meson_des3_setkey,
		.encrypt	= meson_skencrypt,
		.decrypt	= meson_skdecrypt,
	},
	.alg.skcipher.op = {
		.do_one_request = meson_handle_cipher_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_SKCIPHER,
	.blockmode = MESON_OPMODE_ECB,
	.alg.skcipher.base = {
		.base = {
			.cra_name = "ecb(des3_ede)",
			.cra_driver_name = "ecb-des3_ede-gxl",
			.cra_blocksize = DES3_EDE_BLOCK_SIZE,
			.cra_flags = CRYPTO_ALG_TYPE_SKCIPHER |
				CRYPTO_ALG_ASYNC | CRYPTO_ALG_ALLOCATES_MEMORY |
				CRYPTO_ALG_NEED_FALLBACK,
			.cra_ctxsize = sizeof(struct meson_cipher_tfm_ctx),
			.cra_module = THIS_MODULE,
			.cra_alignmask = 0x7,
			.cra_init = meson_cipher_init,
			.cra_exit = meson_cipher_exit,
		},
		.min_keysize	= DES3_EDE_KEY_SIZE,
		.max_keysize	= DES3_EDE_KEY_SIZE,
		.setkey		= meson_des3_setkey,
		.encrypt	= meson_skencrypt,
		.decrypt	= meson_skdecrypt,
	},
	.alg.skcipher.op = {
		.do_one_request = meson_handle_cipher_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA1,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA1_DIGEST_SIZE,
			.statesize = sizeof(struct sha1_state),
			.base = {
				.cra_name = "sha1",
				.cra_driver_name = "sha1-gxl",
				.cra_blocksize = SHA1_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA224,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA224_DIGEST_SIZE,
			.statesize = sizeof(struct sha256_state),
			.base = {
				.cra_name = "sha224",
				.cra_driver_name = "sha224-gxl",
				.cra_blocksize = SHA224_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA256,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA256_DIGEST_SIZE,
			.statesize = sizeof(struct sha256_state),
			.base = {
				.cra_name = "sha256",
				.cra_driver_name = "sha256-gxl",
				.cra_blocksize = SHA256_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA1,
	.is_hmac = true,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.setkey = meson_hash_setkey,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA1_DIGEST_SIZE,
			.statesize = sizeof(struct sha1_state),
			.base = {
				.cra_name = "hmac(sha1)",
				.cra_driver_name = "hmac-sha1-gxl",
				.cra_blocksize = SHA1_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA224,
	.is_hmac = true,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.setkey = meson_hash_setkey,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA224_DIGEST_SIZE,
			.statesize = sizeof(struct sha256_state),
			.base = {
				.cra_name = "hmac(sha224)",
				.cra_driver_name = "hmac-sha224-gxl",
				.cra_blocksize = SHA224_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
{
	.type = CRYPTO_ALG_TYPE_AHASH,
	.blockmode = MODE_SHA256,
	.is_hmac = true,
	.alg.ahash.base = {
		.init = meson_hash_init,
		.update = meson_hash_update,
		.final = meson_hash_final,
		.finup = meson_hash_finup,
		.digest = meson_hash_digest,
		.export = meson_hash_export,
		.import = meson_hash_import,
		.setkey = meson_hash_setkey,
		.init_tfm = meson_hash_init_tfm,
		.exit_tfm = meson_hash_exit_tfm,
		.halg = {
			.digestsize = SHA256_DIGEST_SIZE,
			.statesize = sizeof(struct sha256_state),
			.base = {
				.cra_name = "hmac(sha256)",
				.cra_driver_name = "hmac-sha256-gxl",
				.cra_blocksize = SHA256_BLOCK_SIZE,
				.cra_flags = CRYPTO_ALG_TYPE_AHASH |
					CRYPTO_ALG_ASYNC |
					CRYPTO_ALG_ALLOCATES_MEMORY |
					CRYPTO_ALG_NEED_FALLBACK,
				.cra_ctxsize = sizeof(struct meson_hash_tfm_ctx),
				.cra_module = THIS_MODULE,
			},
		},
	},
	.alg.ahash.op = {
		.do_one_request = meson_handle_hash_request,
	},
},
};

static int meson_debugfs_show(struct seq_file *seq, void *v)
{
	struct meson_dev *mc __maybe_unused = seq->private;
	int i;

	for (i = 0; i < mc->flow_cnt; i++)
		seq_printf(seq, "Channel %d: nreq %lu\n", i,
#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
			   mc->chanlist[i].stat_req);
#else
			   0ul);
#endif

	for (i = 0; i < ARRAY_SIZE(mc_algs); i++) {
		switch (mc_algs[i].type) {
		case CRYPTO_ALG_TYPE_SKCIPHER:
			seq_printf(seq, "%s %s %lu %lu\n",
				   mc_algs[i].alg.skcipher.base.base.cra_driver_name,
				   mc_algs[i].alg.skcipher.base.base.cra_name,
#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
				   mc_algs[i].stat_req, mc_algs[i].stat_fb);
#else
				   0ul, 0ul);
#endif
			break;
		case CRYPTO_ALG_TYPE_AHASH:
			seq_printf(seq, "%s %s %lu %lu\n",
				   mc_algs[i].alg.ahash.base.halg.base.cra_driver_name,
				   mc_algs[i].alg.ahash.base.halg.base.cra_name,
#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
				   mc_algs[i].stat_req, mc_algs[i].stat_fb);
#else
				   0ul, 0ul);
#endif
			break;
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(meson_debugfs);

static void meson_free_chanlist(struct meson_dev *mc, int i)
{
	while (i >= 0) {
		crypto_engine_exit(mc->chanlist[i].engine);
		if (mc->chanlist[i].tl)
			dma_free_coherent(mc->dev, sizeof(struct meson_desc) * MAXDESC,
					  mc->chanlist[i].tl,
					  mc->chanlist[i].t_phy);
		i--;
	}
}

/*
 * Allocate the channel list structure
 */
static int meson_allocate_chanlist(struct meson_dev *mc)
{
	int i, err;

	mc->chanlist = devm_kzalloc_objs(mc->dev, struct meson_flow, mc->flow_cnt);
	if (!mc->chanlist)
		return -ENOMEM;

	for (i = 0; i < mc->flow_cnt; i++) {
		init_completion(&mc->chanlist[i].complete);

		mc->chanlist[i].engine = crypto_engine_alloc_init(mc->dev, true);
		if (!mc->chanlist[i].engine) {
			dev_err(mc->dev, "Cannot allocate engine\n");
			i--;
			err = -ENOMEM;
			goto error_engine;
		}
		err = crypto_engine_start(mc->chanlist[i].engine);
		if (err) {
			dev_err(mc->dev, "Cannot start engine\n");
			goto error_engine;
		}
		mc->chanlist[i].tl = dma_alloc_coherent(mc->dev,
							sizeof(struct meson_desc) * MAXDESC,
							&mc->chanlist[i].t_phy,
							GFP_KERNEL);
		if (!mc->chanlist[i].tl) {
			err = -ENOMEM;
			goto error_engine;
		}
	}
	return 0;
error_engine:
	meson_free_chanlist(mc, i);
	return err;
}

static int meson_register_algs(struct meson_dev *mc)
{
	int err, i;

	for (i = 0; i < ARRAY_SIZE(mc_algs); i++) {
		mc_algs[i].mc = mc;
		switch (mc_algs[i].type) {
		case CRYPTO_ALG_TYPE_SKCIPHER:
			mc_algs[i].alg.skcipher.base.base.cra_priority = mc->pdata->priority;
			err = crypto_engine_register_skcipher(&mc_algs[i].alg.skcipher);
			if (err) {
				dev_err(mc->dev, "Fail to register %s\n",
					mc_algs[i].alg.skcipher.base.base.cra_name);
				mc_algs[i].mc = NULL;
				return err;
			}
			break;
		case CRYPTO_ALG_TYPE_AHASH:
			mc_algs[i].alg.ahash.base.halg.base.cra_priority = mc->pdata->priority;
			err = crypto_engine_register_ahash(&mc_algs[i].alg.ahash);
			if (err) {
				dev_err(mc->dev, "Fail to register %s\n",
					mc_algs[i].alg.ahash.base.halg.base.cra_name);
				mc_algs[i].mc = NULL;
				return err;
			}
			break;
		}
	}

	return 0;
}

static void meson_unregister_algs(struct meson_dev *mc)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mc_algs); i++) {
		if (!mc_algs[i].mc)
			continue;
		switch (mc_algs[i].type) {
		case CRYPTO_ALG_TYPE_SKCIPHER:
			crypto_engine_unregister_skcipher(&mc_algs[i].alg.skcipher);
			break;
		case CRYPTO_ALG_TYPE_AHASH:
			crypto_engine_unregister_ahash(&mc_algs[i].alg.ahash);
			break;
		}
	}
}

static int meson_crypto_probe(struct platform_device *pdev)
{
	struct meson_dev *mc;
	int err, i;

	mc = devm_kzalloc_obj(&pdev->dev, *mc);
	if (!mc)
		return -ENOMEM;

	mc->dev = &pdev->dev;
	platform_set_drvdata(pdev, mc);

	mc->pdata = of_device_get_match_data(&pdev->dev);
	if (!mc->pdata)
		return -EINVAL;

	mc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mc->base))
		return PTR_ERR(mc->base);

	/* GXL only: later SoCs' engine runs from clk81, which is always on */
	mc->busclk = devm_clk_get_optional_enabled(&pdev->dev, "blkmv");
	if (IS_ERR(mc->busclk)) {
		err = PTR_ERR(mc->busclk);
		dev_err(&pdev->dev, "Cannot get/enable core clock err=%d\n", err);
		return err;
	}

	/* one interrupt per flow: two on GXL, one on G12A and later */
	mc->flow_cnt = platform_irq_count(pdev);
	if (mc->flow_cnt <= 0)
		return mc->flow_cnt ? mc->flow_cnt : -ENODEV;

	err = meson_allocate_chanlist(mc);
	if (err)
		return err;

	for (i = 0; i < mc->flow_cnt; i++) {
		mc->chanlist[i].irq = platform_get_irq(pdev, i);
		if (mc->chanlist[i].irq < 0) {
			err = mc->chanlist[i].irq;
			goto error_chanlist;
		}

		err = devm_request_irq(&pdev->dev, mc->chanlist[i].irq,
				       meson_irq_handler, 0, "gxl-crypto", mc);
		if (err < 0) {
			dev_err(mc->dev, "Cannot request IRQ for flow %d\n", i);
			goto error_chanlist;
		}
	}

	err = meson_register_algs(mc);
	if (err)
		goto error_alg;

	if (IS_ENABLED(CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG)) {
		struct dentry *dbgfs_dir;

		dbgfs_dir = debugfs_create_dir("gxl-crypto", NULL);
		debugfs_create_file("stats", 0444, dbgfs_dir, mc, &meson_debugfs_fops);

#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
		mc->dbgfs_dir = dbgfs_dir;
#endif
	}

	return 0;
error_alg:
	meson_unregister_algs(mc);
error_chanlist:
	meson_free_chanlist(mc, mc->flow_cnt - 1);
	return err;
}

static void meson_crypto_remove(struct platform_device *pdev)
{
	struct meson_dev *mc = platform_get_drvdata(pdev);

#ifdef CONFIG_CRYPTO_DEV_AMLOGIC_GXL_DEBUG
	debugfs_remove_recursive(mc->dbgfs_dir);
#endif

	meson_unregister_algs(mc);

	meson_free_chanlist(mc, mc->flow_cnt - 1);
}

static const struct meson_pdata meson_gxl_pdata = {
	.descs_reg = 0x0,
	.status_reg = 0x4,
	.status_ack = 0xf,
	.keyiv_desc_len = 16,
	.has_aes192 = true,
	.ctr_iv_swap = true,
	.priority = 400,
};

/*
 * Below the CPU's AES instructions (aes-ce, 300): they are faster, and the
 * engine is for a user that asks for it by its driver name.
 */
static const struct meson_pdata meson_g12a_pdata = {
	.descs_reg = 0x0,
	.status_reg = 0x8,
	.status_ack = 0xffff,
	.status_err = 0xfff2,
	.keyiv_desc_len = 48,
	.has_aes192 = false,
	.ctr_iv_swap = true,
	.priority = 150,
};

static const struct of_device_id meson_crypto_of_match_table[] = {
	{ .compatible = "amlogic,gxl-crypto", .data = &meson_gxl_pdata },
	{ .compatible = "amlogic,g12a-crypto", .data = &meson_g12a_pdata },
	{}
};
MODULE_DEVICE_TABLE(of, meson_crypto_of_match_table);

static struct platform_driver meson_crypto_driver = {
	.probe		 = meson_crypto_probe,
	.remove		 = meson_crypto_remove,
	.driver		 = {
		.name		   = "gxl-crypto",
		.of_match_table	= meson_crypto_of_match_table,
	},
};

module_platform_driver(meson_crypto_driver);

MODULE_DESCRIPTION("Amlogic GXL cryptographic offloader");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Corentin Labbe <clabbe@baylibre.com>");
