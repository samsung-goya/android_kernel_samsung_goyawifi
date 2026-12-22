// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell MMP/PXA Display Controller DRM/KMS driver
 */

#include <linux/aperture.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#include "mmp_drm.h"

static const struct drm_mode_config_funcs mmp_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Planes must be programmed after the CRTC is enabled: with its clocks gated
 * the register writes are lost and the layers stay off after DPMS or resume.
 */
static const struct drm_mode_config_helper_funcs mmp_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static int mmp_gem_dma_dumb_create(struct drm_file *file,
				   struct drm_device *drm,
				   struct drm_mode_create_dumb *args)
{
	unsigned int min_pitch = DIV_ROUND_UP(args->width * args->bpp, 8);

	/* Align stride to 64 bytes (16 pixels at 32 bpp) for DMA & GPU */
	args->pitch = roundup(min_pitch, 64);
	args->height = roundup(args->height, 4);

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(mmp_drm_fops);

static const struct drm_driver mmp_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &mmp_drm_fops,
	.name = "mmp",
	.desc = "Marvell MMP/PXA Display Controller DRM",
	.major = 1,
	.minor = 0,
	.patchlevel = 0,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(mmp_gem_dma_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int mmp_drm_bind(struct device *dev)
{
	struct mmp_drm *mmp = dev_get_drvdata(dev);
	struct drm_device *drm = &mmp->drm;
	struct drm_connector *connector;
	struct drm_bridge *bridge;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 16;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_width = 2048;
	drm->mode_config.max_height = 2048;
	drm->mode_config.funcs = &mmp_mode_config_funcs;
	drm->mode_config.helper_private = &mmp_mode_config_helpers;

	ret = component_bind_all(dev, drm);
	if (ret)
		return ret;

	if (!mmp->dsi || !mmp_dsi_is_attached(mmp->dsi)) {
		ret = -EPROBE_DEFER;
		goto err_unbind;
	}

	ret = mmp_crtc_init(mmp);
	if (ret)
		goto err_unbind;

	mmp->encoder.possible_crtcs = drm_crtc_mask(&mmp->crtc);
	ret = drm_simple_encoder_init(drm, &mmp->encoder,
				      DRM_MODE_ENCODER_DSI);
	if (ret)
		goto err_unbind;

	bridge = mmp_dsi_get_bridge(mmp->dsi);
	ret = drm_bridge_attach(&mmp->encoder, bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err_unbind;

	connector = drm_bridge_connector_init(drm, &mmp->encoder);
	if (IS_ERR(connector)) {
		ret = PTR_ERR(connector);
		goto err_unbind;
	}
	drm_connector_attach_encoder(connector, &mmp->encoder);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		goto err_unbind;

	ret = aperture_remove_all_conflicting_devices(mmp_drm_driver.name);
	if (ret)
		goto err_unbind;

	ret = devm_request_irq(dev, mmp->irq, mmp_crtc_irq_handler, 0,
			       dev_name(dev), mmp);
	if (ret) {
		dev_err(dev, "failed to request LCD IRQ: %d\n", ret);
		goto err_unbind;
	}

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll_fini;

	drm_client_setup(drm, NULL);

	return 0;

err_poll_fini:
	drm_kms_helper_poll_fini(drm);
err_unbind:
	component_unbind_all(dev, drm);
	return ret;
}

static void mmp_drm_unbind(struct device *dev)
{
	struct mmp_drm *mmp = dev_get_drvdata(dev);
	struct drm_device *drm = &mmp->drm;

	drm_dev_unregister(drm);
	drm_kms_helper_poll_fini(drm);
	drm_atomic_helper_shutdown(drm);
	component_unbind_all(dev, drm);
}

static const struct component_master_ops mmp_drm_master_ops = {
	.bind = mmp_drm_bind,
	.unbind = mmp_drm_unbind,
};

static int mmp_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct component_match *match = NULL;
	struct device_node *remote;
	struct mmp_drm *mmp;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret,
				     "failed to init reserved memory\n");

	mmp = devm_drm_dev_alloc(dev, &mmp_drm_driver, struct mmp_drm, drm);
	if (IS_ERR(mmp))
		return PTR_ERR(mmp);

	mmp->dev = dev;

	mmp->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mmp->regs))
		return PTR_ERR(mmp->regs);

	mmp->irq = platform_get_irq(pdev, 0);
	if (mmp->irq < 0)
		return mmp->irq;

	mmp->axi_clk = devm_clk_get(dev, "axi");
	if (IS_ERR(mmp->axi_clk))
		return dev_err_probe(dev, PTR_ERR(mmp->axi_clk),
				     "failed to get axi clock\n");

	mmp->disp_clk = devm_clk_get(dev, "disp");
	if (IS_ERR(mmp->disp_clk))
		return dev_err_probe(dev, PTR_ERR(mmp->disp_clk),
				     "failed to get disp clock\n");

	remote = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (!remote)
		return dev_err_probe(dev, -ENODEV,
				     "missing output remote endpoint\n");

	drm_of_component_match_add(dev, &match, component_compare_of, remote);
	of_node_put(remote);

	platform_set_drvdata(pdev, mmp);

	return component_master_add_with_match(dev, &mmp_drm_master_ops, match);
}

static void mmp_drm_remove(struct platform_device *pdev)
{
	component_master_del(&pdev->dev, &mmp_drm_master_ops);
	of_reserved_mem_device_release(&pdev->dev);
}

static void mmp_drm_shutdown(struct platform_device *pdev)
{
	struct mmp_drm *mmp = platform_get_drvdata(pdev);

	if (mmp)
		drm_atomic_helper_shutdown(&mmp->drm);
}

static int mmp_drm_suspend(struct device *dev)
{
	struct mmp_drm *mmp = dev_get_drvdata(dev);

	if (!mmp)
		return 0;

	return drm_mode_config_helper_suspend(&mmp->drm);
}

static int mmp_drm_resume(struct device *dev)
{
	struct mmp_drm *mmp = dev_get_drvdata(dev);

	if (!mmp)
		return 0;

	return drm_mode_config_helper_resume(&mmp->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mmp_drm_pm_ops, mmp_drm_suspend,
				mmp_drm_resume);

static const struct of_device_id mmp_drm_of_match[] = {
	{ .compatible = "marvell,pxa988-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmp_drm_of_match);

static struct platform_driver mmp_drm_platform_driver = {
	.probe = mmp_drm_probe,
	.remove = mmp_drm_remove,
	.shutdown = mmp_drm_shutdown,
	.driver = {
		.name = "mmp-drm",
		.of_match_table = mmp_drm_of_match,
		.pm = pm_sleep_ptr(&mmp_drm_pm_ops),
	},
};

static struct platform_driver * const mmp_drivers[] = {
	&mmp_dsi_driver,
	&mmp_drm_platform_driver,
};

static int __init mmp_drm_init(void)
{
	return platform_register_drivers(mmp_drivers, ARRAY_SIZE(mmp_drivers));
}
module_init(mmp_drm_init);

static void __exit mmp_drm_exit(void)
{
	platform_unregister_drivers(mmp_drivers, ARRAY_SIZE(mmp_drivers));
}
module_exit(mmp_drm_exit);

MODULE_DESCRIPTION("Marvell MMP/PXA Display Controller and MIPI DSI DRM Driver");
MODULE_LICENSE("GPL");
