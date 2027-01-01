// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9810 DECON-F and DPP atomic scanout.
 *
 * The initial port takes over the command-mode DSIM and panel configuration
 * left by the bootloader. DECON owns the TE trigger and blends up to six
 * windows. Each shows a layer that a DPP fetches directly, two of which can
 * scale it and read the GPU's compressed buffers. Register definitions follow
 * the Exynos 9810 Samsung DECON/DPP CAL headers.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#include "exynos9810-dpp-coef.h"
#include "exynos9810-dsim-panel.h"

#define DECON_GLOBAL_CONTROL		0x0000
#define  DECON_CMD_MODE			BIT(8)
#define  DECON_IDLE			BIT(5)
#define  DECON_ENABLED			GENMASK(1, 0)
#define DECON_INTERRUPT_ENABLE		0x0040
#define  DECON_FRAME_DONE		BIT(13)
#define  DECON_FRAME_START		BIT(12)
#define  DECON_IRQ_ENABLE		BIT(0)
#define DECON_INTERRUPT_PENDING		0x004c
#define DECON_SHADOW_UPDATE		0x0060
#define  DECON_UPDATE_GLOBAL		BIT(31)
#define  DECON_UPDATE_WINDOWS		GENMASK(5, 0)
#define DECON_OUTFIFO_DATA_ORDER	0x0130
#define  DECON_PIXEL_ORDER		GENMASK(6, 4)
#define DECON_TRIGGER_CONTROL		0x0070
#define  DECON_HW_TRIGGER_MASK		BIT(4)
#define  DECON_HW_TRIGGER_ENABLE	BIT(0)
#define DECON_BACKGROUND_SIZE		0x0200
#define DECON_BACKGROUND_COLOR(n)	(0x0208 + (n) * 4)
#define DECON_WINDOW_ENABLE		0x0214
#define  DECON_WINDOW_EN(win)		BIT(4 * (win))
#define DECON_WINDOW_CHANNEL		0x0218
#define  DECON_WINDOW_CH(win, ch)	((ch) << (4 * (win)))
#define DECON_CRC_DATA			0x0280
#define  DECON_CRC_DSIM0		GENMASK(15, 0)
#define DECON_CRC_CONTROL		0x028c
#define  DECON_CRC_COLOR		GENMASK(17, 16)
#define  DECON_CRC_START		BIT(0)
#define WINDOW_BLEND(win)		(0x1000 + (win) * 0x30)
#define  WINDOW_ALPHA0			GENMASK(23, 16)
#define  WINDOW_FUNCTION		GENMASK(11, 8)
#define   WINDOW_COPY			1
#define   WINDOW_USER_DEFINED		0xd
/* what ALPHA_MULT multiplies ALPHA0 with: the alpha of the pixel */
#define  WINDOW_ALPHA_MULT_PIXEL	2
#define WINDOW_FACTORS(win)		(0x1004 + (win) * 0x30)
#define  WINDOW_FG_COLOR		GENMASK(27, 24)
#define  WINDOW_BG_COLOR		GENMASK(19, 16)
#define  WINDOW_FG_ALPHA		GENMASK(11, 8)
#define  WINDOW_BG_ALPHA		GENMASK(3, 0)
#define WINDOW_START(win)		(0x1008 + (win) * 0x30)
#define WINDOW_END(win)			(0x100c + (win) * 0x30)
#define WINDOW_START_TIME(win)		(0x1018 + (win) * 0x30)

/* The DMA block has registers for all layers, and a page for each. */
#define DMA_QOS_LUT0			0x0070
#define DMA_QOS_LUT1			0x0078
#define  DMA_QOS_DEFAULT		0x44444444
/* clocks to wait for a stuck AFBC decoder: 1 ms of the DISP clock */
#define DMA_RECOVERY_TIME		0x0080
#define  DMA_RECOVERY_DEFAULT		640000
#define DMA_PAGE(n)			(0x1000 * ((n) + 1))

#define IDMA_CONTROL			0x0000
#define  IDMA_SRAM_CLOCK_GATE		BIT(9)
#define IDMA_IRQ			0x0004
#define  IDMA_AFBC_TIMEOUT		BIT(23)
#define  IDMA_AFBC_RECOVERY		BIT(22)
#define  IDMA_CONFIG_ERROR		BIT(21)
#define  IDMA_READ_ERROR		BIT(19)
#define  IDMA_DEADLOCK			BIT(17)
#define  IDMA_ERRORS			(IDMA_AFBC_TIMEOUT | IDMA_AFBC_RECOVERY | \
					 IDMA_CONFIG_ERROR | IDMA_READ_ERROR | IDMA_DEADLOCK)
#define IDMA_INPUT_CONTROL		0x0008
#define  IDMA_PIXEL_FORMAT		GENMASK(15, 11)
#define  IDMA_ROTATION			GENMASK(10, 8)
#define  IDMA_AFBC			BIT(7)
#define  IDMA_BLOCK			BIT(3)
#define IDMA_OUTPUT_CONTROL		0x000c
#define  IDMA_FRAME_ALPHA		GENMASK(31, 24)
#define IDMA_SOURCE_SIZE		0x0010
#define  IDMA_SOURCE_WIDTH		GENMASK(15, 0)
#define  IDMA_SOURCE_HEIGHT		GENMASK(29, 16)
#define IDMA_SOURCE_OFFSET		0x0014
#define IDMA_IMAGE_SIZE			0x0018
#define IDMA_BASE_ADDRESS		0x0040
#define IDMA_BASE_ADDRESS_C		0x0044
#define IDMA_DYNAMIC_GATING		0x0058
#define IDMA_RECOVERY			0x005c
#define  IDMA_RECOVERY_ENABLE		BIT(0)

#define DPP_PAGE(n)			(0x1000 * (n))
#define DPP_CONTROL			0x0000
#define  DPP_CLOCK_GATES		GENMASK(10, 8)
#define DPP_IRQ				0x0004
#define  DPP_CONFIG_ERROR		BIT(21)
#define DPP_INPUT_CONTROL		0x0008
#define  DPP_PIXEL_ALPHA		BIT(3)
#define  DPP_PIXEL_FORMAT		GENMASK(2, 0)
#define DPP_IMAGE_SIZE			0x0018
#define DPP_SCALED_SIZE			0x002c
#define DPP_H_RATIO			0x0044
#define DPP_V_RATIO			0x0048
/* x is the component: 0 for Y or RGB, 1 for chroma */
#define DPP_H_COEF(phase, tap, x)	(0x0290 + (phase) * 4 + (tap) * 0x24 + (x) * 0x200)
#define DPP_V_COEF(phase, tap, x)	(0x0200 + (phase) * 4 + (tap) * 0x24 + (x) * 0x200)
#define DPP_H_START(x)			(0x05b0 + (x) * 8)
#define DPP_V_START(x)			(0x05b4 + (x) * 8)
#define DPP_DYNAMIC_GATING		0x0a54
#define  DPP_ONE			BIT(20)

#define DSIM_INTSRC			0x0050
#define  DSIM_FIFO_OVERFLOW		BIT(27)
#define  DSIM_INVALID_SFR		BIT(23)
#define  DSIM_ABNORMAL_CMD		BIT(22)
#define  DSIM_UNDERRUN			BIT(19)
#define  DSIM_ERRORS			(DSIM_FIFO_OVERFLOW | DSIM_INVALID_SFR | \
					 DSIM_ABNORMAL_CMD | DSIM_UNDERRUN)

#define PANEL_WIDTH			1440
#define PANEL_HEIGHT			2960
#define PANEL_REFRESH			60

/* No layer can be smaller than this, on either side of the scaler. */
#define LAYER_MIN_SIZE			16
#define LAYER_MAX_SIZE			4096

/* AFBC: 16 bytes for each block of 16x16 pixels come first, then the blocks */
#define AFBC_BLOCK			16
#define AFBC_HEADER_ALIGN		128

/* Blend factors: what a colour or an alpha is multiplied with */
enum window_factor {
	FACTOR_ONE = 1,
	FACTOR_PIXEL_ALPHA = 2,
	FACTOR_1_MINUS_PIXEL_ALPHA = 3,
	FACTOR_ALPHA0 = 6,
	FACTOR_1_MINUS_ALPHA0 = 7,
	FACTOR_ALPHA_MULT = 0xa,
	FACTOR_1_MINUS_ALPHA_MULT = 0xb,
};

/*
 * In the order of their register pages. G0 and VG0 share a port to memory, as
 * do G1 and VG1, and VGF0 and VGF1.
 */
static const struct decon_layer {
	const char *name;
	u8 channel;	/* DECON input */
	bool scaler;	/* and AFBC decoder */
} layers[] = {
	{ "G0", 5 },
	{ "G1", 3 },
	{ "VG0", 0 },
	{ "VG1", 4 },
	{ "VGF0", 1, true },
	{ "VGF1", 2, true },
};

#define NUM_LAYERS			ARRAY_SIZE(layers)

struct decon_plane {
	struct drm_plane base;
	const struct decon_layer *layer;
	void __iomem *dma;
	void __iomem *dpp;
	/* the filters the scaler has, or -1 */
	int h_filter, v_filter;
};

#define to_decon_plane(p)		container_of(p, struct decon_plane, base)

struct exynos9810_decon {
	struct drm_device drm;
	struct drm_crtc crtc;
	struct drm_connector connector;
	void __iomem *decon;
	void __iomem *dma;
	void __iomem *dpp;
	void __iomem *dsim;
	struct decon_plane *planes[NUM_LAYERS];
	struct exynos9810_panel *panel;
	/* Serialize TE gating and the pending flip against the frame-done IRQ. */
	spinlock_t lock;
	struct drm_pending_vblank_event *event;
	bool active;
	bool frame_start_irq;
	/* frame checksums for the debugfs crc interface */
	u32 crc;
	u32 next_addr, scan_addr;
	unsigned int errors;
	struct clk *fabric_clk[3];
	/* The minimum MIF rate asked for, and what the last flip, by mif_commit, needs. */
	struct mutex mif_lock;
	unsigned long mif_rate, mif_needed;
	const struct drm_atomic_commit *mif_commit;
};

/*
 * The display path (DPU -> DISP bus -> INT -> MIF -> DRAM) has no devfreq
 * consumer yet, so hold the stock display boot rates while the CRTC is on.
 * Rates are those S-Boot/the vendor kernel use for a 1440x2960 command-mode panel.
 */
static const char * const fabric_names[3] = { "mif", "int", "disp" };
/*
 * MIF is only a minimum, shared with others, and released while the display is
 * off. It depends on the layers, see decon_mif_rate().
 */
static const unsigned long fabric_rates[3] = { 676000000, 667000000, 640000000 };
static const unsigned long mif_rates[] = { 676000000, 1014000000, 1352000000, 1794000000 };

static const struct drm_display_mode panel_mode = {
	/* S6E3HA8 star2: HBP/HFP/HSA 2/2/2 and VBP/VFP/VSA 15/3/1. */
	DRM_MODE("1440x2960", DRM_MODE_TYPE_DRIVER, 258458,
		 PANEL_WIDTH, PANEL_WIDTH + 2, PANEL_WIDTH + 4, PANEL_WIDTH + 6, 0,
		 PANEL_HEIGHT, PANEL_HEIGHT + 3, PANEL_HEIGHT + 4, PANEL_HEIGHT + 19, 0, 0),
	.width_mm = 69,
	.height_mm = 142,
};

static const u32 formats[] = {
	DRM_FORMAT_ARGB8888, DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XRGB8888, DRM_FORMAT_XBGR8888,
};

static const u64 modifiers[] = { DRM_FORMAT_MOD_LINEAR, DRM_FORMAT_MOD_INVALID };

/* the decoder does not know the lossless colour transform (YTR) */
static const u64 afbc_modifiers[] = {
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 | AFBC_FORMAT_MOD_SPARSE),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static u32 idma_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_ABGR8888:
		return 1;
	case DRM_FORMAT_XRGB8888:
		return 4;
	case DRM_FORMAT_XBGR8888:
		return 5;
	default:
		return 0;
	}
}

static int decon_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &panel_mode);
}

static const struct drm_connector_helper_funcs connector_helpers = {
	.get_modes = decon_get_modes,
};

static const struct drm_connector_funcs connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* The part of the buffer to fetch: whole pixels, though the scaler may start within one. */
static struct drm_rect decon_fetch_rect(const struct drm_plane_state *state)
{
	return (struct drm_rect){
		.x1 = state->src.x1 >> 16,
		.y1 = state->src.y1 >> 16,
		.x2 = DIV_ROUND_UP(state->src.x2, 1 << 16),
		.y2 = DIV_ROUND_UP(state->src.y2, 1 << 16),
	};
}

static u32 decon_fb_addr(struct drm_framebuffer *fb)
{
	return lower_32_bits(drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0]);
}

static int decon_plane_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	const struct decon_layer *layer = to_decon_plane(plane)->layer;
	int width, height, fetch_width, fetch_height;
	struct drm_crtc_state *crtc;
	struct drm_rect fetch;
	u32 pitch;
	int ret;

	if (!new->crtc)
		return 0;

	crtc = drm_atomic_get_new_crtc_state(state, new->crtc);
	ret = drm_atomic_helper_check_plane_state(new, crtc,
						  layer->scaler ? DRM_PLANE_NO_SCALING / 8 :
								  DRM_PLANE_NO_SCALING,
						  layer->scaler ? DRM_PLANE_NO_SCALING * 2 :
								  DRM_PLANE_NO_SCALING,
						  true, false);
	if (ret || !new->visible)
		return ret;

	fetch = decon_fetch_rect(new);
	fetch_width = drm_rect_width(&fetch);
	fetch_height = drm_rect_height(&fetch);
	width = drm_rect_width(&new->dst);
	height = drm_rect_height(&new->dst);
	if (min(width, height) < LAYER_MIN_SIZE ||
	    min(fetch_width, fetch_height) < LAYER_MIN_SIZE ||
	    max(fetch_width, fetch_height) > LAYER_MAX_SIZE)
		return -EINVAL;

	if (layer->scaler) {
		if (fetch_width > 2 * width || fetch_height > 2 * height)
			return -EINVAL;
	} else if (((new->src.x1 | new->src.y1) & 0xffff) ||
		   fetch_width != width || fetch_height != height) {
		return -EINVAL;
	}

	pitch = new->fb->pitches[0];
	if (!IS_ALIGNED(pitch, drm_is_afbc(new->fb->modifier) ? AFBC_BLOCK * 4 : 4) ||
	    pitch / 4 > FIELD_MAX(IDMA_SOURCE_WIDTH) ||
	    !IS_ALIGNED(decon_fb_addr(new->fb), 16))
		return -EINVAL;

	return 0;
}

static void decon_plane_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	/* The layers are programmed with the CRTC flush so TE gating covers them. */
}

static const struct drm_plane_helper_funcs plane_helpers = {
	.atomic_check = decon_plane_check,
	.atomic_update = decon_plane_update,
};

static const struct drm_plane_funcs plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static void decon_trigger(struct exynos9810_decon *ctx, bool enable)
{
	u32 val = readl(ctx->decon + DECON_TRIGGER_CONTROL);

	if (enable)
		val = (val & ~DECON_HW_TRIGGER_MASK) | DECON_HW_TRIGGER_ENABLE;
	else
		val |= DECON_HW_TRIGGER_MASK;

	writel(val, ctx->decon + DECON_TRIGGER_CONTROL);
}

static void decon_send_event(struct drm_crtc *crtc, struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	if (!event)
		return;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

/*
 * The hardware latches these whether or not their interrupt is enabled. A frame
 * with an error went to the panel damaged, and the panel shows it until the next.
 */
static void decon_check_errors(struct exynos9810_decon *ctx)
{
	u32 dsim = 0, dma[NUM_LAYERS], dpp[NUM_LAYERS], bad = 0;
	int i;

	if (ctx->dsim)
		dsim = readl(ctx->dsim + DSIM_INTSRC) & DSIM_ERRORS;
	for (i = 0; i < NUM_LAYERS; i++) {
		dma[i] = readl(ctx->planes[i]->dma + IDMA_IRQ) & IDMA_ERRORS;
		dpp[i] = readl(ctx->planes[i]->dpp + DPP_IRQ) & DPP_CONFIG_ERROR;
		if (dma[i] || dpp[i])
			bad |= BIT(i);
	}
	if (likely(!dsim && !bad))
		return;

	ctx->errors++;
	if (dsim) {
		writel(dsim, ctx->dsim + DSIM_INTSRC);
		drm_err_ratelimited(&ctx->drm, "damaged frame %u: dsim %#x%s\n",
				    ctx->errors, dsim, dsim & DSIM_UNDERRUN ? " (underrun)" : "");
	}
	for (i = 0; i < NUM_LAYERS; i++) {
		if (!(bad & BIT(i)))
			continue;
		writel(dma[i], ctx->planes[i]->dma + IDMA_IRQ);
		writel(dpp[i], ctx->planes[i]->dpp + DPP_IRQ);
		drm_err_ratelimited(&ctx->drm, "damaged frame %u: %s dma %#x, dpp %#x\n",
				    ctx->errors, layers[i].name, dma[i], dpp[i]);
	}
}

/*
 * Command-mode panel: the TE edge starts a frame and latches the shadow
 * registers, so FRAME_START is the moment a flip takes effect and the
 * previous buffer is no longer fetched.  Completing flips there (rather than
 * after the whole frame has been shifted out) halves the present latency,
 * which SurfaceFlinger otherwise reads as a missed frame and halves the
 * frame rate.  FRAME_DONE only re-arms the hardware trigger.
 */
static irqreturn_t decon_irq(int irq, void *data)
{
	struct exynos9810_decon *ctx = data;
	struct drm_pending_vblank_event *event = NULL;
	unsigned long flags;
	u32 pending, crc[2];
	bool active, start, have_crc = false;

	spin_lock_irqsave(&ctx->lock, flags);
	pending = readl(ctx->decon + DECON_INTERRUPT_PENDING);
	if (!(pending & (DECON_FRAME_DONE | DECON_FRAME_START))) {
		spin_unlock_irqrestore(&ctx->lock, flags);
		return IRQ_NONE;
	}

	writel(pending & (DECON_FRAME_DONE | DECON_FRAME_START),
	       ctx->decon + DECON_INTERRUPT_PENDING);
	active = ctx->active;
	start = (pending & DECON_FRAME_START) ||
		(!ctx->frame_start_irq && (pending & DECON_FRAME_DONE));
	if (active) {
		/* A pending shadow update means the hardware still uses the old buffer. */
		if (!(readl(ctx->decon + DECON_SHADOW_UPDATE) &
		      (DECON_UPDATE_GLOBAL | DECON_UPDATE_WINDOWS))) {
			event = ctx->event;
			ctx->event = NULL;
		}
		if (pending & DECON_FRAME_DONE) {
			decon_check_errors(ctx);
			if (ctx->crc) {
				crc[0] = FIELD_GET(DECON_CRC_DSIM0,
						   readl(ctx->decon + DECON_CRC_DATA));
				crc[1] = ctx->scan_addr;
				have_crc = true;
				/* it covers one frame after each start */
				writel(ctx->crc & ~DECON_CRC_START,
				       ctx->decon + DECON_CRC_CONTROL);
				writel(ctx->crc, ctx->decon + DECON_CRC_CONTROL);
			}
			decon_trigger(ctx, true);
		}
		if ((pending & DECON_FRAME_START) &&
		    !(readl(ctx->decon + DECON_SHADOW_UPDATE) & DECON_UPDATE_WINDOWS))
			ctx->scan_addr = ctx->next_addr;
	}
	spin_unlock_irqrestore(&ctx->lock, flags);

	if (have_crc)
		drm_crtc_add_crc_entry(&ctx->crtc, false, 0, crc);
	if (active && start)
		drm_crtc_handle_vblank(&ctx->crtc);
	if (event) {
		decon_send_event(&ctx->crtc, event);
		drm_crtc_vblank_put(&ctx->crtc);
	}
	return IRQ_HANDLED;
}

static enum drm_mode_status decon_mode_valid(struct drm_crtc *crtc,
					     const struct drm_display_mode *mode)
{
	return drm_mode_equal(mode, &panel_mode) ? MODE_OK : MODE_BAD;
}

static int decon_crtc_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);

	if (!new->enable)
		return 0;

	/* The background is black, but the panel has never been asked for just that. */
	if (!new->plane_mask)
		return -EINVAL;

	return drm_atomic_add_affected_planes(state, crtc);
}

static void decon_set_mif(struct exynos9810_decon *ctx, unsigned long rate)
{
	int ret;

	lockdep_assert_held(&ctx->mif_lock);
	if (rate == ctx->mif_rate)
		return;

	ret = clk_set_min_rate(ctx->fabric_clk[0], rate);
	if (ret)
		drm_warn(&ctx->drm, "mif clock vote of %lu Hz failed: %d\n", rate, ret);
	else
		ctx->mif_rate = rate;
}

/*
 * The panel is read from top to bottom, and the layers that share a line are all
 * fetched in the time that line takes. Take the line that needs the most, and let
 * the display have a quarter of the 16 bytes that MIF moves per clock: reading
 * memory is never that efficient, and the CPU and GPU want it as well.
 */
static unsigned long decon_mif_rate(struct drm_crtc *crtc)
{
	struct drm_plane *plane, *other;
	u64 rate, peak = 0;
	int i;

	drm_for_each_plane_mask(plane, crtc->dev, crtc->state->plane_mask) {
		if (!plane->state->visible)
			continue;

		rate = 0;
		drm_for_each_plane_mask(other, crtc->dev, crtc->state->plane_mask) {
			struct drm_plane_state *state = other->state;
			struct drm_rect fetch;

			if (!state->visible || state->dst.y1 > plane->state->dst.y1 ||
			    state->dst.y2 <= plane->state->dst.y1)
				continue;
			fetch = decon_fetch_rect(state);
			rate += div_u64((u64)drm_rect_width(&fetch) * drm_rect_height(&fetch) *
					4 * PANEL_REFRESH * PANEL_HEIGHT,
					drm_rect_height(&state->dst));
		}
		peak = max(peak, rate);
	}

	for (i = 0; i < ARRAY_SIZE(mif_rates) - 1; i++)
		if (peak <= (u64)mif_rates[i] * 4)
			break;
	return mif_rates[i];
}

static void decon_vote_fabric(struct exynos9810_decon *ctx)
{
	int i, ret;

	mutex_lock(&ctx->mif_lock);
	decon_set_mif(ctx, fabric_rates[0]);
	mutex_unlock(&ctx->mif_lock);
	for (i = 1; i < ARRAY_SIZE(fabric_names); i++) {
		if (!ctx->fabric_clk[i])
			continue;
		ret = clk_set_rate(ctx->fabric_clk[i], fabric_rates[i]);
		if (ret)
			drm_warn(ctx->crtc.dev, "%s clock vote of %lu Hz failed: %d\n",
				 fabric_names[i], fabric_rates[i], ret);
	}
}

/* The bootloader has set up at most G0, and only for its own picture. */
static void decon_init_layers(struct exynos9810_decon *ctx)
{
	struct decon_plane *dp;
	u32 val;
	int i;

	writel(DMA_QOS_DEFAULT, ctx->dma + DMA_QOS_LUT0);
	writel(DMA_QOS_DEFAULT, ctx->dma + DMA_QOS_LUT1);
	writel(DMA_RECOVERY_DEFAULT, ctx->dma + DMA_RECOVERY_TIME);

	for (i = 0; i < NUM_LAYERS; i++) {
		dp = ctx->planes[i];
		dp->h_filter = -1;
		dp->v_filter = -1;

		val = readl(dp->dma + IDMA_CONTROL);
		writel(val & ~IDMA_SRAM_CLOCK_GATE, dp->dma + IDMA_CONTROL);
		writel(0, dp->dma + IDMA_DYNAMIC_GATING);
		val = readl(dp->dma + IDMA_OUTPUT_CONTROL);
		writel(val | IDMA_FRAME_ALPHA, dp->dma + IDMA_OUTPUT_CONTROL);
		val = readl(dp->dpp + DPP_CONTROL);
		writel(val & ~DPP_CLOCK_GATES, dp->dpp + DPP_CONTROL);
		writel(0, dp->dpp + DPP_DYNAMIC_GATING);

		/* forget what the bootloader left; the errors are polled */
		writel(IDMA_ERRORS, dp->dma + IDMA_IRQ);
		writel(DPP_CONFIG_ERROR, dp->dpp + DPP_IRQ);
	}

	writel(PANEL_HEIGHT << 16 | PANEL_WIDTH, ctx->decon + DECON_BACKGROUND_SIZE);
	writel(0, ctx->decon + DECON_BACKGROUND_COLOR(0));
	writel(0, ctx->decon + DECON_BACKGROUND_COLOR(1));
}

static void decon_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);
	unsigned long flags;

	spin_lock_irqsave(&ctx->lock, flags);
	ctx->active = true;
	/* forget what the bootloader or the panel commands left */
	if (ctx->dsim)
		writel(DSIM_ERRORS, ctx->dsim + DSIM_INTSRC);
	decon_init_layers(ctx);
	writel(DECON_FRAME_DONE | DECON_FRAME_START, ctx->decon + DECON_INTERRUPT_PENDING);
	writel(DECON_IRQ_ENABLE | DECON_FRAME_DONE |
	       (ctx->frame_start_irq ? DECON_FRAME_START : 0),
	       ctx->decon + DECON_INTERRUPT_ENABLE);
	spin_unlock_irqrestore(&ctx->lock, flags);
	decon_vote_fabric(ctx);
	drm_crtc_vblank_on(crtc);
	if (ctx->panel)
		exynos9810_panel_wake(ctx->panel);
}

static void decon_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);
	struct drm_pending_vblank_event *event;
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&ctx->lock, flags);
	ctx->active = false;
	decon_trigger(ctx, false);
	writel(0, ctx->decon + DECON_INTERRUPT_ENABLE);
	event = ctx->event;
	ctx->event = NULL;
	spin_unlock_irqrestore(&ctx->lock, flags);

	if (readl_poll_timeout(ctx->decon + DECON_GLOBAL_CONTROL, val, val & DECON_IDLE,
			       50, 50000))
		drm_err(crtc->dev, "DECON did not drain the last scanout\n");

	if (event) {
		decon_send_event(crtc, event);
		drm_crtc_vblank_put(crtc);
	}

	if (ctx->panel)
		exynos9810_panel_set_enabled(ctx->panel, false);
	drm_crtc_vblank_off(crtc);
	event = crtc->state->event;
	crtc->state->event = NULL;
	decon_send_event(crtc, event);

	/* nothing is scanned out any more */
	mutex_lock(&ctx->mif_lock);
	ctx->mif_commit = NULL;
	decon_set_mif(ctx, 0);
	mutex_unlock(&ctx->mif_lock);
}

static int dpp_filter(u32 ratio)
{
	int i;

	/* the last one is for half the size, the most the scaler shrinks */
	for (i = 0; i < DPP_COEF_FILTERS - 1; i++)
		if (ratio <= DPP_ONE * 8 / (8 - i))
			break;
	return i;
}

static void decon_set_scaler(struct decon_plane *dp, const struct drm_plane_state *state)
{
	u32 width = drm_rect_width(&state->dst), height = drm_rect_height(&state->dst);
	u32 h_ratio = div_u64((u64)drm_rect_width(&state->src) << 4, width);
	u32 v_ratio = div_u64((u64)drm_rect_height(&state->src) << 4, height);
	int h_filter = dpp_filter(h_ratio), v_filter = dpp_filter(v_ratio);
	int phase, tap, x;
	u32 h_start, v_start;

	/*
	 * Where in the fetched pixels the middle of the first pixel of the picture
	 * is, counted from the middle of the first one fetched. It can be negative.
	 */
	h_start = ((state->src.x1 & 0xffff) << 4) + ((int)(h_ratio - DPP_ONE)) / 2;
	v_start = ((state->src.y1 & 0xffff) << 4) + ((int)(v_ratio - DPP_ONE)) / 2;

	writel(height << 16 | width, dp->dpp + DPP_SCALED_SIZE);
	writel(h_ratio, dp->dpp + DPP_H_RATIO);
	writel(v_ratio, dp->dpp + DPP_V_RATIO);
	for (x = 0; x < 2; x++) {
		writel(h_start, dp->dpp + DPP_H_START(x));
		writel(v_start, dp->dpp + DPP_V_START(x));
	}

	if (h_filter != dp->h_filter) {
		for (x = 0; x < 2; x++)
			for (phase = 0; phase < DPP_COEF_PHASES; phase++)
				for (tap = 0; tap < DPP_COEF_H_TAPS; tap++)
					writel(dpp_h_coef[h_filter][phase][tap],
					       dp->dpp + DPP_H_COEF(phase, tap, x));
		dp->h_filter = h_filter;
	}
	if (v_filter != dp->v_filter) {
		for (x = 0; x < 2; x++)
			for (phase = 0; phase < DPP_COEF_PHASES; phase++)
				for (tap = 0; tap < DPP_COEF_V_TAPS; tap++)
					writel(dpp_v_coef[v_filter][phase][tap],
					       dp->dpp + DPP_V_COEF(phase, tap, x));
		dp->v_filter = v_filter;
	}
}

static void decon_set_layer(struct decon_plane *dp, const struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_rect fetch = decon_fetch_rect(state);
	bool afbc = drm_is_afbc(fb->modifier);
	u32 height = afbc ? ALIGN(fb->height, AFBC_BLOCK) : fb->height;
	u32 size = drm_rect_height(&fetch) << 16 | drm_rect_width(&fetch);
	u32 val;

	val = readl(dp->dma + IDMA_INPUT_CONTROL);
	val &= ~(IDMA_PIXEL_FORMAT | IDMA_ROTATION | IDMA_AFBC | IDMA_BLOCK);
	val |= FIELD_PREP(IDMA_PIXEL_FORMAT, idma_format(fb->format->format));
	if (afbc)
		val |= IDMA_AFBC;
	writel(val, dp->dma + IDMA_INPUT_CONTROL);
	writel(FIELD_PREP(IDMA_SOURCE_WIDTH, fb->pitches[0] / 4) |
	       FIELD_PREP(IDMA_SOURCE_HEIGHT, height), dp->dma + IDMA_SOURCE_SIZE);
	writel(fetch.y1 << 16 | fetch.x1, dp->dma + IDMA_SOURCE_OFFSET);
	writel(size, dp->dma + IDMA_IMAGE_SIZE);
	writel(decon_fb_addr(fb), dp->dma + IDMA_BASE_ADDRESS);
	if (dp->layer->scaler) {
		/* the decoder wants the address in both */
		writel(decon_fb_addr(fb), dp->dma + IDMA_BASE_ADDRESS_C);
		writel(afbc ? IDMA_RECOVERY_ENABLE : 0, dp->dma + IDMA_RECOVERY);
	}

	/* without an alpha of its own, a pixel takes the frame's, which is opaque */
	val = readl(dp->dpp + DPP_INPUT_CONTROL) & ~(DPP_PIXEL_ALPHA | DPP_PIXEL_FORMAT);
	if (fb->format->has_alpha)
		val |= DPP_PIXEL_ALPHA;
	writel(val, dp->dpp + DPP_INPUT_CONTROL);
	writel(size, dp->dpp + DPP_IMAGE_SIZE);
	if (dp->layer->scaler)
		decon_set_scaler(dp, state);
}

static void decon_set_window(struct exynos9810_decon *ctx, int win,
			     const struct drm_plane_state *state)
{
	u32 alpha = state->alpha >> 8, function = WINDOW_USER_DEFINED;
	u32 color = FACTOR_ONE, behind;
	bool fade = alpha != 0xff;

	switch (state->pixel_blend_mode) {
	case DRM_MODE_BLEND_PREMULTI:
		if (fade)
			color = FACTOR_ALPHA0;
		behind = fade ? FACTOR_1_MINUS_ALPHA_MULT : FACTOR_1_MINUS_PIXEL_ALPHA;
		break;
	case DRM_MODE_BLEND_COVERAGE:
		color = fade ? FACTOR_ALPHA_MULT : FACTOR_PIXEL_ALPHA;
		behind = fade ? FACTOR_1_MINUS_ALPHA_MULT : FACTOR_1_MINUS_PIXEL_ALPHA;
		break;
	default:
		if (!fade)
			function = WINDOW_COPY;
		color = FACTOR_ALPHA0;
		behind = FACTOR_1_MINUS_ALPHA0;
		break;
	}

	writel(FIELD_PREP(WINDOW_ALPHA0, alpha) | FIELD_PREP(WINDOW_FUNCTION, function) |
	       WINDOW_ALPHA_MULT_PIXEL, ctx->decon + WINDOW_BLEND(win));
	writel(FIELD_PREP(WINDOW_FG_COLOR, color) | FIELD_PREP(WINDOW_BG_COLOR, behind) |
	       FIELD_PREP(WINDOW_FG_ALPHA, color) | FIELD_PREP(WINDOW_BG_ALPHA, behind),
	       ctx->decon + WINDOW_FACTORS(win));
	writel(state->dst.y1 << 16 | state->dst.x1, ctx->decon + WINDOW_START(win));
	writel((state->dst.y2 - 1) << 16 | (state->dst.x2 - 1), ctx->decon + WINDOW_END(win));
	writel(0, ctx->decon + WINDOW_START_TIME(win));
}

static void decon_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);
	struct drm_pending_vblank_event *event = crtc->state->event;
	struct decon_plane *windows[NUM_LAYERS] = { };
	u32 val, enable = 0, channels = 0;
	struct drm_plane *plane;
	unsigned long flags;
	int win, i;

	if (!crtc->state->active)
		return;

	crtc->state->event = NULL;
	if (event && drm_crtc_vblank_get(crtc)) {
		decon_send_event(crtc, event);
		event = NULL;
	}

	/* window 0 is at the bottom */
	drm_for_each_plane_mask(plane, crtc->dev, crtc->state->plane_mask)
		if (plane->state->visible)
			windows[plane->state->normalized_zpos] = to_decon_plane(plane);

	/* ask for more memory bandwidth before the frame, and for less after it */
	mutex_lock(&ctx->mif_lock);
	ctx->mif_commit = state;
	ctx->mif_needed = decon_mif_rate(crtc);
	if (ctx->mif_needed > ctx->mif_rate)
		decon_set_mif(ctx, ctx->mif_needed);
	mutex_unlock(&ctx->mif_lock);

	spin_lock_irqsave(&ctx->lock, flags);
	decon_trigger(ctx, false);
	val = readl(ctx->decon + DECON_OUTFIFO_DATA_ORDER);
	writel(val & ~DECON_PIXEL_ORDER, ctx->decon + DECON_OUTFIFO_DATA_ORDER);

	ctx->next_addr = 0;
	for (win = 0; win < NUM_LAYERS; win++) {
		if (!windows[win])
			continue;
		plane = &windows[win]->base;
		decon_set_layer(windows[win], plane->state);
		decon_set_window(ctx, win, plane->state);
		enable |= DECON_WINDOW_EN(win);
		if (!ctx->next_addr)
			ctx->next_addr = decon_fb_addr(plane->state->fb);
	}

	/* No two windows may share a channel, not even ones that are off. */
	for (win = 0, i = 0; win < NUM_LAYERS; win++) {
		struct decon_plane *dp = windows[win];

		while (!dp && i < NUM_LAYERS) {
			int j;

			for (j = 0; j < NUM_LAYERS; j++)
				if (windows[j] == ctx->planes[i])
					break;
			if (j == NUM_LAYERS)
				dp = ctx->planes[i];
			i++;
		}
		channels |= DECON_WINDOW_CH(win, dp->layer->channel);
	}
	writel(enable, ctx->decon + DECON_WINDOW_ENABLE);
	writel(channels, ctx->decon + DECON_WINDOW_CHANNEL);

	ctx->event = event;
	writel(DECON_UPDATE_GLOBAL | DECON_UPDATE_WINDOWS,
	       ctx->decon + DECON_SHADOW_UPDATE);
	decon_trigger(ctx, true);
	spin_unlock_irqrestore(&ctx->lock, flags);
}

static const struct drm_crtc_helper_funcs crtc_helpers = {
	.mode_valid = decon_mode_valid,
	.atomic_check = decon_crtc_check,
	.atomic_enable = decon_enable,
	.atomic_disable = decon_disable,
	.atomic_flush = decon_flush,
};

static int decon_enable_vblank(struct drm_crtc *crtc)
{
	/* Frame-done stays enabled while the CRTC is active to re-arm TE. */
	return 0;
}

/*
 * The checksum covers one colour of the picture DECON sends to DSIM0. Each entry
 * is that and the address of the buffer it was read from: two entries that differ
 * for a buffer nobody draws to mean the display path damaged a frame.
 */
static const char * const crc_sources[] = { "blue", "green", "red", "auto" };

static const char *const *decon_get_crc_sources(struct drm_crtc *crtc, size_t *count)
{
	*count = ARRAY_SIZE(crc_sources);
	return crc_sources;
}

static int decon_verify_crc_source(struct drm_crtc *crtc, const char *source, size_t *values_cnt)
{
	if (source && match_string(crc_sources, ARRAY_SIZE(crc_sources), source) < 0)
		return -EINVAL;

	*values_cnt = 2;
	return 0;
}

static int decon_set_crc_source(struct drm_crtc *crtc, const char *source)
{
	struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);
	unsigned long flags;
	int color = 1;

	if (source) {
		color = match_string(crc_sources, ARRAY_SIZE(crc_sources), source);
		if (color < 0)
			return -EINVAL;
		if (color > 2)
			color = 1;
	}

	spin_lock_irqsave(&ctx->lock, flags);
	ctx->crc = source ? FIELD_PREP(DECON_CRC_COLOR, color) | DECON_CRC_START : 0;
	if (ctx->active)
		writel(ctx->crc, ctx->decon + DECON_CRC_CONTROL);
	spin_unlock_irqrestore(&ctx->lock, flags);
	return 0;
}

static const struct drm_crtc_funcs crtc_funcs = {
	.set_crc_source = decon_set_crc_source,
	.verify_crc_source = decon_verify_crc_source,
	.get_crc_sources = decon_get_crc_sources,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = decon_enable_vblank,
};

static struct drm_framebuffer *decon_fb_create(struct drm_device *drm, struct drm_file *file,
					       const struct drm_format_info *info,
					       const struct drm_mode_fb_cmd2 *cmd)
{
	struct drm_framebuffer *fb = drm_gem_fb_create(drm, file, info, cmd);
	u64 blocks, size;

	if (IS_ERR(fb) || !drm_is_afbc(fb->modifier))
		return fb;

	/* the core checks for a linear buffer, which is smaller */
	size = (u64)fb->pitches[0] * ALIGN(fb->height, AFBC_BLOCK);
	blocks = div_u64(size, AFBC_BLOCK * AFBC_BLOCK * 4);
	size += ALIGN(blocks * 16, AFBC_HEADER_ALIGN) + fb->offsets[0];
	if (!IS_ALIGNED(fb->pitches[0], AFBC_BLOCK * 4) ||
	    drm_fb_dma_get_gem_obj(fb, 0)->base.size < size) {
		drm_framebuffer_put(fb);
		return ERR_PTR(-EINVAL);
	}

	return fb;
}

static const struct drm_mode_config_funcs mode_config_funcs = {
	.fb_create = decon_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* The flip is done, so the frame before is no longer read. The next commit may have begun. */
static void decon_lower_mif(struct exynos9810_decon *ctx, const struct drm_atomic_commit *state)
{
	mutex_lock(&ctx->mif_lock);
	if (ctx->mif_commit == state) {
		ctx->mif_commit = NULL;
		if (ctx->mif_needed < ctx->mif_rate)
			decon_set_mif(ctx, ctx->mif_needed);
	}
	mutex_unlock(&ctx->mif_lock);
}

static void decon_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct drm_crtc_state *new;
	struct drm_crtc *crtc;
	int i;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	for_each_new_crtc_in_state(state, crtc, new, i) {
		struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);

		if (!ctx->panel || !new->active || !drm_atomic_crtc_needs_modeset(new))
			continue;
		/* have the first frame on its way before the panel shows its memory */
		drm_atomic_helper_wait_for_flip_done(drm, state);
		exynos9810_panel_set_enabled(ctx->panel, true);
	}
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	for_each_new_crtc_in_state(state, crtc, new, i) {
		struct exynos9810_decon *ctx = container_of(crtc, struct exynos9810_decon, crtc);

		decon_lower_mif(ctx, state);
	}
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs mode_config_helpers = {
	.atomic_commit_tail = decon_commit_tail,
};

DEFINE_DRM_GEM_DMA_FOPS(decon_fops);

static const struct drm_driver decon_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_ATOMIC | DRIVER_GEM,
	.fops = &decon_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	.name = "exynos9810",
	.desc = "Exynos 9810 DECON",
	.major = 1,
};

static void decon_put_runtime_pm(void *data)
{
	pm_runtime_put_sync(data);
}

/*
 * Userspace fills AFBC buffers, and their headers say where the decoder reads. A bad
 * one costs a damaged frame, which the layer's interrupt status reports as well.
 */
static int decon_iommu_fault(struct iommu_domain *domain, struct device *dev,
			     unsigned long iova, int flags, void *token)
{
	return 0;
}

static int decon_configure_dma(struct device *dev)
{
	struct iommu_domain *domain;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Older boot DTBs assign a dedicated CMA pool. */
	if (!of_property_present(dev->of_node, "iommus"))
		return devm_of_reserved_mem_device_init(dev);

	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !iommu_is_dma_domain(domain))
		return -ENODEV;
	iommu_set_fault_handler(domain, decon_iommu_fault, NULL);

	/*
	 * Exynos SysMMU follows the master's runtime PM state. Keep it active
	 * across the bootloader handoff and throughout DRM device registration.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, decon_put_runtime_pm, dev);
}

/*
 * One plane per layer. Any can go anywhere, in any order, and G0 is the primary
 * plane because the bootloader shows its picture with it. Only the layers that
 * can scale have a scaling filter property, which tells userspace which these are.
 */
static int decon_create_planes(struct exynos9810_decon *ctx)
{
	struct drm_device *drm = &ctx->drm;
	struct decon_plane *dp;
	int i, ret;

	for (i = 0; i < NUM_LAYERS; i++) {
		dp = drmm_universal_plane_alloc(drm, struct decon_plane, base, 1, &plane_funcs,
						formats, ARRAY_SIZE(formats),
						layers[i].scaler ? afbc_modifiers : modifiers,
						i ? DRM_PLANE_TYPE_OVERLAY :
						    DRM_PLANE_TYPE_PRIMARY,
						"%s", layers[i].name);
		if (IS_ERR(dp))
			return PTR_ERR(dp);
		dp->layer = &layers[i];
		dp->dma = ctx->dma + DMA_PAGE(i);
		dp->dpp = ctx->dpp + DPP_PAGE(i);
		ctx->planes[i] = dp;
		drm_plane_helper_add(&dp->base, &plane_helpers);

		ret = drm_plane_create_zpos_property(&dp->base, i, 0, NUM_LAYERS - 1);
		if (ret)
			return ret;
		ret = drm_plane_create_alpha_property(&dp->base);
		if (ret)
			return ret;
		ret = drm_plane_create_blend_mode_property(&dp->base,
							   BIT(DRM_MODE_BLEND_PIXEL_NONE) |
							   BIT(DRM_MODE_BLEND_PREMULTI) |
							   BIT(DRM_MODE_BLEND_COVERAGE));
		if (ret)
			return ret;
		if (layers[i].scaler) {
			ret = drm_plane_create_scaling_filter_property(
				&dp->base, BIT(DRM_SCALING_FILTER_DEFAULT));
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9810_decon *ctx;
	struct drm_encoder *encoder;
	struct drm_device *drm;
	void __iomem *dsim;
	int ret, irq, i;
	u32 val;

	ctx = devm_drm_dev_alloc(dev, &decon_driver, struct exynos9810_decon, drm);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	drm = &ctx->drm;
	spin_lock_init(&ctx->lock);
	ret = drmm_mutex_init(drm, &ctx->mif_lock);
	if (ret)
		return ret;
	ctx->decon = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(ctx->decon))
		return PTR_ERR(ctx->decon);
	ctx->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(ctx->dma))
		return PTR_ERR(ctx->dma);
	ctx->dpp = devm_platform_ioremap_resource_byname(pdev, "dpp");
	if (IS_ERR(ctx->dpp))
		return PTR_ERR(ctx->dpp);

	val = readl(ctx->decon + DECON_GLOBAL_CONTROL);
	if ((val & (DECON_ENABLED | DECON_CMD_MODE)) != (DECON_ENABLED | DECON_CMD_MODE))
		return dev_err_probe(dev, -ENODEV, "bootloader command-mode pipeline is inactive\n");

	ret = decon_configure_dma(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure scanout DMA\n");

	dsim = devm_platform_ioremap_resource_byname(pdev, "dsim");
	if (!IS_ERR(dsim)) {
		ctx->dsim = dsim;
		ctx->panel = exynos9810_panel_create(dev, dsim);
	}
	if (IS_ERR(ctx->panel))
		return PTR_ERR(ctx->panel);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.funcs = &mode_config_funcs;
	drm->mode_config.helper_private = &mode_config_helpers;
	drm->mode_config.max_width = 8192;
	drm->mode_config.max_height = 8192;

	drm->mode_config.normalize_zpos = true;

	ret = decon_create_planes(ctx);
	if (ret)
		return ret;
	ret = drmm_crtc_init_with_planes(drm, &ctx->crtc, &ctx->planes[0]->base, NULL,
					 &crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&ctx->crtc, &crtc_helpers);

	encoder = drmm_simple_encoder_alloc(drm, struct drm_encoder, dev, DRM_MODE_ENCODER_DSI);
	if (IS_ERR(encoder))
		return PTR_ERR(encoder);
	encoder->possible_crtcs = drm_crtc_mask(&ctx->crtc);

	ret = drmm_connector_init(drm, &ctx->connector, &connector_funcs, DRM_MODE_CONNECTOR_DSI,
				  NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&ctx->connector, &connector_helpers);
	ret = drm_connector_attach_encoder(&ctx->connector, encoder);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(fabric_names); i++) {
		ctx->fabric_clk[i] = devm_clk_get_optional(dev, fabric_names[i]);
		if (IS_ERR(ctx->fabric_clk[i]))
			return dev_err_probe(dev, PTR_ERR(ctx->fabric_clk[i]),
					     "%s clock\n", fabric_names[i]);
	}

	mutex_lock(&ctx->mif_lock);
	decon_set_mif(ctx, fabric_rates[0]);
	mutex_unlock(&ctx->mif_lock);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "frame-done");
	if (irq < 0)
		return irq;
	writel(0, ctx->decon + DECON_INTERRUPT_ENABLE);
	writel(DECON_FRAME_DONE, ctx->decon + DECON_INTERRUPT_PENDING);
	ret = devm_request_irq(dev, irq, decon_irq, 0, dev_name(dev), ctx);
	if (ret)
		return ret;

	/* FRAME_START has its own interrupt line (SPI 182). */
	irq = platform_get_irq_byname_optional(pdev, "frame-start");
	if (irq > 0) {
		ret = devm_request_irq(dev, irq, decon_irq, 0, dev_name(dev), ctx);
		if (ret)
			return ret;
		ctx->frame_start_irq = true;
	}

	drm_mode_config_reset(drm);
	platform_set_drvdata(pdev, ctx);
	return drm_dev_register(drm, 0);
}

static void decon_remove(struct platform_device *pdev)
{
	struct exynos9810_decon *ctx = platform_get_drvdata(pdev);

	drm_dev_unregister(&ctx->drm);
	drm_atomic_helper_shutdown(&ctx->drm);
}

/*
 * The scanout has to stop before the SysMMU underneath it is suspended, else
 * DECON hangs mid-frame and takes the DSIM command path with it.
 */
static int decon_suspend(struct device *dev)
{
	struct exynos9810_decon *ctx = dev_get_drvdata(dev);

	return drm_mode_config_helper_suspend(&ctx->drm);
}

static int decon_resume(struct device *dev)
{
	struct exynos9810_decon *ctx = dev_get_drvdata(dev);

	return drm_mode_config_helper_resume(&ctx->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(decon_pm_ops, decon_suspend, decon_resume);

static const struct of_device_id decon_of_match[] = {
	{ .compatible = "samsung,exynos9810-decon" },
	{ }
};
MODULE_DEVICE_TABLE(of, decon_of_match);

static struct platform_driver decon_platform_driver = {
	.probe = decon_probe,
	.remove = decon_remove,
	.driver = {
		.name = "exynos9810-decon",
		.of_match_table = decon_of_match,
		.pm = pm_sleep_ptr(&decon_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(decon_platform_driver);
