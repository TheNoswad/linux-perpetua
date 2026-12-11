// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google gs101 CSIS camera receiver
 *
 * The CSIS block takes MIPI CSI-2 data on eight links, each fed by a port
 * of the camera D-PHY, and writes it to memory through a write DMA (WDMA)
 * with four contexts. An elastic buffer between the links and the WDMA is
 * bypassed. The CSIS system registers route a link to a WDMA context.
 *
 * Each link in use gets a subdev (sink: the sensor, source: the WDMA) and
 * a video capture node. The WDMA common block is reset at the start of a
 * stream and that reset reaches every context, so one link streams at a
 * time, always on context 0.
 *
 * Frames are written as 10-bit Bayer in 16-bit words. The WDMA alternates
 * between two address slots: at frame start it moves to the other, already
 * programmed slot, and the frame-end interrupt hands back the slot that has
 * just completed and refills it with the next buffer (or a scratch frame
 * when userspace holds none), with a whole frame time to do so.
 *
 * The link passes every line on its virtual channel, whatever its data
 * type, so lines a sensor sends before the image (embedded data) land in
 * the buffer ahead of it. The sensor reports how many through
 * g_skip_top_lines; each buffer has room for them, and its data_offset
 * points past them to the image.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define GS101_CSIS_NUM_LINKS		8
#define GS101_CSIS_LINK_SIZE		0x10000

/* CSI-2 link registers */
#define CSIS_CMN_CTRL			0x004
#define  CSIS_CMN_CTRL_PHY_SEL		BIT(21)
#define  CSIS_CMN_CTRL_LANE_NUMBER	GENMASK(9, 8)
#define  CSIS_CMN_CTRL_SW_RESET		BIT(1)
#define  CSIS_CMN_CTRL_CSI_EN		BIT(0)
#define CSIS_UPD_SDW			0x00c
#define  CSIS_UPD_SDW_ALL		GENMASK(5, 0)
#define CSIS_INT_SRC0			0x014
#define  CSIS_INT_SRC0_ERRORS		0x00fff07f
#define CSIS_INT_SRC1			0x01c
#define  CSIS_INT_SRC1_LOST_FS		BIT(4)
#define  CSIS_INT_SRC1_LOST_FE		BIT(3)
#define  CSIS_INT_SRC1_FRAMESTART	BIT(2)
#define  CSIS_INT_SRC1_FRAMEEND		BIT(1)
#define CSIS_ISP_CONFIG_CH0		0x040
#define  CSIS_ISP_CONFIG_VC		GENMASK(20, 16)
#define  CSIS_ISP_CONFIG_PIXEL_MODE	GENMASK(13, 12)
#define  CSIS_PIXEL_MODE_QUAD		2
#define  CSIS_ISP_CONFIG_DATAFORMAT	GENMASK(7, 2)
#define CSIS_ISP_RESOL_CH0		0x044
#define  CSIS_ISP_RESOL_V		GENMASK(31, 16)
#define  CSIS_ISP_RESOL_H		GENMASK(15, 0)
#define CSIS_FRM_CNT_CH0		0x500
#define CSIS_DBG_OPTION_SUITE		0x690
#define  CSIS_DBG_PIXEL_ALIGN_EN	BIT(23)
#define CSIS_PHY_STATUS			0x700
#define CSIS_PHY_CMN_CTRL		0x704
#define  CSIS_PHY_CMN_CTRL_ENABLE_DAT	GENMASK(4, 1)
#define  CSIS_PHY_CMN_CTRL_ENABLE_CLK	BIT(0)

/* Elastic buffer */
#define EBUF_CTRL			0x000
#define  EBUF_CTRL_BYPASS		BIT(0)

/* WDMA common block */
#define WDMA_CMN_CTRL			0x008
#define  WDMA_CMN_CTRL_IP_PROCESSING	BIT(1)
#define  WDMA_CMN_CTRL_SW_RESET		BIT(0)
#define WDMA_CMN_CLK_CTRL		0x014
#define  WDMA_CMN_CLK_CTRL_CLKGATE_OFF	BIT(0)

/* WDMA context: four channels at 0x100 each, then the context control */
#define WDMA_CTX(n)			(0x7000 + (n) * 0x1000)
#define WDMA_CH_CTRL			0x000
#define  WDMA_CH_CTRL_UPDT_FRAMEPTR	GENMASK(6, 2)
#define  WDMA_CH_CTRL_UPDT_PTR_EN	BIT(1)
#define  WDMA_CH_CTRL_DMA_ENABLE	BIT(0)
#define WDMA_CH_FMT			0x004
#define  WDMA_CH_FMT_DIM_1D		BIT(6)
#define  WDMA_CH_FMT_DATAFORMAT		GENMASK(4, 0)
#define  WDMA_FMT_U10BIT_UNPACK_MSB_ZERO	6
#define WDMA_CH_ADDR(n)			(0x010 + (n) * 4)
#define WDMA_CH_ACT_CTRL		0x090
#define  WDMA_CH_ACT_FRAMEPTR		GENMASK(6, 2)
#define WDMA_CH_RESOL			0x0a4
#define  WDMA_CH_RESOL_V		GENMASK(29, 16)
#define  WDMA_CH_RESOL_H		GENMASK(14, 0)
#define WDMA_CH_STRIDE			0x0a8
#define WDMA_CH_FCNTSEQ			0x0b0
#define WDMA_CTX_DATA_CTRL		0x400
#define  WDMA_DATA_CTRL_INPUT_PATH_CH0	BIT(0)
#define WDMA_CTX_INT_ENABLE		0x404
#define WDMA_CTX_INT_SRC		0x408
#define  WDMA_INT_FRAME_START		BIT(4)
#define  WDMA_INT_FRAME_END		BIT(8)
#define  WDMA_INT_FIFO_FULL		BIT(12)
#define  WDMA_INT_OVERLAP		BIT(20)
#define  WDMA_INT_ERRORS		(WDMA_INT_FIFO_FULL | WDMA_INT_OVERLAP)

/* CSIS system registers: link -> routing slot -> WDMA context */
#define SYSREG_CSIS_DMA_MUX(ctx)	(0x408 + (ctx) * 4)
#define SYSREG_CSIS_LINK_SLOT(slot)	(0x430 + (slot) * 4)
#define SYSREG_CSIS_DMA_EN		0x488
#define  SYSREG_CSIS_DMA_EN_BIT(link, slot)	BIT((link) + (slot) * 8)

#define GS101_CSIS_DT_RAW10		0x2b

/*
 * The CAM performance domain runs the CSIS bus at 67 MHz by default, which
 * overflows a link carrying a 4-lane sensor at full speed. 400 MHz is
 * enough for any sensor of the phone.
 */
#define GS101_CSIS_DVFS_RATE		400000000

#define GS101_CSIS_PAD_SINK		0
#define GS101_CSIS_PAD_SOURCE		1
#define GS101_CSIS_NUM_PADS		2

#define GS101_CSIS_MIN_SIZE		64
#define GS101_CSIS_MAX_WIDTH		8192
#define GS101_CSIS_MAX_HEIGHT		8192
#define GS101_CSIS_DEF_WIDTH		1920
#define GS101_CSIS_DEF_HEIGHT		1080
#define GS101_CSIS_MAX_SKIP_LINES	16

struct gs101_csis_format {
	u32 code;
	u32 fourcc;
};

static const struct gs101_csis_format gs101_csis_formats[] = {
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10 },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10 },
};

struct gs101_csis_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct gs101_csis;

struct gs101_csis_link {
	struct gs101_csis *csis;
	unsigned int index;
	unsigned int lanes;
	void __iomem *regs;
	struct phy *phy;

	struct v4l2_subdev sd;
	struct media_pad pads[GS101_CSIS_NUM_PADS];
	struct media_pad *sensor_pad;

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct media_pipeline pipe;
	struct vb2_queue queue;
	struct mutex lock;		/* serialises the video node */
	struct v4l2_pix_format_mplane pix;
	u32 skip_lines;			/* lines before the image, from the sensor */

	spinlock_t buf_lock;		/* protects the members below */
	struct list_head buf_list;
	struct gs101_csis_buffer *slot_buf[2];
	unsigned int writing;		/* slot the WDMA writes */
	unsigned int sequence;

	void *scratch;
	dma_addr_t scratch_addr;
	size_t scratch_size;
};

struct gs101_csis_asd {
	struct v4l2_async_connection asc;
	struct gs101_csis_link *link;
};

struct gs101_csis {
	struct device *dev;
	void __iomem *links;
	void __iomem *ebuf;
	void __iomem *dma;
	struct regmap *sysreg;
	struct clk_bulk_data clks[4];
	struct clk *dvfs;
	unsigned long dvfs_saved;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;

	struct gs101_csis_link *link[GS101_CSIS_NUM_LINKS];

	spinlock_t active_lock;		/* protects active */
	struct gs101_csis_link *active;
};

static const struct gs101_csis_format *gs101_csis_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_formats); i++)
		if (gs101_csis_formats[i].code == code)
			return &gs101_csis_formats[i];
	return NULL;
}

static const struct gs101_csis_format *gs101_csis_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_formats); i++)
		if (gs101_csis_formats[i].fourcc == fourcc)
			return &gs101_csis_formats[i];
	return NULL;
}

static void __iomem *gs101_csis_ctx(struct gs101_csis *csis)
{
	return csis->dma + WDMA_CTX(0);
}

static void gs101_csis_rmw(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* ---------------- hardware ---------------- */

static int gs101_csis_wdma_reset(struct gs101_csis *csis)
{
	void __iomem *ctrl = csis->dma + WDMA_CMN_CTRL;
	u32 val;
	int ret;

	writel(readl(ctrl) | WDMA_CMN_CTRL_SW_RESET, ctrl);
	ret = readl_poll_timeout_atomic(ctrl, val,
					!(val & WDMA_CMN_CTRL_SW_RESET), 10, 1000);
	if (ret) {
		dev_err(csis->dev, "WDMA reset timed out\n");
		return ret;
	}

	/* Without IP_PROCESSING the WDMA aborts every write. */
	writel((val & ~WDMA_CMN_CTRL_SW_RESET) | WDMA_CMN_CTRL_IP_PROCESSING,
	       ctrl);
	writel(WDMA_CMN_CLK_CTRL_CLKGATE_OFF, csis->dma + WDMA_CMN_CLK_CTRL);

	return 0;
}

static void gs101_csis_wdma_set_slot(struct gs101_csis_link *link,
				     unsigned int slot, dma_addr_t addr)
{
	writel(lower_32_bits(addr),
	       gs101_csis_ctx(link->csis) + WDMA_CH_ADDR(slot));
}

static dma_addr_t gs101_csis_buf_addr(struct gs101_csis_link *link,
				      struct gs101_csis_buffer *buf)
{
	if (!buf)
		return link->scratch_addr;
	return vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
}

/* Route the link to context 0 and program channel 0, without enabling it. */
static int gs101_csis_wdma_setup(struct gs101_csis_link *link)
{
	struct gs101_csis *csis = link->csis;
	void __iomem *ctx = gs101_csis_ctx(csis);
	int ret;

	ret = gs101_csis_wdma_reset(csis);
	if (ret)
		return ret;

	/*
	 * The elastic buffer's bypass bit reads 0 after boot, and with it
	 * clear and nothing else programmed no data reaches the WDMA.
	 */
	writel(EBUF_CTRL_BYPASS, csis->ebuf + EBUF_CTRL);

	/* Slot 0 takes the link; context 0 takes slot 0. */
	regmap_write(csis->sysreg, SYSREG_CSIS_LINK_SLOT(0), link->index);
	regmap_write(csis->sysreg, SYSREG_CSIS_DMA_MUX(0), 0);
	regmap_update_bits(csis->sysreg, SYSREG_CSIS_DMA_EN,
			   SYSREG_CSIS_DMA_EN_BIT(link->index, 0),
			   SYSREG_CSIS_DMA_EN_BIT(link->index, 0));

	/* The link output goes straight to the WDMA (on the fly). */
	gs101_csis_rmw(ctx + WDMA_CTX_DATA_CTRL, WDMA_DATA_CTRL_INPUT_PATH_CH0, 0);

	writel(FIELD_PREP(WDMA_CH_FMT_DATAFORMAT,
			  WDMA_FMT_U10BIT_UNPACK_MSB_ZERO), ctx + WDMA_CH_FMT);
	writel(FIELD_PREP(WDMA_CH_RESOL_H, link->pix.width) |
	       FIELD_PREP(WDMA_CH_RESOL_V, link->pix.height + link->skip_lines),
	       ctx + WDMA_CH_RESOL);
	writel(link->pix.plane_fmt[0].bytesperline, ctx + WDMA_CH_STRIDE);

	gs101_csis_wdma_set_slot(link, 0, gs101_csis_buf_addr(link, link->slot_buf[0]));
	gs101_csis_wdma_set_slot(link, 1, gs101_csis_buf_addr(link, link->slot_buf[1]));
	/* Use address slots 0 and 1; the reset value enables all 32. */
	writel(BIT(0) | BIT(1), ctx + WDMA_CH_FCNTSEQ);

	/*
	 * The frame pointer resets to slot 31 and only moves when it is
	 * written together with UPDT_PTR_EN. The channel is enabled later,
	 * on a frame boundary.
	 */
	writel(WDMA_CH_CTRL_UPDT_PTR_EN | FIELD_PREP(WDMA_CH_CTRL_UPDT_FRAMEPTR, 0),
	       ctx + WDMA_CH_CTRL);

	writel(~0U, ctx + WDMA_CTX_INT_SRC);
	writel(WDMA_INT_FRAME_START | WDMA_INT_FRAME_END | WDMA_INT_ERRORS,
	       ctx + WDMA_CTX_INT_ENABLE);

	return 0;
}

static void gs101_csis_wdma_enable(struct gs101_csis_link *link, bool on)
{
	gs101_csis_rmw(gs101_csis_ctx(link->csis) + WDMA_CH_CTRL,
		       WDMA_CH_CTRL_DMA_ENABLE, on ? WDMA_CH_CTRL_DMA_ENABLE : 0);
}

static void gs101_csis_wdma_stop(struct gs101_csis_link *link)
{
	struct gs101_csis *csis = link->csis;
	void __iomem *ctx = gs101_csis_ctx(csis);

	gs101_csis_wdma_enable(link, false);
	writel(0, ctx + WDMA_CTX_INT_ENABLE);
	writel(~0U, ctx + WDMA_CTX_INT_SRC);
	regmap_update_bits(csis->sysreg, SYSREG_CSIS_DMA_EN,
			   SYSREG_CSIS_DMA_EN_BIT(link->index, 0), 0);
}

static void gs101_csis_link_start(struct gs101_csis_link *link,
				  const struct v4l2_mbus_framefmt *fmt)
{
	void __iomem *regs = link->regs;

	writel(readl(regs + CSIS_CMN_CTRL) | CSIS_CMN_CTRL_SW_RESET,
	       regs + CSIS_CMN_CTRL);
	usleep_range(20, 40);

	gs101_csis_rmw(regs + CSIS_CMN_CTRL,
		       CSIS_CMN_CTRL_LANE_NUMBER | CSIS_CMN_CTRL_PHY_SEL,
		       FIELD_PREP(CSIS_CMN_CTRL_LANE_NUMBER, link->lanes - 1));
	/* Without pixel alignment the WDMA keeps 2 of every 4 pixels. */
	gs101_csis_rmw(regs + CSIS_DBG_OPTION_SUITE, CSIS_DBG_PIXEL_ALIGN_EN,
		       CSIS_DBG_PIXEL_ALIGN_EN);
	gs101_csis_rmw(regs + CSIS_PHY_CMN_CTRL, CSIS_PHY_CMN_CTRL_ENABLE_DAT,
		       FIELD_PREP(CSIS_PHY_CMN_CTRL_ENABLE_DAT,
				  GENMASK(link->lanes - 1, 0)));

	gs101_csis_rmw(regs + CSIS_ISP_CONFIG_CH0,
		       CSIS_ISP_CONFIG_VC | CSIS_ISP_CONFIG_PIXEL_MODE |
		       CSIS_ISP_CONFIG_DATAFORMAT,
		       FIELD_PREP(CSIS_ISP_CONFIG_VC, 0) |
		       FIELD_PREP(CSIS_ISP_CONFIG_PIXEL_MODE, CSIS_PIXEL_MODE_QUAD) |
		       FIELD_PREP(CSIS_ISP_CONFIG_DATAFORMAT, GS101_CSIS_DT_RAW10));
	/*
	 * The link passes the lines ahead of the image but counts only the
	 * image lines: with them included it flags a height mismatch.
	 */
	writel(FIELD_PREP(CSIS_ISP_RESOL_H, fmt->width) |
	       FIELD_PREP(CSIS_ISP_RESOL_V, fmt->height),
	       regs + CSIS_ISP_RESOL_CH0);

	writel(CSIS_UPD_SDW_ALL, regs + CSIS_UPD_SDW);
	gs101_csis_rmw(regs + CSIS_PHY_CMN_CTRL, CSIS_PHY_CMN_CTRL_ENABLE_CLK,
		       CSIS_PHY_CMN_CTRL_ENABLE_CLK);
	gs101_csis_rmw(regs + CSIS_CMN_CTRL, CSIS_CMN_CTRL_CSI_EN,
		       CSIS_CMN_CTRL_CSI_EN);
}

static void gs101_csis_link_stop(struct gs101_csis_link *link)
{
	void __iomem *regs = link->regs;

	dev_dbg(link->csis->dev,
		"link%u: PHY_STATUS %#x FRM_CNT %u INT_SRC0 %#x INT_SRC1 %#x\n",
		link->index, readl(regs + CSIS_PHY_STATUS),
		readl(regs + CSIS_FRM_CNT_CH0), readl(regs + CSIS_INT_SRC0),
		readl(regs + CSIS_INT_SRC1));

	gs101_csis_rmw(regs + CSIS_CMN_CTRL, CSIS_CMN_CTRL_CSI_EN, 0);
	gs101_csis_rmw(regs + CSIS_PHY_CMN_CTRL, CSIS_PHY_CMN_CTRL_ENABLE_CLK, 0);
}

/*
 * Wait for a frame the link received whole and without errors. The WDMA
 * channel must be enabled between two frames: enabled while a frame is
 * arriving, it takes the boundary at a random place, flags an overlap and
 * stops for good.
 */
static int gs101_csis_wait_clean_frame(struct gs101_csis_link *link)
{
	void __iomem *regs = link->regs;
	unsigned long timeout = jiffies + msecs_to_jiffies(1000);
	u32 src0, src1;

	writel(~0U, regs + CSIS_INT_SRC0);
	writel(~0U, regs + CSIS_INT_SRC1);

	while (time_before(jiffies, timeout)) {
		src1 = readl(regs + CSIS_INT_SRC1);
		if (src1 & CSIS_INT_SRC1_FRAMEEND) {
			src0 = readl(regs + CSIS_INT_SRC0);
			writel(~0U, regs + CSIS_INT_SRC0);
			writel(~0U, regs + CSIS_INT_SRC1);
			if ((src1 & CSIS_INT_SRC1_FRAMESTART) &&
			    !(src1 & (CSIS_INT_SRC1_LOST_FS | CSIS_INT_SRC1_LOST_FE)) &&
			    !(src0 & CSIS_INT_SRC0_ERRORS))
				return 0;
		}
		usleep_range(500, 1000);
	}

	return -ETIMEDOUT;
}

static irqreturn_t gs101_csis_irq(int irq, void *data)
{
	struct gs101_csis *csis = data;
	void __iomem *ctx = gs101_csis_ctx(csis);
	struct gs101_csis_buffer *done = NULL, *next;
	struct gs101_csis_link *link;
	u32 src, ptr;

	src = readl(ctx + WDMA_CTX_INT_SRC);
	if (!src)
		return IRQ_NONE;
	writel(src, ctx + WDMA_CTX_INT_SRC);

	spin_lock(&csis->active_lock);
	link = csis->active;
	if (!link) {
		spin_unlock(&csis->active_lock);
		return IRQ_HANDLED;
	}

	if (src & WDMA_INT_ERRORS)
		dev_warn_ratelimited(csis->dev, "link%u: WDMA error %#x\n",
				     link->index, src);

	spin_lock(&link->buf_lock);
	/*
	 * Frame end normally comes together with the next frame start:
	 * "writing" still names the slot that has just completed, while the
	 * channel already writes the other one.
	 */
	if (src & WDMA_INT_FRAME_END) {
		unsigned int slot = link->writing;

		done = link->slot_buf[slot];
		next = list_first_entry_or_null(&link->buf_list,
						struct gs101_csis_buffer, list);
		if (next)
			list_del(&next->list);
		link->slot_buf[slot] = next;
		gs101_csis_wdma_set_slot(link, slot, gs101_csis_buf_addr(link, next));
	}
	if (src & WDMA_INT_FRAME_START) {
		ptr = FIELD_GET(WDMA_CH_ACT_FRAMEPTR, readl(ctx + WDMA_CH_ACT_CTRL));
		if (ptr <= 1)
			link->writing = ptr;
		else
			link->writing ^= 1;
	}
	spin_unlock(&link->buf_lock);
	spin_unlock(&csis->active_lock);

	if (done) {
		struct vb2_plane *plane = &done->vb.vb2_buf.planes[0];

		/* vb2 clears data_offset at every queueing. */
		plane->data_offset = link->skip_lines *
				     link->pix.plane_fmt[0].bytesperline;
		vb2_set_plane_payload(&done->vb.vb2_buf, 0,
				      link->pix.plane_fmt[0].sizeimage);
		done->vb.vb2_buf.timestamp = ktime_get_ns();
		done->vb.sequence = link->sequence++;
		done->vb.field = V4L2_FIELD_NONE;
		vb2_buffer_done(&done->vb.vb2_buf,
				src & WDMA_INT_ERRORS ? VB2_BUF_STATE_ERROR :
							VB2_BUF_STATE_DONE);
	}

	return IRQ_HANDLED;
}

/* ---------------- subdev ---------------- */

static inline struct gs101_csis_link *sd_to_link(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gs101_csis_link, sd);
}

static int gs101_csis_enable_streams(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     u32 pad, u64 streams_mask)
{
	struct gs101_csis_link *link = sd_to_link(sd);
	struct gs101_csis *csis = link->csis;
	const struct v4l2_mbus_framefmt *fmt;
	union phy_configure_opts opts = { };
	struct v4l2_subdev *sensor;
	s64 link_freq;
	int ret;

	link->sensor_pad = media_pad_remote_pad_unique(&link->pads[GS101_CSIS_PAD_SINK]);
	if (IS_ERR(link->sensor_pad))
		return PTR_ERR(link->sensor_pad);
	sensor = media_entity_to_v4l2_subdev(link->sensor_pad->entity);

	/* 10 bits per pixel, two bits per lane per clock cycle */
	link_freq = v4l2_get_link_freq(link->sensor_pad, 10, 2 * link->lanes);
	if (link_freq < 0) {
		dev_err(csis->dev, "link%u: no link frequency: %lld\n",
			link->index, link_freq);
		return link_freq;
	}

	opts.mipi_dphy.lanes = link->lanes;
	opts.mipi_dphy.hs_clk_rate = link_freq * 2;
	ret = phy_init(link->phy);
	if (ret)
		return ret;
	ret = phy_configure(link->phy, &opts);
	if (ret)
		goto err_exit;
	ret = phy_power_on(link->phy);
	if (ret)
		goto err_exit;

	fmt = v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK);
	gs101_csis_link_start(link, fmt);

	ret = v4l2_subdev_enable_streams(sensor, link->sensor_pad->index, BIT(0));
	if (ret)
		goto err_stop;

	if (gs101_csis_wait_clean_frame(link))
		dev_warn(csis->dev, "link%u: no clean frame within 1 s\n",
			 link->index);

	return 0;

err_stop:
	gs101_csis_link_stop(link);
	phy_power_off(link->phy);
err_exit:
	phy_exit(link->phy);
	return ret;
}

static int gs101_csis_disable_streams(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      u32 pad, u64 streams_mask)
{
	struct gs101_csis_link *link = sd_to_link(sd);
	struct v4l2_subdev *sensor;

	sensor = media_entity_to_v4l2_subdev(link->sensor_pad->entity);
	v4l2_subdev_disable_streams(sensor, link->sensor_pad->index, BIT(0));
	gs101_csis_link_stop(link);
	phy_power_off(link->phy);
	phy_exit(link->phy);

	return 0;
}

static int gs101_csis_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	const struct v4l2_mbus_framefmt *fmt;

	if (code->pad == GS101_CSIS_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		fmt = v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SOURCE);
		code->code = fmt->code;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(gs101_csis_formats))
		return -EINVAL;
	code->code = gs101_csis_formats[code->index].code;

	return 0;
}

static int gs101_csis_set_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt;

	/* The source pad follows the sink pad. */
	if (format->pad == GS101_CSIS_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, format);

	if (!gs101_csis_find_code(format->format.code))
		format->format.code = gs101_csis_formats[0].code;
	format->format.width = clamp_t(u32, ALIGN(format->format.width, 4),
				       GS101_CSIS_MIN_SIZE, GS101_CSIS_MAX_WIDTH);
	format->format.height = clamp_t(u32, format->format.height,
					GS101_CSIS_MIN_SIZE,
					GS101_CSIS_MAX_HEIGHT);
	format->format.field = V4L2_FIELD_NONE;
	if (format->format.colorspace == V4L2_COLORSPACE_DEFAULT)
		format->format.colorspace = V4L2_COLORSPACE_RAW;

	fmt = v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SINK);
	*fmt = format->format;
	fmt = v4l2_subdev_state_get_format(state, GS101_CSIS_PAD_SOURCE);
	*fmt = format->format;

	return 0;
}

static int gs101_csis_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format format = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = GS101_CSIS_PAD_SINK,
		.format = {
			.code = gs101_csis_formats[0].code,
			.width = GS101_CSIS_DEF_WIDTH,
			.height = GS101_CSIS_DEF_HEIGHT,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	return gs101_csis_set_fmt(sd, state, &format);
}

static const struct v4l2_subdev_video_ops gs101_csis_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gs101_csis_pad_ops = {
	.enum_mbus_code = gs101_csis_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gs101_csis_set_fmt,
	.enable_streams = gs101_csis_enable_streams,
	.disable_streams = gs101_csis_disable_streams,
};

static const struct v4l2_subdev_ops gs101_csis_subdev_ops = {
	.video = &gs101_csis_video_ops,
	.pad = &gs101_csis_pad_ops,
};

static const struct v4l2_subdev_internal_ops gs101_csis_internal_ops = {
	.init_state = gs101_csis_init_state,
};

static const struct media_entity_operations gs101_csis_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* ---------------- video node ---------------- */

static void gs101_csis_fill_pix(struct gs101_csis_link *link,
				struct v4l2_pix_format_mplane *pix)
{
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	unsigned int min_bpl;

	if (!gs101_csis_find_fourcc(pix->pixelformat))
		pix->pixelformat = gs101_csis_formats[0].fourcc;
	pix->width = clamp_t(u32, ALIGN(pix->width, 4), GS101_CSIS_MIN_SIZE,
			     GS101_CSIS_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height, GS101_CSIS_MIN_SIZE,
			      GS101_CSIS_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->reserved, 0, sizeof(pix->reserved));

	/*
	 * 16 bits per pixel. A 64-byte multiple lets the GPU import the
	 * buffers; a larger stride from the caller is kept. The lines the
	 * sensor sends before the image are in the plane too.
	 */
	min_bpl = ALIGN(pix->width * 2, 64);
	plane->bytesperline = ALIGN(max(plane->bytesperline, min_bpl), 64);
	plane->sizeimage = plane->bytesperline *
			   (pix->height + link->skip_lines);
	memset(plane->reserved, 0, sizeof(plane->reserved));
}

static int gs101_csis_querycap(struct file *file, void *priv,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, "gs101-csis", sizeof(cap->driver));
	strscpy(cap->card, "gs101 CSIS", sizeof(cap->card));

	return 0;
}

static int gs101_csis_enum_fmt(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(gs101_csis_formats); i++) {
		if (f->mbus_code && gs101_csis_formats[i].code != f->mbus_code)
			continue;
		if (n++ == f->index) {
			f->pixelformat = gs101_csis_formats[i].fourcc;
			return 0;
		}
	}

	return -EINVAL;
}

static int gs101_csis_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !gs101_csis_find_fourcc(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = GS101_CSIS_MIN_SIZE;
	fsize->stepwise.max_width = GS101_CSIS_MAX_WIDTH;
	fsize->stepwise.step_width = 4;
	fsize->stepwise.min_height = GS101_CSIS_MIN_SIZE;
	fsize->stepwise.max_height = GS101_CSIS_MAX_HEIGHT;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int gs101_csis_g_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct gs101_csis_link *link = video_drvdata(file);

	f->fmt.pix_mp = link->pix;

	return 0;
}

static int gs101_csis_try_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct gs101_csis_link *link = video_drvdata(file);

	gs101_csis_fill_pix(link, &f->fmt.pix_mp);

	return 0;
}

static int gs101_csis_s_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct gs101_csis_link *link = video_drvdata(file);

	if (vb2_is_busy(&link->queue))
		return -EBUSY;

	gs101_csis_fill_pix(link, &f->fmt.pix_mp);
	link->pix = f->fmt.pix_mp;

	return 0;
}

static const struct v4l2_ioctl_ops gs101_csis_ioctl_ops = {
	.vidioc_querycap = gs101_csis_querycap,
	.vidioc_enum_fmt_vid_cap = gs101_csis_enum_fmt,
	.vidioc_enum_framesizes = gs101_csis_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = gs101_csis_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = gs101_csis_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = gs101_csis_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations gs101_csis_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

static int gs101_csis_video_link_validate(struct media_link *mlink)
{
	struct video_device *vdev =
		media_entity_to_video_device(mlink->sink->entity);
	struct gs101_csis_link *link = video_get_drvdata(vdev);
	struct v4l2_subdev *sd =
		media_entity_to_v4l2_subdev(mlink->source->entity);
	const struct gs101_csis_format *f;
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	fmt = v4l2_subdev_state_get_format(state, mlink->source->index);
	f = gs101_csis_find_fourcc(link->pix.pixelformat);
	if (fmt->width != link->pix.width || fmt->height != link->pix.height ||
	    !f || f->code != fmt->code) {
		dev_dbg(link->csis->dev,
			"link%u: format mismatch: %ux%u %#x on the subdev, %ux%u %p4cc on the video node\n",
			link->index, fmt->width, fmt->height, fmt->code,
			link->pix.width, link->pix.height,
			&link->pix.pixelformat);
		ret = -EPIPE;
	}
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct media_entity_operations gs101_csis_vdev_entity_ops = {
	.link_validate = gs101_csis_video_link_validate,
};

/* ---------------- vb2 ---------------- */

static int gs101_csis_queue_setup(struct vb2_queue *q,
				  unsigned int *num_buffers,
				  unsigned int *num_planes,
				  unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct gs101_csis_link *link = vb2_get_drv_priv(q);

	unsigned int size = link->pix.plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int gs101_csis_buf_prepare(struct vb2_buffer *vb)
{
	struct gs101_csis_link *link = vb2_get_drv_priv(vb->vb2_queue);

	unsigned int size = link->pix.plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);

	return 0;
}

static void gs101_csis_buf_queue(struct vb2_buffer *vb)
{
	struct gs101_csis_link *link = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct gs101_csis_buffer *buf =
		container_of(vbuf, struct gs101_csis_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&link->buf_lock, flags);
	list_add_tail(&buf->list, &link->buf_list);
	spin_unlock_irqrestore(&link->buf_lock, flags);
}

static void gs101_csis_return_buffers(struct gs101_csis_link *link,
				      enum vb2_buffer_state state)
{
	struct gs101_csis_buffer *buf, *tmp;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&link->buf_lock, flags);
	for (i = 0; i < ARRAY_SIZE(link->slot_buf); i++) {
		if (link->slot_buf[i])
			vb2_buffer_done(&link->slot_buf[i]->vb.vb2_buf, state);
		link->slot_buf[i] = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &link->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&link->buf_lock, flags);
}

static struct gs101_csis_buffer *gs101_csis_take_buf(struct gs101_csis_link *link)
{
	struct gs101_csis_buffer *buf;

	buf = list_first_entry_or_null(&link->buf_list,
				       struct gs101_csis_buffer, list);
	if (buf)
		list_del(&buf->list);
	return buf;
}

static int gs101_csis_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gs101_csis_link *link = vb2_get_drv_priv(q);
	struct gs101_csis *csis = link->csis;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&csis->active_lock, flags);
	if (csis->active) {
		spin_unlock_irqrestore(&csis->active_lock, flags);
		ret = -EBUSY;
		goto err_return;
	}
	csis->active = link;
	spin_unlock_irqrestore(&csis->active_lock, flags);

	ret = video_device_pipeline_start(&link->vdev, &link->pipe);
	if (ret)
		goto err_inactive;

	link->scratch_size = link->pix.plane_fmt[0].sizeimage;
	link->scratch = dma_alloc_coherent(csis->dev, link->scratch_size,
					   &link->scratch_addr, GFP_KERNEL);
	if (!link->scratch) {
		ret = -ENOMEM;
		goto err_pipeline;
	}

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(csis->clks), csis->clks);
	if (ret)
		goto err_scratch;

	if (csis->dvfs) {
		csis->dvfs_saved = clk_get_rate(csis->dvfs);
		ret = clk_set_rate(csis->dvfs, GS101_CSIS_DVFS_RATE);
		if (ret)
			dev_warn(csis->dev, "CAM DVFS vote failed: %d\n", ret);
	}

	spin_lock_irqsave(&link->buf_lock, flags);
	link->slot_buf[0] = gs101_csis_take_buf(link);
	link->slot_buf[1] = gs101_csis_take_buf(link);
	link->writing = 0;
	link->sequence = 0;
	spin_unlock_irqrestore(&link->buf_lock, flags);

	ret = gs101_csis_wdma_setup(link);
	if (ret)
		goto err_clk;

	ret = v4l2_subdev_enable_streams(&link->sd, GS101_CSIS_PAD_SOURCE, BIT(0));
	if (ret)
		goto err_wdma;

	/* The link has just passed a frame end: enable the channel now. */
	gs101_csis_wdma_enable(link, true);

	return 0;

err_wdma:
	gs101_csis_wdma_stop(link);
err_clk:
	if (csis->dvfs && csis->dvfs_saved)
		clk_set_rate(csis->dvfs, csis->dvfs_saved);
	clk_bulk_disable_unprepare(ARRAY_SIZE(csis->clks), csis->clks);
err_scratch:
	dma_free_coherent(csis->dev, link->scratch_size, link->scratch,
			  link->scratch_addr);
	link->scratch = NULL;
err_pipeline:
	video_device_pipeline_stop(&link->vdev);
err_inactive:
	spin_lock_irqsave(&csis->active_lock, flags);
	csis->active = NULL;
	spin_unlock_irqrestore(&csis->active_lock, flags);
err_return:
	gs101_csis_return_buffers(link, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void gs101_csis_stop_streaming(struct vb2_queue *q)
{
	struct gs101_csis_link *link = vb2_get_drv_priv(q);
	struct gs101_csis *csis = link->csis;
	unsigned long flags;

	v4l2_subdev_disable_streams(&link->sd, GS101_CSIS_PAD_SOURCE, BIT(0));
	gs101_csis_wdma_stop(link);
	synchronize_irq(csis->irq);

	spin_lock_irqsave(&csis->active_lock, flags);
	csis->active = NULL;
	spin_unlock_irqrestore(&csis->active_lock, flags);

	if (csis->dvfs && csis->dvfs_saved)
		clk_set_rate(csis->dvfs, csis->dvfs_saved);
	clk_bulk_disable_unprepare(ARRAY_SIZE(csis->clks), csis->clks);

	video_device_pipeline_stop(&link->vdev);
	gs101_csis_return_buffers(link, VB2_BUF_STATE_ERROR);

	dma_free_coherent(csis->dev, link->scratch_size, link->scratch,
			  link->scratch_addr);
	link->scratch = NULL;
}

static const struct vb2_ops gs101_csis_vb2_ops = {
	.queue_setup = gs101_csis_queue_setup,
	.buf_prepare = gs101_csis_buf_prepare,
	.buf_queue = gs101_csis_buf_queue,
	.start_streaming = gs101_csis_start_streaming,
	.stop_streaming = gs101_csis_stop_streaming,
};

/* ---------------- setup ---------------- */

static int gs101_csis_link_init(struct gs101_csis *csis,
				struct gs101_csis_link *link)
{
	struct v4l2_subdev *sd = &link->sd;
	struct video_device *vdev = &link->vdev;
	struct vb2_queue *q = &link->queue;
	int ret;

	mutex_init(&link->lock);
	spin_lock_init(&link->buf_lock);
	INIT_LIST_HEAD(&link->buf_list);

	link->pix.width = GS101_CSIS_DEF_WIDTH;
	link->pix.height = GS101_CSIS_DEF_HEIGHT;
	gs101_csis_fill_pix(link, &link->pix);

	v4l2_subdev_init(sd, &gs101_csis_subdev_ops);
	sd->internal_ops = &gs101_csis_internal_ops;
	sd->owner = THIS_MODULE;
	sd->dev = csis->dev;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &gs101_csis_entity_ops;
	snprintf(sd->name, sizeof(sd->name), "gs101-csis link%u", link->index);

	link->pads[GS101_CSIS_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
						MEDIA_PAD_FL_MUST_CONNECT;
	link->pads[GS101_CSIS_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, GS101_CSIS_NUM_PADS,
				     link->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_entity;

	ret = v4l2_device_register_subdev(&csis->v4l2_dev, sd);
	if (ret)
		goto err_subdev;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = link;
	q->buf_struct_size = sizeof(struct gs101_csis_buffer);
	q->ops = &gs101_csis_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 2;
	q->lock = &link->lock;
	q->dev = csis->dev;
	ret = vb2_queue_init(q);
	if (ret)
		goto err_unregister;

	snprintf(vdev->name, sizeof(vdev->name), "gs101-csis link%u capture",
		 link->index);
	vdev->fops = &gs101_csis_fops;
	vdev->ioctl_ops = &gs101_csis_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &csis->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &link->lock;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	vdev->entity.ops = &gs101_csis_vdev_entity_ops;
	video_set_drvdata(vdev, link);

	link->vdev_pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &link->vdev_pad);
	if (ret)
		goto err_unregister;

	return 0;

err_unregister:
	v4l2_device_unregister_subdev(sd);
err_subdev:
	v4l2_subdev_cleanup(sd);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void gs101_csis_link_cleanup(struct gs101_csis_link *link)
{
	vb2_video_unregister_device(&link->vdev);
	media_entity_cleanup(&link->vdev.entity);
	v4l2_device_unregister_subdev(&link->sd);
	v4l2_subdev_cleanup(&link->sd);
	media_entity_cleanup(&link->sd.entity);
	mutex_destroy(&link->lock);
}

static int gs101_csis_notify_bound(struct v4l2_async_notifier *notifier,
				   struct v4l2_subdev *sd,
				   struct v4l2_async_connection *asc)
{
	struct gs101_csis_asd *asd = container_of(asc, struct gs101_csis_asd, asc);
	struct gs101_csis_link *link = asd->link;
	u32 lines = 0;
	int ret;

	ret = v4l2_subdev_call(sd, sensor, g_skip_top_lines, &lines);
	if (ret && ret != -ENOIOCTLCMD)
		return ret;
	if (lines > GS101_CSIS_MAX_SKIP_LINES) {
		dev_err(link->csis->dev, "link%u: %s skips %u lines\n",
			link->index, sd->name, lines);
		return -EINVAL;
	}
	link->skip_lines = ret ? 0 : lines;
	gs101_csis_fill_pix(link, &link->pix);

	return v4l2_create_fwnode_links_to_pad(sd, &link->pads[GS101_CSIS_PAD_SINK],
					       MEDIA_LNK_FL_ENABLED |
					       MEDIA_LNK_FL_IMMUTABLE);
}

static int gs101_csis_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct gs101_csis *csis = container_of(notifier, struct gs101_csis,
					       notifier);
	unsigned int i;
	int ret;

	for (i = 0; i < GS101_CSIS_NUM_LINKS; i++) {
		struct gs101_csis_link *link = csis->link[i];

		if (!link)
			continue;

		ret = video_register_device(&link->vdev, VFL_TYPE_VIDEO, -1);
		if (ret)
			return ret;

		ret = media_create_pad_link(&link->sd.entity,
					    GS101_CSIS_PAD_SOURCE,
					    &link->vdev.entity, 0,
					    MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
		if (ret)
			return ret;
	}

	ret = v4l2_device_register_subdev_nodes(&csis->v4l2_dev);
	if (ret)
		return ret;

	return media_device_register(&csis->mdev);
}

static const struct v4l2_async_notifier_operations gs101_csis_notify_ops = {
	.bound = gs101_csis_notify_bound,
	.complete = gs101_csis_notify_complete,
};

static int gs101_csis_parse_endpoint(struct gs101_csis *csis,
				     struct fwnode_handle *ep)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct device *dev = csis->dev;
	struct fwnode_endpoint fep;
	struct gs101_csis_link *link;
	struct gs101_csis_asd *asd;
	char name[8];
	int ret;

	ret = fwnode_graph_parse_endpoint(ep, &fep);
	if (ret)
		return ret;
	if (fep.port >= GS101_CSIS_NUM_LINKS || csis->link[fep.port])
		return dev_err_probe(dev, -EINVAL, "bad port %u\n", fep.port);

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret)
		return dev_err_probe(dev, ret, "port %u: bad endpoint\n",
				     fep.port);

	link = devm_kzalloc(dev, sizeof(*link), GFP_KERNEL);
	if (!link)
		return -ENOMEM;
	link->csis = csis;
	link->index = fep.port;
	link->lanes = vep.bus.mipi_csi2.num_data_lanes;
	link->regs = csis->links + link->index * GS101_CSIS_LINK_SIZE;

	snprintf(name, sizeof(name), "link%u", link->index);
	link->phy = devm_phy_get(dev, name);
	if (IS_ERR(link->phy))
		return dev_err_probe(dev, PTR_ERR(link->phy), "no PHY for %s\n",
				     name);

	ret = gs101_csis_link_init(csis, link);
	if (ret)
		return ret;
	csis->link[link->index] = link;

	asd = v4l2_async_nf_add_fwnode_remote(&csis->notifier, ep,
					      struct gs101_csis_asd);
	if (IS_ERR(asd))
		return dev_err_probe(dev, PTR_ERR(asd),
				     "%s: cannot add the sensor\n", name);
	asd->link = link;

	return 0;
}

static void gs101_csis_cleanup(struct gs101_csis *csis)
{
	unsigned int i;

	v4l2_async_nf_unregister(&csis->notifier);
	v4l2_async_nf_cleanup(&csis->notifier);
	media_device_unregister(&csis->mdev);
	for (i = 0; i < GS101_CSIS_NUM_LINKS; i++)
		if (csis->link[i])
			gs101_csis_link_cleanup(csis->link[i]);
	v4l2_device_unregister(&csis->v4l2_dev);
	media_device_cleanup(&csis->mdev);
}

static int gs101_csis_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *ep;
	struct gs101_csis *csis;
	int ret;

	csis = devm_kzalloc(dev, sizeof(*csis), GFP_KERNEL);
	if (!csis)
		return -ENOMEM;
	csis->dev = dev;
	spin_lock_init(&csis->active_lock);
	platform_set_drvdata(pdev, csis);

	csis->links = devm_platform_ioremap_resource_byname(pdev, "link");
	if (IS_ERR(csis->links))
		return PTR_ERR(csis->links);
	csis->ebuf = devm_platform_ioremap_resource_byname(pdev, "ebuf");
	if (IS_ERR(csis->ebuf))
		return PTR_ERR(csis->ebuf);
	csis->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(csis->dma))
		return PTR_ERR(csis->dma);

	csis->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "samsung,sysreg");
	if (IS_ERR(csis->sysreg))
		return dev_err_probe(dev, PTR_ERR(csis->sysreg),
				     "no CSIS system registers\n");

	csis->clks[0].id = "pclk";
	csis->clks[1].id = "link";
	csis->clks[2].id = "dma";
	csis->clks[3].id = "ebuf";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(csis->clks), csis->clks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get the clocks\n");
	csis->dvfs = devm_clk_get_optional(dev, "dvfs");
	if (IS_ERR(csis->dvfs))
		return dev_err_probe(dev, PTR_ERR(csis->dvfs),
				     "cannot get the DVFS clock\n");

	/* The WDMA takes 32-bit addresses. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = devm_of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "cannot use the memory region\n");

	csis->irq = platform_get_irq_byname(pdev, "dma0");
	if (csis->irq < 0)
		return csis->irq;
	ret = devm_request_irq(dev, csis->irq, gs101_csis_irq, 0,
			       dev_name(dev), csis);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the IRQ\n");

	csis->mdev.dev = dev;
	strscpy(csis->mdev.model, "gs101-csis", sizeof(csis->mdev.model));
	media_device_init(&csis->mdev);
	csis->v4l2_dev.mdev = &csis->mdev;
	ret = v4l2_device_register(dev, &csis->v4l2_dev);
	if (ret) {
		media_device_cleanup(&csis->mdev);
		return ret;
	}

	v4l2_async_nf_init(&csis->notifier, &csis->v4l2_dev);
	csis->notifier.ops = &gs101_csis_notify_ops;

	fwnode_graph_for_each_endpoint(dev_fwnode(dev), ep) {
		ret = gs101_csis_parse_endpoint(csis, ep);
		if (ret) {
			fwnode_handle_put(ep);
			goto err_cleanup;
		}
	}

	ret = v4l2_async_nf_register(&csis->notifier);
	if (ret)
		goto err_cleanup;

	return 0;

err_cleanup:
	gs101_csis_cleanup(csis);
	return ret;
}

static void gs101_csis_remove(struct platform_device *pdev)
{
	gs101_csis_cleanup(platform_get_drvdata(pdev));
}

static const struct of_device_id gs101_csis_of_match[] = {
	{ .compatible = "google,gs101-csis" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_csis_of_match);

static struct platform_driver gs101_csis_driver = {
	.probe = gs101_csis_probe,
	.remove = gs101_csis_remove,
	.driver = {
		.name = "gs101-csis",
		.of_match_table = gs101_csis_of_match,
	},
};
module_platform_driver(gs101_csis_driver);

MODULE_DESCRIPTION("Google gs101 CSIS camera receiver");
MODULE_LICENSE("GPL");
