// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.

#define CREATE_TRACE_POINTS
#include <trace/events/qcom_geni_i2c.h>

#include <linux/acpi.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/dma/qcom-gpi-dma.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/qcom/geni-se.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#define SE_I2C_TX_TRANS_LEN		0x26c
#define SE_I2C_RX_TRANS_LEN		0x270
#define SE_I2C_SCL_COUNTERS		0x278

#define SE_I2C_ERR  (M_CMD_OVERRUN_EN | M_ILLEGAL_CMD_EN | M_CMD_FAILURE_EN |\
			M_GP_IRQ_1_EN | M_GP_IRQ_3_EN | M_GP_IRQ_4_EN)

/* M_CMD OP codes for I2C */
#define I2C_WRITE		0x1
#define I2C_READ		0x2
#define I2C_WRITE_READ		0x3
#define I2C_ADDR_ONLY		0x4
#define I2C_BUS_CLEAR		0x6
#define I2C_STOP_ON_BUS		0x7
/* M_CMD params for I2C */
#define PRE_CMD_DELAY		BIT(0)
#define TIMESTAMP_BEFORE	BIT(1)
#define STOP_STRETCH		BIT(2)
#define TIMESTAMP_AFTER		BIT(3)
#define POST_COMMAND_DELAY	BIT(4)
#define IGNORE_ADD_NACK		BIT(6)
#define READ_FINISHED_WITH_ACK	BIT(7)
#define BYPASS_ADDR_PHASE	BIT(8)
#define SLV_ADDR_MSK		GENMASK(15, 9)
#define SLV_ADDR_SHFT		9
/* I2C SCL COUNTER fields */
#define HIGH_COUNTER_MSK	GENMASK(29, 20)
#define HIGH_COUNTER_SHFT	20
#define LOW_COUNTER_MSK		GENMASK(19, 10)
#define LOW_COUNTER_SHFT	10
#define CYCLE_COUNTER_MSK	GENMASK(9, 0)

#define I2C_PACK_TX		BIT(0)
#define I2C_PACK_RX		BIT(1)

enum geni_i2c_err_code {
	GP_IRQ0,
	ADDR_NACK,
	DATA_NACK,
	GP_IRQ2,
	BUS_PROTO,
	ARB_LOST,
	GP_IRQ5,
	GENI_OVERRUN,
	GENI_ILLEGAL_CMD,
	GENI_ABORT_DONE,
	GENI_TIMEOUT,
};

#define I2C_AUTO_SUSPEND_DELAY	25
#define PACKING_BYTES_PW	4

#define ABORT_TIMEOUT		HZ
#define CANCEL_TIMEOUT		HZ
#define XFER_TIMEOUT		HZ
#define RST_TIMEOUT		HZ

#define GENI_SE_CLK_32MHZ	(32 * HZ_PER_MHZ)
#define GENI_SE_CLK_19P2MHZ	19200000UL

struct geni_i2c_desc {
	bool no_dma_support;
	unsigned int tx_fifo_depth;
	int (*resources_init)(struct geni_se *se);
	int (*set_rate)(struct geni_se *se, unsigned long freq);
	int (*power_on)(struct geni_se *se);
	int (*power_off)(struct geni_se *se);
};

struct geni_i2c_gpi_buf {
	void *buf;
	dma_addr_t addr;
	enum dma_data_direction dir;
};

struct geni_i2c_dev {
	struct geni_se se;
	struct device *wrapper_dev;
	u32 tx_wm;
	int irq;
	int err;
	struct i2c_adapter adap;
	struct completion done;
	struct completion abort_done;
	struct completion cancel_done;
	struct completion tx_reset_done;
	struct completion rx_reset_done;
	struct i2c_msg *cur;
	int cur_wr;
	int cur_rd;
	spinlock_t lock;
	u32 clk_freq_out;
	const struct geni_i2c_clk_fld *clk_fld;
	u32 clk_idx;
	void *dma_buf;
	size_t xfer_len;
	dma_addr_t dma_addr;
	struct dma_chan *tx_c;
	struct dma_chan *rx_c;
	bool no_dma;
	enum geni_se_xfer_mode mode;
	bool gpi_needs_reset;
	struct geni_i2c_gpi_buf window[2];
	const struct geni_i2c_desc *dev_data;
};

struct geni_i2c_err_log {
	int err;
	const char *msg;
};

static const struct geni_i2c_err_log gi2c_log[] = {
	[GP_IRQ0] = {-EIO, "Unknown I2C err GP_IRQ0"},
	[ADDR_NACK] = {-ENXIO, "NACK: target device unresponsive, check its power/reset-ln"},
	[DATA_NACK] = {-EIO, "Data NACK: TX transfer NACK"},
	[GP_IRQ2] = {-EIO, "Unknown I2C err GP IRQ2"},
	[BUS_PROTO] = {-EPROTO, "Bus proto err, noisy/unexpected start/stop"},
	[ARB_LOST] = {-EAGAIN, "Bus arbitration lost, clock line undriveable"},
	[GP_IRQ5] = {-EIO, "Unknown I2C err GP IRQ5"},
	[GENI_OVERRUN] = {-EIO, "Cmd overrun, check GENI cmd-state machine"},
	[GENI_ILLEGAL_CMD] = {-EIO, "Illegal cmd, check GENI cmd-state machine"},
	[GENI_ABORT_DONE] = {-ETIMEDOUT, "Abort after timeout successful"},
	[GENI_TIMEOUT] = {-ETIMEDOUT, "I2C TXN timed out"},
};

struct geni_i2c_clk_fld {
	u32	clk_freq_out;
	u8	clk_div;
	u8	t_high_cnt;
	u8	t_low_cnt;
	u8	t_cycle_cnt;
};

/*
 * Hardware uses the underlying formula to calculate time periods of
 * SCL clock cycle. Firmware uses some additional cycles excluded from the
 * below formula and it is confirmed that the time periods are within
 * specification limits.
 *
 * time of high period of SCL: t_high = (t_high_cnt * clk_div) / source_clock
 * time of low period of SCL: t_low = (t_low_cnt * clk_div) / source_clock
 * time of full period of SCL: t_cycle = (t_cycle_cnt * clk_div) / source_clock
 * clk_freq_out = t / t_cycle
 * source_clock = 19.2 MHz
 */
static const struct geni_i2c_clk_fld geni_i2c_clk_map_19p2mhz[] = {
	{ I2C_MAX_STANDARD_MODE_FREQ, 7, 10, 12, 26 },
	{ I2C_MAX_FAST_MODE_FREQ, 2,  5, 11, 22 },
	{ I2C_MAX_FAST_MODE_PLUS_FREQ, 1, 2,  8, 18 },
	{}
};

/* source_clock = 32 MHz */
static const struct geni_i2c_clk_fld geni_i2c_clk_map_32mhz[] = {
	{ I2C_MAX_STANDARD_MODE_FREQ, 12, 9, 10, 26 },
	{ I2C_MAX_FAST_MODE_FREQ, 4, 3, 9, 19 },
	{ I2C_MAX_FAST_MODE_PLUS_FREQ, 2, 3, 5, 15 },
	{}
};

static int geni_i2c_clk_map_idx(struct geni_i2c_dev *gi2c)
{
	const struct geni_i2c_clk_fld *itr;
	unsigned long req_freq, res_freq;
	int ret;

	/*
	 * Use 32 MHz only if already selected, otherwise use 19.2 MHz.
	 * Preferring 32 MHz merely because DFS supports it breaks I2C
	 * transfers on X1E80100 CRD.
	 */
	if (clk_get_rate(gi2c->se.clk) == GENI_SE_CLK_32MHZ) {
		req_freq = GENI_SE_CLK_32MHZ;
		itr = geni_i2c_clk_map_32mhz;
	} else {
		req_freq = GENI_SE_CLK_19P2MHZ;
		itr = geni_i2c_clk_map_19p2mhz;
	}

	ret = geni_se_clk_freq_match(&gi2c->se, req_freq, &gi2c->clk_idx,
				     &res_freq, true);
	if (ret)
		return dev_err_probe(gi2c->se.dev, ret,
				     "Failed to find SE source clock %lu Hz\n",
				     req_freq);
	if (res_freq != req_freq) {
		dev_err(gi2c->se.dev, "Unsupported SE source clock %lu Hz\n",
			res_freq);
		return -EINVAL;
	}

	while (itr->clk_freq_out != 0) {
		if (itr->clk_freq_out == gi2c->clk_freq_out) {
			gi2c->clk_fld = itr;
			dev_dbg(gi2c->se.dev,
				"I2C clk selected: freq: %u Hz, clk_idx: %u\n",
				gi2c->clk_freq_out, gi2c->clk_idx);
			return 0;
		}
		itr++;
	}

	dev_err(gi2c->se.dev, "Unsupported I2C output frequency %u Hz\n", gi2c->clk_freq_out);

	return -EINVAL;
}

static int qcom_geni_i2c_conf(struct geni_se *se, unsigned long freq)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(se->dev);
	const struct geni_i2c_clk_fld *itr = gi2c->clk_fld;
	u32 val;

	writel_relaxed(gi2c->clk_idx, gi2c->se.base + SE_GENI_CLK_SEL);

	val = (itr->clk_div << CLK_DIV_SHFT) | SER_CLK_EN;
	writel_relaxed(val, gi2c->se.base + GENI_SER_M_CLK_CFG);

	val = itr->t_high_cnt << HIGH_COUNTER_SHFT;
	val |= itr->t_low_cnt << LOW_COUNTER_SHFT;
	val |= itr->t_cycle_cnt;
	writel_relaxed(val, gi2c->se.base + SE_I2C_SCL_COUNTERS);
	trace_geni_i2c_bus_setup(gi2c->se.dev, gi2c->clk_freq_out,
				 itr->clk_div, itr->t_high_cnt,
				 itr->t_low_cnt, itr->t_cycle_cnt);
	return 0;
}

static void geni_i2c_err_misc(struct geni_i2c_dev *gi2c)
{
	u32 m_cmd = readl_relaxed(gi2c->se.base + SE_GENI_M_CMD0);
	u32 m_stat = readl_relaxed(gi2c->se.base + SE_GENI_M_IRQ_STATUS);
	u32 geni_s = readl_relaxed(gi2c->se.base + SE_GENI_STATUS);
	u32 geni_ios = readl_relaxed(gi2c->se.base + SE_GENI_IOS);
	u32 dma = readl_relaxed(gi2c->se.base + SE_GENI_DMA_MODE_EN);
	u32 rx_st, tx_st;

	if (dma) {
		rx_st = readl_relaxed(gi2c->se.base + SE_DMA_RX_IRQ_STAT);
		tx_st = readl_relaxed(gi2c->se.base + SE_DMA_TX_IRQ_STAT);
	} else {
		rx_st = readl_relaxed(gi2c->se.base + SE_GENI_RX_FIFO_STATUS);
		tx_st = readl_relaxed(gi2c->se.base + SE_GENI_TX_FIFO_STATUS);
	}
	dev_dbg(gi2c->se.dev, "DMA:%d tx_stat:0x%x, rx_stat:0x%x, irq-stat:0x%x\n",
		dma, tx_st, rx_st, m_stat);
	dev_dbg(gi2c->se.dev, "m_cmd:0x%x, geni_status:0x%x, geni_ios:0x%x\n",
		m_cmd, geni_s, geni_ios);
}

static void geni_i2c_err(struct geni_i2c_dev *gi2c, int err)
{
	if (!gi2c->err)
		gi2c->err = gi2c_log[err].err;
	if (gi2c->cur)
		dev_dbg(gi2c->se.dev, "len:%d, slv-addr:0x%x, RD/WR:%d\n",
			gi2c->cur->len, gi2c->cur->addr, gi2c->cur->flags);

	trace_geni_i2c_err(gi2c->se.dev, gi2c_log[err].err, gi2c_log[err].msg);

	switch (err) {
	case GENI_ABORT_DONE:
	case ADDR_NACK:
	case DATA_NACK:
	case GENI_TIMEOUT:
		dev_dbg(gi2c->se.dev, "%s\n", gi2c_log[err].msg);
		break;
	default:
		dev_err(gi2c->se.dev, "%s\n", gi2c_log[err].msg);
		geni_i2c_err_misc(gi2c);
		break;
	}
}

static void geni_i2c_check_addr_data_nack(struct geni_i2c_dev *gi2c)
{
	if (!readl_relaxed(gi2c->se.base + SE_GENI_M_GP_LENGTH))
		geni_i2c_err(gi2c, ADDR_NACK);
	else if (!(gi2c->cur->flags & I2C_M_RD))
		geni_i2c_err(gi2c, DATA_NACK);
}

static irqreturn_t geni_i2c_irq(int irq, void *dev)
{
	struct geni_i2c_dev *gi2c = dev;
	void __iomem *base = gi2c->se.base;
	int j, p;
	u32 m_stat, status;
	u32 rx_st;
	u32 dm_tx_st;
	u32 dm_rx_st;
	u32 dma;
	u32 val;
	struct i2c_msg *cur;

	spin_lock(&gi2c->lock);
	m_stat = readl_relaxed(base + SE_GENI_M_IRQ_STATUS);
	rx_st = readl_relaxed(base + SE_GENI_RX_FIFO_STATUS);
	dm_tx_st = readl_relaxed(base + SE_DMA_TX_IRQ_STAT);
	dm_rx_st = readl_relaxed(base + SE_DMA_RX_IRQ_STAT);
	dma = readl_relaxed(base + SE_GENI_DMA_MODE_EN);
	cur = gi2c->cur;

	trace_geni_i2c_irq(gi2c->se.dev, m_stat, rx_st, dm_tx_st, dm_rx_st);

	/* The same GP lines occupy different fields in the two status registers. */
	status = m_stat;
	if (dma)
		status |= FIELD_PREP(M_GENI_GP_IRQ, FIELD_GET(RX_GENI_GP_IRQ, dm_rx_st));

	if (!cur || (status & (SE_I2C_ERR | M_CMD_ABORT_EN))) {
		if (cur && (status & M_GP_IRQ_1_EN))
			geni_i2c_check_addr_data_nack(gi2c);
		if (status & M_GP_IRQ_3_EN)
			geni_i2c_err(gi2c, BUS_PROTO);
		if (status & M_GP_IRQ_4_EN)
			geni_i2c_err(gi2c, ARB_LOST);
		if (status & M_CMD_OVERRUN_EN)
			geni_i2c_err(gi2c, GENI_OVERRUN);
		if (status & M_ILLEGAL_CMD_EN)
			geni_i2c_err(gi2c, GENI_ILLEGAL_CMD);
		if (status & M_CMD_ABORT_EN)
			geni_i2c_err(gi2c, GENI_ABORT_DONE);
		if (status & M_GP_IRQ_0_EN)
			geni_i2c_err(gi2c, GP_IRQ0);

		/* Disable the TX Watermark interrupt to stop TX */
		if (!dma)
			writel_relaxed(0, base + SE_GENI_TX_WATERMARK_REG);
	} else if (dma) {
		dev_dbg(gi2c->se.dev, "i2c dma tx:0x%x, dma rx:0x%x\n",
			dm_tx_st, dm_rx_st);
	} else if (cur->flags & I2C_M_RD &&
		   m_stat & (M_RX_FIFO_WATERMARK_EN | M_RX_FIFO_LAST_EN)) {
		u32 rxcnt = rx_st & RX_FIFO_WC_MSK;

		for (j = 0; j < rxcnt; j++) {
			p = 0;
			val = readl_relaxed(base + SE_GENI_RX_FIFOn);
			while (gi2c->cur_rd < cur->len && p < sizeof(val)) {
				cur->buf[gi2c->cur_rd++] = val & 0xff;
				val >>= 8;
				p++;
			}
			if (gi2c->cur_rd == cur->len)
				break;
		}
	} else if (!(cur->flags & I2C_M_RD) &&
		   m_stat & M_TX_FIFO_WATERMARK_EN) {
		for (j = 0; j < gi2c->tx_wm; j++) {
			u32 temp;

			val = 0;
			p = 0;
			while (gi2c->cur_wr < cur->len && p < sizeof(val)) {
				temp = cur->buf[gi2c->cur_wr++];
				val |= temp << (p * 8);
				p++;
			}
			writel_relaxed(val, base + SE_GENI_TX_FIFOn);
			/* TX Complete, Disable the TX Watermark interrupt */
			if (gi2c->cur_wr == cur->len) {
				writel_relaxed(0, base + SE_GENI_TX_WATERMARK_REG);
				break;
			}
		}
	}

	if (m_stat)
		writel_relaxed(m_stat, base + SE_GENI_M_IRQ_CLEAR);

	if (dma && dm_tx_st)
		writel_relaxed(dm_tx_st, base + SE_DMA_TX_IRQ_CLR);
	if (dma && dm_rx_st)
		writel_relaxed(dm_rx_st, base + SE_DMA_RX_IRQ_CLR);

	/* if this is err with done-bit not set, handle that through timeout. */
	if (m_stat & M_CMD_DONE_EN ||
	    dm_tx_st & TX_DMA_DONE ||
	    dm_rx_st & RX_DMA_DONE)
		complete(&gi2c->done);
	if (m_stat & M_CMD_CANCEL_EN)
		complete(&gi2c->cancel_done);
	if (m_stat & M_CMD_ABORT_EN)
		complete(&gi2c->abort_done);
	if (dm_tx_st & TX_RESET_DONE)
		complete(&gi2c->tx_reset_done);
	if (dm_rx_st & RX_RESET_DONE)
		complete(&gi2c->rx_reset_done);

	spin_unlock(&gi2c->lock);

	return IRQ_HANDLED;
}

static void geni_i2c_abort_xfer(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = ABORT_TIMEOUT;
	unsigned long flags;

	reinit_completion(&gi2c->abort_done);

	spin_lock_irqsave(&gi2c->lock, flags);
	geni_se_abort_m_cmd(&gi2c->se);
	spin_unlock_irqrestore(&gi2c->lock, flags);

	time_left = wait_for_completion_timeout(&gi2c->abort_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout abort_m_cmd\n");
}

static void geni_i2c_cancel_xfer(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = CANCEL_TIMEOUT;
	unsigned long flags;

	reinit_completion(&gi2c->cancel_done);

	spin_lock_irqsave(&gi2c->lock, flags);
	if (!gi2c->err)
		geni_i2c_err(gi2c, GENI_TIMEOUT);
	gi2c->cur = NULL;
	geni_se_cancel_m_cmd(&gi2c->se);
	spin_unlock_irqrestore(&gi2c->lock, flags);

	time_left = wait_for_completion_timeout(&gi2c->cancel_done, time_left);
	if (!time_left) {
		dev_err(gi2c->se.dev, "Timeout cancel_m_cmd\n");
		geni_i2c_abort_xfer(gi2c);
	}
}

static void geni_i2c_rx_fsm_rst(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = RST_TIMEOUT;

	reinit_completion(&gi2c->rx_reset_done);
	writel_relaxed(1, gi2c->se.base + SE_DMA_RX_FSM_RST);

	time_left = wait_for_completion_timeout(&gi2c->rx_reset_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout resetting RX_FSM\n");
}

static void geni_i2c_tx_fsm_rst(struct geni_i2c_dev *gi2c)
{
	unsigned long time_left = RST_TIMEOUT;

	reinit_completion(&gi2c->tx_reset_done);
	writel_relaxed(1, gi2c->se.base + SE_DMA_TX_FSM_RST);

	time_left = wait_for_completion_timeout(&gi2c->tx_reset_done, time_left);
	if (!time_left)
		dev_err(gi2c->se.dev, "Timeout resetting TX_FSM\n");
}

static void geni_i2c_rx_msg_cleanup(struct geni_i2c_dev *gi2c,
				     struct i2c_msg *cur)
{
	gi2c->cur_rd = 0;
	if (gi2c->dma_buf) {
		if (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err)
			geni_i2c_rx_fsm_rst(gi2c);
		geni_se_rx_dma_unprep(&gi2c->se, gi2c->dma_addr, gi2c->xfer_len);
		i2c_put_dma_safe_msg_buf(gi2c->dma_buf, cur, !gi2c->err);
		gi2c->dma_buf = NULL;
	}
}

static void geni_i2c_tx_msg_cleanup(struct geni_i2c_dev *gi2c,
				     struct i2c_msg *cur)
{
	gi2c->cur_wr = 0;
	if (gi2c->dma_buf) {
		if (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err)
			geni_i2c_tx_fsm_rst(gi2c);
		geni_se_tx_dma_unprep(&gi2c->se, gi2c->dma_addr, gi2c->xfer_len);
		i2c_put_dma_safe_msg_buf(gi2c->dma_buf, cur, !gi2c->err);
		gi2c->dma_buf = NULL;
	}
}

static int geni_i2c_rx_one_msg(struct geni_i2c_dev *gi2c, struct i2c_msg *msg,
				u32 m_param)
{
	dma_addr_t rx_dma = 0;
	unsigned long time_left;
	void *dma_buf;
	struct geni_se *se = &gi2c->se;
	size_t len = msg->len;
	struct i2c_msg *cur;

	dma_buf = gi2c->no_dma ? NULL : i2c_get_dma_safe_msg_buf(msg, 32);
	if (dma_buf)
		geni_se_select_mode(se, GENI_SE_DMA);
	else
		geni_se_select_mode(se, GENI_SE_FIFO);

	writel_relaxed(len, se->base + SE_I2C_RX_TRANS_LEN);
	geni_se_setup_m_cmd(se, I2C_READ, m_param);

	if (dma_buf && geni_se_rx_dma_prep(se, dma_buf, len, &rx_dma)) {
		geni_se_select_mode(se, GENI_SE_FIFO);
		i2c_put_dma_safe_msg_buf(dma_buf, msg, false);
		dma_buf = NULL;
	} else {
		gi2c->xfer_len = len;
		gi2c->dma_addr = rx_dma;
		gi2c->dma_buf = dma_buf;
	}

	cur = gi2c->cur;
	time_left = wait_for_completion_timeout(&gi2c->done, XFER_TIMEOUT);
	if (!time_left || (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err))
		geni_i2c_cancel_xfer(gi2c);

	geni_i2c_rx_msg_cleanup(gi2c, cur);

	return gi2c->err;
}

static int geni_i2c_tx_one_msg(struct geni_i2c_dev *gi2c, struct i2c_msg *msg,
				u32 m_param)
{
	dma_addr_t tx_dma = 0;
	unsigned long time_left;
	void *dma_buf;
	struct geni_se *se = &gi2c->se;
	size_t len = msg->len;
	struct i2c_msg *cur;

	dma_buf = gi2c->no_dma ? NULL : i2c_get_dma_safe_msg_buf(msg, 32);
	if (dma_buf)
		geni_se_select_mode(se, GENI_SE_DMA);
	else
		geni_se_select_mode(se, GENI_SE_FIFO);

	writel_relaxed(len, se->base + SE_I2C_TX_TRANS_LEN);
	geni_se_setup_m_cmd(se, I2C_WRITE, m_param);

	if (dma_buf && geni_se_tx_dma_prep(se, dma_buf, len, &tx_dma)) {
		geni_se_select_mode(se, GENI_SE_FIFO);
		i2c_put_dma_safe_msg_buf(dma_buf, msg, false);
		dma_buf = NULL;
	} else {
		gi2c->xfer_len = len;
		gi2c->dma_addr = tx_dma;
		gi2c->dma_buf = dma_buf;
	}

	if (!dma_buf) /* Get FIFO IRQ */
		writel_relaxed(1, se->base + SE_GENI_TX_WATERMARK_REG);

	cur = gi2c->cur;
	time_left = wait_for_completion_timeout(&gi2c->done, XFER_TIMEOUT);
	if (!time_left || (gi2c->err && gi2c->err != gi2c_log[ADDR_NACK].err))
		geni_i2c_cancel_xfer(gi2c);

	geni_i2c_tx_msg_cleanup(gi2c, cur);

	return gi2c->err;
}

static void i2c_gpi_cb_result(void *cb, const struct dmaengine_result *result)
{
	struct geni_i2c_dev *gi2c = cb;

	if (result->result != DMA_TRANS_NOERROR) {
		dev_err(gi2c->se.dev, "DMA txn failed:%d\n", result->result);
		gi2c->err = -EIO;
	} else if (result->residue) {
		dev_dbg(gi2c->se.dev, "DMA xfer has pending: %d\n", result->residue);
		/* A partial read cannot satisfy the I2C message. */
		if (gi2c->cur && (gi2c->cur->flags & I2C_M_RD))
			gi2c->err = -EIO;
	}

	complete(&gi2c->done);
}

static void geni_i2c_read_go_done(void *cb, const struct dmaengine_result *result)
{
	/* A successful GO only retires the command. RX still owns the data. */
	if (result->result != DMA_TRANS_NOERROR)
		i2c_gpi_cb_result(cb, result);
}

static int geni_i2c_gpi_submit(struct geni_i2c_dev *gi2c, struct dma_slave_config *config,
			       enum i2c_op op, dma_addr_t addr, unsigned long *flags)
{
	struct gpi_i2c_config *peripheral = config->peripheral_config;
	struct i2c_msg *msg = gi2c->cur;
	bool read_go = op == I2C_WRITE && (msg->flags & I2C_M_RD);
	struct dma_async_tx_descriptor *desc;
	enum dma_transfer_direction dir;
	struct dma_chan *chan;
	int ret;

	if (op == I2C_WRITE) {
		chan = gi2c->tx_c;
		dir = DMA_MEM_TO_DEV;
	} else {
		chan = gi2c->rx_c;
		dir = DMA_DEV_TO_MEM;
	}

	peripheral->multi_msg = read_go;
	peripheral->rx_len = msg->len;
	peripheral->op = op;
	ret = dmaengine_slave_config(chan, config);
	if (ret)
		return ret;

	peripheral->set_config = 0;
	desc = dmaengine_prep_slave_single(chan, addr, msg->len, dir, *flags);
	if (!desc && !(*flags & DMA_PREP_INTERRUPT)) {
		/* Drain the batch when the transfer ring is almost full. */
		*flags |= DMA_PREP_INTERRUPT;
		desc = dmaengine_prep_slave_single(chan, addr, msg->len, dir, *flags);
	}
	if (!desc)
		return -EIO;

	desc->callback_result = read_go ? geni_i2c_read_go_done : i2c_gpi_cb_result;
	desc->callback_param = gi2c;
	return dma_submit_error(dmaengine_submit(desc));
}

static bool geni_i2c_use_windows(struct geni_i2c_dev *gi2c, struct i2c_msg *msgs, int num)
{
	if (!gi2c->window[0].buf || num < 1 || num > ARRAY_SIZE(gi2c->window))
		return false;

	for (int i = 0; i < num; i++)
		if (!msgs[i].len || msgs[i].len > PAGE_SIZE)
			return false;

	/* The adapter lock serializes transfers, but messages share a batch. */
	return num == 1 || ((msgs[0].flags ^ msgs[1].flags) & I2C_M_RD);
}

static int geni_i2c_gpi_xfer(struct geni_i2c_dev *gi2c, struct i2c_msg msgs[], int num)
{
	struct dma_slave_config config = {};
	struct gpi_i2c_config peripheral = {};
	struct geni_i2c_gpi_buf local[2], *buf = local;
	bool windows = geni_i2c_use_windows(gi2c, msgs, num);
	bool batch = true;
	int i, ret, mapped = 0, completed = 0;
	const struct geni_i2c_clk_fld *itr = gi2c->clk_fld;

	/* Do not submit into a ring that still holds aborted descriptors. */
	if (gi2c->gpi_needs_reset) {
		ret = dmaengine_terminate_sync(gi2c->tx_c);
		if (ret)
			return ret;
		gi2c->gpi_needs_reset = false;
	}

	config.peripheral_config = &peripheral;
	config.peripheral_size = sizeof(peripheral);

	peripheral.pack_enable = I2C_PACK_TX | I2C_PACK_RX;
	peripheral.cycle_count = itr->t_cycle_cnt;
	peripheral.high_count = itr->t_high_cnt;
	peripheral.low_count = itr->t_low_cnt;
	peripheral.clk_div = itr->clk_div;
	peripheral.set_config = 1;

	trace_geni_i2c_bus_setup(gi2c->se.dev, gi2c->clk_freq_out,
				 itr->clk_div, itr->t_high_cnt,
				 itr->t_low_cnt, itr->t_cycle_cnt);

	if (num > ARRAY_SIZE(local)) {
		buf = kmalloc_objs(*buf, num);
		if (!buf)
			return -ENOMEM;
	}

	/* Only consecutive writes can share a block event interrupt. */
	for (i = 0; i < num; i++) {
		if (msgs[i].flags & I2C_M_RD) {
			batch = false;
			break;
		}
	}

	/*
	 * Keep each mapping until STOP. A repeated START must not recycle
	 * the register write's read-only IOVA for the incoming data.
	 */
	for (i = 0; i < num; i++) {
		struct i2c_msg *msg = &msgs[i];

		if (windows) {
			bool read = msg->flags & I2C_M_RD;

			buf[i] = gi2c->window[read];
			if (!read) {
				dma_sync_single_for_cpu(gi2c->wrapper_dev, buf[i].addr,
							msg->len, buf[i].dir);
				memcpy(buf[i].buf, msg->buf, msg->len);
			}
			dma_sync_single_for_device(gi2c->wrapper_dev, buf[i].addr,
						   msg->len, buf[i].dir);
			continue;
		}

		buf[i].buf = i2c_get_dma_safe_msg_buf(msg, 1);
		if (!buf[i].buf) {
			ret = -ENOMEM;
			goto unmap;
		}

		buf[i].dir = msg->flags & I2C_M_RD ? DMA_FROM_DEVICE : DMA_TO_DEVICE;
		buf[i].addr = dma_map_single(gi2c->wrapper_dev, buf[i].buf,
					     msg->len, buf[i].dir);
		if (dma_mapping_error(gi2c->wrapper_dev, buf[i].addr)) {
			i2c_put_dma_safe_msg_buf(buf[i].buf, msg, false);
			ret = -ENOMEM;
			goto unmap;
		}
		mapped++;
	}

	gi2c->err = 0;
	reinit_completion(&gi2c->done);
	for (i = 0; i < num; i++) {
		bool read = msgs[i].flags & I2C_M_RD;
		unsigned long flags = DMA_CTRL_ACK;

		gi2c->cur = &msgs[i];
		peripheral.stretch = i < num - 1;
		peripheral.addr = msgs[i].addr;
		if (!batch || i == num - 1)
			flags |= DMA_PREP_INTERRUPT;

		/* A read uses TX for the GO command only. */
		ret = geni_i2c_gpi_submit(gi2c, &config, I2C_WRITE,
					   read ? 0 : buf[i].addr, &flags);
		if (ret)
			goto terminate;

		if (read) {
			ret = geni_i2c_gpi_submit(gi2c, &config, I2C_READ, buf[i].addr, &flags);
			if (ret)
				goto terminate;
			dma_async_issue_pending(gi2c->rx_c);
		}
		dma_async_issue_pending(gi2c->tx_c);
		if (!(flags & DMA_PREP_INTERRUPT))
			continue;

		/* Each data descriptor posts one completion, including batched writes. */
		while (completed <= i) {
			if (!wait_for_completion_timeout(&gi2c->done, XFER_TIMEOUT)) {
				ret = -ETIMEDOUT;
				goto terminate;
			}
			if (gi2c->err) {
				ret = gi2c->err;
				goto terminate;
			}
			completed++;
		}
	}
	ret = num;
	goto unmap;

terminate:
	dev_err(gi2c->se.dev, "GPI message %d at %#x failed: %d\n", i, msgs[i].addr, ret);
	/* The GPI driver stops and resets both I2C channels as a pair. */
	if (dmaengine_terminate_sync(gi2c->tx_c) &&
	    dmaengine_terminate_sync(gi2c->rx_c))
		gi2c->gpi_needs_reset = true;
unmap:
	if (windows) {
		for (i = 0; i < completed; i++) {
			if (buf[i].dir != DMA_FROM_DEVICE)
				continue;
			dma_sync_single_for_cpu(gi2c->wrapper_dev, buf[i].addr,
						msgs[i].len, buf[i].dir);
			memcpy(msgs[i].buf, buf[i].buf, msgs[i].len);
		}
		return ret;
	}

	for (i = mapped - 1; i >= 0; i--)
		dma_unmap_single(gi2c->wrapper_dev, buf[i].addr, msgs[i].len, buf[i].dir);

	/* Read messages may share a destination. Copy them back in bus order. */
	for (i = 0; i < mapped; i++)
		i2c_put_dma_safe_msg_buf(buf[i].buf, &msgs[i], i < completed);
	if (buf != local)
		kfree(buf);

	return ret;
}

static int geni_i2c_fifo_xfer(struct geni_i2c_dev *gi2c,
			      struct i2c_msg msgs[], int num)
{
	int i, ret = 0;

	for (i = 0; i < num; i++) {
		u32 m_param = i < (num - 1) ? STOP_STRETCH : 0;

		m_param |= ((msgs[i].addr << SLV_ADDR_SHFT) & SLV_ADDR_MSK);

		gi2c->cur = &msgs[i];
		gi2c->err = 0;
		reinit_completion(&gi2c->done);
		if (msgs[i].flags & I2C_M_RD)
			ret = geni_i2c_rx_one_msg(gi2c, &msgs[i], m_param);
		else
			ret = geni_i2c_tx_one_msg(gi2c, &msgs[i], m_param);

		if (ret)
			return ret;
	}

	return num;
}

static int geni_i2c_xfer(struct i2c_adapter *adap,
			 struct i2c_msg msgs[],
			 int num)
{
	struct geni_i2c_dev *gi2c = i2c_get_adapdata(adap);
	int ret;

	ret = pm_runtime_get_sync(gi2c->se.dev);
	if (ret < 0) {
		dev_err(gi2c->se.dev, "error turning SE resources:%d\n", ret);
		pm_runtime_put_noidle(gi2c->se.dev);
		/* Set device in suspended since resume failed */
		pm_runtime_set_suspended(gi2c->se.dev);
		return ret;
	}

	ret = gi2c->dev_data->set_rate(&gi2c->se, gi2c->clk_freq_out);
	if (ret)
		goto out_pm;

	if (gi2c->mode == GENI_GPI_DMA)
		ret = geni_i2c_gpi_xfer(gi2c, msgs, num);
	else
		ret = geni_i2c_fifo_xfer(gi2c, msgs, num);

out_pm:
	pm_runtime_put_autosuspend(gi2c->se.dev);
	gi2c->cur = NULL;
	gi2c->err = 0;
	return ret;
}

static u32 geni_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm geni_i2c_algo = {
	.xfer = geni_i2c_xfer,
	.functionality = geni_i2c_func,
};

static void geni_i2c_free_windows(struct geni_i2c_dev *gi2c)
{
	for (int i = 0; i < ARRAY_SIZE(gi2c->window); i++) {
		struct geni_i2c_gpi_buf *win = &gi2c->window[i];

		if (win->buf)
			dma_free_noncoherent(gi2c->wrapper_dev, PAGE_SIZE, win->buf,
					     win->addr, win->dir);
		win->buf = NULL;
	}
}

static void geni_i2c_alloc_windows(struct geni_i2c_dev *gi2c)
{
	/* Keep independent QUP2 mappings across register reads and repeated STARTs. */
	for (int i = 0; i < ARRAY_SIZE(gi2c->window); i++) {
		struct geni_i2c_gpi_buf *win = &gi2c->window[i];

		win->dir = i ? DMA_FROM_DEVICE : DMA_TO_DEVICE;
		win->buf = dma_alloc_noncoherent(gi2c->wrapper_dev, PAGE_SIZE, &win->addr,
						 win->dir, GFP_KERNEL);
		if (!win->buf) {
			geni_i2c_free_windows(gi2c);
			dev_warn(gi2c->se.dev, "using per-message GPI mappings\n");
			return;
		}
	}
}

static void release_gpi_dma(struct geni_i2c_dev *gi2c)
{
	if (gi2c->rx_c)
		dma_release_channel(gi2c->rx_c);

	if (gi2c->tx_c)
		dma_release_channel(gi2c->tx_c);

	geni_i2c_free_windows(gi2c);
}

static int setup_gpi_dma(struct geni_i2c_dev *gi2c)
{
	int ret;

	geni_se_select_mode(&gi2c->se, GENI_GPI_DMA);
	gi2c->tx_c = dma_request_chan(gi2c->se.dev, "tx");
	if (IS_ERR(gi2c->tx_c)) {
		ret = dev_err_probe(gi2c->se.dev, PTR_ERR(gi2c->tx_c),
				    "Failed to get tx DMA ch\n");
		goto err_tx;
	}

	gi2c->rx_c = dma_request_chan(gi2c->se.dev, "rx");
	if (IS_ERR(gi2c->rx_c)) {
		ret = dev_err_probe(gi2c->se.dev, PTR_ERR(gi2c->rx_c),
				    "Failed to get rx DMA ch\n");
		goto err_rx;
	}

	dev_dbg(gi2c->se.dev, "Grabbed GPI dma channels\n");
	return 0;

err_rx:
	dma_release_channel(gi2c->tx_c);
err_tx:
	return ret;
}

static int geni_i2c_init(struct geni_i2c_dev *gi2c)
{
	u32 proto, tx_depth;
	bool fifo_disable;
	int ret;

	ret = pm_runtime_resume_and_get(gi2c->se.dev);
	if (ret < 0) {
		dev_err(gi2c->se.dev, "error turning on device :%d\n", ret);
		return ret;
	}

	proto = geni_se_read_proto(&gi2c->se);
	if (proto == GENI_SE_INVALID_PROTO) {
		ret = geni_load_se_firmware(&gi2c->se, GENI_SE_I2C);
		if (ret) {
			dev_err_probe(gi2c->se.dev, ret, "i2c firmware load failed ret: %d\n", ret);
			goto err;
		}
	} else if (proto != GENI_SE_I2C) {
		ret = dev_err_probe(gi2c->se.dev, -ENXIO, "Invalid proto %d\n", proto);
		goto err;
	}

	if (gi2c->dev_data->no_dma_support) {
		fifo_disable = false;
		gi2c->no_dma = true;
	} else {
		fifo_disable = readl_relaxed(gi2c->se.base + GENI_IF_DISABLE_RO) & FIFO_IF_DISABLE;
	}

	if (fifo_disable) {
		/* FIFO is disabled, so we can only use GPI DMA */
		ret = setup_gpi_dma(gi2c);
		if (ret)
			goto err;

		gi2c->mode = GENI_GPI_DMA;
		dev_dbg(gi2c->se.dev, "Using GPI DMA mode for I2C\n");
	} else {
		tx_depth = geni_se_get_tx_fifo_depth(&gi2c->se);

		/* I2C Master Hub Serial Elements doesn't have the HW_PARAM_0 register */
		if (!tx_depth && gi2c->se.core_clk)
			tx_depth = gi2c->dev_data->tx_fifo_depth;

		if (!tx_depth) {
			ret = dev_err_probe(gi2c->se.dev, -EINVAL,
					    "Invalid TX FIFO depth\n");
			goto err;
		}

		gi2c->tx_wm = tx_depth - 1;
		geni_se_init(&gi2c->se, gi2c->tx_wm, tx_depth);
		geni_se_config_packing(&gi2c->se, BITS_PER_BYTE,
				       PACKING_BYTES_PW, true, true, true);

		/* FIFO and SE DMA share this IRQ. GPI completes on its own ring. */
		gi2c->mode = GENI_SE_FIFO;
		enable_irq(gi2c->irq);
		dev_dbg(gi2c->se.dev, "i2c fifo/se-dma mode. fifo depth:%d\n", tx_depth);
	}

err:
	pm_runtime_put(gi2c->se.dev);
	return ret;
}

static int geni_i2c_resources_init(struct geni_se *se)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(se->dev);
	int ret;

	ret = geni_se_resources_init(&gi2c->se);
	if (ret)
		return ret;

	ret = geni_i2c_clk_map_idx(gi2c);
	if (ret)
		return ret;

	return geni_icc_set_bw_ab(&gi2c->se, GENI_DEFAULT_BW, GENI_DEFAULT_BW,
				  Bps_to_icc(gi2c->clk_freq_out));
}

static struct device *geni_i2c_get_wrapper(struct device *dev)
{
	struct device_node *node __free(device_node) = NULL;
	struct platform_device *pdev;
	struct device *wrapper;

	if (!device_property_present(dev, "qcom,wrapper-core"))
		return dev->parent;

	node = of_parse_phandle(dev->of_node, "qcom,wrapper-core", 0);
	if (!of_device_is_compatible(node, "qcom,geni-se-qup"))
		return ERR_PTR(-EINVAL);

	pdev = of_find_device_by_node(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	wrapper = &pdev->dev;
	if (!device_link_add(dev, wrapper, DL_FLAG_AUTOREMOVE_CONSUMER))
		wrapper = ERR_PTR(-EINVAL);
	else if (!device_is_bound(wrapper))
		wrapper = ERR_PTR(-EPROBE_DEFER);

	platform_device_put(pdev);
	return wrapper;
}

static int geni_i2c_probe(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c;
	int ret;
	struct device *dev = &pdev->dev;

	gi2c = devm_kzalloc(dev, sizeof(*gi2c), GFP_KERNEL);
	if (!gi2c)
		return -ENOMEM;

	gi2c->wrapper_dev = geni_i2c_get_wrapper(dev);
	if (IS_ERR(gi2c->wrapper_dev))
		return dev_err_probe(dev, PTR_ERR(gi2c->wrapper_dev),
				     "failed to get QUP wrapper\n");

	gi2c->se.dev = dev;
	gi2c->se.wrapper = dev_get_drvdata(gi2c->wrapper_dev);
	gi2c->se.base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gi2c->se.base))
		return PTR_ERR(gi2c->se.base);

	gi2c->dev_data = device_get_match_data(&pdev->dev);
	if (!gi2c->dev_data)
		return -EINVAL;

	ret = device_property_read_u32(dev, "clock-frequency",
				       &gi2c->clk_freq_out);
	if (ret) {
		dev_info(dev, "Bus frequency not specified, default to 100kHz.\n");
		gi2c->clk_freq_out = I2C_MAX_STANDARD_MODE_FREQ;
	}

	if (has_acpi_companion(dev))
		ACPI_COMPANION_SET(&gi2c->adap.dev, ACPI_COMPANION(dev));

	gi2c->irq = platform_get_irq(pdev, 0);
	if (gi2c->irq < 0)
		return gi2c->irq;

	gi2c->adap.algo = &geni_i2c_algo;
	init_completion(&gi2c->done);
	init_completion(&gi2c->abort_done);
	init_completion(&gi2c->cancel_done);
	init_completion(&gi2c->tx_reset_done);
	init_completion(&gi2c->rx_reset_done);
	spin_lock_init(&gi2c->lock);
	platform_set_drvdata(pdev, gi2c);

	ret = gi2c->dev_data->resources_init(&gi2c->se);
	if (ret)
		return ret;

	/* The first runtime resume precedes transfer mode detection. */
	{
		struct device_node *ts_node;
		unsigned long irq_flags = IRQF_NO_AUTOEN;

		ts_node = of_get_compatible_child(dev->of_node,
						  "samsung,s6sy761");
		if (ts_node) {
			irq_flags |= IRQF_PERF_AFFINE;
			of_node_put(ts_node);
		}
		ret = devm_request_irq(dev, gi2c->irq, geni_i2c_irq, irq_flags,
				       dev_name(dev), gi2c);
	}
	if (ret)
		return ret;

	i2c_set_adapdata(&gi2c->adap, gi2c);
	gi2c->adap.dev.parent = dev;
	gi2c->adap.dev.of_node = dev->of_node;
	strscpy(gi2c->adap.name, "Geni-I2C", sizeof(gi2c->adap.name));

	pm_runtime_set_suspended(dev);
	pm_runtime_set_autosuspend_delay(dev, I2C_AUTO_SUSPEND_DELAY);
	pm_runtime_use_autosuspend(dev);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = geni_i2c_init(gi2c);
	if (ret < 0)
		return ret;

	if (gi2c->mode == GENI_GPI_DMA && oneplus_sm8150_machine()) {
		struct device_node *touch __free(device_node) =
			of_get_child_by_name(dev->of_node, "touchscreen");

		if (of_device_is_available(touch))
			geni_i2c_alloc_windows(gi2c);
	}

	ret = i2c_add_adapter(&gi2c->adap);
	if (ret) {
		release_gpi_dma(gi2c);
		return dev_err_probe(dev, ret, "Error adding i2c adapter\n");
	}

	dev_dbg(dev, "Geni-I2C adaptor successfully added\n");

	return 0;
}

static void geni_i2c_remove(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&gi2c->adap);
	release_gpi_dma(gi2c);
}

static void geni_i2c_shutdown(struct platform_device *pdev)
{
	struct geni_i2c_dev *gi2c = platform_get_drvdata(pdev);

	/* Make client i2c transfers start failing */
	i2c_mark_adapter_suspended(&gi2c->adap);
}

static int __maybe_unused geni_i2c_runtime_suspend(struct device *dev)
{
	int ret = 0;
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);

	if (gi2c->mode == GENI_SE_FIFO)
		disable_irq(gi2c->irq);

	if (gi2c->dev_data->power_off) {
		ret = gi2c->dev_data->power_off(&gi2c->se);
		if (ret) {
			if (gi2c->mode == GENI_SE_FIFO)
				enable_irq(gi2c->irq);
			return ret;
		}
	}

	return 0;
}

static int __maybe_unused geni_i2c_runtime_resume(struct device *dev)
{
	int ret = 0;
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);

	if (gi2c->dev_data->power_on) {
		ret = gi2c->dev_data->power_on(&gi2c->se);
		if (ret)
			return ret;
	}

	if (gi2c->mode == GENI_SE_FIFO)
		enable_irq(gi2c->irq);

	return 0;
}

static int __maybe_unused geni_i2c_suspend_noirq(struct device *dev)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);
	int ret;

	i2c_mark_adapter_suspended(&gi2c->adap);

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		i2c_mark_adapter_resumed(&gi2c->adap);

	return ret;
}

static int __maybe_unused geni_i2c_resume_noirq(struct device *dev)
{
	struct geni_i2c_dev *gi2c = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	i2c_mark_adapter_resumed(&gi2c->adap);
	return 0;
}

static const struct dev_pm_ops geni_i2c_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(geni_i2c_suspend_noirq, geni_i2c_resume_noirq)
	SET_RUNTIME_PM_OPS(geni_i2c_runtime_suspend, geni_i2c_runtime_resume,
									NULL)
};

static const struct geni_i2c_desc geni_i2c = {
	.resources_init = geni_i2c_resources_init,
	.set_rate = qcom_geni_i2c_conf,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct geni_i2c_desc i2c_master_hub = {
	.no_dma_support = true,
	.tx_fifo_depth = 16,
	.resources_init = geni_i2c_resources_init,
	.set_rate = qcom_geni_i2c_conf,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct geni_i2c_desc sa8255p_geni_i2c = {
	.resources_init = geni_se_domain_attach,
	.set_rate = geni_se_set_perf_opp,
};

#ifdef CONFIG_ACPI
static const struct acpi_device_id geni_i2c_acpi_match[] = {
	{ "QCOM0220", (kernel_ulong_t)&geni_i2c},
	{ "QCOM0411", (kernel_ulong_t)&geni_i2c},
	{ }
};
MODULE_DEVICE_TABLE(acpi, geni_i2c_acpi_match);
#endif

static const struct of_device_id geni_i2c_dt_match[] = {
	{ .compatible = "qcom,geni-i2c", .data = &geni_i2c },
	{ .compatible = "qcom,geni-i2c-master-hub", .data = &i2c_master_hub },
	{ .compatible = "qcom,sa8255p-geni-i2c", .data = &sa8255p_geni_i2c },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, geni_i2c_dt_match);

static struct platform_driver geni_i2c_driver = {
	.probe  = geni_i2c_probe,
	.remove = geni_i2c_remove,
	.shutdown = geni_i2c_shutdown,
	.driver = {
		.name = "geni_i2c",
		.pm = &geni_i2c_pm_ops,
		.of_match_table = geni_i2c_dt_match,
		.acpi_match_table = ACPI_PTR(geni_i2c_acpi_match),
	},
};

module_platform_driver(geni_i2c_driver);

MODULE_DESCRIPTION("I2C Controller Driver for GENI based QUP cores");
MODULE_LICENSE("GPL v2");
