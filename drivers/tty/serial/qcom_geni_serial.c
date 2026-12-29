// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2017-2018, The Linux foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

/* Disable MMIO tracing to prevent excessive logging of unwanted MMIO traces */
#define __DISABLE_TRACE_MMIO__

#define CREATE_TRACE_POINTS
#include <trace/events/qcom_geni_serial.h>

#include <linux/clk.h>
#include <linux/console.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irq_work.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/oneplus/sm8150.h>
#include <linux/panic_notifier.h>
#include <linux/pm_opp.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/soc/qcom/geni-se.h>
#include <linux/serial.h>
#include <linux/serial_core.h>
#include <linux/slab.h>
#include <linux/tty.h>
#include <linux/tty_flip.h>
#include <dt-bindings/interconnect/qcom,icc.h>

/* UART specific GENI registers */
#define SE_UART_LOOPBACK_CFG		0x22c
#define SE_UART_IO_MACRO_CTRL		0x240
#define SE_UART_TX_TRANS_CFG		0x25c
#define SE_UART_TX_WORD_LEN		0x268
#define SE_UART_TX_STOP_BIT_LEN		0x26c
#define SE_UART_TX_TRANS_LEN		0x270
#define SE_UART_RX_TRANS_CFG		0x280
#define SE_UART_RX_WORD_LEN		0x28c
#define SE_UART_RX_STALE_CNT		0x294
#define SE_UART_TX_PARITY_CFG		0x2a4
#define SE_UART_RX_PARITY_CFG		0x2a8
#define SE_UART_MANUAL_RFR		0x2ac

/* SE_UART_TRANS_CFG */
#define UART_TX_PAR_EN			BIT(0)
#define UART_CTS_MASK			BIT(1)

/* SE_UART_TX_STOP_BIT_LEN */
#define TX_STOP_BIT_LEN_1		0
#define TX_STOP_BIT_LEN_2		2

/* SE_UART_RX_TRANS_CFG */
#define UART_RX_PAR_EN			BIT(4)

/* SE_UART_RX_WORD_LEN */
#define RX_WORD_LEN_MASK		GENMASK(9, 0)

/* SE_UART_RX_STALE_CNT */
#define RX_STALE_CNT			GENMASK(23, 0)

/* SE_UART_TX_PARITY_CFG/RX_PARITY_CFG */
#define PAR_CALC_EN			BIT(0)
#define PAR_EVEN			0x00
#define PAR_ODD				0x01
#define PAR_SPACE			0x10

/* SE_UART_MANUAL_RFR register fields */
#define UART_MANUAL_RFR_EN		BIT(31)
#define UART_RFR_NOT_READY		BIT(1)
#define UART_RFR_READY			BIT(0)
#define UART_MANUAL_RFR_DELAY_US	10

/* UART M_CMD OP codes */
#define UART_START_TX			0x1
/* UART S_CMD OP codes */
#define UART_START_READ			0x1
#define UART_PARAM			0x1
#define UART_PARAM_RFR_OPEN		BIT(7)

#define UART_OVERSAMPLING		32
#define STALE_TIMEOUT			16
#define DEFAULT_BITS_PER_CHAR		10
#define GENI_UART_CONS_PORTS		1
#define DEF_FIFO_DEPTH_WORDS		16
#define DEF_TX_WM			2
#define DEF_FIFO_WIDTH_BITS		32
#define UART_RX_WM			2
#define CONSOLE_TX_CHUNK_SIZE		32

/* SE_UART_LOOPBACK_CFG */
#define RX_TX_SORTED			BIT(0)
#define CTS_RTS_SORTED			BIT(1)
#define RX_TX_CTS_RTS_SORTED		(RX_TX_SORTED | CTS_RTS_SORTED)

/* UART pin swap value */
#define DEFAULT_IO_MACRO_IO0_IO1_MASK	GENMASK(3, 0)
#define IO_MACRO_IO0_SEL		0x3
#define DEFAULT_IO_MACRO_IO2_IO3_MASK	GENMASK(15, 4)
#define IO_MACRO_IO2_IO3_SWAP		0x4640

/* We always configure 4 bytes per FIFO word */
#define BYTES_PER_FIFO_WORD		4U

#define DMA_RX_BUF_SIZE		2048

/* Qualcomm Android UART clock ioctls. */
#define TIOCPMGET			0x544d
#define TIOCPMPUT			0x544e
#define TIOCPMACT			0x544f

#define SM8150_DEBUG_UART_BASE		0xa90000
#define SM8150_BT_UART_BASE		0xc8c000
#define SM8150_BT_IBS_WAKE_BYTE		0xfd
#define SM8150_BT_AUTOSUSPEND_MS	150
#define SM8150_BT_WAKE_EVENT_MS		100

static DEFINE_IDA(port_ida);

struct qcom_geni_device_data {
	bool console;
	enum geni_se_xfer_mode mode;
	int (*resources_init)(struct geni_se *se);
	int (*set_rate)(struct geni_se *se, unsigned long baud);
	int (*power_on)(struct geni_se *se);
	int (*power_off)(struct geni_se *se);
};

struct qcom_geni_private_data {
	/* NOTE: earlycon port will have NULL here */
	struct uart_driver *drv;

	u32 poll_cached_bytes;
	unsigned int poll_cached_bytes_cnt;

	u32 write_cached_bytes;
	unsigned int write_cached_bytes_cnt;
};

struct qcom_geni_serial_port {
	struct uart_port uport;
	struct geni_se se;
	const char *name;
	u32 tx_fifo_depth;
	u32 tx_fifo_width;
	u32 rx_fifo_depth;
	dma_addr_t tx_dma_addr;
	dma_addr_t rx_dma_addr;
	bool setup;
	unsigned long poll_timeout_us;
	unsigned long clk_rate;
	unsigned int clock_votes; /* Protected by the tty port mutex. */
	bool startup_pm_held; /* Startup RPM ref held until first TIOCPMGET. */
	bool ibs_managed; /* Userspace has taken over PM via TIOCPMGET. */
	bool rx_running; /* TTY open; runtime PM manages RX DMA and UART IRQ. */
	bool rpm_suspended; /* Clocks off or suspending; skip MMIO accesses. */
	bool termios_changing; /* Quiesce active transfers during termios update. */
	bool ibs_suspend_skipped; /* System suspend skipped while IBS-suspended. */
	void *rx_buf;
	u32 loopback;
	bool brk;

	unsigned int tx_remaining;
	unsigned int tx_queued;
	bool tx_dma_stale;
	int rx_wake_irq;
	bool rx_wake_armed;
	bool rx_wake_irq_wake;
	u8 rx_wake_edges;
	bool rx_tx_swap;
	bool cts_rts_swap;
	bool manual_flow;
	bool tx_kick_enabled;
	struct irq_work tx_kick;
	struct qcom_geni_private_data private_data;
	const struct qcom_geni_device_data *dev_data;
	struct notifier_block panic_nb;
};

static const struct uart_ops qcom_geni_console_pops;
static const struct uart_ops qcom_geni_uart_pops;
static struct uart_driver qcom_geni_console_driver;
static struct uart_driver qcom_geni_uart_driver;

static void qcom_geni_serial_stop_tx_dma(struct uart_port *uport);
static void __qcom_geni_serial_cancel_tx_cmd(struct uart_port *uport);
static void qcom_geni_serial_cancel_tx_cmd(struct uart_port *uport);
static int qcom_geni_serial_port_setup(struct uart_port *uport);
static void qcom_geni_serial_start_tx_fifo(struct uart_port *uport);
static void qcom_geni_serial_resume_tx(struct uart_port *uport);
static bool
qcom_geni_serial_has_clock_ioctls(struct qcom_geni_serial_port *port);

static inline struct qcom_geni_serial_port *to_dev_port(struct uart_port *uport)
{
	return container_of(uport, struct qcom_geni_serial_port, uport);
}

static struct qcom_geni_serial_port qcom_geni_console_port = {
	.uport = {
		.iotype = UPIO_MEM,
		.ops = &qcom_geni_console_pops,
		.flags = UPF_BOOT_AUTOCONF,
		.line = 0,
	},
};

static const struct serial_rs485 qcom_geni_rs485_supported = {
	.flags = SER_RS485_ENABLED | SER_RS485_RTS_AFTER_SEND | SER_RS485_RTS_ON_SEND,
};

/**
 * qcom_geni_set_rs485_mode - Set RTS pin state for RS485 mode
 * @uport: UART port
 * @flag: RS485 flag to determine RTS polarity
 *
 * Enables manual RTS control for RS485. Sets RTS to READY or NOT_READY
 * based on the specified flag if RS485 mode is enabled.
 */
static void qcom_geni_set_rs485_mode(struct uart_port *uport, u32 flag)
{
	if (!(uport->rs485.flags & SER_RS485_ENABLED))
		return;

	u32 rfr = UART_MANUAL_RFR_EN;

	if (uport->rs485.flags & flag)
		rfr |= UART_RFR_NOT_READY;
	else
		rfr |= UART_RFR_READY;

	writel(rfr, uport->membase + SE_UART_MANUAL_RFR);
}

static int qcom_geni_serial_request_port(struct uart_port *uport)
{
	struct platform_device *pdev = to_platform_device(uport->dev);
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	uport->membase = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(uport->membase))
		return PTR_ERR(uport->membase);
	port->se.base = uport->membase;
	return 0;
}

static void qcom_geni_serial_config_port(struct uart_port *uport, int cfg_flags)
{
	if (cfg_flags & UART_CONFIG_TYPE) {
		uport->type = PORT_MSM;
		qcom_geni_serial_request_port(uport);
	}
}

static unsigned int qcom_geni_serial_get_mctrl(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	unsigned int mctrl = TIOCM_DSR | TIOCM_CAR;
	u32 geni_ios = 0;

	if (uart_console(uport)) {
		mctrl |= TIOCM_CTS;
	} else if (!port->rpm_suspended) {
		geni_ios = readl(uport->membase + SE_GENI_IOS);
		if (!(geni_ios & IO2_DATA_IN))
			mctrl |= TIOCM_CTS;
	}

	trace_geni_serial_get_mctrl(uport->dev, mctrl, geni_ios);

	return mctrl;
}

static void qcom_geni_serial_set_manual_rfr(struct uart_port *uport,
					    bool not_ready)
{
	if (!not_ready) {
		writel(0, uport->membase + SE_UART_MANUAL_RFR);
		return;
	}

	writel(UART_MANUAL_RFR_EN, uport->membase + SE_UART_MANUAL_RFR);
	/* QUPv3 UART firmware requires a 10 us busy wait under port lock. */
	udelay(UART_MANUAL_RFR_DELAY_US);
	writel(UART_MANUAL_RFR_EN | UART_RFR_NOT_READY,
	       uport->membase + SE_UART_MANUAL_RFR);
}

static void qcom_geni_serial_restore_rfr(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	bool not_ready = port->manual_flow && !(uport->mctrl & TIOCM_RTS) &&
			 !uport->suspended;

	qcom_geni_serial_set_manual_rfr(uport, not_ready);
}

static void qcom_geni_serial_set_mctrl(struct uart_port *uport,
				       unsigned int mctrl)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	bool not_ready;
	u32 uart_manual_rfr = 0;

	if (uart_console(uport))
		return;

	if (mctrl & TIOCM_LOOP)
		port->loopback = RX_TX_CTS_RTS_SORTED;

	if (port->rpm_suspended || port->termios_changing)
		return;

	not_ready = port->manual_flow && !(mctrl & TIOCM_RTS) &&
		    !uport->suspended;
	if (not_ready)
		uart_manual_rfr = UART_MANUAL_RFR_EN | UART_RFR_NOT_READY;
	qcom_geni_serial_set_manual_rfr(uport, not_ready);

	trace_geni_serial_set_mctrl(uport->dev, mctrl, uart_manual_rfr);
}

static const char *qcom_geni_serial_get_type(struct uart_port *uport)
{
	return "MSM";
}

static struct qcom_geni_serial_port *get_port_from_line(int line, bool console, struct device *dev)
{
	struct qcom_geni_serial_port *port;
	int nr_ports = console ? GENI_UART_CONS_PORTS : CONFIG_SERIAL_QCOM_GENI_UART_PORTS;

	if (console) {
		if (line < 0 || line >= nr_ports)
			return ERR_PTR(-ENXIO);

		port = &qcom_geni_console_port;
	} else {
		int max_alias_num = of_alias_get_highest_id("serial");

		port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
		if (!port)
			return ERR_PTR(-ENOMEM);

		if (line < 0 || line >= nr_ports)
			line = ida_alloc_range(&port_ida, max_alias_num + 1,
					       nr_ports - 1, GFP_KERNEL);
		else
			line = ida_alloc_range(&port_ida, line,
					       nr_ports - 1, GFP_KERNEL);

		if (line < 0)
			return ERR_PTR(-ENXIO);

		port->uport.iotype = UPIO_MEM;
		port->uport.ops = &qcom_geni_uart_pops;
		port->uport.flags = UPF_BOOT_AUTOCONF;
		port->uport.line = line;
	}
	return port;
}

static bool qcom_geni_serial_main_active(struct uart_port *uport)
{
	return readl(uport->membase + SE_GENI_STATUS) & M_GENI_CMD_ACTIVE;
}

static bool qcom_geni_serial_secondary_active(struct uart_port *uport)
{
	return readl(uport->membase + SE_GENI_STATUS) & S_GENI_CMD_ACTIVE;
}

static bool __qcom_geni_serial_poll_bitfield(struct uart_port *uport,
					     unsigned int offset, u32 field,
					     u32 val, bool any)
{
	u32 reg;
	struct qcom_geni_serial_port *port;
	unsigned long timeout_us = 20000;
	struct qcom_geni_private_data *private_data = uport->private_data;

	if (private_data->drv) {
		port = to_dev_port(uport);
		if (port->poll_timeout_us)
			timeout_us = port->poll_timeout_us;
	}

	/*
	 * Use custom implementation instead of readl_poll_atomic since ktimer
	 * is not ready at the time of early console.
	 */
	timeout_us = DIV_ROUND_UP(timeout_us, 10) * 10;
	while (timeout_us) {
		reg = readl(uport->membase + offset);
		if (any ? (reg & field) : ((reg & field) == val))
			return true;
		udelay(10);
		timeout_us -= 10;
	}
	return false;
}

static bool qcom_geni_serial_poll_bitfield(struct uart_port *uport,
					   unsigned int offset, u32 field, u32 val)
{
	return __qcom_geni_serial_poll_bitfield(uport, offset, field, val, false);
}

static bool qcom_geni_serial_poll_bit(struct uart_port *uport,
				      unsigned int offset, u32 field, bool set)
{
	return qcom_geni_serial_poll_bitfield(uport, offset, field, set ? field : 0);
}

static bool qcom_geni_serial_poll_any_bit(struct uart_port *uport,
					  unsigned int offset, u32 mask)
{
	return __qcom_geni_serial_poll_bitfield(uport, offset, mask, 0, true);
}

static void qcom_geni_serial_setup_tx(struct uart_port *uport, u32 xmit_size)
{
	u32 m_cmd;

	writel(xmit_size, uport->membase + SE_UART_TX_TRANS_LEN);
	m_cmd = UART_START_TX << M_OPCODE_SHFT;
	writel(m_cmd, uport->membase + SE_GENI_M_CMD0);
}

static void qcom_geni_serial_poll_tx_done(struct uart_port *uport)
{
	int done;

	done = qcom_geni_serial_poll_bit(uport, SE_GENI_M_IRQ_STATUS,
						M_CMD_DONE_EN, true);
	if (!done) {
		writel(M_GENI_CMD_ABORT, uport->membase +
						SE_GENI_M_CMD_CTRL_REG);
		qcom_geni_serial_poll_bit(uport, SE_GENI_M_IRQ_STATUS,
							M_CMD_ABORT_EN, true);
		writel(M_CMD_ABORT_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
	}
}

static void qcom_geni_serial_abort_rx(struct uart_port *uport)
{
	u32 irq_clear = S_CMD_DONE_EN | S_CMD_CANCEL_EN | S_CMD_ABORT_EN;

	writel(S_GENI_CMD_ABORT, uport->membase + SE_GENI_S_CMD_CTRL_REG);
	qcom_geni_serial_poll_bit(uport, SE_GENI_S_CMD_CTRL_REG,
					S_GENI_CMD_ABORT, false);
	writel(irq_clear, uport->membase + SE_GENI_S_IRQ_CLEAR);
	if (uart_console(uport))
		writel(FORCE_DEFAULT, uport->membase + GENI_FORCE_DEFAULT_REG);
}

#ifdef CONFIG_CONSOLE_POLL
static int qcom_geni_serial_get_char(struct uart_port *uport)
{
	struct qcom_geni_private_data *private_data = uport->private_data;
	u32 status;
	u32 word_cnt;
	int ret;

	if (!private_data->poll_cached_bytes_cnt) {
		status = readl(uport->membase + SE_GENI_M_IRQ_STATUS);
		writel(status, uport->membase + SE_GENI_M_IRQ_CLEAR);

		status = readl(uport->membase + SE_GENI_S_IRQ_STATUS);
		writel(status, uport->membase + SE_GENI_S_IRQ_CLEAR);

		status = readl(uport->membase + SE_GENI_RX_FIFO_STATUS);
		word_cnt = status & RX_FIFO_WC_MSK;
		if (!word_cnt)
			return NO_POLL_CHAR;

		if (word_cnt == 1 && (status & RX_LAST))
			/*
			 * NOTE: If RX_LAST_BYTE_VALID is 0 it needs to be
			 * treated as if it was BYTES_PER_FIFO_WORD.
			 */
			private_data->poll_cached_bytes_cnt =
				(status & RX_LAST_BYTE_VALID_MSK) >>
				RX_LAST_BYTE_VALID_SHFT;

		if (private_data->poll_cached_bytes_cnt == 0)
			private_data->poll_cached_bytes_cnt = BYTES_PER_FIFO_WORD;

		private_data->poll_cached_bytes =
			readl(uport->membase + SE_GENI_RX_FIFOn);
	}

	private_data->poll_cached_bytes_cnt--;
	ret = private_data->poll_cached_bytes & 0xff;
	private_data->poll_cached_bytes >>= 8;

	return ret;
}

static void qcom_geni_serial_poll_put_char(struct uart_port *uport,
							unsigned char c)
{
	if (qcom_geni_serial_main_active(uport)) {
		qcom_geni_serial_poll_tx_done(uport);
		__qcom_geni_serial_cancel_tx_cmd(uport);
	}

	writel(M_CMD_DONE_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
	qcom_geni_serial_setup_tx(uport, 1);
	writel(c, uport->membase + SE_GENI_TX_FIFOn);
	qcom_geni_serial_poll_tx_done(uport);
}

static int qcom_geni_serial_poll_init(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	int ret;

	if (!port->setup) {
		ret = qcom_geni_serial_port_setup(uport);
		if (ret)
			return ret;
	}

	if (!qcom_geni_serial_secondary_active(uport))
		geni_se_setup_s_cmd(&port->se, UART_START_READ, 0);

	return 0;
}
#endif

#ifdef CONFIG_SERIAL_QCOM_GENI_CONSOLE
static void handle_rx_console(struct uart_port *uport, u32 bytes, bool drop)
{
	u32 i;
	unsigned char buf[sizeof(u32)];
	struct tty_port *tport;
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	tport = &uport->state->port;
	for (i = 0; i < bytes; ) {
		int c;
		int chunk = min_t(int, bytes - i, BYTES_PER_FIFO_WORD);

		ioread32_rep(uport->membase + SE_GENI_RX_FIFOn, buf, 1);
		i += chunk;
		if (drop)
			continue;

		for (c = 0; c < chunk; c++) {
			int sysrq;

			uport->icount.rx++;
			if (port->brk && buf[c] == 0) {
				port->brk = false;
				if (uart_handle_break(uport))
					continue;
			}

			sysrq = uart_prepare_sysrq_char(uport, buf[c]);

			if (!sysrq)
				tty_insert_flip_char(tport, buf[c], TTY_NORMAL);
		}
	}
	if (!drop)
		tty_flip_buffer_push(tport);
}
#else
static void handle_rx_console(struct uart_port *uport, u32 bytes, bool drop)
{

}
#endif

static void qcom_geni_serial_handle_rx_fifo(struct uart_port *uport, bool drop)
{
	u32 status;
	u32 word_cnt;
	u32 last_word_byte_cnt;
	u32 last_word_partial;
	u32 total_bytes;

	status = readl(uport->membase +	SE_GENI_RX_FIFO_STATUS);
	word_cnt = status & RX_FIFO_WC_MSK;
	last_word_partial = status & RX_LAST;
	last_word_byte_cnt = (status & RX_LAST_BYTE_VALID_MSK) >>
						RX_LAST_BYTE_VALID_SHFT;

	if (!word_cnt)
		return;
	total_bytes = BYTES_PER_FIFO_WORD * (word_cnt - 1);
	if (last_word_partial && last_word_byte_cnt)
		total_bytes += last_word_byte_cnt;
	else
		total_bytes += BYTES_PER_FIFO_WORD;
	handle_rx_console(uport, total_bytes, drop);
}

#ifdef CONFIG_SERIAL_QCOM_GENI_CONSOLE
/* Caller holds the UART port lock. */
static void qcom_geni_serial_poll_rx_fifo_locked(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	u32 s_irq_status;
	bool drop_rx = false;

	s_irq_status = readl(uport->membase + SE_GENI_S_IRQ_STATUS);
	writel(s_irq_status, uport->membase + SE_GENI_S_IRQ_CLEAR);

	if (s_irq_status & S_RX_FIFO_WR_ERR_EN) {
		uport->icount.overrun++;
		tty_insert_flip_char(tport, 0, TTY_OVERRUN);
	}

	if (s_irq_status & (S_GP_IRQ_0_EN | S_GP_IRQ_1_EN)) {
		if (s_irq_status & S_GP_IRQ_0_EN)
			uport->icount.parity++;
		drop_rx = true;
	} else if (s_irq_status & (S_GP_IRQ_2_EN | S_GP_IRQ_3_EN)) {
		uport->icount.brk++;
		port->brk = true;
	}

	qcom_geni_serial_handle_rx_fifo(uport, drop_rx);
}

static void qcom_geni_serial_drain_fifo(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	qcom_geni_serial_poll_bitfield(uport, SE_GENI_M_GP_LENGTH, GP_LENGTH,
			port->tx_queued);
}

static void qcom_geni_serial_wr_char(struct uart_port *uport, unsigned char ch)
{
	struct qcom_geni_private_data *private_data = uport->private_data;

	private_data->write_cached_bytes =
		(private_data->write_cached_bytes >> 8) | (ch << 24);
	private_data->write_cached_bytes_cnt++;

	if (private_data->write_cached_bytes_cnt == BYTES_PER_FIFO_WORD) {
		writel(private_data->write_cached_bytes,
		       uport->membase + SE_GENI_TX_FIFOn);
		private_data->write_cached_bytes_cnt = 0;
	}
}

static void
__qcom_geni_serial_console_write(struct uart_port *uport, const char *s,
				 unsigned int count, bool poll_rx)
{
	struct qcom_geni_private_data *private_data = uport->private_data;

	int i;
	u32 bytes_to_send = count;

	for (i = 0; i < count; i++) {
		/*
		 * uart_console_write() adds a carriage return for each newline.
		 * Account for additional bytes to be written.
		 */
		if (s[i] == '\n')
			bytes_to_send++;
	}

	writel(DEF_TX_WM, uport->membase + SE_GENI_TX_WATERMARK_REG);
	writel(M_CMD_DONE_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
	qcom_geni_serial_setup_tx(uport, bytes_to_send);
	for (i = 0; i < count; ) {
		size_t chars_to_write = 0;
		size_t avail = DEF_FIFO_DEPTH_WORDS - DEF_TX_WM;

		/*
		 * If the WM bit never set, then the Tx state machine is not
		 * in a valid state, so break, cancel/abort any existing
		 * command. Unfortunately the current data being written is
		 * lost.
		 */
		if (!qcom_geni_serial_poll_bit(uport, SE_GENI_M_IRQ_STATUS,
						M_TX_FIFO_WATERMARK_EN, true))
			break;
		if (poll_rx)
			qcom_geni_serial_poll_rx_fifo_locked(uport);
		chars_to_write = min_t(size_t, count - i, avail / 2);
		uart_console_write(uport, s + i, chars_to_write,
						qcom_geni_serial_wr_char);
		writel(M_TX_FIFO_WATERMARK_EN, uport->membase +
							SE_GENI_M_IRQ_CLEAR);
		i += chars_to_write;
	}

	if (private_data->write_cached_bytes_cnt) {
		private_data->write_cached_bytes >>= BITS_PER_BYTE *
			(BYTES_PER_FIFO_WORD - private_data->write_cached_bytes_cnt);
		writel(private_data->write_cached_bytes,
		       uport->membase + SE_GENI_TX_FIFOn);
		private_data->write_cached_bytes_cnt = 0;
	}

	qcom_geni_serial_poll_tx_done(uport);
}

static void qcom_geni_serial_console_takeover(struct uart_port *uport,
					       bool preserve_tx)
{
	if (qcom_geni_serial_main_active(uport)) {
		struct qcom_geni_serial_port *port = to_dev_port(uport);

		if (preserve_tx) {
			if (port->tx_remaining == 0)
				qcom_geni_serial_poll_tx_done(uport);
			else
				qcom_geni_serial_drain_fifo(uport);
		}

		qcom_geni_serial_cancel_tx_cmd(uport);
	}
}

static void qcom_geni_serial_console_write_thread(struct console *co,
						  struct nbcon_write_context *wctxt)
{
	struct qcom_geni_serial_port *port;
	struct uart_port *uport;
	unsigned int offset = 0;

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port))
		return;

	uport = &port->uport;
	if (!nbcon_enter_unsafe(wctxt))
		return;

	qcom_geni_serial_console_takeover(uport, true);
	if (!nbcon_exit_unsafe(wctxt))
		return;

	while (offset < wctxt->len) {
		/*
		 * Printk records can be much larger than the FIFO. Limit one
		 * M-side command to 32 source bytes so atomic console output can
		 * take over between commands instead of waiting for the record.
		 */
		unsigned int count = min_t(unsigned int, wctxt->len - offset,
						   CONSOLE_TX_CHUNK_SIZE);

		if (!nbcon_enter_unsafe(wctxt))
			return;

		__qcom_geni_serial_console_write(uport, wctxt->outbuf + offset,
						 count, true);
		offset += count;

		if (!nbcon_exit_unsafe(wctxt))
			return;
	}

	if (!nbcon_enter_unsafe(wctxt))
		return;

	qcom_geni_serial_resume_tx(uport);
	nbcon_exit_unsafe(wctxt);
}

static void qcom_geni_serial_console_write_atomic(struct console *co,
						  struct nbcon_write_context *wctxt)
{
	struct qcom_geni_serial_port *port;
	struct uart_port *uport;
	u32 m_irq_en;

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port))
		return;

	uport = &port->uport;
	if (!nbcon_enter_unsafe(wctxt))
		return;

	m_irq_en = readl(uport->membase + SE_GENI_M_IRQ_EN);
	writel(m_irq_en & ~(M_CMD_DONE_EN | M_TX_FIFO_WATERMARK_EN),
		uport->membase + SE_GENI_M_IRQ_EN);

	/* Atomic console output takes priority over an active normal TX command. */
	qcom_geni_serial_console_takeover(uport, false);
	__qcom_geni_serial_console_write(uport, wctxt->outbuf, wctxt->len, false);

	writel(m_irq_en, uport->membase + SE_GENI_M_IRQ_EN);
	nbcon_exit_unsafe(wctxt);

	/* Restart TTY data left queued when atomic output canceled M TX. */
	if (READ_ONCE(port->tx_kick_enabled))
		irq_work_queue(&port->tx_kick);
}

static void qcom_geni_serial_console_device_lock(struct console *co,
						  unsigned long *flags)
{
	struct qcom_geni_serial_port *port;

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port))
		return;

	__uart_port_lock_irqsave(&port->uport, flags);
}

static void qcom_geni_serial_console_device_unlock(struct console *co,
						    unsigned long flags)
{
	struct qcom_geni_serial_port *port;
#ifdef CONFIG_MAGIC_SYSRQ_SERIAL
	u8 sysrq_ch;
#endif

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port))
		return;

#ifdef CONFIG_MAGIC_SYSRQ_SERIAL
	/* The threaded console writer can receive a SysRq character. */
	sysrq_ch = port->uport.sysrq_ch;
	port->uport.sysrq_ch = 0;
#endif
	__uart_port_unlock_irqrestore(&port->uport, flags);

#ifdef CONFIG_MAGIC_SYSRQ_SERIAL
	if (sysrq_ch)
		handle_sysrq(sysrq_ch);
#endif
}

#endif /* CONFIG_SERIAL_QCOM_GENI_CONSOLE */

static void handle_rx_uart(struct uart_port *uport, u32 bytes)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	int ret;

	ret = tty_insert_flip_string(tport, port->rx_buf, bytes);
	if (ret != bytes) {
		dev_err_ratelimited(uport->dev, "failed to push data (%d < %u)\n",
				ret, bytes);
	}
	uport->icount.rx += ret;
	tty_flip_buffer_push(tport);
}

static unsigned int qcom_geni_serial_tx_empty(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (READ_ONCE(port->rpm_suspended))
		return TIOCSER_TEMT;

	if (READ_ONCE(port->tx_dma_addr) ||
	    qcom_geni_serial_main_active(uport) ||
	    readl(uport->membase + SE_GENI_TX_FIFO_STATUS))
		return 0;

	return TIOCSER_TEMT;
}

static void qcom_geni_serial_flush_buffer_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	qcom_geni_serial_stop_tx_dma(uport);
	port->tx_remaining = 0;
	port->tx_queued = 0;
}

static void qcom_geni_serial_stop_tx_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (port->rpm_suspended)
		return;

	if (qcom_geni_serial_main_active(uport))
		__qcom_geni_serial_cancel_tx_cmd(uport);

	if (port->tx_dma_addr) {
		writel(1, uport->membase + SE_DMA_TX_FSM_RST);
		if (!qcom_geni_serial_poll_bit(uport, SE_DMA_TX_IRQ_STAT,
					       TX_RESET_DONE, true))
			dev_err_ratelimited(uport->dev, "TX DMA reset failed");
		writel(TX_RESET_DONE | TX_DMA_DONE,
		       uport->membase + SE_DMA_TX_IRQ_CLR);

		geni_se_tx_dma_unprep(&port->se, port->tx_dma_addr,
				      port->tx_remaining);
		port->tx_dma_addr = 0;
	}
}

static void qcom_geni_serial_start_tx_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	unsigned int xmit_size;
	u8 *tail;
	int ret;

	if (port->rpm_suspended) {
		if (qcom_geni_serial_has_clock_ioctls(port) &&
		    !kfifo_is_empty(&tport->xmit_fifo)) {
			pm_runtime_get(uport->dev);
			pm_runtime_mark_last_busy(uport->dev);
			pm_runtime_put_autosuspend(uport->dev);
		}
		return;
	}

	if (port->termios_changing || port->tx_dma_addr)
		return;

	if (kfifo_is_empty(&tport->xmit_fifo))
		return;

	xmit_size = kfifo_out_linear_ptr(&tport->xmit_fifo, &tail,
			UART_XMIT_SIZE);

	trace_geni_serial_tx_data(uport->dev, tail, xmit_size);

	qcom_geni_set_rs485_mode(uport, SER_RS485_RTS_ON_SEND);

	qcom_geni_serial_setup_tx(uport, xmit_size);

	ret = geni_se_tx_dma_prep(&port->se, tail, xmit_size,
				  &port->tx_dma_addr);
	if (ret) {
		dev_err(uport->dev, "unable to start TX SE DMA: %d\n", ret);
		qcom_geni_serial_stop_tx_dma(uport);
		return;
	}

	port->tx_remaining = xmit_size;
	port->tx_dma_stale = false;
}

static void qcom_geni_serial_start_tx_fifo(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	unsigned char c;
	u32 irq_en;

	if (port->rpm_suspended || port->termios_changing)
		return;

	/*
	 * Start a new transfer in case the previous command was cancelled and
	 * left data in the FIFO which may prevent the watermark interrupt
	 * from triggering. Note that the stale data is discarded.
	 */
	if (!qcom_geni_serial_main_active(uport) &&
	    !qcom_geni_serial_tx_empty(uport)) {
		if (uart_fifo_out(uport, &c, 1) == 1) {
			writel(M_CMD_DONE_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
			qcom_geni_serial_setup_tx(uport, 1);
			writel(c, uport->membase + SE_GENI_TX_FIFOn);
		}
	}

	irq_en = readl(uport->membase +	SE_GENI_M_IRQ_EN);
	irq_en |= M_TX_FIFO_WATERMARK_EN | M_CMD_DONE_EN;
	writel(DEF_TX_WM, uport->membase + SE_GENI_TX_WATERMARK_REG);
	writel(irq_en, uport->membase +	SE_GENI_M_IRQ_EN);
}

/* Caller holds the UART port lock. */
static void qcom_geni_serial_resume_tx(struct uart_port *uport)
{
	if (!uart_tx_stopped(uport) &&
	    !kfifo_is_empty(&uport->state->port.xmit_fifo))
		qcom_geni_serial_start_tx_fifo(uport);
}

static void qcom_geni_serial_restart_tx(struct irq_work *work)
{
	struct qcom_geni_serial_port *port = container_of(work,
						      struct qcom_geni_serial_port, tx_kick);
	struct uart_port *uport = &port->uport;

	if (!READ_ONCE(port->tx_kick_enabled) || !uport->state || uport->suspended)
		return;

	uart_port_lock(uport);
	if (READ_ONCE(port->tx_kick_enabled) && uport->state && !uport->suspended)
		qcom_geni_serial_resume_tx(uport);
	uart_port_unlock(uport);
}

static void qcom_geni_serial_stop_tx_fifo(struct uart_port *uport)
{
	u32 irq_en;

	irq_en = readl(uport->membase + SE_GENI_M_IRQ_EN);
	irq_en &= ~(M_CMD_DONE_EN | M_TX_FIFO_WATERMARK_EN);
	writel(0, uport->membase + SE_GENI_TX_WATERMARK_REG);
	writel(irq_en, uport->membase + SE_GENI_M_IRQ_EN);
}

static void __qcom_geni_serial_cancel_tx_cmd(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	geni_se_cancel_m_cmd(&port->se);
	if (!qcom_geni_serial_poll_bit(uport, SE_GENI_M_IRQ_STATUS,
						M_CMD_CANCEL_EN, true)) {
		geni_se_abort_m_cmd(&port->se);
		qcom_geni_serial_poll_bit(uport, SE_GENI_M_IRQ_STATUS,
						M_CMD_ABORT_EN, true);
		writel(M_CMD_ABORT_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
	}
	writel(M_CMD_CANCEL_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
}

static void qcom_geni_serial_cancel_tx_cmd(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (!qcom_geni_serial_main_active(uport))
		return;

	__qcom_geni_serial_cancel_tx_cmd(uport);

	port->tx_remaining = 0;
	port->tx_queued = 0;
}

static void qcom_geni_serial_stop_rx_fifo(struct uart_port *uport)
{
	u32 irq_en;
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	u32 s_irq_status;

	irq_en = readl(uport->membase + SE_GENI_S_IRQ_EN);
	irq_en &= ~(S_RX_FIFO_WATERMARK_EN | S_RX_FIFO_LAST_EN);
	writel(irq_en, uport->membase + SE_GENI_S_IRQ_EN);

	if (!qcom_geni_serial_secondary_active(uport))
		return;

	geni_se_cancel_s_cmd(&port->se);
	qcom_geni_serial_poll_bit(uport, SE_GENI_S_IRQ_STATUS,
					S_CMD_CANCEL_EN, true);
	/*
	 * If timeout occurs secondary engine remains active
	 * and Abort sequence is executed.
	 */
	s_irq_status = readl(uport->membase + SE_GENI_S_IRQ_STATUS);
	/* Flush the Rx buffer */
	if (s_irq_status & S_RX_FIFO_LAST_EN)
		qcom_geni_serial_handle_rx_fifo(uport, true);
	writel(s_irq_status, uport->membase + SE_GENI_S_IRQ_CLEAR);

	if (qcom_geni_serial_secondary_active(uport))
		qcom_geni_serial_abort_rx(uport);
}

static void qcom_geni_serial_start_rx_fifo(struct uart_port *uport)
{
	u32 irq_en;
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (qcom_geni_serial_secondary_active(uport))
		qcom_geni_serial_stop_rx_fifo(uport);

	geni_se_setup_s_cmd(&port->se, UART_START_READ, 0);

	irq_en = readl(uport->membase + SE_GENI_S_IRQ_EN);
	irq_en |= S_RX_FIFO_WATERMARK_EN | S_RX_FIFO_LAST_EN;
	writel(irq_en, uport->membase + SE_GENI_S_IRQ_EN);
}

static void qcom_geni_serial_stop_rx_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	u32 dma_rx_status;
	u32 word_cnt;
	bool done;

	if (port->rpm_suspended || !qcom_geni_serial_secondary_active(uport))
		return;

	geni_se_cancel_s_cmd(&port->se);
	done = qcom_geni_serial_poll_any_bit(uport, SE_DMA_RX_IRQ_STAT,
					     RX_EOT | RX_GENI_CANCEL_IRQ);
	if (done && qcom_geni_serial_secondary_active(uport))
		done = qcom_geni_serial_poll_bit(uport, SE_GENI_S_IRQ_STATUS,
						 S_CMD_CANCEL_EN, true);
	dma_rx_status = readl(uport->membase + SE_DMA_RX_IRQ_STAT);

	if (!done)
		qcom_geni_serial_abort_rx(uport);

	if (!done || !(dma_rx_status & RX_EOT)) {
		writel(1, uport->membase + SE_DMA_RX_FSM_RST);
		qcom_geni_serial_poll_bit(uport, SE_DMA_RX_IRQ_STAT,
					  RX_RESET_DONE, true);
	}

	word_cnt = readl(uport->membase + SE_GENI_RX_FIFO_STATUS) &
		   RX_FIFO_WC_MSK;
	while (word_cnt--)
		readl(uport->membase + SE_GENI_RX_FIFOn);

	writel(RX_RESET_DONE | RX_DMA_DONE | RX_EOT | RX_GENI_CANCEL_IRQ,
	       uport->membase + SE_DMA_RX_IRQ_CLR);
	writel(S_RX_FIFO_LAST_EN | S_RX_FIFO_WATERMARK_EN |
	       S_CMD_CANCEL_EN | S_CMD_DONE_EN | S_CMD_ABORT_EN,
	       uport->membase + SE_GENI_S_IRQ_CLEAR);
	writel(M_RX_FIFO_LAST_EN, uport->membase + SE_GENI_M_IRQ_CLEAR);
}

static void qcom_geni_serial_start_rx_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (port->rpm_suspended)
		return;

	if (qcom_geni_serial_secondary_active(uport))
		qcom_geni_serial_stop_rx_dma(uport);

	if (!port->rx_dma_addr) {
		dev_err(uport->dev, "RX DMA buffer not mapped\n");
		return;
	}

	dma_sync_single_for_device(uport->dev->parent, port->rx_dma_addr,
				   DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
	geni_se_rx_init_dma(&port->se, port->rx_dma_addr, DMA_RX_BUF_SIZE);
	geni_se_setup_s_cmd(&port->se, UART_START_READ, UART_PARAM_RFR_OPEN);
}

static void qcom_geni_serial_handle_rx_dma(struct uart_port *uport, bool drop)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	bool sec_active = qcom_geni_serial_secondary_active(uport);
	u32 rx_in;

	if (!sec_active &&
	    !(qcom_geni_serial_has_clock_ioctls(port) && port->rx_running))
		return;

	if (!port->rx_dma_addr)
		return;

	dma_sync_single_for_cpu(uport->dev->parent, port->rx_dma_addr,
				DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);

	rx_in = readl(uport->membase + SE_DMA_RX_LEN_IN);
	if (rx_in > DMA_RX_BUF_SIZE || (!rx_in && sec_active)) {
		dev_warn_ratelimited(uport->dev, "invalid RX DMA length %u\n",
				     rx_in);
	} else if (rx_in > 0 && !drop) {
		trace_geni_serial_rx_data(uport->dev, port->rx_buf, rx_in);
		handle_rx_uart(uport, rx_in);
	}

	if (!sec_active) {
		qcom_geni_serial_start_rx_dma(uport);
		return;
	}

	dma_sync_single_for_device(uport->dev->parent, port->rx_dma_addr,
				   DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
	geni_se_rx_init_dma(&port->se, port->rx_dma_addr, DMA_RX_BUF_SIZE);
}

static void qcom_geni_serial_start_rx(struct uart_port *uport)
{
	uport->ops->start_rx(uport);
}

static void qcom_geni_serial_stop_rx(struct uart_port *uport)
{
	uport->ops->stop_rx(uport);
}

static void qcom_geni_serial_stop_tx(struct uart_port *uport)
{
	uport->ops->stop_tx(uport);
}

static void qcom_geni_serial_send_chunk_fifo(struct uart_port *uport,
					     unsigned int chunk)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	unsigned int tx_bytes, remaining = chunk;
	u8 buf[BYTES_PER_FIFO_WORD];

	while (remaining) {
		memset(buf, 0, sizeof(buf));
		tx_bytes = min(remaining, BYTES_PER_FIFO_WORD);

		uart_fifo_out(uport, buf, tx_bytes);

		iowrite32_rep(uport->membase + SE_GENI_TX_FIFOn, buf, 1);

		remaining -= tx_bytes;
		port->tx_remaining -= tx_bytes;
	}
}

static void qcom_geni_serial_handle_tx_fifo(struct uart_port *uport,
					    bool done, bool active)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	size_t avail;
	size_t pending;
	u32 status;
	u32 irq_en;
	unsigned int chunk;

	status = readl(uport->membase + SE_GENI_TX_FIFO_STATUS);

	/* Complete the current tx command before taking newly added data */
	if (active)
		pending = port->tx_remaining;
	else
		pending = kfifo_len(&tport->xmit_fifo);

	/* All data has been transmitted or command has been cancelled */
	if (!pending && done) {
		qcom_geni_serial_stop_tx_fifo(uport);
		goto out_write_wakeup;
	}

	if (active)
		avail = port->tx_fifo_depth - (status & TX_FIFO_WC);
	else
		avail = port->tx_fifo_depth;

	avail *= BYTES_PER_FIFO_WORD;

	chunk = min(avail, pending);
	if (!chunk)
		goto out_write_wakeup;

	if (!active) {
		qcom_geni_serial_setup_tx(uport, pending);
		port->tx_remaining = pending;
		port->tx_queued = 0;

		irq_en = readl(uport->membase + SE_GENI_M_IRQ_EN);
		if (!(irq_en & M_TX_FIFO_WATERMARK_EN))
			writel(irq_en | M_TX_FIFO_WATERMARK_EN,
					uport->membase + SE_GENI_M_IRQ_EN);
	}

	qcom_geni_serial_send_chunk_fifo(uport, chunk);
	port->tx_queued += chunk;

	/*
	 * The tx fifo watermark is level triggered and latched. Though we had
	 * cleared it in qcom_geni_serial_isr it will have already reasserted
	 * so we must clear it again here after our writes.
	 */
	writel(M_TX_FIFO_WATERMARK_EN,
			uport->membase + SE_GENI_M_IRQ_CLEAR);

out_write_wakeup:
	if (!port->tx_remaining) {
		irq_en = readl(uport->membase + SE_GENI_M_IRQ_EN);
		if (irq_en & M_TX_FIFO_WATERMARK_EN)
			writel(irq_en & ~M_TX_FIFO_WATERMARK_EN,
					uport->membase + SE_GENI_M_IRQ_EN);
	}

	if (kfifo_len(&tport->xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(uport);
}

static void qcom_geni_serial_handle_tx_dma(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	unsigned int fifo_len = kfifo_len(&tport->xmit_fifo);
	bool tx_dma_stale = port->tx_dma_stale;

	/*
	 * Only advance the kfifo if it still contains the bytes that were
	 * transferred. uart_flush_buffer() may have run before this IRQ
	 * fired: it calls kfifo_reset() under the port lock, making
	 * fifo_len = 0 while tx_remaining remains non-zero. Calling
	 * uart_xmit_advance() in that case would underflow kfifo->out past
	 * kfifo->in, making kfifo_len() wrap to UART_XMIT_SIZE - tx_remaining
	 * and triggering a spurious large DMA transfer of stale data.
	 */
	if (!tx_dma_stale && fifo_len >= port->tx_remaining)
		uart_xmit_advance(uport, port->tx_remaining);

	geni_se_tx_dma_unprep(&port->se, port->tx_dma_addr, port->tx_remaining);
	port->tx_dma_addr = 0;
	port->tx_remaining = 0;
	port->tx_dma_stale = false;

	if (!kfifo_is_empty(&tport->xmit_fifo))
		qcom_geni_serial_start_tx_dma(uport);

	if (kfifo_len(&tport->xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(uport);
}

static irqreturn_t qcom_geni_serial_isr(int isr, void *dev)
{
	u32 m_irq_en;
	u32 m_irq_status;
	u32 s_irq_status;
	u32 geni_status;
	u32 dma;
	u32 dma_tx_status;
	u32 dma_rx_status;
	struct uart_port *uport = dev;
	bool drop_rx = false;
	struct tty_port *tport = &uport->state->port;
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	uart_port_lock(uport);
	if (port->rpm_suspended) {
		uart_port_unlock(uport);
		return IRQ_NONE;
	}

	s_irq_status = readl(uport->membase + SE_GENI_S_IRQ_STATUS);
	dma_rx_status = readl(uport->membase + SE_DMA_RX_IRQ_STAT);
	writel(s_irq_status, uport->membase + SE_GENI_S_IRQ_CLEAR);
	writel(dma_rx_status, uport->membase + SE_DMA_RX_IRQ_CLR);

	if (uport->suspended || port->termios_changing) {
		m_irq_status = readl(uport->membase + SE_GENI_M_IRQ_STATUS);
		dma_tx_status = readl(uport->membase + SE_DMA_TX_IRQ_STAT);
		writel(m_irq_status, uport->membase + SE_GENI_M_IRQ_CLEAR);
		writel(dma_tx_status, uport->membase + SE_DMA_TX_IRQ_CLR);
		goto out_unlock;
	}

	if (s_irq_status & S_RX_FIFO_WR_ERR_EN) {
		uport->icount.overrun++;
		tty_insert_flip_char(tport, 0, TTY_OVERRUN);
	}

	if (s_irq_status & (S_GP_IRQ_0_EN | S_GP_IRQ_1_EN)) {
		if (s_irq_status & S_GP_IRQ_0_EN)
			uport->icount.parity++;
		drop_rx = true;
	} else if (s_irq_status & (S_GP_IRQ_2_EN | S_GP_IRQ_3_EN)) {
		uport->icount.brk++;
		port->brk = true;
	}

	m_irq_status = readl(uport->membase + SE_GENI_M_IRQ_STATUS);
	dma_tx_status = readl(uport->membase + SE_DMA_TX_IRQ_STAT);
	geni_status = readl(uport->membase + SE_GENI_STATUS);
	dma = readl(uport->membase + SE_GENI_DMA_MODE_EN);
	m_irq_en = readl(uport->membase + SE_GENI_M_IRQ_EN);

	trace_geni_serial_irq(uport->dev, m_irq_status, s_irq_status,
			      dma_tx_status, dma_rx_status);

	writel(m_irq_status, uport->membase + SE_GENI_M_IRQ_CLEAR);
	writel(dma_tx_status, uport->membase + SE_DMA_TX_IRQ_CLR);

	if (WARN_ON(m_irq_status & M_ILLEGAL_CMD_EN))
		goto handle_rx;

	if (dma) {
		if (dma_tx_status & TX_DMA_DONE) {
			qcom_geni_serial_handle_tx_dma(uport);
			qcom_geni_set_rs485_mode(uport, SER_RS485_RTS_AFTER_SEND);
		}
	} else if (m_irq_status & m_irq_en &
		   (M_TX_FIFO_WATERMARK_EN | M_CMD_DONE_EN)) {
		qcom_geni_serial_handle_tx_fifo(uport,
				m_irq_status & M_CMD_DONE_EN,
				geni_status & M_GENI_CMD_ACTIVE);
	}

handle_rx:
	if (dma) {
		if (dma_rx_status) {
			if (dma_rx_status & RX_RESET_DONE)
				goto out_unlock;

			if (dma_rx_status & RX_DMA_PARITY_ERR) {
				uport->icount.parity++;
				drop_rx = true;
			}

			if (dma_rx_status & RX_DMA_BREAK)
				uport->icount.brk++;

			if (dma_rx_status & (RX_DMA_DONE | RX_EOT))
				qcom_geni_serial_handle_rx_dma(uport, drop_rx);
		}
	} else {
		if (s_irq_status & (S_RX_FIFO_WATERMARK_EN | S_RX_FIFO_LAST_EN))
			qcom_geni_serial_handle_rx_fifo(uport, drop_rx);
	}

out_unlock:
	uart_unlock_and_check_sysrq(uport);

	return IRQ_HANDLED;
}

static void setup_fifos(struct qcom_geni_serial_port *port)
{
	/* The UART RX DMA mapping has a fixed size independent of FIFO depth. */
	port->tx_fifo_depth = geni_se_get_tx_fifo_depth(&port->se);
	port->tx_fifo_width = geni_se_get_tx_fifo_width(&port->se);
	port->rx_fifo_depth = geni_se_get_rx_fifo_depth(&port->se);
	port->uport.fifosize = port->tx_fifo_depth * port->tx_fifo_width / BITS_PER_BYTE;
}

static bool qcom_geni_serial_has_clock_ioctls(struct qcom_geni_serial_port *port)
{
	return IS_ENABLED(CONFIG_PM) && !port->dev_data->console &&
	       port->uport.line == 0 && port->uport.mapbase == SM8150_BT_UART_BASE &&
	       oneplus_sm8150_machine();
}

static int qcom_geni_serial_arm_rx_wake(struct qcom_geni_serial_port *port,
					bool system_wake)
{
	struct device *dev = port->uport.dev;
	int ret;

	if (!port->rx_wake_irq)
		return 0;

	if (system_wake && device_may_wakeup(dev) && !port->rx_wake_irq_wake) {
		ret = enable_irq_wake(port->rx_wake_irq);
		if (ret)
			return ret;
		port->rx_wake_irq_wake = true;
	}

	if (!port->rx_wake_armed) {
		port->rx_wake_edges = 0;
		enable_irq(port->rx_wake_irq);
		port->rx_wake_armed = true;
	}

	return 0;
}

static void qcom_geni_serial_disarm_rx_wake(struct qcom_geni_serial_port *port)
{
	if (port->rx_wake_armed) {
		disable_irq(port->rx_wake_irq);
		port->rx_wake_armed = false;
	}

	if (port->rx_wake_irq_wake) {
		disable_irq_wake(port->rx_wake_irq);
		port->rx_wake_irq_wake = false;
	}
}

static void qcom_geni_serial_wait_tx_idle(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;
	int i;

	for (i = 0; i < 20; i++) {
		bool busy;

		uart_port_lock_irq(uport);
		busy = !port->rpm_suspended &&
		       (!kfifo_is_empty(&tport->xmit_fifo) ||
			port->tx_dma_addr ||
			qcom_geni_serial_main_active(uport));
		uart_port_unlock_irq(uport);
		if (!busy)
			return;
		usleep_range(1000, 1500);
	}
}

static int qcom_geni_serial_ioctl(struct uart_port *uport, unsigned int cmd,
				  unsigned long arg)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tty_port = &uport->state->port;
	struct device *dev = uport->dev;
	int ret;

	if (!qcom_geni_serial_has_clock_ioctls(port))
		return -ENOIOCTLCMD;

	lockdep_assert_held(&tty_port->mutex);
	if (!tty_port_initialized(tty_port))
		return -EIO;

	switch (cmd) {
	case TIOCPMGET:
		if (port->clock_votes == UINT_MAX)
			return -EOVERFLOW;
		if (port->startup_pm_held) {
			/* Transfer the open-time PM reference to IBS clock votes. */
			port->startup_pm_held = false;
			port->ibs_managed = true;
		} else if (!port->clock_votes) {
			ret = pm_runtime_resume_and_get(dev);
			if (ret < 0)
				return ret;
			port->ibs_managed = true;
		}
		port->clock_votes++;
		return 0;
	case TIOCPMPUT:
		if (!port->clock_votes)
			return -EPERM;
		if (!--port->clock_votes) {
			qcom_geni_serial_wait_tx_idle(uport);
			pm_runtime_mark_last_busy(dev);
			pm_runtime_put_autosuspend(dev);
		}
		return 0;
	case TIOCPMACT:
		return !pm_runtime_status_suspended(dev);
	default:
		return -ENOIOCTLCMD;
	}
}

static void qcom_geni_serial_shutdown(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;

	/* Atomic console output queues tx_kick without taking the port lock. */
	WRITE_ONCE(port->tx_kick_enabled, false);
	irq_work_sync(&port->tx_kick);

	if (qcom_geni_serial_has_clock_ioctls(port)) {
		bool had_pm_ref = port->startup_pm_held || port->clock_votes;
		int ret;

		port->startup_pm_held = false;
		port->clock_votes = 0;
		if (!tty_port_suspended(tport))
			port->ibs_managed = false;

		ret = pm_runtime_resume_and_get(uport->dev);
		if (ret < 0) {
			qcom_geni_serial_disarm_rx_wake(port);
			uart_port_lock_irq(uport);
			port->rx_running = false;
			uart_port_unlock_irq(uport);
			if (had_pm_ref)
				pm_runtime_put_noidle(uport->dev);
			return;
		}

		qcom_geni_serial_wait_tx_idle(uport);

		disable_irq(uport->irq);

		uart_port_lock_irq(uport);
		port->rx_running = false;
		qcom_geni_serial_stop_tx(uport);
		qcom_geni_serial_stop_rx(uport);
		qcom_geni_serial_cancel_tx_cmd(uport);
		uart_port_unlock_irq(uport);

		if (had_pm_ref)
			pm_runtime_put_noidle(uport->dev);
		pm_runtime_put_sync_suspend(uport->dev);
		return;
	}

	disable_irq(uport->irq);

	uart_port_lock_irq(uport);
	qcom_geni_serial_stop_tx(uport);
	qcom_geni_serial_stop_rx(uport);

	qcom_geni_serial_cancel_tx_cmd(uport);
	uart_port_unlock_irq(uport);

	pm_runtime_put_sync(uport->dev);
}

static void qcom_geni_serial_flush_buffer_fifo(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);

	if (port->tx_dma_addr)
		port->tx_dma_stale = true;
	qcom_geni_serial_cancel_tx_cmd(uport);
}

static int qcom_geni_serial_port_setup(struct uart_port *uport)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	u32 rxstale = DEFAULT_BITS_PER_CHAR * STALE_TIMEOUT;
	u32 proto;
	u32 pin_swap;
	int ret;

	proto = geni_se_read_proto(&port->se);
	if (proto == GENI_SE_INVALID_PROTO) {
		ret = geni_load_se_firmware(&port->se, GENI_SE_UART);
		if (ret) {
			dev_err(uport->dev, "UART firmware load failed ret: %d\n", ret);
			return ret;
		}
	} else if (proto != GENI_SE_UART) {
		dev_err(uport->dev, "Invalid FW loaded, proto: %d\n", proto);
		return -ENXIO;
	}

	qcom_geni_serial_stop_rx(uport);

	setup_fifos(port);

	writel(rxstale, uport->membase + SE_UART_RX_STALE_CNT);

	pin_swap = readl(uport->membase + SE_UART_IO_MACRO_CTRL);
	if (port->rx_tx_swap) {
		pin_swap &= ~DEFAULT_IO_MACRO_IO2_IO3_MASK;
		pin_swap |= IO_MACRO_IO2_IO3_SWAP;
	}
	if (port->cts_rts_swap) {
		pin_swap &= ~DEFAULT_IO_MACRO_IO0_IO1_MASK;
		pin_swap |= IO_MACRO_IO0_SEL;
	}
	/* Configure this register if RX-TX, CTS-RTS pins are swapped */
	if (port->rx_tx_swap || port->cts_rts_swap)
		writel(pin_swap, uport->membase + SE_UART_IO_MACRO_CTRL);

	/*
	 * Make an unconditional cancel on the main sequencer to reset
	 * it else we could end up in data loss scenarios.
	 */
	if (uart_console(uport))
		qcom_geni_serial_poll_tx_done(uport);
	geni_se_config_packing(&port->se, BITS_PER_BYTE, BYTES_PER_FIFO_WORD,
			       false, true, true);
	geni_se_init(&port->se, UART_RX_WM, port->rx_fifo_depth - 2);
	geni_se_select_mode(&port->se, port->dev_data->mode);
	port->setup = true;

	return 0;
}

static int qcom_geni_serial_startup(struct uart_port *uport)
{
	int ret;
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	struct tty_port *tport = &uport->state->port;

	ret = pm_runtime_resume_and_get(uport->dev);
	if (ret < 0) {
		dev_err(uport->dev, "Failed to resume and get %d\n", ret);
		return ret;
	}

	if (!port->setup) {
		ret = qcom_geni_serial_port_setup(uport);
		if (ret) {
			pm_runtime_put_sync(uport->dev);
			return ret;
		}
	}

	/*
	 * Skip the close-time transmit drain for console ports so that
	 * shutdown can proceed without waiting for pending TX completion.
	 */
	if (uart_console(uport))
		tport->closing_wait = ASYNC_CLOSING_WAIT_NONE;

	uart_port_lock_irq(uport);
	if (qcom_geni_serial_has_clock_ioctls(port))
		port->rx_running = true;
	else
		qcom_geni_serial_start_rx(uport);
	uart_port_unlock_irq(uport);

	enable_irq(uport->irq);
	WRITE_ONCE(port->tx_kick_enabled, true);

	if (qcom_geni_serial_has_clock_ioctls(port)) {
		if (port->ibs_managed && tty_port_suspended(tport)) {
			/* System resume while IBS was idle; autosuspend after wake window. */
			port->startup_pm_held = false;
			pm_runtime_mark_last_busy(uport->dev);
			pm_runtime_put_autosuspend(uport->dev);
		} else {
			port->startup_pm_held = true;
		}
	}

	return 0;
}

static int geni_serial_set_rate(struct geni_se *se, unsigned long baud)
{
	struct qcom_geni_serial_port *port = dev_get_drvdata(se->dev);
	struct uart_port *uport = &port->uport;
	unsigned long clk_rate;
	unsigned int avg_bw_core, clk_idx;
	unsigned int clk_div;
	u32 ver, sampling_rate;
	u32 ser_clk_cfg;
	int ret;

	sampling_rate = UART_OVERSAMPLING;
	/* Sampling rate is halved for IP versions >= 2.5 */
	ver = geni_se_get_qup_hw_version(&port->se);
	if (ver >= QUP_SE_VERSION_2_5)
		sampling_rate /= 2;

	ret = geni_se_clk_freq_match(&port->se, baud * sampling_rate, &clk_idx, &clk_rate, false);
	if (ret) {
		dev_err(port->se.dev, "Failed to find src clk for baud rate: %lu ret: %d\n",
			baud, ret);
		return ret;
	}

	clk_div = DIV_ROUND_UP(clk_rate, baud * sampling_rate);
	/* Check if calculated divider exceeds maximum allowed value */
	if (clk_div > (CLK_DIV_MSK >> CLK_DIV_SHFT)) {
		dev_err(port->se.dev, "Calculated clock divider %u exceeds maximum\n", clk_div);
		return -EINVAL;
	}

	trace_geni_serial_clk_cfg(uport->dev, baud * sampling_rate, clk_rate,
				  clk_div, clk_idx);

	uport->uartclk = clk_rate;
	port->clk_rate = clk_rate;
	dev_pm_opp_set_rate(uport->dev, clk_rate);
	ser_clk_cfg = SER_CLK_EN;
	ser_clk_cfg |= clk_div << CLK_DIV_SHFT;

	/*
	 * Bump up BW votes on CPU and CORE paths, plus DDR in SE DMA mode.
	 */
	avg_bw_core = baud > 115200 ? CORE_2X_50_MHZ : CORE_2X_19_2_MHZ;
	port->se.icc_paths[GENI_TO_CORE].avg_bw = Bps_to_icc(avg_bw_core);
	port->se.icc_paths[CPU_TO_GENI].avg_bw = Bps_to_icc(baud);
	if (port->dev_data->mode == GENI_SE_DMA)
		port->se.icc_paths[GENI_TO_DDR].avg_bw = Bps_to_icc(baud);
	geni_icc_set_bw(&port->se);

	writel(ser_clk_cfg, uport->membase + GENI_SER_M_CLK_CFG);
	writel(ser_clk_cfg, uport->membase + GENI_SER_S_CLK_CFG);
	/* Configure clock selection register with the selected clock index */
	writel(clk_idx & CLK_SEL_MSK, uport->membase + SE_GENI_CLK_SEL);
	return 0;
}

static void qcom_geni_serial_set_termios(struct uart_port *uport,
					 struct ktermios *termios,
					 const struct ktermios *old)
{
	struct qcom_geni_serial_port *port = to_dev_port(uport);
	bool has_clock_ioctls = qcom_geni_serial_has_clock_ioctls(port);
	bool was_rx_active;
	unsigned int baud;
	unsigned long timeout;
	u32 bits_per_char;
	u32 tx_trans_cfg;
	u32 tx_parity_cfg;
	u32 rx_trans_cfg;
	u32 rx_parity_cfg;
	u32 stop_bit_len;
	int ret = 0;

	if (has_clock_ioctls) {
		ret = pm_runtime_resume_and_get(uport->dev);
		if (ret < 0)
			return;
	}

	/* baud rate */
	baud = uart_get_baud_rate(uport, termios, old, 300, 8000000);

	if (uart_console(uport)) {
		if (qcom_geni_serial_main_active(uport))
			qcom_geni_serial_poll_tx_done(uport);
	} else if (uport->state) {
		qcom_geni_serial_wait_tx_idle(uport);
	}

	uart_port_lock_irq(uport);
	port->termios_changing = true;
	was_rx_active = port->rx_running ||
			qcom_geni_serial_secondary_active(uport);
	if (!uart_console(uport))
		qcom_geni_serial_set_manual_rfr(uport, true);
	qcom_geni_serial_stop_rx(uport);
	if (port->tx_dma_addr || qcom_geni_serial_main_active(uport)) {
		qcom_geni_serial_stop_tx(uport);
		if (uart_console(uport))
			qcom_geni_serial_cancel_tx_cmd(uport);
	}
	uart_port_unlock_irq(uport);

	ret = port->dev_data->set_rate(&port->se, baud);
	uart_port_lock_irq(uport);
	if (ret)
		goto out_unlock;

	/* parity */
	tx_trans_cfg = readl(uport->membase + SE_UART_TX_TRANS_CFG);
	tx_parity_cfg = readl(uport->membase + SE_UART_TX_PARITY_CFG);
	rx_trans_cfg = readl(uport->membase + SE_UART_RX_TRANS_CFG);
	rx_parity_cfg = readl(uport->membase + SE_UART_RX_PARITY_CFG);
	if (termios->c_cflag & PARENB) {
		tx_trans_cfg |= UART_TX_PAR_EN;
		rx_trans_cfg |= UART_RX_PAR_EN;
		tx_parity_cfg |= PAR_CALC_EN;
		rx_parity_cfg |= PAR_CALC_EN;
		if (termios->c_cflag & PARODD) {
			tx_parity_cfg |= PAR_ODD;
			rx_parity_cfg |= PAR_ODD;
		} else if (termios->c_cflag & CMSPAR) {
			tx_parity_cfg |= PAR_SPACE;
			rx_parity_cfg |= PAR_SPACE;
		} else {
			tx_parity_cfg |= PAR_EVEN;
			rx_parity_cfg |= PAR_EVEN;
		}
	} else {
		tx_trans_cfg &= ~UART_TX_PAR_EN;
		rx_trans_cfg &= ~UART_RX_PAR_EN;
		tx_parity_cfg &= ~PAR_CALC_EN;
		rx_parity_cfg &= ~PAR_CALC_EN;
	}

	/* bits per char */
	bits_per_char = tty_get_char_size(termios->c_cflag);

	/* stop bits */
	if (termios->c_cflag & CSTOPB)
		stop_bit_len = TX_STOP_BIT_LEN_2;
	else
		stop_bit_len = TX_STOP_BIT_LEN_1;

	/* Configure flow control based on CRTSCTS flag.
	 * When CRTSCTS is set, use HW/auto flow control mode, where HW
	 * controls the RTS/CTS pin based FIFO state.
	 * When CRTSCTS is clear, the CTS pin value is ignored for TX
	 * path and RTS pin can be set/cleared using registers, for RX
	 * path.
	 */

	if (termios->c_cflag & CRTSCTS) {
		tx_trans_cfg &= ~UART_CTS_MASK;
		uport->status |= UPSTAT_AUTOCTS;
		/*
		 * The OnePlus 7 Bluetooth HAL drops RTS across a baud rate
		 * change. Hold off the controller's reply until RTS rises
		 * again, then let the hardware manage receive flow as usual.
		 */
		port->manual_flow = has_clock_ioctls;
	} else {
		tx_trans_cfg |= UART_CTS_MASK;
		uport->status &= ~UPSTAT_AUTOCTS;
		port->manual_flow = true;
	}

	if (baud) {
		uart_update_timeout(uport, termios->c_cflag, baud);

		/*
		 * Make sure that qcom_geni_serial_poll_bitfield() waits for
		 * the FIFO, two-word intermediate transfer register and shift
		 * register to clear.
		 *
		 * Note that uart_fifo_timeout() also adds a 20 ms margin.
		 */
		timeout = jiffies_to_usecs(uart_fifo_timeout(uport));
		timeout += 3 * timeout / port->tx_fifo_depth;
		WRITE_ONCE(port->poll_timeout_us, timeout);
	}

	if (!uart_console(uport))
		writel(port->loopback,
				uport->membase + SE_UART_LOOPBACK_CFG);
	writel(tx_trans_cfg, uport->membase + SE_UART_TX_TRANS_CFG);
	writel(tx_parity_cfg, uport->membase + SE_UART_TX_PARITY_CFG);
	writel(rx_trans_cfg, uport->membase + SE_UART_RX_TRANS_CFG);
	writel(rx_parity_cfg, uport->membase + SE_UART_RX_PARITY_CFG);
	writel(bits_per_char, uport->membase + SE_UART_TX_WORD_LEN);
	writel(bits_per_char, uport->membase + SE_UART_RX_WORD_LEN);
	writel(stop_bit_len, uport->membase + SE_UART_TX_STOP_BIT_LEN);

	trace_geni_serial_set_termios(uport->dev, baud, bits_per_char,
				      tx_trans_cfg, tx_parity_cfg, rx_trans_cfg,
				      rx_parity_cfg, stop_bit_len);
out_unlock:
	port->termios_changing = false;
	if (!uart_console(uport))
		qcom_geni_serial_restore_rfr(uport);
	if (was_rx_active && (!has_clock_ioctls || port->rx_running))
		qcom_geni_serial_start_rx(uport);
	if (uport->state && !uart_tx_stopped(uport) &&
	    !kfifo_is_empty(&uport->state->port.xmit_fifo))
		uport->ops->start_tx(uport);
	uart_port_unlock_irq(uport);

	if (has_clock_ioctls) {
		pm_runtime_mark_last_busy(uport->dev);
		pm_runtime_put_autosuspend(uport->dev);
	}
}

#ifdef CONFIG_SERIAL_QCOM_GENI_CONSOLE
static int qcom_geni_console_setup(struct console *co, char *options)
{
	struct uart_port *uport;
	struct qcom_geni_serial_port *port;
	int baud = 115200;
	int bits = 8;
	int parity = 'n';
	int flow = 'n';
	int ret;

	if (co->index >= GENI_UART_CONS_PORTS  || co->index < 0)
		return -ENXIO;

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port)) {
		pr_err("Invalid line %d\n", co->index);
		return PTR_ERR(port);
	}

	uport = &port->uport;

	if (unlikely(!uport->membase))
		return -ENXIO;

	ret = pm_runtime_resume_and_get(uport->dev);
	if (ret < 0)
		return ret;

	if (!port->setup) {
		ret = qcom_geni_serial_port_setup(uport);
		if (ret) {
			pm_runtime_put_sync(uport->dev);
			return ret;
		}
	}

	if (options)
		uart_parse_options(options, &baud, &parity, &bits, &flow);

	ret = uart_set_options(uport, co, baud, parity, bits, flow);
	if (ret)
		pm_runtime_put_sync(uport->dev);

	return ret;
}

static int qcom_geni_console_exit(struct console *co)
{
	struct qcom_geni_serial_port *port;

	port = get_port_from_line(co->index, true, NULL);
	if (IS_ERR(port))
		return PTR_ERR(port);

	return pm_runtime_put_sync(port->uport.dev);
}

static void qcom_geni_serial_earlycon_write(struct console *con,
					const char *s, unsigned int n)
{
	struct earlycon_device *dev = con->data;

	__qcom_geni_serial_console_write(&dev->port, s, n, false);
}

#ifdef CONFIG_CONSOLE_POLL
static int qcom_geni_serial_earlycon_read(struct console *con,
					  char *s, unsigned int n)
{
	struct earlycon_device *dev = con->data;
	struct uart_port *uport = &dev->port;
	int num_read = 0;
	int ch;

	while (num_read < n) {
		ch = qcom_geni_serial_get_char(uport);
		if (ch == NO_POLL_CHAR)
			break;
		s[num_read++] = ch;
	}

	return num_read;
}

static void __init qcom_geni_serial_enable_early_read(struct geni_se *se,
						      struct console *con)
{
	geni_se_setup_s_cmd(se, UART_START_READ, 0);
	con->read = qcom_geni_serial_earlycon_read;
}
#else
static inline void qcom_geni_serial_enable_early_read(struct geni_se *se,
						      struct console *con) { }
#endif

static struct qcom_geni_private_data earlycon_private_data;

static int __init qcom_geni_serial_earlycon_setup(struct earlycon_device *dev,
								const char *opt)
{
	struct uart_port *uport = &dev->port;
	u32 tx_trans_cfg;
	u32 tx_parity_cfg = 0;	/* Disable Tx Parity */
	u32 rx_trans_cfg = 0;
	u32 rx_parity_cfg = 0;	/* Disable Rx Parity */
	u32 stop_bit_len = 0;	/* Default stop bit length - 1 bit */
	u32 bits_per_char;
	struct geni_se se;

	if (!uport->membase)
		return -EINVAL;

	uport->private_data = &earlycon_private_data;

	memset(&se, 0, sizeof(se));
	se.base = uport->membase;
	if (geni_se_read_proto(&se) != GENI_SE_UART)
		return -ENXIO;
	/*
	 * Ignore Flow control.
	 * n = 8.
	 */
	tx_trans_cfg = UART_CTS_MASK;
	bits_per_char = BITS_PER_BYTE;

	/*
	 * Make an unconditional cancel on the main sequencer to reset
	 * it else we could end up in data loss scenarios.
	 */
	qcom_geni_serial_poll_tx_done(uport);
	qcom_geni_serial_abort_rx(uport);
	geni_se_config_packing(&se, BITS_PER_BYTE, BYTES_PER_FIFO_WORD,
			       false, true, true);
	geni_se_init(&se, DEF_FIFO_DEPTH_WORDS / 2, DEF_FIFO_DEPTH_WORDS - 2);
	geni_se_select_mode(&se, GENI_SE_FIFO);

	writel(tx_trans_cfg, uport->membase + SE_UART_TX_TRANS_CFG);
	writel(tx_parity_cfg, uport->membase + SE_UART_TX_PARITY_CFG);
	writel(rx_trans_cfg, uport->membase + SE_UART_RX_TRANS_CFG);
	writel(rx_parity_cfg, uport->membase + SE_UART_RX_PARITY_CFG);
	writel(bits_per_char, uport->membase + SE_UART_TX_WORD_LEN);
	writel(bits_per_char, uport->membase + SE_UART_RX_WORD_LEN);
	writel(stop_bit_len, uport->membase + SE_UART_TX_STOP_BIT_LEN);

	dev->con->write = qcom_geni_serial_earlycon_write;
	dev->con->setup = NULL;
	qcom_geni_serial_enable_early_read(&se, dev->con);

	return 0;
}
OF_EARLYCON_DECLARE(qcom_geni, "qcom,geni-debug-uart",
				qcom_geni_serial_earlycon_setup);

#if defined(CONFIG_OF_EARLY_FLATTREE) && !defined(MODULE)
static int __init qcom_geni_oneplus_sm8150_earlycon_setup(struct earlycon_device *dev,
						     const char *opt)
{
	if (dev->port.mapbase != SM8150_DEBUG_UART_BASE ||
	    !initial_boot_params ||
	    !of_flat_dt_is_compatible(of_get_flat_dt_root(), "oneplus,sm8150"))
		return -ENODEV;

	return qcom_geni_serial_earlycon_setup(dev, opt);
}

EARLYCON_DECLARE(msm_geni_serial, qcom_geni_oneplus_sm8150_earlycon_setup);
#endif

static int __init console_register(struct uart_driver *drv)
{
	return uart_register_driver(drv);
}

static void console_unregister(struct uart_driver *drv)
{
	uart_unregister_driver(drv);
}

static struct console cons_ops = {
	.name = "ttyMSM",
	.write_atomic = qcom_geni_serial_console_write_atomic,
	.write_thread = qcom_geni_serial_console_write_thread,
	.device_lock = qcom_geni_serial_console_device_lock,
	.device_unlock = qcom_geni_serial_console_device_unlock,
	.device = uart_console_device,
	.setup = qcom_geni_console_setup,
	.exit = qcom_geni_console_exit,
	.flags = CON_PRINTBUFFER | CON_NBCON,
	.index = -1,
	.data = &qcom_geni_console_driver,
};

static struct uart_driver qcom_geni_console_driver = {
	.owner = THIS_MODULE,
	.driver_name = "qcom_geni_console",
	.dev_name = "ttyMSM",
	.nr =  GENI_UART_CONS_PORTS,
	.cons = &cons_ops,
};
#else
static int console_register(struct uart_driver *drv)
{
	return 0;
}

static void console_unregister(struct uart_driver *drv)
{
}
#endif /* CONFIG_SERIAL_QCOM_GENI_CONSOLE */

static struct uart_driver qcom_geni_uart_driver = {
	.owner = THIS_MODULE,
	.driver_name = "qcom_geni_uart",
	.dev_name = "ttyHS",
	.nr = CONFIG_SERIAL_QCOM_GENI_UART_PORTS,
};

/**
 * qcom_geni_rs485_config - Configure RS485 settings for the UART port
 * @uport: Pointer to the UART port structure
 * @termios: Pointer to the termios structure
 * @rs485: Pointer to the RS485 configuration structure
 * This function configures the RTS (Request to Send) pin behavior for RS485 mode.
 * When RS485 mode is enabled, the RTS pin is kept in default ACTIVE HIGH state.
 * Return: Always returns 0.
 */

static int qcom_geni_rs485_config(struct uart_port *uport,
				  struct ktermios *termios, struct serial_rs485 *rs485)
{
	qcom_geni_set_rs485_mode(uport, SER_RS485_ENABLED);

	return 0;
}

static const struct uart_ops qcom_geni_console_pops = {
	.tx_empty = qcom_geni_serial_tx_empty,
	.stop_tx = qcom_geni_serial_stop_tx_fifo,
	.start_tx = qcom_geni_serial_start_tx_fifo,
	.stop_rx = qcom_geni_serial_stop_rx_fifo,
	.start_rx = qcom_geni_serial_start_rx_fifo,
	.set_termios = qcom_geni_serial_set_termios,
	.startup = qcom_geni_serial_startup,
	.request_port = qcom_geni_serial_request_port,
	.config_port = qcom_geni_serial_config_port,
	.shutdown = qcom_geni_serial_shutdown,
	.flush_buffer = qcom_geni_serial_flush_buffer_fifo,
	.type = qcom_geni_serial_get_type,
	.set_mctrl = qcom_geni_serial_set_mctrl,
	.get_mctrl = qcom_geni_serial_get_mctrl,
#ifdef CONFIG_CONSOLE_POLL
	.poll_get_char	= qcom_geni_serial_get_char,
	.poll_put_char	= qcom_geni_serial_poll_put_char,
	.poll_init = qcom_geni_serial_poll_init,
#endif
};

static const struct uart_ops qcom_geni_uart_pops = {
	.tx_empty = qcom_geni_serial_tx_empty,
	.stop_tx = qcom_geni_serial_stop_tx_dma,
	.start_tx = qcom_geni_serial_start_tx_dma,
	.start_rx = qcom_geni_serial_start_rx_dma,
	.stop_rx = qcom_geni_serial_stop_rx_dma,
	.set_termios = qcom_geni_serial_set_termios,
	.startup = qcom_geni_serial_startup,
	.request_port = qcom_geni_serial_request_port,
	.config_port = qcom_geni_serial_config_port,
	.shutdown = qcom_geni_serial_shutdown,
	.flush_buffer = qcom_geni_serial_flush_buffer_dma,
	.type = qcom_geni_serial_get_type,
	.set_mctrl = qcom_geni_serial_set_mctrl,
	.get_mctrl = qcom_geni_serial_get_mctrl,
	.ioctl = qcom_geni_serial_ioctl,
};

static int qcom_geni_serial_panic_notifier(struct notifier_block *nb,
					   unsigned long action, void *data)
{
	struct qcom_geni_serial_port *port =
		container_of(nb, struct qcom_geni_serial_port, panic_nb);
	struct uart_port *uport = &port->uport;

	if (pm_runtime_status_suspended(uport->dev) || READ_ONCE(port->rpm_suspended))
		return NOTIFY_OK;

	qcom_geni_serial_stop_tx(uport);
	qcom_geni_serial_stop_rx(uport);

	return NOTIFY_OK;
}

static irqreturn_t qcom_geni_serial_rx_wake_irq(int irq, void *data)
{
	struct device *dev = data;
	struct qcom_geni_serial_port *port = dev_get_drvdata(dev);
	struct uart_port *uport = &port->uport;
	unsigned long flags;

	uart_port_lock_irqsave(uport, &flags);
	if (port->rx_running && port->rpm_suspended && uport->state) {
		if (port->rx_wake_edges == 0) {
			struct tty_port *tport = &uport->state->port;

			tty_insert_flip_char(tport, SM8150_BT_IBS_WAKE_BYTE,
					     TTY_NORMAL);
			tty_flip_buffer_push(tport);
			pm_wakeup_event(uport->dev, SM8150_BT_WAKE_EVENT_MS);
		}
		if (port->rx_wake_edges < U8_MAX)
			port->rx_wake_edges++;
	} else {
		pm_wakeup_event(dev, 0);
	}
	uart_port_unlock_irqrestore(uport, flags);

	return IRQ_HANDLED;
}

static int qcom_geni_serial_probe(struct platform_device *pdev)
{
	int ret = 0;
	int wakeup_irq = -ENXIO;
	int line;
	struct qcom_geni_serial_port *port;
	struct uart_port *uport;
	struct resource *res;
	int irq;
	struct uart_driver *drv;
	const struct qcom_geni_device_data *data;

	data = of_device_get_match_data(&pdev->dev);
	if (!data)
		return -EINVAL;

	if (data->console) {
		drv = &qcom_geni_console_driver;
		line = of_alias_get_id(pdev->dev.of_node, "serial");
	} else {
		wakeup_irq = platform_get_irq_optional(pdev, 1);
		if (wakeup_irq < 0 && wakeup_irq != -ENXIO)
			return dev_err_probe(&pdev->dev, wakeup_irq,
					     "failed to get wakeup IRQ\n");

		drv = &qcom_geni_uart_driver;
		line = of_alias_get_id(pdev->dev.of_node, "serial");
		if (line == -ENODEV) /* compat with non-standard aliases */
			line = of_alias_get_id(pdev->dev.of_node, "hsuart");
	}

	port = get_port_from_line(line, data->console, &pdev->dev);
	if (IS_ERR(port)) {
		dev_err(&pdev->dev, "Invalid line %d\n", line);
		return PTR_ERR(port);
	}

	uport = &port->uport;
	/* Don't allow 2 drivers to access the same port */
	if (uport->private_data)
		return -ENODEV;

	uport->dev = &pdev->dev;
	port->dev_data = data;
	port->se.dev = &pdev->dev;
	port->se.wrapper = dev_get_drvdata(pdev->dev.parent);

	ret = port->dev_data->resources_init(&port->se);
	if (ret)
		goto error_line;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		ret = -EINVAL;
		goto error;
	}

	uport->mapbase = res->start;

	uport->rs485_config = qcom_geni_rs485_config;
	uport->rs485_supported = qcom_geni_rs485_supported;
	port->tx_fifo_depth = DEF_FIFO_DEPTH_WORDS;
	port->rx_fifo_depth = DEF_FIFO_DEPTH_WORDS;
	port->tx_fifo_width = DEF_FIFO_WIDTH_BITS;

	if (!data->console) {
		port->rx_buf = devm_kzalloc(uport->dev,
					    DMA_RX_BUF_SIZE, GFP_KERNEL);
		if (!port->rx_buf) {
			ret = -ENOMEM;
			goto error;
		}

		port->rx_dma_addr = dma_map_single(pdev->dev.parent, port->rx_buf,
						   DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
		if (dma_mapping_error(pdev->dev.parent, port->rx_dma_addr)) {
			ret = -EIO;
			port->rx_dma_addr = 0;
			dev_err(&pdev->dev, "Failed to map RX DMA buffer: %d\n", ret);
			goto error;
		}
	}

	port->name = devm_kasprintf(uport->dev, GFP_KERNEL,
			"qcom_geni_serial_%s%d",
			uart_console(uport) ? "console" : "uart", uport->line);
	if (!port->name) {
		ret = -ENOMEM;
		goto error;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto error;
	}

	uport->irq = irq;
	uport->has_sysrq = IS_ENABLED(CONFIG_SERIAL_QCOM_GENI_CONSOLE);

	if (of_property_read_bool(pdev->dev.of_node, "rx-tx-swap"))
		port->rx_tx_swap = true;

	if (of_property_read_bool(pdev->dev.of_node, "cts-rts-swap"))
		port->cts_rts_swap = true;

	port->private_data.drv = drv;
	uport->private_data = &port->private_data;
	init_irq_work(&port->tx_kick, qcom_geni_serial_restart_tx);
	platform_set_drvdata(pdev, port);

	irq_set_status_flags(uport->irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(uport->dev, uport->irq, qcom_geni_serial_isr,
			IRQF_TRIGGER_HIGH, port->name, uport);
	if (ret) {
		dev_err(uport->dev, "Failed to get IRQ ret %d\n", ret);
		goto error;
	}

	ret = uart_get_rs485_mode(uport);
	if (ret)
		goto error;

	if (wakeup_irq > 0) {
		ret = device_init_wakeup(&pdev->dev, true);
		if (ret)
			goto error_wakeup;

		if (qcom_geni_serial_has_clock_ioctls(port) &&
		    !of_get_available_child_count(pdev->dev.of_node)) {
			ret = devm_request_irq(&pdev->dev, wakeup_irq,
					       qcom_geni_serial_rx_wake_irq,
					       IRQF_NO_AUTOEN, port->name, &pdev->dev);
			if (!ret)
				port->rx_wake_irq = wakeup_irq;
		} else {
			ret = dev_pm_set_dedicated_wake_irq(&pdev->dev, wakeup_irq);
		}
		if (ret)
			goto error_wakeup;
	}

	devm_pm_runtime_enable(port->se.dev);
	if (qcom_geni_serial_has_clock_ioctls(port)) {
		pm_suspend_ignore_children(uport->dev, true);
		pm_runtime_set_autosuspend_delay(uport->dev, SM8150_BT_AUTOSUSPEND_MS);
		pm_runtime_use_autosuspend(uport->dev);
	}

	ret = pm_runtime_resume_and_get(uport->dev);
	if (ret < 0) {
		dev_err(uport->dev, "Failed to resume and get %d\n", ret);
		goto error_wake_irq;
	}

	ret = uart_add_one_port(drv, uport);
	if (qcom_geni_serial_has_clock_ioctls(port))
		pm_runtime_put_sync_suspend(uport->dev);
	else
		pm_runtime_put(uport->dev);
	if (ret)
		goto error_wake_irq;

	port->panic_nb.notifier_call = qcom_geni_serial_panic_notifier;
	atomic_notifier_chain_register(&panic_notifier_list, &port->panic_nb);

	return 0;

error_wake_irq:
	if (qcom_geni_serial_has_clock_ioctls(port))
		pm_runtime_dont_use_autosuspend(uport->dev);
	if (wakeup_irq > 0)
		dev_pm_clear_wake_irq(&pdev->dev);
error_wakeup:
	if (wakeup_irq > 0)
		device_init_wakeup(&pdev->dev, false);
error:
	if (port->rx_dma_addr) {
		dma_unmap_single(pdev->dev.parent, port->rx_dma_addr,
				 DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
		port->rx_dma_addr = 0;
	}
	uport->private_data = NULL;
error_line:
	if (!data->console)
		ida_free(&port_ida, uport->line);
	return ret;
}

static void qcom_geni_serial_remove(struct platform_device *pdev)
{
	struct qcom_geni_serial_port *port = platform_get_drvdata(pdev);
	struct uart_port *uport = &port->uport;
	struct uart_driver *drv = port->private_data.drv;

	atomic_notifier_chain_unregister(&panic_notifier_list, &port->panic_nb);

	WRITE_ONCE(port->tx_kick_enabled, false);
	irq_work_sync(&port->tx_kick);
	qcom_geni_serial_disarm_rx_wake(port);
	if (qcom_geni_serial_has_clock_ioctls(port))
		pm_runtime_dont_use_autosuspend(uport->dev);
	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
	uart_remove_one_port(drv, &port->uport);
	if (!port->dev_data->console)
		ida_free(&port_ida, uport->line);
	uport->private_data = NULL;

	if (port->rx_dma_addr) {
		dma_unmap_single(pdev->dev.parent, port->rx_dma_addr,
				 DMA_RX_BUF_SIZE, DMA_FROM_DEVICE);
		port->rx_dma_addr = 0;
	}
}

static int __maybe_unused qcom_geni_serial_runtime_suspend(struct device *dev)
{
	struct qcom_geni_serial_port *port = dev_get_drvdata(dev);
	struct uart_port *uport = &port->uport;
	int ret;

	if (qcom_geni_serial_has_clock_ioctls(port) && port->rx_running) {
		struct tty_port *tport = &uport->state->port;

		disable_irq(uport->irq);

		uart_port_lock_irq(uport);
		if (!kfifo_is_empty(&tport->xmit_fifo) ||
		    port->tx_dma_addr ||
		    qcom_geni_serial_main_active(uport)) {
			uart_port_unlock_irq(uport);
			enable_irq(uport->irq);
			return -EBUSY;
		}

		qcom_geni_serial_set_manual_rfr(uport, true);
		qcom_geni_serial_stop_rx(uport);
		WRITE_ONCE(port->rpm_suspended, true);
		uart_port_unlock_irq(uport);

		ret = port->dev_data->power_off ?
		      port->dev_data->power_off(&port->se) : 0;
		if (ret) {
			uart_port_lock_irq(uport);
			WRITE_ONCE(port->rpm_suspended, false);
			qcom_geni_serial_restore_rfr(uport);
			qcom_geni_serial_start_rx(uport);
			uart_port_unlock_irq(uport);
			enable_irq(uport->irq);
			return ret;
		}

		qcom_geni_serial_arm_rx_wake(port, false);
		return 0;
	}

	WRITE_ONCE(port->rpm_suspended, true);
	ret = port->dev_data->power_off ?
	      port->dev_data->power_off(&port->se) : 0;
	if (ret)
		WRITE_ONCE(port->rpm_suspended, false);
	return ret;
}

static int __maybe_unused qcom_geni_serial_runtime_resume(struct device *dev)
{
	struct qcom_geni_serial_port *port = dev_get_drvdata(dev);
	struct uart_port *uport = &port->uport;
	bool rx_running = qcom_geni_serial_has_clock_ioctls(port) &&
			  port->rx_running;
	int ret;

	qcom_geni_serial_disarm_rx_wake(port);

	if (port->dev_data->power_on) {
		ret = port->dev_data->power_on(&port->se);
		if (ret)
			goto err_power_on;
	}

	if (port->se.has_opp && port->clk_rate) {
		ret = dev_pm_opp_set_rate(uport->dev, port->clk_rate);
		if (ret)
			goto err_opp;
	}

	if (rx_running) {
		uart_port_lock_irq(uport);
		WRITE_ONCE(port->rpm_suspended, false);
		qcom_geni_serial_restore_rfr(uport);
		qcom_geni_serial_start_rx(uport);
		if (!uart_tx_stopped(uport) &&
		    !kfifo_is_empty(&uport->state->port.xmit_fifo))
			qcom_geni_serial_start_tx_dma(uport);
		uart_port_unlock_irq(uport);
		enable_irq(uport->irq);
	} else {
		WRITE_ONCE(port->rpm_suspended, false);
	}

	return 0;

err_opp:
	if (port->dev_data->power_off)
		port->dev_data->power_off(&port->se);
err_power_on:
	if (rx_running)
		qcom_geni_serial_arm_rx_wake(port, false);
	return ret;
}

static int qcom_geni_serial_resume_port(struct qcom_geni_serial_port *port)
{
	struct uart_port *uport = &port->uport;
	struct uart_driver *drv = port->private_data.drv;
	int ret;

	if (uart_console(uport) || !tty_port_suspended(&uport->state->port))
		return uart_resume_port(drv, uport);

	/* Serial core sets modem control before the port startup callback. */
	ret = pm_runtime_resume_and_get(uport->dev);
	if (ret < 0)
		return ret;

	ret = uart_resume_port(drv, uport);
	if (qcom_geni_serial_has_clock_ioctls(port)) {
		pm_runtime_mark_last_busy(uport->dev);
		pm_runtime_put_autosuspend(uport->dev);
	} else {
		pm_runtime_put(uport->dev);
	}
	return ret;
}

static int qcom_geni_serial_suspend(struct device *dev)
{
	struct qcom_geni_serial_port *port = dev_get_drvdata(dev);
	struct uart_port *uport = &port->uport;
	struct qcom_geni_private_data *private_data = uport->private_data;
	int ret;

	if (qcom_geni_serial_has_clock_ioctls(port)) {
		guard(mutex)(&uport->state->port.mutex);
		if (port->clock_votes)
			return -EBUSY;

		if (pm_runtime_status_suspended(dev)) {
			if (port->rx_running && device_may_wakeup(dev)) {
				ret = qcom_geni_serial_arm_rx_wake(port, true);
				if (ret)
					return ret;
			}
			port->ibs_suspend_skipped = true;
			return 0;
		}
	}

	/*
	 * This is done so we can hit the lowest possible state in suspend
	 * even with no_console_suspend
	 */
	if (uart_console(uport)) {
		geni_icc_set_tag(&port->se, QCOM_ICC_TAG_ACTIVE_ONLY);
		geni_icc_set_bw(&port->se);
	}

	ret = uart_suspend_port(private_data->drv, uport);
	if (ret)
		return ret;

	/*
	 * When no_console_suspend is set the console must remain active
	 * across system sleep, so skip the force suspend path.
	 */
	if (!console_suspend_enabled && uart_console(uport))
		return 0;

	ret = pm_runtime_force_suspend(dev);
	if (ret) {
		qcom_geni_serial_resume_port(port);
		return ret;
	}

	if (device_may_wakeup(dev) && tty_port_suspended(&uport->state->port)) {
		ret = qcom_geni_serial_arm_rx_wake(port, true);
		if (ret) {
			int resume_ret = pm_runtime_force_resume(dev);

			if (!resume_ret)
				resume_ret = qcom_geni_serial_resume_port(port);
			if (resume_ret)
				dev_err(dev, "failed to restore UART after wake IRQ error: %pe\n",
					ERR_PTR(resume_ret));
		}
	}

	return ret;
}

static int qcom_geni_serial_resume(struct device *dev)
{
	int ret;
	struct qcom_geni_serial_port *port = dev_get_drvdata(dev);
	struct uart_port *uport = &port->uport;

	if (port->ibs_suspend_skipped) {
		port->ibs_suspend_skipped = false;
		if (port->rx_wake_irq_wake) {
			disable_irq_wake(port->rx_wake_irq);
			port->rx_wake_irq_wake = false;
		}
		return 0;
	}

	qcom_geni_serial_disarm_rx_wake(port);

	if (console_suspend_enabled || !uart_console(uport)) {
		ret = pm_runtime_force_resume(dev);
		if (ret)
			return ret;
	}

	if (console_suspend_enabled && uart_console(uport)) {
		ret = pm_runtime_resume(dev);
		if (ret < 0)
			return ret;
	}

	ret = qcom_geni_serial_resume_port(port);
	if (uart_console(uport)) {
		geni_icc_set_tag(&port->se, QCOM_ICC_TAG_ALWAYS);
		geni_icc_set_bw(&port->se);
	}
	return ret;
}

#if IS_ENABLED(CONFIG_SERIAL_QCOM_GENI_CONSOLE)
static const struct qcom_geni_device_data qcom_geni_console_data = {
	.console = true,
	.mode = GENI_SE_FIFO,
	.resources_init = geni_se_resources_init,
	.set_rate = geni_serial_set_rate,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct qcom_geni_device_data sa8255p_qcom_geni_console_data = {
	.console = true,
	.mode = GENI_SE_FIFO,
	.resources_init = geni_se_domain_attach,
	.set_rate = geni_se_set_perf_level,
};
#endif

static const struct qcom_geni_device_data qcom_geni_uart_data = {
	.console = false,
	.mode = GENI_SE_DMA,
	.resources_init = geni_se_resources_init,
	.set_rate = geni_serial_set_rate,
	.power_on = geni_se_resources_activate,
	.power_off = geni_se_resources_deactivate,
};

static const struct qcom_geni_device_data sa8255p_qcom_geni_uart_data = {
	.console = false,
	.mode = GENI_SE_DMA,
	.resources_init = geni_se_domain_attach,
	.set_rate = geni_se_set_perf_level,
};

static const struct dev_pm_ops qcom_geni_serial_pm_ops = {
	SET_RUNTIME_PM_OPS(qcom_geni_serial_runtime_suspend,
			   qcom_geni_serial_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(qcom_geni_serial_suspend, qcom_geni_serial_resume)
};

static void qcom_geni_serial_sys_shutdown(struct platform_device *pdev)
{
	struct qcom_geni_serial_port *port = platform_get_drvdata(pdev);
	struct uart_port *uport = &port->uport;

	if (pm_runtime_status_suspended(uport->dev) || READ_ONCE(port->rpm_suspended))
		return;

	qcom_geni_serial_stop_tx(uport);
	qcom_geni_serial_stop_rx(uport);
}

static const struct of_device_id qcom_geni_serial_match_table[] = {
#if IS_ENABLED(CONFIG_SERIAL_QCOM_GENI_CONSOLE)
	{
		.compatible = "qcom,geni-debug-uart",
		.data = &qcom_geni_console_data,
	},
	{
		.compatible = "qcom,sa8255p-geni-debug-uart",
		.data = &sa8255p_qcom_geni_console_data,
	},
#endif
	{
		.compatible = "qcom,geni-uart",
		.data = &qcom_geni_uart_data,
	},
	{
		.compatible = "qcom,sa8255p-geni-uart",
		.data = &sa8255p_qcom_geni_uart_data,
	},
	{}
};
MODULE_DEVICE_TABLE(of, qcom_geni_serial_match_table);

static struct platform_driver qcom_geni_serial_platform_driver = {
	.remove = qcom_geni_serial_remove,
	.probe = qcom_geni_serial_probe,
	.shutdown = qcom_geni_serial_sys_shutdown,
	.driver = {
		.name = "qcom_geni_serial",
		.of_match_table = qcom_geni_serial_match_table,
		.pm = &qcom_geni_serial_pm_ops,
	},
};

static int __init qcom_geni_serial_init(void)
{
	int ret;

	ret = console_register(&qcom_geni_console_driver);
	if (ret)
		return ret;

	ret = uart_register_driver(&qcom_geni_uart_driver);
	if (ret) {
		console_unregister(&qcom_geni_console_driver);
		return ret;
	}

	ret = platform_driver_register(&qcom_geni_serial_platform_driver);
	if (ret) {
		console_unregister(&qcom_geni_console_driver);
		uart_unregister_driver(&qcom_geni_uart_driver);
	}
	return ret;
}
module_init(qcom_geni_serial_init);

static void __exit qcom_geni_serial_exit(void)
{
	platform_driver_unregister(&qcom_geni_serial_platform_driver);
	console_unregister(&qcom_geni_console_driver);
	uart_unregister_driver(&qcom_geni_uart_driver);
}
module_exit(qcom_geni_serial_exit);

MODULE_DESCRIPTION("Serial driver for GENI based QUP cores");
MODULE_LICENSE("GPL v2");
