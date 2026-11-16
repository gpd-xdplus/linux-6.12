// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 * Author: Jie Qiu <jie.qiu@mediatek.com>
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <media/cec.h>
#include <media/cec-notifier.h>

#include "mtk_cec.h"
#include "mtk_hdmi.h"
#include "mtk_drm_drv.h"

#define TR_CONFIG		0x00
#define TR_DEVICE_ADDR3			GENMASK(27, 24)
#define TR_DEVICE_ADDR2			GENMASK(23, 20)
#define TR_DEVICE_ADDR			GENMASK(19, 16)
#define CLEAR_CEC_IRQ			BIT(15)
#define TX_EN				BIT(12)
#define RX_EN				BIT(8)
#define CEC_EN				BIT(0)

#define CEC_CKGEN		0x04
#define CEC_32K_PDN			BIT(19)
#define CLK_SEL_DIV			BIT(17)
#define PDN				BIT(16)
#define DIV_SEL				GENMASK(15, 0)

/* Bus timings in 10 us ticks: the 26 MHz clock divided down to 100 kHz. */
#define RX_T_START_R		0x08
#define RX_T_START_F		0x0c
#define RX_T_DATA		0x10
#define RX_T_ACK		0x14
#define RX_T_ERROR		0x18
#define TX_T_START		0x1c
#define TX_T_DATA_R		0x20
#define TX_T_DATA_F		0x24
#define TX_ARB			0x28

#define RX_HEADER		0x40
#define RXED_DATA_MASK			GENMASK(27, 24)
#define RXED_SRC			GENMASK(23, 20)
#define RXED_DST			GENMASK(19, 16)
#define RXED_D_EOM			BIT(13)
#define RX_DATA			0x44
#define RX_HD_NEXT		0x48
#define RXING_H_ACK			BIT(14)
#define RXING_D_ACK			BIT(12)

#define RX_EVENT		0x54
#define HDMI_PORD			BIT(25)
#define HDMI_HTPLG			BIT(24)
#define HEADER_RDY			BIT(22)
#define RX_OV				BIT(20)
#define BR_RDY				BIT(16)
#define HDMI_PORD_INT_EN		BIT(9)
#define HDMI_HTPLG_INT_EN		BIT(8)
#define I_EN_HEADER			BIT(6)
#define I_EN_OV				BIT(4)
#define I_EN_BR				BIT(0)
#define RX_I_EN_ALL			GENMASK(7, 0)

#define RX_GEN_WD		0x58
#define HDMI_PORD_INT_32K_STATUS	BIT(26)
#define RX_RISC_INT_32K_STATUS		BIT(25)
#define HDMI_HTPLG_INT_32K_STATUS	BIT(24)
#define HDMI_PORD_INT_32K_CLR		BIT(18)
#define RX_INT_32K_CLR			BIT(17)
#define HDMI_HTPLG_INT_32K_CLR		BIT(16)
#define HDMI_PORD_INT_32K_STA_MASK	BIT(10)
#define RX_RISC_INT_32K_STA_MASK	BIT(9)
#define HDMI_HTPLG_INT_32K_STA_MASK	BIT(8)
#define HDMI_PORD_INT_32K_EN		BIT(2)
#define RX_INT_32K_EN			BIT(1)
#define HDMI_HTPLG_INT_32K_EN		BIT(0)

#define NORMAL_INT_CTRL		0x5C
#define HDMI_HTPLG_INT_STA		BIT(0)
#define HDMI_PORD_INT_STA		BIT(1)
#define HDMI_HTPLG_INT_CLR		BIT(16)
#define HDMI_PORD_INT_CLR		BIT(17)
#define HDMI_FULL_INT_CLR		BIT(20)

#define RX_GEN_INTR		0x64

#define TX_HD_NEXT		0x80
#define WTX_DATA_MASK			GENMASK(27, 24)
#define WTX_SRC				GENMASK(23, 20)
#define WTX_DST				GENMASK(19, 16)
#define WTX_H_EOM			BIT(15)
#define WTX_D_EOM			BIT(13)
#define WTX_M3_ID			GENMASK(10, 8)
#define WTX_M1				GENMASK(7, 4)
#define WTX_MODE			GENMASK(1, 0)
#define TX_DATA_NEXT		0x84
#define RX_CAP_90		0x90
#define TX_EVENT		0x94
#define TX_UN				BIT(20)
#define TX_FAIL_EV			BIT(19)
#define TX_LOWB				BIT(18)
#define TX_BS				BIT(17)
#define TX_RB_RDY			BIT(16)
#define I_EN_UN				BIT(4)
#define I_EN_FAIL			BIT(3)
#define I_EN_LOW			BIT(2)
#define I_EN_BS				BIT(1)
#define I_EN_RB				BIT(0)
#define TX_I_EN_ALL			GENMASK(7, 0)
#define TX_GEN_MASK		0x9c
#define TX_GEN_INTR		0xa4
#define TX_FAIL			0xa8
#define TX_FAIL_SOURCE			BIT(12)
#define TX_STATUS		0xac
#define TX_FSM				GENMASK(14, 0)
#define TX_FSM_IDLE			0x01
#define TX_FSM_FAIL			0x10
#define TR_TEST			0xbc

/* A 16-byte frame takes about 450 ms; past this the attempt has died. */
#define MTK_CEC_TX_TIMEOUT_MS		1000
#define MTK_CEC_TX_POLL_MS		5

struct mtk_cec {
	void __iomem *regs;
	struct clk *clk;
	int irq;
	bool hpd;
	void (*hpd_event)(bool hpd, struct device *dev);
	struct device *hdmi_dev;
	spinlock_t lock;

	struct cec_adapter *adap;
	struct cec_notifier *notifier;
	bool cec_on;
	u8 la;
	/* transmit: msg[0] is the header, tx_idx the next byte to load */
	struct cec_msg tx_msg;
	unsigned int tx_idx;
	bool tx_active;
	unsigned long tx_deadline;
	struct delayed_work tx_work;
	/* receive: the frame being assembled */
	struct cec_msg rx_msg;
	bool rx_open;
	bool rx_for_us;
};

static void mtk_cec_clear_bits(struct mtk_cec *cec, unsigned int offset,
			       unsigned int bits)
{
	void __iomem *reg = cec->regs + offset;
	u32 tmp;

	tmp = readl(reg);
	tmp &= ~bits;
	writel(tmp, reg);
}

static void mtk_cec_set_bits(struct mtk_cec *cec, unsigned int offset,
			     unsigned int bits)
{
	void __iomem *reg = cec->regs + offset;
	u32 tmp;

	tmp = readl(reg);
	tmp |= bits;
	writel(tmp, reg);
}

static void mtk_cec_mask(struct mtk_cec *cec, unsigned int offset,
			 unsigned int val, unsigned int mask)
{
	u32 tmp = readl(cec->regs + offset) & ~mask;

	tmp |= val & mask;
	writel(tmp, cec->regs + offset);
}

/*
 * CEC transport, after the vendor's register sequences: the block moves a
 * frame as a header (initiator, destination) plus data blocks of up to four
 * bytes, refilled one block at a time; each block names its byte count as a
 * mask and whether it ends the message.
 */
static void mtk_cec_hw_init(struct mtk_cec *cec)
{
	writel(0x000a0082, cec->regs + CEC_CKGEN);
	writel(0x40004019, cec->regs + TR_TEST);
	writel(CEC_EN, cec->regs + TR_CONFIG);

	writel(0x01980154, cec->regs + RX_T_START_R);
	writel(0x01e801a9, cec->regs + RX_T_START_F);
	writel(0x006e00c7, cec->regs + RX_T_DATA);
	writel(0x00000096, cec->regs + RX_T_ACK);
	writel(0x01680212, cec->regs + RX_T_ERROR);
	writel(0x01c20172, cec->regs + TX_T_START);
	writel(0x003c0096, cec->regs + TX_T_DATA_R);
	writel(0x00f000f0, cec->regs + TX_T_DATA_F);
	writel(0x00000596, cec->regs + TX_ARB);

	/* general-mode buffers unused */
	writel(0, cec->regs + TX_GEN_INTR);
	writel(0, cec->regs + RX_CAP_90);
	writel(0, cec->regs + TX_GEN_MASK);
	writel(0, cec->regs + RX_GEN_WD);
	writel(0, cec->regs + NORMAL_INT_CTRL);
	writel(0, cec->regs + RX_GEN_INTR);

	/* acknowledge frames addressed to us */
	mtk_cec_clear_bits(cec, RX_HD_NEXT, RXING_H_ACK | RXING_D_ACK);
	mtk_cec_mask(cec, TX_HD_NEXT, FIELD_PREP(WTX_MODE, 3),
		     WTX_M3_ID | WTX_M1 | WTX_MODE);

	writel(0x8fff1101, cec->regs + TR_CONFIG);
	mtk_cec_mask(cec, TX_EVENT, 0, TX_I_EN_ALL);
	mtk_cec_mask(cec, RX_EVENT, I_EN_OV | I_EN_BR | I_EN_HEADER, RX_I_EN_ALL);
}

static void mtk_cec_hw_off(struct mtk_cec *cec)
{
	mtk_cec_clear_bits(cec, RX_EVENT, RX_I_EN_ALL);
	mtk_cec_clear_bits(cec, TX_EVENT, TX_I_EN_ALL);
	mtk_cec_clear_bits(cec, TR_CONFIG, TX_EN | RX_EN);
	mtk_cec_mask(cec, TR_CONFIG, TR_DEVICE_ADDR3 | TR_DEVICE_ADDR2 |
		     TR_DEVICE_ADDR, TR_DEVICE_ADDR3 | TR_DEVICE_ADDR2 |
		     TR_DEVICE_ADDR);
}

static u32 mtk_cec_tx_fsm(struct mtk_cec *cec)
{
	return FIELD_GET(TX_FSM, readl(cec->regs + TX_STATUS));
}

static void mtk_cec_tx_reset(struct mtk_cec *cec)
{
	mtk_cec_clear_bits(cec, TR_CONFIG, TX_EN);
	mtk_cec_set_bits(cec, TR_CONFIG, TX_EN);
}

/* Load the next block of up to four data bytes and hand it to the block. */
static void mtk_cec_tx_load(struct mtk_cec *cec, bool first)
{
	struct cec_msg *msg = &cec->tx_msg;
	unsigned int left = msg->len - cec->tx_idx;
	unsigned int n = min(left, 4U);
	u32 hd = 0, data = 0;
	unsigned int i;

	if (first)
		hd |= FIELD_PREP(WTX_SRC, cec_msg_initiator(msg)) |
		      FIELD_PREP(WTX_DST, cec_msg_destination(msg));
	if (n == 0)
		hd |= WTX_H_EOM;	/* a poll: header only */
	else
		hd |= FIELD_PREP(WTX_DATA_MASK, (1 << n) - 1) |
		      (left <= 4 ? WTX_D_EOM : 0);
	mtk_cec_mask(cec, TX_HD_NEXT, hd, WTX_DATA_MASK | WTX_H_EOM | WTX_D_EOM |
		     (first ? WTX_SRC | WTX_DST : 0));

	for (i = 0; i < n; i++)
		data |= msg->msg[cec->tx_idx + i] << (8 * i);
	cec->tx_idx += n;

	if (cec->tx_idx == msg->len)
		mtk_cec_mask(cec, TX_EVENT, I_EN_FAIL | I_EN_BS, TX_I_EN_ALL);
	else
		mtk_cec_mask(cec, TX_EVENT, I_EN_FAIL | I_EN_RB | I_EN_LOW | I_EN_UN,
			     TX_I_EN_ALL);

	writel(data, cec->regs + TX_DATA_NEXT);
	mtk_cec_clear_bits(cec, TX_EVENT, TX_BS);
	mtk_cec_set_bits(cec, TX_EVENT, TX_RB_RDY);
}

/*
 * The transmit state, called with the lock held: refill, or say how the
 * attempt ended (CEC_TX_STATUS_*), 0 while it runs.
 */
static u8 mtk_cec_tx_step(struct mtk_cec *cec)
{
	u32 ev = readl(cec->regs + TX_EVENT);
	u32 fail = readl(cec->regs + TX_FAIL);

	if (ev & (TX_UN | TX_LOWB))
		mtk_cec_clear_bits(cec, TX_EVENT, ev & (TX_UN | TX_LOWB));

	if ((ev & I_EN_FAIL) && fail) {
		mtk_cec_clear_bits(cec, TX_EVENT, TX_I_EN_ALL);
		mtk_cec_tx_reset(cec);
		return fail & TX_FAIL_SOURCE ? CEC_TX_STATUS_ARB_LOST :
					       CEC_TX_STATUS_NACK;
	}
	if (cec->tx_idx < cec->tx_msg.len) {
		if ((ev & I_EN_RB) && !(ev & TX_RB_RDY))
			mtk_cec_tx_load(cec, false);
		return 0;
	}
	if ((ev & TX_BS) && mtk_cec_tx_fsm(cec) == TX_FSM_IDLE) {
		mtk_cec_clear_bits(cec, TX_EVENT, TX_I_EN_ALL);
		return CEC_TX_STATUS_OK;
	}
	if (time_after(jiffies, cec->tx_deadline)) {
		mtk_cec_clear_bits(cec, TX_EVENT, TX_I_EN_ALL);
		mtk_cec_tx_reset(cec);
		return CEC_TX_STATUS_ERROR;
	}
	return 0;
}

static void mtk_cec_tx_report(struct mtk_cec *cec, u8 status)
{
	switch (status) {
	case CEC_TX_STATUS_OK:
		cec_transmit_attempt_done(cec->adap, CEC_TX_STATUS_OK);
		break;
	case 0:
		break;
	default:
		cec_transmit_attempt_done(cec->adap, status);
	}
}

/* The block reports the end of a frame by status only: poll while one runs. */
static void mtk_cec_tx_work(struct work_struct *work)
{
	struct mtk_cec *cec = container_of(work, struct mtk_cec, tx_work.work);
	unsigned long flags;
	u8 status = 0;

	spin_lock_irqsave(&cec->lock, flags);
	if (cec->tx_active) {
		status = mtk_cec_tx_step(cec);
		if (status)
			cec->tx_active = false;
		else
			schedule_delayed_work(&cec->tx_work,
					      msecs_to_jiffies(MTK_CEC_TX_POLL_MS));
	}
	spin_unlock_irqrestore(&cec->lock, flags);
	mtk_cec_tx_report(cec, status);
}

/* Receive, called with the lock held; true when a whole frame is in rx_msg. */
static bool mtk_cec_rx_step(struct mtk_cec *cec)
{
	struct cec_msg *msg = &cec->rx_msg;
	u32 ev = readl(cec->regs + RX_EVENT);
	u32 hd, data;
	unsigned int n, i;

	if (ev & RX_OV)
		mtk_cec_clear_bits(cec, RX_EVENT, RX_OV);

	/* a new header ends whatever frame was open */
	if (ev & HEADER_RDY) {
		mtk_cec_clear_bits(cec, RX_EVENT, HEADER_RDY);
		cec->rx_open = false;
	}
	if (!(ev & BR_RDY))
		return false;

	hd = readl(cec->regs + RX_HEADER);
	data = readl(cec->regs + RX_DATA);
	mtk_cec_clear_bits(cec, RX_EVENT, BR_RDY);

	n = hweight32(FIELD_GET(RXED_DATA_MASK, hd));
	cec->rx_for_us = FIELD_GET(RXED_DST, hd) == cec->la ||
			 FIELD_GET(RXED_DST, hd) == CEC_LOG_ADDR_BROADCAST;
	if (n == 0 || !cec->rx_for_us)
		return false;	/* polls carry no data; others' frames */

	if (!cec->rx_open) {
		memset(msg, 0, sizeof(*msg));
		msg->msg[0] = FIELD_GET(RXED_SRC, hd) << 4 | FIELD_GET(RXED_DST, hd);
		msg->len = 1;
		cec->rx_open = true;
	}
	for (i = 0; i < n && msg->len < CEC_MAX_MSG_SIZE; i++, data >>= 8)
		msg->msg[msg->len++] = data & 0xff;

	if (!(hd & RXED_D_EOM))
		return false;
	cec->rx_open = false;
	return true;
}

static void mtk_cec_isr(struct mtk_cec *cec)
{
	struct cec_msg rx;
	unsigned long flags;
	bool got;
	u8 status = 0;

	spin_lock_irqsave(&cec->lock, flags);
	if (!cec->cec_on) {
		spin_unlock_irqrestore(&cec->lock, flags);
		return;
	}
	got = mtk_cec_rx_step(cec);
	if (got)
		rx = cec->rx_msg;
	if (cec->tx_active) {
		status = mtk_cec_tx_step(cec);
		if (status)
			cec->tx_active = false;
	}
	spin_unlock_irqrestore(&cec->lock, flags);

	if (got)
		cec_received_msg(cec->adap, &rx);
	mtk_cec_tx_report(cec, status);
}

static int mtk_cec_adap_enable(struct cec_adapter *adap, bool enable)
{
	struct mtk_cec *cec = cec_get_drvdata(adap);
	unsigned long flags;

	if (!enable)
		cancel_delayed_work_sync(&cec->tx_work);

	spin_lock_irqsave(&cec->lock, flags);
	cec->tx_active = false;
	cec->rx_open = false;
	cec->la = CEC_LOG_ADDR_INVALID;
	if (enable)
		mtk_cec_hw_init(cec);
	else
		mtk_cec_hw_off(cec);
	cec->cec_on = enable;
	spin_unlock_irqrestore(&cec->lock, flags);
	return 0;
}

static int mtk_cec_adap_log_addr(struct cec_adapter *adap, u8 logical_addr)
{
	struct mtk_cec *cec = cec_get_drvdata(adap);
	unsigned long flags;
	u8 la = logical_addr == CEC_LOG_ADDR_INVALID ? 0xf : logical_addr;

	spin_lock_irqsave(&cec->lock, flags);
	cec->la = la;
	mtk_cec_mask(cec, TR_CONFIG, FIELD_PREP(TR_DEVICE_ADDR, la), TR_DEVICE_ADDR);
	spin_unlock_irqrestore(&cec->lock, flags);
	return 0;
}

static int mtk_cec_adap_transmit(struct cec_adapter *adap, u8 attempts,
				 u32 signal_free_time, struct cec_msg *msg)
{
	struct mtk_cec *cec = cec_get_drvdata(adap);
	unsigned long flags;
	u32 fsm;

	spin_lock_irqsave(&cec->lock, flags);
	fsm = mtk_cec_tx_fsm(cec);
	if (fsm != TX_FSM_IDLE || readl(cec->regs + TX_FAIL))
		mtk_cec_tx_reset(cec);
	cec->tx_msg = *msg;
	cec->tx_idx = 1;
	cec->tx_active = true;
	cec->tx_deadline = jiffies + msecs_to_jiffies(MTK_CEC_TX_TIMEOUT_MS);
	mtk_cec_tx_load(cec, true);
	spin_unlock_irqrestore(&cec->lock, flags);

	schedule_delayed_work(&cec->tx_work, msecs_to_jiffies(MTK_CEC_TX_POLL_MS));
	return 0;
}

static const struct cec_adap_ops mtk_cec_adap_ops = {
	.adap_enable = mtk_cec_adap_enable,
	.adap_log_addr = mtk_cec_adap_log_addr,
	.adap_transmit = mtk_cec_adap_transmit,
};

void mtk_cec_set_hpd_event(struct device *dev,
			   void (*hpd_event)(bool hpd, struct device *dev),
			   struct device *hdmi_dev)
{
	struct mtk_cec *cec = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&cec->lock, flags);
	cec->hdmi_dev = hdmi_dev;
	cec->hpd_event = hpd_event;
	spin_unlock_irqrestore(&cec->lock, flags);

	if (cec->adap && !cec->notifier) {
		cec->notifier = cec_notifier_cec_adap_register(hdmi_dev, NULL,
							       cec->adap);
		if (!cec->notifier)
			dev_warn(dev, "no CEC notifier: CEC stays without an address\n");
	}
}

bool mtk_cec_hpd_high(struct device *dev)
{
	struct mtk_cec *cec = dev_get_drvdata(dev);
	unsigned int status;

	status = readl(cec->regs + RX_EVENT);

	return (status & (HDMI_PORD | HDMI_HTPLG)) == (HDMI_PORD | HDMI_HTPLG);
}

static void mtk_cec_htplg_irq_init(struct mtk_cec *cec)
{
	mtk_cec_mask(cec, CEC_CKGEN, 0 | CEC_32K_PDN, PDN | CEC_32K_PDN);
	mtk_cec_set_bits(cec, RX_GEN_WD, HDMI_PORD_INT_32K_CLR |
			 RX_INT_32K_CLR | HDMI_HTPLG_INT_32K_CLR);
	mtk_cec_mask(cec, RX_GEN_WD, 0, HDMI_PORD_INT_32K_CLR | RX_INT_32K_CLR |
		     HDMI_HTPLG_INT_32K_CLR | HDMI_PORD_INT_32K_EN |
		     RX_INT_32K_EN | HDMI_HTPLG_INT_32K_EN);
}

static void mtk_cec_htplg_irq_enable(struct mtk_cec *cec)
{
	mtk_cec_set_bits(cec, RX_EVENT, HDMI_PORD_INT_EN | HDMI_HTPLG_INT_EN);
}

static void mtk_cec_htplg_irq_disable(struct mtk_cec *cec)
{
	mtk_cec_clear_bits(cec, RX_EVENT, HDMI_PORD_INT_EN | HDMI_HTPLG_INT_EN);
}

static void mtk_cec_clear_htplg_irq(struct mtk_cec *cec)
{
	mtk_cec_set_bits(cec, TR_CONFIG, CLEAR_CEC_IRQ);
	mtk_cec_set_bits(cec, NORMAL_INT_CTRL, HDMI_HTPLG_INT_CLR |
			 HDMI_PORD_INT_CLR | HDMI_FULL_INT_CLR);
	mtk_cec_set_bits(cec, RX_GEN_WD, HDMI_PORD_INT_32K_CLR |
			 RX_INT_32K_CLR | HDMI_HTPLG_INT_32K_CLR);
	usleep_range(5, 10);
	mtk_cec_clear_bits(cec, NORMAL_INT_CTRL, HDMI_HTPLG_INT_CLR |
			   HDMI_PORD_INT_CLR | HDMI_FULL_INT_CLR);
	mtk_cec_clear_bits(cec, TR_CONFIG, CLEAR_CEC_IRQ);
	mtk_cec_clear_bits(cec, RX_GEN_WD, HDMI_PORD_INT_32K_CLR |
			   RX_INT_32K_CLR | HDMI_HTPLG_INT_32K_CLR);
}

static void mtk_cec_hpd_event(struct mtk_cec *cec, bool hpd)
{
	void (*hpd_event)(bool hpd, struct device *dev);
	struct device *hdmi_dev;
	unsigned long flags;

	spin_lock_irqsave(&cec->lock, flags);
	hpd_event = cec->hpd_event;
	hdmi_dev = cec->hdmi_dev;
	spin_unlock_irqrestore(&cec->lock, flags);

	if (hpd_event)
		hpd_event(hpd, hdmi_dev);
}

static irqreturn_t mtk_cec_htplg_isr_thread(int irq, void *arg)
{
	struct device *dev = arg;
	struct mtk_cec *cec = dev_get_drvdata(dev);
	bool hpd;

	mtk_cec_clear_htplg_irq(cec);
	hpd = mtk_cec_hpd_high(dev);

	if (cec->hpd != hpd) {
		dev_dbg(dev, "hotplug event! cur hpd = %d, hpd = %d\n",
			cec->hpd, hpd);
		cec->hpd = hpd;
		mtk_cec_hpd_event(cec, hpd);
	}
	mtk_cec_isr(cec);
	return IRQ_HANDLED;
}

static int mtk_cec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_cec *cec;
	int ret;

	cec = devm_kzalloc(dev, sizeof(*cec), GFP_KERNEL);
	if (!cec)
		return -ENOMEM;

	platform_set_drvdata(pdev, cec);
	spin_lock_init(&cec->lock);

	cec->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cec->regs))
		return dev_err_probe(dev, PTR_ERR(cec->regs),
				     "Failed to ioremap cec\n");

	cec->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(cec->clk))
		return dev_err_probe(dev, PTR_ERR(cec->clk),
				     "Failed to get cec clock\n");

	cec->irq = platform_get_irq(pdev, 0);
	if (cec->irq < 0)
		return cec->irq;

	ret = devm_request_threaded_irq(dev, cec->irq, NULL,
					mtk_cec_htplg_isr_thread,
					IRQF_SHARED | IRQF_TRIGGER_LOW |
					IRQF_ONESHOT, "hdmi hpd", dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register cec irq\n");

	ret = clk_prepare_enable(cec->clk);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable cec clock\n");

	mtk_cec_htplg_irq_init(cec);
	mtk_cec_htplg_irq_enable(cec);

	INIT_DELAYED_WORK(&cec->tx_work, mtk_cec_tx_work);
	cec->la = CEC_LOG_ADDR_INVALID;
	cec->adap = cec_allocate_adapter(&mtk_cec_adap_ops, cec, "mtk-cec",
					 CEC_CAP_DEFAULTS, 1);
	if (IS_ERR(cec->adap)) {
		dev_warn(dev, "CEC adapter: %ld, hotplug only\n", PTR_ERR(cec->adap));
		cec->adap = NULL;
		return 0;
	}
	ret = cec_register_adapter(cec->adap, dev);
	if (ret) {
		dev_warn(dev, "CEC adapter not registered: %d, hotplug only\n", ret);
		cec_delete_adapter(cec->adap);
		cec->adap = NULL;
	}
	return 0;
}

static void mtk_cec_remove(struct platform_device *pdev)
{
	struct mtk_cec *cec = platform_get_drvdata(pdev);

	if (cec->adap) {
		cec_notifier_cec_adap_unregister(cec->notifier, cec->adap);
		cec_unregister_adapter(cec->adap);
	}
	mtk_cec_htplg_irq_disable(cec);
	clk_disable_unprepare(cec->clk);
}

static const struct of_device_id mtk_cec_of_ids[] = {
	{ .compatible = "mediatek,mt8173-cec", },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_cec_of_ids);

struct platform_driver mtk_cec_driver = {
	.probe = mtk_cec_probe,
	.remove_new = mtk_cec_remove,
	.driver = {
		.name = "mediatek-cec",
		.of_match_table = mtk_cec_of_ids,
	},
};
