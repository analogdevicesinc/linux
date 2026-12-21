// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices ADSP SoC i2c support
 *
 * Copyright (C) 2026 Analog Devices Inc.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

#define ADI_I2C_CLKDIV		0x00
#define ADI_I2C_CTL		0x04
#define ADI_I2C_TGTCTL		0x08
#define ADI_I2C_TGTSTAT		0x0c
#define ADI_I2C_TGTADDR		0x10
#define ADI_I2C_CTLRCTL		0x14
#define ADI_I2C_CTLRSTAT	0x18
#define ADI_I2C_MSTRADDR	0x1c
#define ADI_I2C_ISTAT		0x20
#define ADI_I2C_IMSK		0x24
#define ADI_I2C_FIFOCTL		0x28
#define ADI_I2C_FIFOSTAT	0x2c
#define ADI_I2C_TXDATA8		0x80
#define ADI_I2C_TXDATA16	0x84
#define ADI_I2C_RXDATA8		0x88
#define ADI_I2C_RXDATA16	0x8c

#define ADI_I2C_CLKDIV_CLKLO	GENMASK(7, 0)
#define ADI_I2C_CLKDIV_CLKHI	GENMASK(15, 8)

#define ADI_I2C_CTL_PRESCALE	GENMASK(6, 0)
#define ADI_I2C_CTL_EN		BIT(7)
#define ADI_I2C_CTL_SCCB	BIT(9)

#define ADI_I2C_TGTCTL_EN	BIT(0)
#define ADI_I2C_TGTCTL_TDVAL	BIT(2)
#define ADI_I2C_TGTCTL_NAK	BIT(3)
#define ADI_I2C_TGTCTL_GEN	BIT(4)

#define ADI_I2C_TGTSTAT_DIR	BIT(0)
#define ADI_I2C_TGTSTAT_GCALL	BIT(1)

#define ADI_I2C_TGTADDR_ADDR	GENMASK(6, 0)

#define ADI_I2C_CTLRCTL_EN	BIT(0)
#define ADI_I2C_CTLRCTL_DIR	BIT(2)
#define ADI_I2C_CTLRCTL_FAST	BIT(3)
#define ADI_I2C_CTLRCTL_STOP	BIT(4)
#define ADI_I2C_CTLRCTL_RSTART	BIT(5)
#define ADI_I2C_CTLRCTL_DCNT	GENMASK(13, 6)
#define ADI_I2C_CTLRCTL_SDAOVR	BIT(14)
#define ADI_I2C_CTLRCTL_SCLOVR	BIT(15)

#define ADI_I2C_CTLRSTAT_CPROG		BIT(0)
#define ADI_I2C_CTLRSTAT_LOSTARB	BIT(1)
#define ADI_I2C_CTLRSTAT_ANAK		BIT(2)
#define ADI_I2C_CTLRSTAT_DNAK		BIT(3)
#define ADI_I2C_CTLRSTAT_BUFRDERR	BIT(4)
#define ADI_I2C_CTLRSTAT_BUFWRERR	BIT(5)
#define ADI_I2C_CTLRSTAT_SDASEN		BIT(6)
#define ADI_I2C_CTLRSTAT_SCLSEN		BIT(7)
#define ADI_I2C_CTLRSTAT_BUSBUSY	BIT(8)

#define ADI_I2C_CTLRSTAT_ERRORS	GENMASK(5, 1)
#define ADI_I2C_CTLRADDR_ADDR	GENMASK(6, 0)

#define ADI_I2C_INT_TINIT	BIT(0)
#define ADI_I2C_INT_TCOMP	BIT(1)
#define ADI_I2C_INT_TERR	BIT(2)
#define ADI_I2C_INT_TOVF	BIT(3)
#define ADI_I2C_INT_CCOMP	BIT(4)
#define ADI_I2C_INT_CERR	BIT(5)
#define ADI_I2C_INT_TXSERV	BIT(6)
#define ADI_I2C_INT_RXSERV	BIT(7)
#define ADI_I2C_INT_SDAI	BIT(14)
#define ADI_I2C_INT_SCLI	BIT(15)

#define ADI_I2C_INT_TARGET	GENMASK(3, 0)
#define ADI_I2C_INT_CONTROLLER	GENMASK(5, 4)
#define ADI_I2C_INT_FIFO	GENMASK(7, 6)
#define ADI_I2C_INT_LINE	GENMASK(15, 14)

#define ADI_I2C_INT_ALL                                                   \
	(ADI_I2C_INT_TARGET | ADI_I2C_INT_CONTROLLER | ADI_I2C_INT_FIFO | \
	 ADI_I2C_INT_LINE)

#define ADI_I2C_FIFOCTL_TXFLUSH	BIT(0)
#define ADI_I2C_FIFOCTL_RXFLUSH	BIT(1)
#define ADI_I2C_FIFOCTL_TXILEN	BIT(2)
#define ADI_I2C_FIFOCTL_RXILEN	BIT(3)

#define ADI_I2C_FIFOSTAT_TXSTAT	GENMASK(1, 0)
#define ADI_I2C_FIFOSTAT_RXSTAT	GENMASK(3, 2)

#define ADI_I2C_FIFO_EMPTY	0x0
#define ADI_I2C_FIFO_ONE_BYTE	0x1
#define ADI_I2C_FIFO_FULL	0x3

#define ADI_I2C_TXDATA8_VALUE	GENMASK(7, 0)
#define ADI_I2C_TXDATA16_VALUE	GENMASK(15, 0)
#define ADI_I2C_RXDATA8_VALUE	GENMASK(7, 0)
#define ADI_I2C_RXDATA16_VALUE	GENMASK(15, 0)

#define ADI_I2C_REF_CLK_HZ	10000000
#define ADI_I2C_FIFO_DEPTH	2
#define ADI_I2C_MAX_COUNT	0xfe
#define ADI_I2C_COUNT_UNLIMITED	0xff

enum adsp_i2c_state {
	ADSP_STATE_TERR,
	ADSP_STATE_TCOMP,
	ADSP_STATE_TXSERV,
	ADSP_STATE_RXSERV,
};

struct adsp_i2c_dev {
	struct device *dev;
	struct i2c_adapter adapt;
	
	void __iomem *base;
	struct clk *clk;
	u32 clock_freq;

	/* i2c_msgs being processed and number of i2c_msgs structs */
	struct i2c_msg *msgs;
	int msgs_num;

	/* index of current i2c_msg in msgs */
	u32 msg_idx;
	/* number of unprocessed messages in msgs[msg_idx].buf */
	u32 unprocessed;

	enum adsp_i2c_state state;
	struct completion complete;
};

static void adsp_i2c_enable(struct adsp_i2c_dev *i2c)
{
	u32 val;

	val = readw(i2c->base + ADI_I2C_CTL);
	val |= ADI_I2C_CTL_EN;
	writew(val, i2c->base + ADI_I2C_CTL);
}

static void adsp_i2c_disable(struct adsp_i2c_dev *i2c)
{
	u32 val;

	val = readw(i2c->base + ADI_I2C_CTL);
	val &= ~ADI_I2C_CTL_EN;
	writew(val, i2c->base + ADI_I2C_CTL);
}

static void adsp_i2c_flush_fifos(struct adsp_i2c_dev *i2c)
{
	writew(ADI_I2C_FIFOCTL_TXFLUSH |
	       ADI_I2C_FIFOCTL_RXFLUSH,
	       i2c->base + ADI_I2C_FIFOCTL);

	writew(0, i2c->base + ADI_I2C_FIFOCTL);
}

static void adsp_i2c_start(struct adsp_i2c_dev *i2c)
{
        struct i2c_msg *msg = &i2c->msgs[i2c->msg_idx];
        u16 mask = ADI_I2C_INT_CONTROLLER;
        u16 ctl;

        writew(FIELD_PREP(ADI_I2C_CTLRADDR_ADDR, msg->addr),
               i2c->base + ADI_I2C_CTLRADDR);

        ctl = FIELD_PREP(ADI_I2C_CTLRCTL_DCNT, msg->len);

        if (msg->flags & I2C_M_RD) {
                ctl |= ADI_I2C_CTLRCTL_DIR;
                mask |= ADI_I2C_INT_RXSERV;
        } else {
                adsp_i2c_fill_tx_fifo(i2c);
                mask |= ADI_I2C_INT_TXSERV;
        }

        writew(mask, i2c->base + ADI_I2C_IMSK);
        writew(ctl, i2c->base + ADI_I2C_CTLRCTL);

	adsp_i2c_enable(i2c);
}

static int adsp_i2c_xfer(struct i2c_adapter *adap,
			 struct i2c_msg *msgs, int num)
{
	struct adsp_i2c_dev *i2c = i2c_get_adapdata(adap);
	struct i2c_msg *msg;
	int ret;

	i2c->msgs = msgs;
	i2c->msgs_num = num;

	if (msgs->flags & I2C_M_RD) {
		/* rx */
	}
	else {
		for (i2c->msg_idx = 0; i2c->msg_id < i2c->msgs_num; i2c->msg_idx++) {
			msg = &msgs[i2c->msg_idx];
			i2c->unprocessed = msg->len;

			reinit_completion(&i2c->complete);
			
			adsp_i2c_start()
		} 
	}
}

static u32 adsp_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C;
}

static const struct i2c_algorithm adsp_i2c_algo = {
	.xfer = adsp_i2c_xfer,
	.functionality = adsp_i2c_func,
};

static int adsp_i2c_scl_setup(struct adsp_i2c_dev *i2c)
{
	u32 prescale, clkhi, clklo;
	unsigned long rate, ref_clk, clkdiv;

	rate = clk_get_rate(i2c->clk);
	if (!rate)
		return -EINVAL;

	/* 
	 * prescale is the number of SCLK0 periods that make up
	 * one internal reference clock cycle. The internal
	 * reference clock must be <= 10MHz.
	 */
	prescale = DIV_ROUND_UP(rate, ADI_I2C_REF_CLK_HZ);

	ref_clk = DIV_ROUND_UP(rate, prescale);

	/* number of reference clock periods per SCL period. */
	clkdiv = DIV_ROUND_UP(ref_clk, i2c->clock_freq);

	/* use a 50% duty cycle for the SCL clock */
	clklo = DIV_ROUND_UP(clkdiv, 2);
	clkhi = clkdiv - clklo;

	writew(FIELD_PREP(ADI_I2C_CLKDIV_CLKHI, clkhi) |
	       FIELD_PREP(ADI_I2C_CLKDIV_CLKLO, clklo),
	       i2c->base + ADI_I2C_CLKDIV);
	
	writew(FIELD_PREP(ADI_I2C_CTL_PRESCALE, prescale),
	       i2c->base + ADI_I2C_CTL);

	return 0;
}

static irqreturn_t adsp_isr(int irq, void *data)
{
	struct adsp_i2c_dev *i2c = data;
}

static int adsp_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct adsp_i2c_dev *i2c;
	int ret, irq;

	i2c = devm_kzalloc_obj(dev, *i2c);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = dev;

	of_property_read_u32(of_node, "clock-frequency",
			     &i2c->clock_freq);

	if (i2c->clock_freq > I2C_MAX_STANDARD_MODE_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "invalid clock-freq %u\n",
				     i2c->clock_freq);

	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	i2c->clk = devm_clk_get_enabled(dev, "sclk0");
	if (IS_ERR(i2c->clk))
		return dev_err_probe(dev, PTR_ERR(i2c->clk),
				     "failed to get clk\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, adsp_isr, 0, pdev->name, i2c);
	if (ret)
		return ret;	

	ret = adsp_i2c_scl_setup(i2c);
	if (ret)
		return ret;

	i2c_set_adapdata(&i2c->adap, i2c);
	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &adsp_i2c_algo;
	i2c->adap.dev.parent = i2c->dev;
	i2c->adap.dev.of_node = dev->of_node;
	i2c->adap.nr = pdev->id;
	strscpy(i2c->adap.name, "adsp-i2c-adapter",
		sizeof(i2c->adap.name));

	init_completion(&i2c->complete);

	platform_set_drvdata(pdev, i2c);

	return devm_i2c_add_adapter(dev, &i2c->adap);
}

static const struct of_device_id adsp_i2c_of_match[] = {
	{ .compatible = "adi,adsp-sc846-i2c", .data = adsp_sc846_match_data },
	{ .compatible = "adi,adsp-sc598-i2c", .data = adsp_sc598_match_data },
	{ .compatible = "adi,adsp-sc594-i2c", .data = adsp_sc594_match_data },
	{ .compatible = "adi,adsp-sc589-i2c", .data = adsp_sc589_match_data },
	{ .compatible = "adi,adsp-sc573-i2c", .data = adsp_sc573_match_data },
	{ }
};
MODULE_DEVICE_TABLE(of, adsp_i2c_of_match);

static struct platform_driver adsp_i2c_driver = {
	.probe = adi_i2c_probe,
	.driver = {
		.name = "i2c-adsp",
		.of_match_table = adsp_i2c_of_match,
	},
};
module_platform_driver(adsp_i2c_driver);

MODULE_AUTHOR("Qasim Ijaz <qasim.ijaz@analog.com>");
MODULE_DESCRIPTION("Analog Devices ADSP SoC I2C driver");
MODULE_LICENSE("GPL");
