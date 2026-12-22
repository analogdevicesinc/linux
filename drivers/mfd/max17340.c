// SPDX-License-Identifier: GPL-2.0-only
/*
 * Analog Devices MAX17340 MFD Core Driver
 *
 * Copyright (C) 2024-2026 Analog Devices, Inc.
 *
 * The MAX17340 is an integrated single-cell battery management IC combining
 * ModelGauge m5 fuel gauge with charger and protection circuits. It uses two
 * I2C addresses: 0x36 for FG_RAM (runtime data) and 0x0B for FG_NVM
 * (configuration and model data).
 */

#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/core.h>
#include <linux/mfd/max17340.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define MAX17340_MBOX_TIMEOUT_MS	5000
#define MAX17340_MBOX_MAX_ARGS		32
#define MAX17340_MBOX_MAX_RESP		32

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
/*
 * Number of response data bytes that follow the result byte (AP_DATAIN0) for
 * the general mailbox commands. The FW writes AP_DATAIN_M1 (0x50) only for
 * the security commands (MAX17340_MBOX_CMD_IS_ECDSA()), so for every other
 * opcode the response length is fixed. Opcodes not listed return only the
 * result byte.
 */
static unsigned int max17340_mbox_resp_data_len(u8 opcode)
{
	switch (opcode) {
	case MAX17340_MBOX_CMD_GET_FG_STATUS:
	case MAX17340_MBOX_CMD_GET_FG_MASK:
		return 8;
	case MAX17340_MBOX_CMD_GET_PAGE_WR_CNT:
	case MAX17340_MBOX_CMD_RISCV_REG_READ:
		return 4;
	case MAX17340_MBOX_CMD_RECALL_LIFE_LOG:
	case MAX17340_MBOX_CMD_BATTVIMON_READ_SAMPLES:
	case MAX17340_MBOX_CMD_BATTVIMON_READ_LATEST:
	case MAX17340_MBOX_CMD_BATTVIMON_READ_OLDEST:
		return 32;
	default:
		return 0;
	}
}

/*
 * Get the response length (result byte + data bytes) of the last command.
 * Security commands report it in AP_DATAIN_M1 (0x50); it is not updated by
 * the general commands, so those use the fixed per-opcode length.
 *
 * Returns 0 on success, -EPROTO if the FW reports an invalid length, or the
 * regmap error if AP_DATAIN_M1 cannot be read.
 */
static int max17340_mbox_resp_len(struct max17340_dev *mfd, u8 opcode,
				  unsigned int *resp_len)
{
	int ret;

	if (!MAX17340_MBOX_CMD_IS_ECDSA(opcode)) {
		*resp_len = 1 + max17340_mbox_resp_data_len(opcode);
		return 0;
	}

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_RISCV_RESP_LEN,
			  resp_len);
	if (ret)
		return ret;

	if (*resp_len == 0 || *resp_len > 1 + MAX17340_MBOX_MAX_RESP) {
		dev_err(mfd->dev, "Invalid response length 0x%02x\n", *resp_len);
		return -EPROTO;
	}

	return 0;
}
#endif /* CONFIG_MFD_MAX17340_MAILBOX */

static const struct mfd_cell max17340_cells[] = {
	{ .name = "max17340-battery" },
	{ .name = "max17340-charger" },
	{ .name = "max17340-gpio" },
};

static const struct regmap_config max17340_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
	.max_register = 0xFF,
};

static const struct regmap_config max17340_func_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xFF,
};

static int max17340_wait_dnr_clear(struct max17340_dev *mfd)
{
	unsigned int fstat;
	int timeout = 50;
	int ret;

	do {
		ret = regmap_read(mfd->regmap, MAX17340_FSTAT, &fstat);
		if (ret)
			return ret;

		if (!(fstat & MAX17340_FSTAT_DNR))
			return 0;

		usleep_range(10000, 15000);
	} while (--timeout);

	return -ETIMEDOUT;
}

/* ========== Model data loading ========== */

/*
 * The model data is written to the NV shadow RAM (FG_NVM) from the device
 * tree and applied with Config2.LdMdl. It is not copied to the NVM itself,
 * since the number of NV writes is limited. Every property is named after
 * the register ("adi,<register name in lower case>") and holds one cell per
 * 16-bit word.
 */
#define MAX17340_MODEL_MAX_WORDS	12
#define MAX17340_MODEL_RAW_PROP		"adi,raw-regs"
/* FG_NVM offsets (low byte) of the registers raw-regs may address */
#define MAX17340_MODEL_RAW_FIRST	0x100
#define MAX17340_MODEL_RAW_LAST		0x1DF

struct max17340_model_reg {
	const char *prop;
	u8 offset;	/* FG_NVM register offset */
	u8 count;	/* number of 16-bit words */
};

#define MODEL_REG(_name, _offset, _count) \
	{ .prop = "adi," _name, .offset = _offset, .count = _count }

static const struct max17340_model_reg max17340_model_regs[] = {
	MODEL_REG("rslowthreshold",  0x1D, 1),
	MODEL_REG("chgfsmctrl6",     0x26, 1),
	MODEL_REG("chgfsmctrl7",     0x27, 1),
	MODEL_REG("chgfsmctrlc",     0x2C, 1),
	MODEL_REG("nchgctrl2",       0x32, 1),
	MODEL_REG("nchgcfg0",        0x33, 1),
	MODEL_REG("nchgcfg1",        0x34, 1),
	MODEL_REG("nchgcfg2",        0x35, 1),
	MODEL_REG("nvchgcfg1",       0x36, 1),
	MODEL_REG("nvchgcfg2",       0x37, 1),
	MODEL_REG("nichgcfg1",       0x38, 1),
	MODEL_REG("nichgcfg2",       0x39, 1),
	MODEL_REG("nstepvolt",       0x3A, 1),
	MODEL_REG("nstepcurr",       0x3B, 1),
	MODEL_REG("nfullcfg",        0x3C, 1),
	MODEL_REG("nzvccfg",         0x3D, 1),
	MODEL_REG("nstartupcfg",     0x3E, 1),
	MODEL_REG("nuvprtth",        0x40, 1),
	MODEL_REG("novprtth",        0x41, 1),
	MODEL_REG("ntprtth1",        0x42, 1),
	MODEL_REG("ntprtth2",        0x43, 1),
	MODEL_REG("niprtth1",        0x44, 1),
	MODEL_REG("niprtth2",        0x45, 1),
	MODEL_REG("ndelaycfg",       0x49, 1),
	MODEL_REG("ndelaycfg2",      0x4A, 1),
	MODEL_REG("nprotmiscth",     0x4D, 1),
	MODEL_REG("nprotcfg",        0x4E, 1),
	MODEL_REG("nprotcfg2",       0x4F, 1),
	MODEL_REG("ncaptable",       0x80, 12),
	MODEL_REG("nqrtable",        0x8C, 4),
	MODEL_REG("nocvtable",       0x90, 12),
	MODEL_REG("nichgterm",       0x9C, 1),
	MODEL_REG("nvempty",         0x9E, 1),
	MODEL_REG("nlearncfg",       0x9F, 1),
	MODEL_REG("nnvcfg0",         0xA0, 1),
	MODEL_REG("nnvcfg1",         0xA1, 1),
	MODEL_REG("nnvcfg2",         0xA2, 1),
	MODEL_REG("rslow-cfg",       0xA5, 1),
	MODEL_REG("realocv-cfg",     0xA6, 1),
	MODEL_REG("nconfig",         0xB0, 1),
	MODEL_REG("nmisccfg",        0xB2, 1),
	MODEL_REG("ndesigncap",      0xB3, 1),
	MODEL_REG("ndesignvolt",     0xB4, 1),
	MODEL_REG("nrelaxcfg",       0xB5, 1),
	MODEL_REG("nconvgcfg",       0xB6, 1),
	MODEL_REG("nhibcfg",         0xB7, 1),
	MODEL_REG("nttfcfg",         0xB8, 1),
	MODEL_REG("nfiltercfg",      0xB9, 1),
	MODEL_REG("nthermcfg",       0xC0, 1),
	MODEL_REG("npackcfg",        0xC1, 1),
	MODEL_REG("nrgain",          0xC3, 1),
	MODEL_REG("ncgain",          0xC4, 1),
	MODEL_REG("nvalrtth",        0xC8, 1),
	MODEL_REG("ntalrtth",        0xC9, 1),
	MODEL_REG("nialrtth",        0xCA, 1),
	MODEL_REG("nsalrtth",        0xCB, 1),
	MODEL_REG("nrsense",         0xCC, 1),
	MODEL_REG("npresoh",         0xD2, 1),
	MODEL_REG("nfullcapnom",     0xD5, 1),
	MODEL_REG("nrcomp0",         0xD6, 1),
	MODEL_REG("ntempco",         0xD7, 1),
	MODEL_REG("nfullcaprep",     0xD9, 1),
};

/*
 * Registers that the device tree must never write (also through raw-regs):
 * ROM ID, lock control and the logs and counters the FW maintains.
 */
static const struct {
	u8 first;
	u8 last;
} max17340_model_excluded[] = {
	{ 0xAC, 0xAF },	/* nROMID0-3 */
	{ 0xCF, 0xCF },	/* nLOCKCtrl */
	{ 0xD4, 0xD4 },	/* nCycles */
	{ 0xD8, 0xD8 },	/* nBattStatus */
	{ 0xDA, 0xDF },	/* nVoltTemp, nMaxMin*, nFaultLog, nTimerH */
};

static bool max17340_model_addr_excluded(unsigned int offset)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(max17340_model_excluded); i++)
		if (offset >= max17340_model_excluded[i].first &&
		    offset <= max17340_model_excluded[i].last)
			return true;

	return false;
}

static bool max17340_model_present(struct device *dev)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(max17340_model_regs); i++)
		if (device_property_present(dev, max17340_model_regs[i].prop))
			return true;

	return device_property_present(dev, MAX17340_MODEL_RAW_PROP);
}

/* Write words to the NV shadow RAM and read them back to verify */
static int max17340_model_write(struct max17340_dev *mfd, unsigned int offset,
				const u32 *val, unsigned int count)
{
	unsigned int i, rb;
	int ret;

	for (i = 0; i < count; i++) {
		if (val[i] > U16_MAX) {
			dev_err(mfd->dev, "Model data 0x%x for 0x%03x does not fit in 16 bits\n",
				val[i], 0x100 + offset + i);
			return -EINVAL;
		}

		dev_dbg(mfd->dev, "Model data write 0x%03x = 0x%04x\n",
			0x100 + offset + i, val[i]);

		ret = regmap_write(mfd->regmap_nvm, offset + i, val[i]);
		if (ret)
			return ret;

		ret = regmap_read(mfd->regmap_nvm, offset + i, &rb);
		if (ret)
			return ret;

		if (rb != val[i]) {
			dev_err(mfd->dev, "Model data verify failed at 0x%03x: wrote 0x%04x, read 0x%04x\n",
				0x100 + offset + i, val[i], rb);
			return -EIO;
		}
	}

	return 0;
}

static int max17340_model_write_dt(struct max17340_dev *mfd)
{
	u32 *raw __free(kfree) = NULL;
	u32 buf[MAX17340_MODEL_MAX_WORDS];
	int i, nraw, ret;

	dev_info(mfd->dev, "Trying to load model data\n");
	for (i = 0; i < ARRAY_SIZE(max17340_model_regs); i++) {
		const struct max17340_model_reg *reg = &max17340_model_regs[i];

		if (!device_property_present(mfd->dev, reg->prop))
			continue;

		if (device_property_count_u32(mfd->dev, reg->prop) != reg->count) {
			dev_err(mfd->dev, "%s must have %u value(s)\n",
				reg->prop, reg->count);
			return -EINVAL;
		}

		ret = device_property_read_u32_array(mfd->dev, reg->prop, buf,
						     reg->count);
		if (ret)
			return ret;

		ret = max17340_model_write(mfd, reg->offset, buf, reg->count);
		if (ret)
			return ret;
	}

	/* Registers without a name: <address value> pairs */
	nraw = device_property_count_u32(mfd->dev, MAX17340_MODEL_RAW_PROP);
	if (nraw <= 0)
		return 0;

	if (nraw % 2) {
		dev_err(mfd->dev, "%s must be <address value> pairs\n",
			MAX17340_MODEL_RAW_PROP);
		return -EINVAL;
	}

	raw = kcalloc(nraw, sizeof(*raw), GFP_KERNEL);
	if (!raw)
		return -ENOMEM;

	ret = device_property_read_u32_array(mfd->dev, MAX17340_MODEL_RAW_PROP,
					     raw, nraw);
	if (ret)
		return ret;

	for (i = 0; i < nraw; i += 2) {
		if (raw[i] < MAX17340_MODEL_RAW_FIRST ||
		    raw[i] > MAX17340_MODEL_RAW_LAST ||
		    max17340_model_addr_excluded(raw[i] & 0xFF)) {
			dev_err(mfd->dev, "%s: 0x%x = 0x%x not allowed\n",
				MAX17340_MODEL_RAW_PROP, raw[i], raw[i + 1]);
			return -EINVAL;
		}

		ret = max17340_model_write(mfd, raw[i] & 0xFF, &raw[i + 1], 1);
		if (ret)
			return ret;
	}
	dev_info(mfd->dev, "Complete to load model data\n");

	return 0;
}

/*
 * max17340_load_model - Load the model data from the device tree
 *
 * Writes the data to the NV shadow RAM with write protection released, asks
 * the FW to apply it (Config2.LdMdl) and waits for the FW to finish. Write
 * protection is restored on every path.
 */
static int max17340_load_model(struct max17340_dev *mfd)
{
	unsigned int val;
	int ret, lock_ret;

	ret = max17340_wait_dnr_clear(mfd);
	if (ret)
		return ret;

	ret = max17340_unlock_write(mfd);
	if (ret)
		return ret;

	ret = max17340_model_write_dt(mfd);
	if (ret)
		goto out_lock;

	/* The OCV table is ignored by the IC unless enOCV is set */
	if (device_property_present(mfd->dev, "adi,nocvtable")) {
		ret = regmap_read(mfd->regmap_nvm, MAX17340_NVM_NVCFG0, &val);
		if (ret)
			goto out_lock;

		if (!(val & MAX17340_NVCFG0_ENOCV))
			dev_warn(mfd->dev, "nocvtable is set but nNVCfg0.enOCV is not, the table is not used\n");
	}

	ret = regmap_set_bits(mfd->regmap, MAX17340_CONFIG2,
			      MAX17340_CONFIG2_LDMDL);
	if (ret)
		goto out_lock;

	/* The FW clears LdMdl when the model is loaded */
	ret = regmap_read_poll_timeout(mfd->regmap, MAX17340_CONFIG2, val,
				       !(val & MAX17340_CONFIG2_LDMDL), 10000,
				       MAX17340_MODEL_LOAD_TIMEOUT_US);
	if (ret)
		dev_err(mfd->dev, "Timed out waiting for LdMdl to clear\n");

out_lock:
	lock_ret = max17340_lock_write(mfd);
	if (lock_ret)
		dev_err(mfd->dev, "Failed to restore write protection: %d\n",
			lock_ret);

	return ret ?: lock_ret;
}

static int max17340_model_reload(struct max17340_dev *mfd)
{
	int ret, i;

	for (i = 1; i <= MAX17340_MODEL_RETRIES; i++) {
		ret = max17340_load_model(mfd);
		if (!ret)
			break;

		dev_err(mfd->dev, "Failed to load model data (try %d of %d): %d\n",
			i, MAX17340_MODEL_RETRIES, ret);
		if (i < MAX17340_MODEL_RETRIES)
			msleep(MAX17340_MODEL_RETRY_DELAY_MS);
	}

	/*
	 * Also after a failure: PONR keeps the alert line asserted, so leaving
	 * it set would retrigger the IRQ endlessly.
	 */
	regmap_update_bits(mfd->regmap, MAX17340_STATUS, MAX17340_STATUS_PONR, 0);

	/* Probe leaves the write protection released for runtime access */
	max17340_unlock_write(mfd);

	return ret;
}

/* Reload the model data after a power-on reset (runs outside the IRQ thread) */
static void max17340_model_work(struct work_struct *work)
{
	struct max17340_dev *mfd = container_of(work, struct max17340_dev,
						model_work);
	int ret;

	dev_info(mfd->dev, "POR detected, reloading model data\n");

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
	/* Mailbox commands wait here until the FW has applied the model */
	scoped_guard(mutex, &mfd->mailbox_lock)
		ret = max17340_model_reload(mfd);
#else
	ret = max17340_model_reload(mfd);
#endif

	/* Not before PONR is cleared, so loading itself cannot retrigger it */
	WRITE_ONCE(mfd->model_loading, false);

	/* Pairs with the disable_irq_nosync() in the IRQ handler */
	enable_irq(mfd->irq);

	if (ret) {
		dev_err(mfd->dev, "Model data is not loaded, the readings are not valid\n");
		return;
	}

	/* The IRQ thread skipped the notifications while the model was loading */
	if (mfd->battery)
		power_supply_changed(mfd->battery);
	if (mfd->charger)
		power_supply_changed(mfd->charger);
}

/* Last resort on the error paths, the IRQ is already freed here */
static void max17340_cancel_model_work(void *data)
{
	cancel_work_sync(&((struct max17340_dev *)data)->model_work);
}

/*
 * Runs before the child devices are removed (devres releases in reverse
 * order): no new work can be queued and a running one has finished, so it
 * cannot notify a power supply that is gone.
 */
static void max17340_stop_model_work(void *data)
{
	struct max17340_dev *mfd = data;

	if (mfd->irq_requested)
		disable_irq(mfd->irq);
	cancel_work_sync(&mfd->model_work);
}

static int max17340_init_device(struct max17340_dev *mfd)
{
	unsigned int status, config, rsense_raw;
	int ret;

	ret = max17340_wait_dnr_clear(mfd);
	if (ret)
		return ret;

	ret = regmap_read(mfd->regmap, MAX17340_STATUS, &status);
	if (ret)
		return ret;

	if (status & MAX17340_STATUS_PONR) {
		dev_info(mfd->dev, "POR detected, initializing device\n");
		msleep(MAX17340_MODEL_DELAY_MS);
		regmap_update_bits(mfd->regmap, MAX17340_STATUS,
				   MAX17340_STATUS_PONR, 0);
	}

	/* Load the model data on every boot. A failure is not fatal. */
	if (mfd->model_present) {
		ret = max17340_load_model(mfd);
		if (ret)
			dev_err(mfd->dev, "Failed to load model data: %d\n", ret);

		regmap_update_bits(mfd->regmap, MAX17340_STATUS,
				   MAX17340_STATUS_PONR, 0);
	}

	/* The model data may have set the RSense, so read it after loading */
	if (!mfd->rsense) {
		ret = regmap_read(mfd->regmap_nvm, MAX17340_NVM_RSENSE,
				  &rsense_raw);
		if (!ret && rsense_raw)
			mfd->rsense = rsense_raw * 10;
		else
			mfd->rsense = MAX17340_DEFAULT_RSENSE_UOHM;
	}

	dev_info(mfd->dev, "RSense = %u uOhm\n", mfd->rsense);

	ret = regmap_read(mfd->regmap, MAX17340_CONFIG, &config);
	if (ret)
		return ret;

	config |= MAX17340_CONFIG_AEN | MAX17340_CONFIG_TEN | MAX17340_CONFIG_SS;
	return regmap_write(mfd->regmap, MAX17340_CONFIG, config);
}

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
static int max17340_init_mailbox_irq(struct max17340_dev *mfd)
{
	unsigned int mbox_int[5];
	int ret;

	/* Enable AP_INT_01 (CMD_DONE) and AP_INT_02 (ECDSA), mask others
	 * Mask convention: 1 = masked (disabled), 0 = enabled
	 */
	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_INT_M_0,
			   ~(MAX17340_MBOX_INT0_CMD_DONE | MAX17340_MBOX_INT0_ECDSA) & 0xFF);
	if (ret)
		return ret;

	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_INT_M_1, 0xFF);
	if (ret)
		return ret;

	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_INT_M_2, 0xFF);
	if (ret)
		return ret;

	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_INT_M_3, 0xFF);
	if (ret)
		return ret;

	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_INT_M_4, 0xFF);
	if (ret)
		return ret;

	/* Read MBOX_INT registers to clear pending interrupts */
	regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_0, &mbox_int[0]);
	regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_1, &mbox_int[1]);
	regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_2, &mbox_int[2]);
	regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_3, &mbox_int[3]);
	regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_4, &mbox_int[4]);

	return 0;
}
#endif

static const char * const max17340_status_names[16] = {
	[1] = "PONR", [3] = "Bst", [5] = "AllowChgB", [7] = "dSOCi",
	[8] = "Vmn", [9] = "Tmn", [10] = "Smn", [11] = "CA",
	[12] = "Vmx", [13] = "Tmx", [14] = "Smx", [15] = "PA",
};

static const char * const max17340_protalrt_names[16] = {
	[1] = "BlockDis/TooColdD", [2] = "ODCP", [3] = "UVP", [4] = "TooHotD",
	[5] = "DieHot", [6] = "TempRegionChange", [7] = "BlockChg",
	[8] = "RiscWDi", [9] = "QOvflw", [10] = "OCCP", [11] = "OVP",
	[12] = "TooColdC", [13] = "Full", [14] = "TooHotC",
	[15] = "ChgWDT/LDet",
};

static void max17340_log_bits(struct max17340_dev *mfd, const char *reg,
			      const char * const *names, unsigned int val,
			      bool warn)
{
	int i;

	for (i = 0; i < 16; i++) {
		if (!(val & BIT(i)) || !names[i])
			continue;
		if (warn)
			dev_warn(mfd->dev, "%s: %s\n", reg, names[i]);
		else
			dev_info(mfd->dev, "%s: %s\n", reg, names[i]);
	}
}

static irqreturn_t max17340_irq_handler(int irq, void *data)
{
	struct max17340_dev *mfd = data;
	unsigned int status, protalrt;
	bool notify_battery = false;

	/* Read FG/Protection status */
	if (regmap_read(mfd->regmap, MAX17340_STATUS, &status))
		return IRQ_HANDLED;

	if (regmap_read(mfd->regmap, MAX17340_PROTALRT, &protalrt))
		return IRQ_HANDLED;

	if (status || protalrt)
		dev_info(mfd->dev, "irq: STATUS=0x%04x PROTALRT=0x%04x\n", status, protalrt);

	/* Report which events caused the interrupt (protection faults are warnings) */
	max17340_log_bits(mfd, "STATUS", max17340_status_names, status, false);
	max17340_log_bits(mfd, "PROTALRT", max17340_protalrt_names, protalrt, true);

	/* A power-on reset drops the model data, so load it again */
	if ((status & MAX17340_STATUS_PONR) && mfd->model_present &&
	    !READ_ONCE(mfd->model_loading)) {
		WRITE_ONCE(mfd->model_loading, true);
		/* PONR keeps the alert asserted until the work clears it */
		disable_irq_nosync(mfd->irq);
		schedule_work(&mfd->model_work);
	}

	/* FG/Protection event handling */
	if (status & MAX17340_STATUS_ALERT_MASK)
		notify_battery = true;

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
	/* Read all MBOX_INT registers to clear pending interrupts */
	{
		unsigned int mbox_int[5];

		regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_0, &mbox_int[0]);
		regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_1, &mbox_int[1]);
		regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_2, &mbox_int[2]);
		regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_3, &mbox_int[3]);
		regmap_read(mfd->regmap_func, MAX17340_MBOX_INT_4, &mbox_int[4]);

		dev_dbg(mfd->dev, "irq: MBOX_INT=%02x %02x %02x %02x %02x\n",
			mbox_int[0], mbox_int[1], mbox_int[2], mbox_int[3], mbox_int[4]);

		/* Mailbox command completion (AP_INT_01 or AP_INT_02 for ECDSA) */
		if (mbox_int[0] & (MAX17340_MBOX_INT0_CMD_DONE | MAX17340_MBOX_INT0_ECDSA))
			complete(&mfd->mailbox_done);
	}
#endif

	/* ProtAlrt must be written to 0 before Status.PA can be cleared */
	regmap_write(mfd->regmap, MAX17340_PROTALRT, 0);

	/* Status bits are cleared by writing 0, only clear the events seen */
	regmap_clear_bits(mfd->regmap, MAX17340_STATUS,
			  status & MAX17340_STATUS_CLEAR_MASK);

	/*
	 * Notify userspace of battery state change. Not while the model is
	 * loading: the readings are not valid yet, the work notifies when done.
	 */
	if (notify_battery && !READ_ONCE(mfd->model_loading)) {
		struct power_supply *battery = READ_ONCE(mfd->battery);
		struct power_supply *charger = READ_ONCE(mfd->charger);

		if (battery)
			power_supply_changed(battery);
		if (charger)
			power_supply_changed(charger);
	}

	return IRQ_HANDLED;
}

static void max17340_unregister_i2c_client(void *data)
{
	i2c_unregister_device(data);
}

#define MAX17340_FW_VERSION_STR_LEN	128

static int max17340_get_fw_version_str(struct max17340_dev *mfd, char *str,
				       size_t size)
{
	unsigned int dev_id, dev_rev, fw_rev, fw_sub;
	int ret;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_DEVICE_ID, &dev_id);
	if (ret)
		return ret;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_DEVICE_REV, &dev_rev);
	if (ret)
		return ret;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_FW_REV, &fw_rev);
	if (ret)
		return ret;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_FW_SUB_REV, &fw_sub);
	if (ret)
		return ret;

	snprintf(str, size,
		 "Device: 0x%02x Rev: 0x%02x FW_REV: 0x%02X FW_SUB: 0x%02X FW:%d.%d.%d (Quality:%d)",
		 dev_id, dev_rev, fw_rev, fw_sub,
		 (fw_rev & 0xF0) >> 4, fw_rev & 0x0F,
		 (fw_sub & 0xF8) >> 3, fw_sub & 0x07);

	return 0;
}

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
static void max17340_debugfs_init(struct max17340_dev *mfd);
#endif

static void max17340_lock_write_action(void *data)
{
	max17340_lock_write(data);
}

static int max17340_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct i2c_client *nvm_client, *func_client;
	struct max17340_dev *mfd;
	unsigned int devname;
	char fw_str[MAX17340_FW_VERSION_STR_LEN];
	int ret;

	mfd = devm_kzalloc(dev, sizeof(*mfd), GFP_KERNEL);
	if (!mfd)
		return -ENOMEM;

	mfd->dev = dev;
	mfd->irq = client->irq;
	i2c_set_clientdata(client, mfd);

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
	init_completion(&mfd->mailbox_done);
	mutex_init(&mfd->mailbox_lock);
#endif

	/* FG_RAM regmap (0x36, 16-bit) */
	mfd->regmap = devm_regmap_init_i2c(client, &max17340_regmap_cfg);
	if (IS_ERR(mfd->regmap))
		return dev_err_probe(dev, PTR_ERR(mfd->regmap),
				     "Failed to init FG_RAM regmap\n");

	/* FG_NVM client and regmap (0x0B, 16-bit) */
	nvm_client = i2c_new_dummy_device(client->adapter, MAX17340_ADDR_FG_NVM);
	if (IS_ERR(nvm_client))
		return dev_err_probe(dev, PTR_ERR(nvm_client),
				     "Failed to create NVM client\n");

	ret = devm_add_action_or_reset(dev, max17340_unregister_i2c_client,
				       nvm_client);
	if (ret)
		return ret;

	mfd->regmap_nvm = devm_regmap_init_i2c(nvm_client, &max17340_regmap_cfg);
	if (IS_ERR(mfd->regmap_nvm))
		return dev_err_probe(dev, PTR_ERR(mfd->regmap_nvm),
				     "Failed to init FG_NVM regmap\n");

	/* FUNC client and regmap (0x37, 8-bit) */
	func_client = i2c_new_dummy_device(client->adapter, MAX17340_ADDR_FUNC);
	if (IS_ERR(func_client))
		return dev_err_probe(dev, PTR_ERR(func_client),
				     "Failed to create FUNC client\n");

	ret = devm_add_action_or_reset(dev, max17340_unregister_i2c_client,
				       func_client);
	if (ret)
		return ret;

	mfd->regmap_func = devm_regmap_init_i2c(func_client,
						&max17340_func_regmap_cfg);
	if (IS_ERR(mfd->regmap_func))
		return dev_err_probe(dev, PTR_ERR(mfd->regmap_func),
				     "Failed to init FUNC regmap\n");

	ret = regmap_read(mfd->regmap, MAX17340_DEVNAME, &devname);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read device ID\n");

	dev_info(dev, "MAX17340 detected, DevName=0x%04X\n", devname);

	ret = max17340_get_fw_version_str(mfd, fw_str, sizeof(fw_str));
	if (ret)
		dev_warn(dev, "Failed to read FW version: %d\n", ret);
	else
		dev_info(dev, "%s\n", fw_str);

	/*
	 * DT shunt-resistor-micro-ohms wins. Without it the RSense is read from
	 * the NVM after the model data is loaded, see max17340_init_device().
	 */
	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms", &mfd->rsense);
	if (ret)
		mfd->rsense = 0;

	mfd->model_present = max17340_model_present(dev);
	INIT_WORK(&mfd->model_work, max17340_model_work);
	ret = devm_add_action_or_reset(dev, max17340_cancel_model_work, mfd);
	if (ret)
		return ret;

	ret = max17340_init_device(mfd);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize device\n");

	/* Unlock write protection for runtime register access */
	ret = max17340_unlock_write(mfd);
	if (ret) {
		dev_warn(dev, "Failed to unlock write protection: %d\n", ret);
	} else {
		/* Protect the registers again when the driver is removed */
		ret = devm_add_action_or_reset(dev, max17340_lock_write_action,
					       mfd);
		if (ret)
			return ret;
	}

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
	ret = max17340_init_mailbox_irq(mfd);
	if (ret)
		dev_warn(dev, "Failed to initialize mailbox IRQ: %d\n", ret);
#endif

	if (mfd->irq) {
		ret = devm_request_threaded_irq(dev, mfd->irq, NULL,
						max17340_irq_handler,
						IRQF_ONESHOT,
						"max17340-alert", mfd);
		if (ret)
			dev_warn(dev, "Failed to request IRQ: %d\n", ret);
		else
			mfd->irq_requested = true;
	}

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
	max17340_debugfs_init(mfd);
#endif

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, max17340_cells,
				   ARRAY_SIZE(max17340_cells), NULL, 0, NULL);
	if (ret)
		return ret;

	/* Registered after the children, so it runs before they are removed */
	return devm_add_action_or_reset(dev, max17340_stop_model_work, mfd);
}

/* ========== Sysfs Interface ========== */

static ssize_t fw_version_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct max17340_dev *mfd = dev_get_drvdata(dev);
	char str[MAX17340_FW_VERSION_STR_LEN];
	int ret;

	ret = max17340_get_fw_version_str(mfd, str, sizeof(str));
	if (ret)
		return ret;

	return sysfs_emit(buf, "%s\n", str);
}
static DEVICE_ATTR_RO(fw_version);

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
/*
 * Commands that cannot be undone (OTP burn, lock, RMA state) must not be
 * issued through the debug interface.
 */
static bool max17340_mbox_opcode_blocked(u8 opcode)
{
	switch (opcode) {
	case MAX17340_MBOX_CMD_OTP_SLP_BURN:
	case MAX17340_MBOX_CMD_LOCK:
	case MAX17340_MBOX_CMD_SET_RMA_STATE:
		return true;
	default:
		return false;
	}
}

static ssize_t max17340_mbox_run_cmd(struct max17340_dev *mfd, const char *buf,
				     size_t count)
{
	u8 opcode, args[MAX17340_MBOX_MAX_ARGS];
	int num_args = 0;
	char *input, *token, *cur;
	unsigned long val;
	int ret;

	input = kstrdup(buf, GFP_KERNEL);
	if (!input)
		return -ENOMEM;

	cur = input;

	/* Parse opcode (first token) */
	token = strsep(&cur, " \t\n");
	if (!token || !*token) {
		ret = -EINVAL;
		goto out;
	}

	ret = kstrtoul(token, 0, &val);
	if (ret || val > 0xFF) {
		ret = -EINVAL;
		goto out;
	}
	opcode = val;

	if (max17340_mbox_opcode_blocked(opcode)) {
		dev_warn(mfd->dev, "mailbox opcode 0x%02x is blocked\n", opcode);
		ret = -EPERM;
		goto out;
	}

	/* Parse data arguments */
	while ((token = strsep(&cur, " \t\n")) != NULL) {
		if (!*token)
			continue;

		if (num_args >= MAX17340_MBOX_MAX_ARGS) {
			ret = -EINVAL;
			goto out;
		}

		ret = kstrtoul(token, 0, &val);
		if (ret || val > 0xFF) {
			ret = -EINVAL;
			goto out;
		}
		args[num_args++] = val;
	}

	ret = max17340_mailbox_cmd(mfd, opcode, args, num_args, NULL, 0);
	if (ret)
		goto out;

	ret = count;

out:
	kfree(input);
	return ret;
}

/* @buf must be page aligned for sysfs_emit_at() */
static ssize_t max17340_mbox_format_resp(struct max17340_dev *mfd, char *buf)
{
	u8 resp_buf[1 + MAX17340_MBOX_MAX_ARGS];
	unsigned int resp_len;
	u8 resp_opcode;
	u8 *resp_data;
	int ret, i, len = 0;

	/* Do not read the response while a command is in flight */
	guard(mutex)(&mfd->mailbox_lock);

	/* Response length depends on the last issued opcode */
	ret = max17340_mbox_resp_len(mfd, mfd->pending_opcode, &resp_len);
	if (ret == -EPROTO) {
		len += sysfs_emit_at(buf, len, "Invalid response length\n");
		return len;
	}
	if (ret)
		return ret;

	len += sysfs_emit_at(buf, len, "last opcode: 0x%02x\n", mfd->pending_opcode);
	len += sysfs_emit_at(buf, len, "resp_len: %u (result + %u data bytes)\n",
			     resp_len, resp_len - 1);

	/* Read response opcode + data (only resp_len bytes) */
	ret = regmap_bulk_read(mfd->regmap_func, MAX17340_MBOX_RISCV_RESP_OPCODE,
			       resp_buf, resp_len);
	if (ret)
		return ret;

	resp_opcode = resp_buf[0];
	resp_data = &resp_buf[1];

	len += sysfs_emit_at(buf, len, "resp_opcode: 0x%02x", resp_opcode);

	switch (resp_opcode) {
	case MAX17340_RESP_SUCCESS:
		len += sysfs_emit_at(buf, len, " (SUCCESS)\n");
		break;
	case MAX17340_RESP_NOT_IMPLEMENTED:
		len += sysfs_emit_at(buf, len, " (NOT_IMPLEMENTED)\n");
		break;
	case MAX17340_RESP_FAILURE:
		len += sysfs_emit_at(buf, len, " (FAILURE)\n");
		break;
	default:
		len += sysfs_emit_at(buf, len, "\n");
		break;
	}

	/* Display response data (only valid bytes based on resp_len) */
	{
		int data_len = resp_len - 1;  /* exclude opcode */

		len += sysfs_emit_at(buf, len, "resp[0-7]:   ");
		for (i = 0; i < 8; i++) {
			if (i < data_len)
				len += sysfs_emit_at(buf, len, "%02x ", resp_data[i]);
			else
				len += sysfs_emit_at(buf, len, "-- ");
		}
		len += sysfs_emit_at(buf, len, "\n");

		len += sysfs_emit_at(buf, len, "resp[8-15]:  ");
		for (i = 8; i < 16; i++) {
			if (i < data_len)
				len += sysfs_emit_at(buf, len, "%02x ", resp_data[i]);
			else
				len += sysfs_emit_at(buf, len, "-- ");
		}
		len += sysfs_emit_at(buf, len, "\n");

		len += sysfs_emit_at(buf, len, "resp[16-23]: ");
		for (i = 16; i < 24; i++) {
			if (i < data_len)
				len += sysfs_emit_at(buf, len, "%02x ", resp_data[i]);
			else
				len += sysfs_emit_at(buf, len, "-- ");
		}
		len += sysfs_emit_at(buf, len, "\n");

		len += sysfs_emit_at(buf, len, "resp[24-31]: ");
		for (i = 24; i < 32; i++) {
			if (i < data_len)
				len += sysfs_emit_at(buf, len, "%02x ", resp_data[i]);
			else
				len += sysfs_emit_at(buf, len, "-- ");
		}
		len += sysfs_emit_at(buf, len, "\n");
	}

	return len;
}

static ssize_t max17340_mbox_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct max17340_dev *mfd = file->private_data;
	char *kbuf;
	ssize_t ret;

	if (!count || count > PAGE_SIZE)
		return -EINVAL;

	kbuf = memdup_user_nul(ubuf, count);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	ret = max17340_mbox_run_cmd(mfd, kbuf, count);
	kfree(kbuf);

	return ret;
}

static ssize_t max17340_mbox_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct max17340_dev *mfd = file->private_data;
	char *kbuf;
	ssize_t len;

	kbuf = (char *)get_zeroed_page(GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	len = max17340_mbox_format_resp(mfd, kbuf);
	if (len >= 0)
		len = simple_read_from_buffer(ubuf, count, ppos, kbuf, len);

	free_page((unsigned long)kbuf);

	return len;
}

static const struct file_operations max17340_mbox_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = max17340_mbox_read,
	.write = max17340_mbox_write,
	.llseek = default_llseek,
};

static void max17340_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void max17340_debugfs_init(struct max17340_dev *mfd)
{
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(mfd->dev), NULL);
	debugfs_create_file("mailbox_cmd", 0600, dir, mfd, &max17340_mbox_fops);

	if (devm_add_action_or_reset(mfd->dev, max17340_debugfs_remove, dir))
		dev_warn(mfd->dev, "Failed to register debugfs cleanup\n");
}
#endif /* CONFIG_MFD_MAX17340_MAILBOX */

static struct attribute *max17340_attrs[] = {
	&dev_attr_fw_version.attr,
	NULL,
};
ATTRIBUTE_GROUPS(max17340);

static const struct of_device_id max17340_of_match[] = {
	{ .compatible = "adi,max17340" },
	{ }
};
MODULE_DEVICE_TABLE(of, max17340_of_match);

static const struct i2c_device_id max17340_id[] = {
	{ "max17340" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max17340_id);

static struct i2c_driver max17340_driver = {
	.driver = {
		.name = "max17340",
		.of_match_table = max17340_of_match,
		.dev_groups = max17340_groups,
	},
	.probe = max17340_probe,
	.id_table = max17340_id,
};
module_i2c_driver(max17340_driver);

/*
 * WRITE_PROT takes effect only when the same value is written twice in a row.
 * One regmap sequence holds the regmap lock for both writes, so the IRQ
 * handler and the mailbox cannot access the FUNC registers in between.
 */
static int max17340_write_prot(struct max17340_dev *mfd, unsigned int val)
{
	const struct reg_sequence seq[] = {
		{ MAX17340_WRITE_PROT, val },
		{ MAX17340_WRITE_PROT, val },
	};

	return regmap_multi_reg_write(mfd->regmap_func, seq, ARRAY_SIZE(seq));
}

/**
 * max17340_unlock_write - Unlock write protection
 * @mfd: MAX17340 device
 *
 * Clears the temporary write protection (WRITE_PROT register).
 * Must write twice in a row without accessing other registers.
 * Note: nLOCKCtrl (permanent lock) has priority over WRITE_PROT.
 *
 * Returns 0 on success, negative errno on failure.
 */
int max17340_unlock_write(struct max17340_dev *mfd)
{
	return max17340_write_prot(mfd, 0x00);
}
EXPORT_SYMBOL_GPL(max17340_unlock_write);

/**
 * max17340_lock_write - Lock write protection
 * @mfd: MAX17340 device
 *
 * Sets all write protection bits (WRITE_PROT register).
 * Must write twice in a row without accessing other registers.
 *
 * Returns 0 on success, negative errno on failure.
 */
int max17340_lock_write(struct max17340_dev *mfd)
{
	return max17340_write_prot(mfd, 0xFF);
}
EXPORT_SYMBOL_GPL(max17340_lock_write);

#if IS_ENABLED(CONFIG_MFD_MAX17340_MAILBOX)
/*
 * Mailbox API
 *
 * The mailbox provides communication between the host and internal RISCV
 * firmware. Commands are sent by writing to AP_REQ_OPCODE and arguments
 * to AP_REQ_DATA. The RISCV triggers an interrupt (AP_INT_0 bit 0) when
 * the response is ready.
 */

/**
 * max17340_mailbox_cmd - Send a mailbox command and wait for response
 * @mfd: MAX17340 device
 * @opcode: Command opcode
 * @args: Command arguments (may be NULL if num_args is 0)
 * @num_args: Number of argument bytes (max 32)
 * @resp: Response buffer (may be NULL if num_resp is 0)
 * @num_resp: Number of response bytes to read (max 32)
 *
 * Returns 0 on success, negative errno on failure.
 */
int max17340_mailbox_cmd(struct max17340_dev *mfd, u8 opcode,
			 const u8 *args, int num_args,
			 u8 *resp, int num_resp)
{
	u8 cmd_buf[1 + MAX17340_MBOX_MAX_ARGS];
	unsigned int resp_opcode;
	int ret, i;

	if (num_args > MAX17340_MBOX_MAX_ARGS ||
	    num_resp > MAX17340_MBOX_MAX_RESP)
		return -EINVAL;

	/*
	 * The mailbox registers, the completion and pending_opcode are shared:
	 * serialize the whole transaction (request, wait and response read).
	 */
	guard(mutex)(&mfd->mailbox_lock);

	/* Build args buffer (padded to 32 bytes) */
	for (i = 0; i < num_args; i++)
		cmd_buf[i] = args[i];
	for (i = num_args; i < MAX17340_MBOX_MAX_ARGS; i++)
		cmd_buf[i] = 0x00;

	/* Step 1: Write parameters to AP_DATAOUT1~32 (0x22~0x41) */
	ret = regmap_bulk_write(mfd->regmap_func, MAX17340_MBOX_AP_REQ_DATA,
				cmd_buf, MAX17340_MBOX_MAX_ARGS);
	if (ret)
		return ret;

	/* Step 2: Write length to AP_DATAOUT_M1 (0x20): 1 + parameter_count */
	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_AP_REQ_LEN,
			   1 + num_args);
	if (ret)
		return ret;

	/* Reset completion before sending command */
	reinit_completion(&mfd->mailbox_done);

	/* Step 3: Write opcode to AP_DATAOUT0 (0x21) - triggers mbox_irq */
	ret = regmap_write(mfd->regmap_func, MAX17340_MBOX_AP_REQ_OPCODE, opcode);
	if (ret)
		return ret;

	/* Remember the issued opcode: it selects the response length when reading back */
	mfd->pending_opcode = opcode;

	/* Wait for completion via IRQ handler */
	if (MAX17340_MBOX_CMD_NO_INT(opcode)) {
		/* RAM_CODE_EXEC has no completion interrupt, just delay */
		usleep_range(10000, 20000);
	} else {
		unsigned long timeout;

		timeout = wait_for_completion_timeout(&mfd->mailbox_done,
						      msecs_to_jiffies(MAX17340_MBOX_TIMEOUT_MS));
		if (!timeout) {
			/*
			 * An unsupported opcode returns NOT_IMPLEMENTED in
			 * AP_DATAIN0 (0x51) but does not raise an interrupt.
			 */
			if (!regmap_read(mfd->regmap_func,
					 MAX17340_MBOX_RISCV_RESP_OPCODE,
					 &resp_opcode) &&
			    resp_opcode == MAX17340_RESP_NOT_IMPLEMENTED) {
				dev_err(mfd->dev, "Mailbox opcode 0x%02x not implemented\n",
					opcode);
				return -EOPNOTSUPP;
			}
			dev_err(mfd->dev, "Mailbox timeout for opcode 0x%02x\n", opcode);
			return -ETIMEDOUT;
		}
	}

	{
		unsigned int resp_len;
		u8 resp_buf[1 + MAX17340_MBOX_MAX_RESP];

		ret = max17340_mbox_resp_len(mfd, opcode, &resp_len);
		if (ret)
			return ret;

		/* Read response opcode + data (only resp_len bytes) */
		ret = regmap_bulk_read(mfd->regmap_func, MAX17340_MBOX_RISCV_RESP_OPCODE,
				       resp_buf, resp_len);
		if (ret)
			return ret;

		resp_opcode = resp_buf[0];

		if (resp_opcode == MAX17340_RESP_NOT_IMPLEMENTED) {
			dev_err(mfd->dev, "Mailbox opcode 0x%02x not implemented\n", opcode);
			return -EOPNOTSUPP;
		}

		if (resp_opcode == MAX17340_RESP_FAILURE) {
			dev_err(mfd->dev, "Mailbox opcode 0x%02x failed\n", opcode);
			return -EIO;
		}

		if (MAX17340_MBOX_CMD_IS_ECDSA(opcode)) {
			if (resp_opcode != MAX17340_RESP_ECDSA_SUCCESS) {
				dev_err(mfd->dev, "Mailbox ECDSA opcode 0x%02x failed, response 0x%02x\n",
					opcode, resp_opcode);
				return -EPROTO;
			}
		} else {
			if (resp_opcode != MAX17340_RESP_SUCCESS) {
				dev_err(mfd->dev, "Mailbox opcode 0x%02x unknown response 0x%02x\n",
					opcode, resp_opcode);
				return -EPROTO;
			}
		}

		/* Copy response data (only what was actually received) */
		if (num_resp > (int)(resp_len - 1)) {
			dev_warn(mfd->dev, "Requested %d resp bytes but only %u available\n",
				 num_resp, resp_len - 1);
			num_resp = resp_len - 1;
		}
		for (i = 0; i < num_resp; i++)
			resp[i] = resp_buf[1 + i];
	}

	return 0;
}
EXPORT_SYMBOL_GPL(max17340_mailbox_cmd);

/**
 * max17340_mailbox_read_fw_version - Read firmware version
 * @mfd: MAX17340 device
 * @major: Firmware major version
 * @minor: Firmware minor version
 *
 * Returns 0 on success, negative errno on failure.
 */
int max17340_mailbox_read_fw_version(struct max17340_dev *mfd,
				     u8 *major, u8 *minor)
{
	unsigned int val;
	int ret;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_FW_REV, &val);
	if (ret)
		return ret;
	*major = val;

	ret = regmap_read(mfd->regmap_func, MAX17340_MBOX_FW_SUB_REV, &val);
	if (ret)
		return ret;
	*minor = val;

	return 0;
}
EXPORT_SYMBOL_GPL(max17340_mailbox_read_fw_version);
#endif /* CONFIG_MFD_MAX17340_MAILBOX */

MODULE_DESCRIPTION("Analog Devices MAX17340 MFD Core Driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Joan Na <joan.na@analog.com>");
