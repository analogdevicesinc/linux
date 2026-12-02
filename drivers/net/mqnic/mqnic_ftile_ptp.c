// SPDX-License-Identifier: BSD-2-Clause-Views
/*
 * Copyright (c) 2026 Analog Devices, Inc.
 */

/*
 * PTP client flow (UG 683023 4.4.3) of the F-tile Ethernet Hard IP, FGT, for
 * the modes in ftile_modes[]. Port of the eth_f example design's
 * hwtest/altera/ptp/ptp_fw.tcl and ptp_vl_calc.tcl (Quartus 25.3).
 *
 * The Agilex 5 GTS Ethernet Hard IP at 10GE-1 (UG 817676 15.4.2) runs the
 * same flow as the F-tile 10G mode on the same soft PTP registers; only its
 * MAC and PCS registers are elsewhere (gts_regs, from the GTS example
 * design's ptp_fw.tcl, Quartus 26.1.0).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include "mqnic.h"

#define FTILE_MAX_PL			4
#define FTILE_MAX_FL			4
#define FTILE_MAX_VL			20
#define FTILE_TX_PMA_DELAY_UI		79
#define FTILE_RX_PMA_DELAY_UI		88
#define FTILE_TAM_CNT_MIN		6
#define FTILE_TAM_CNT_MAX		32768
#define FTILE_BILLION_NS_FNS		0x3B9ACA000000ull
#define FTILE_UI_TRIES			1000

#define FTILE_TX_TAM_ADJUST		0x800
#define FTILE_RX_TAM_ADJUST		0x804
#define FTILE_REF_LANE			0x80C
#define FTILE_TX_USER_CFG		0x814
#define FTILE_RX_USER_CFG		0x818
#define FTILE_TAM_SNAPSHOT		0x81C
#define FTILE_TX_TAM_INFO0		0x820
#define FTILE_TX_TAM_INFO1		0x824
#define FTILE_RX_TAM_INFO0		0x828
#define FTILE_RX_TAM_INFO1		0x82C
#define FTILE_PTP_STATUS		0x830
#define FTILE_TX_CONSTDELAY		0x8F0
#define FTILE_RX_CONSTDELAY		0x8F4
#define FTILE_TX_OFFSET(pl)		(0x900 + (pl) * 32)
#define FTILE_RX_OFFSET(pl)		(0x904 + (pl) * 32)
#define FTILE_TX_TIME(pl)		(0x908 + (pl) * 32)
#define FTILE_RX_TIME(pl)		(0x90C + (pl) * 32)
#define FTILE_TX_WIREDELAY(pl)		(0x910 + (pl) * 32)
#define FTILE_RX_WIREDELAY(pl)		(0x914 + (pl) * 32)

/* relative to ftile_mode.ehip, F-tile only */
#define FTILE_PCS_VL_DATA_LO(vl)	(0x114 + (vl) * 4)
#define FTILE_PCS_VL_DATA_HI(vl)	(0x164 + (vl) * 4)
#define FTILE_PCS_TX_VL_OFFSET		0x2F4
#define FTILE_PCS_RX_VL_OFFSET		0x358

/* relative to ftile_mode.fec_base */
#define FTILE_FEC_LANE_RX_STAT		0x154
#define FTILE_FEC_AGGR_RX_STAT		0x160
#define FTILE_FEC_RX_CW_POS(fl)		(0x174 + (fl) * 0x200)

/* relative to fp->xcvr */
#define FTILE_XCVR_LANE(pl)		((pl) * 0x100000)
#define FTILE_XCVR_RX_LAT_ASYNC0	0xF0028
#define FTILE_XCVR_CURR_LANE		0xFFFFC
#define FTILE_XCVR_TOP_LANE		15

#define FTILE_RS528_CW_ADJ		0x5280
#define FTILE_CW_ROLLOVER		0x4E20
#define FTILE_RS528_VL_UI		66
#define FTILE_APULSE_ROLLOVER		0x01F40000
#define FTILE_AM_COUNT			81920

#define FTILE_REF_LANE_TX		GENMASK(2, 0)
#define FTILE_REF_LANE_RX		GENMASK(5, 3)
#define FTILE_XCVR_PULSE_ADJ		GENMASK(17, 0)
#define FTILE_RX_USER_CFG_PULSE_ADJ	BIT(1)

#define FTILE_PTP_TX_OFFSET_VALID	BIT(0)
#define FTILE_PTP_RX_OFFSET_VALID	BIT(1)
#define FTILE_PTP_TX_READY		BIT(2)
#define FTILE_PTP_RX_READY		BIT(3)

#define FTILE_PTP_CHECK_MS		200
#define FTILE_PTP_SETTLE_US		5000
#define FTILE_PTP_REPORT_S		10

/* MAC and PCS registers of the flow, relative to ftile_mode.ehip */
struct ftile_regs {
	const char *name;
	u32 size;
	u32 pcs_rx_status;
	u32 pcs_rx_bitslip;
	u32 mac_tx_extra_lat;
	u32 mac_tx_ptp_ui;
	u32 mac_rx_extra_lat;
	u32 mac_rx_ptp_ui;
};

static const struct ftile_regs ftile_regs = {
	.name = "F-tile",
	.size = 0x400,
	.pcs_rx_status = 0x084,
	.pcs_rx_bitslip = 0x110,
	.mac_tx_extra_lat = 0x2E0,
	.mac_tx_ptp_ui = 0x2E4,
	.mac_rx_extra_lat = 0x344,
	.mac_rx_ptp_ui = 0x348,
};

/* the GTS MAC at 0x50000 and PCS at 0x60000 */
static const struct ftile_regs gts_regs = {
	.name = "GTS",
	.size = 0x10200,
	.pcs_rx_status = 0x10084,
	.pcs_rx_bitslip = 0x10110,
	.mac_tx_extra_lat = 0x0E0,
	.mac_tx_ptp_ui = 0x0E4,
	.mac_rx_extra_lat = 0x0FC,
	.mac_rx_ptp_ui = 0x100,
};

struct ftile_mode {
	u32 rate;
	u32 fec;
	u8 pl;
	u8 fl;
	u8 vl;
	u64 ui;
	u32 tx_tam_interval;
	u32 rx_tam_interval;
	u32 ehip;
	u32 fec_base;
	const struct ftile_regs *regs;
};

/*
 * UI and TAM intervals (whole IP, per PL = interval / pl) as in ptp_fw.tcl
 * determine_ui and measure_{tx,rx}_ui; EHIP and FEC bases of the eth_f CSR map.
 */
static const struct ftile_mode ftile_modes[] = {
	{  10,   0, 1, 1,  1, 0x018D3019,  5406720,   168960, 0x1000,      0, &ftile_regs },
	{  25,   0, 1, 1,  1, 0x009EE00A,  5406720,   168960, 0x1000,      0, &ftile_regs },
	{  25, 528, 1, 1,  1, 0x009EE00A,  5406720,  5406720, 0x1000, 0x6000, &ftile_regs },
	{ 100,   0, 4, 4, 20, 0x009EE00A, 21626880, 21626880, 0x3000,      0, &ftile_regs },
	{ 100, 528, 4, 4, 20, 0x009EE00A, 21626880, 21626880, 0x3000, 0x6600, &ftile_regs },
};

static const struct ftile_mode gts_mode = {
	.rate = 10, .fec = 0, .pl = 1, .fl = 1, .vl = 1, .ui = 0x018D3019,
	.tx_tam_interval = 5406720, .rx_tam_interval = 168960,
	.ehip = 0x50000, .fec_base = 0, .regs = &gts_regs,
};

struct mqnic_ftile_ptp_dir {
	const char *name;
	u32 ready;
	int (*init)(struct mqnic_ftile_ptp *fp);
	bool failing;
	unsigned long last_report;
};

struct mqnic_ftile_ptp {
	struct device *dev;
	u8 __iomem *regs;
	u8 __iomem *xcvr;
	const struct ftile_mode *mode;

	/* read from the bitstream, see ftile_read_routing_adj() */
	s32 tx_routing_adj_fs[FTILE_MAX_PL];
	s32 rx_routing_adj_fs[FTILE_MAX_PL];
	s32 tx_ext_delay_ps[FTILE_MAX_PL];
	s32 rx_ext_delay_ps[FTILE_MAX_PL];

	struct mqnic_ftile_ptp_dir tx;
	struct mqnic_ftile_ptp_dir rx;
	struct delayed_work work;
};

struct mqnic_ftile_tam {
	u64 tam;
	u32 cnt;
	bool valid;
};

static const struct ftile_mode *ftile_find_mode(u32 rate, u32 fec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ftile_modes); i++)
		if (ftile_modes[i].rate == rate && ftile_modes[i].fec == fec)
			return &ftile_modes[i];
	return NULL;
}

/* the FEC block has one 0x200 window per FEC lane */
static u32 ftile_eth_min_size(const struct ftile_mode *m)
{
	return max(m->ehip + m->regs->size, m->fec ? m->fec_base + m->fl * 0x200 : 0);
}

static int ftile_expand_lanes(const s32 *v, int n, int pl, s32 *out)
{
	int i;

	if (pl < 1 || pl > FTILE_MAX_PL || (n != 1 && n != pl))
		return -EINVAL;
	for (i = 0; i < pl; i++)
		out[i] = v[n == 1 ? 0 : i];
	return 0;
}

static u32 ftile_rd(struct mqnic_ftile_ptp *fp, u32 reg)
{
	return ioread32(fp->regs + reg);
}

static void ftile_wr(struct mqnic_ftile_ptp *fp, u32 reg, u32 val)
{
	iowrite32(val, fp->regs + reg);
}

static int ftile_wait_bit(struct mqnic_ftile_ptp *fp, u32 reg, u32 mask)
{
	u32 val;

	return readl_poll_timeout(fp->regs + reg, val, val & mask, 10000, 1000000);
}

/* {N ns, 16 fns} fixed point, truncated toward zero like Tcl int() */
static s64 ftile_ps_to_fns(s32 ps)
{
	return div_s64((s64)ps * 65536, 1000);
}

static s64 ftile_fs_to_fns(s32 fs)
{
	return div_s64((s64)fs * 65536, 1000000);
}

static u32 ftile_sign_mag(u32 v)
{
	return (v >> 31) ? 0u - (v & 0x7FFFFFFF) : (v & 0x7FFFFFFF);
}

/* UI is {4 ns, 28 fns}; delays are {N ns, 16 fns} */
static u32 ftile_ui_to_fns(const struct ftile_mode *m, u64 ui_count, u64 mask)
{
	return (u32)(((ui_count * m->ui) & mask) >> 12);
}

static struct mqnic_ftile_tam ftile_snapshot(struct mqnic_ftile_ptp *fp, u32 req,
					     u32 info0, u32 info1)
{
	struct mqnic_ftile_tam t;
	u32 lo, hi;

	ftile_wr(fp, FTILE_TAM_SNAPSHOT, req);
	lo = ftile_rd(fp, info0);
	hi = ftile_rd(fp, info1);
	t.tam = ((u64)(hi & 0xFFFF) << 32) | lo;
	t.cnt = (hi & 0x7FFF0000) >> 16;
	t.valid = hi >> 31;
	return t;
}

static int ftile_measure_ui(struct mqnic_ftile_ptp *fp, u32 req, u32 info0, u32 info1,
			    u64 interval, u32 ui_reg)
{
	struct mqnic_ftile_tam t0, tn;
	u64 tam_delta;
	u32 delta;
	int tries = 0;

	/* ptp_fw.tcl spins forever on an invalid TAM (e.g. a reset mid-flow); bound it */
	for (;;) {
		do {
			if (++tries > FTILE_UI_TRIES)
				return -ETIMEDOUT;
			t0 = ftile_snapshot(fp, req, info0, info1);
			if (!t0.valid)
				usleep_range(1000, 2000);
		} while (!t0.valid);
		usleep_range(5000, 6000);
		tn = ftile_snapshot(fp, req, info0, info1);
		delta = tn.cnt > t0.cnt ? tn.cnt - t0.cnt : tn.cnt + FTILE_TAM_CNT_MAX - t0.cnt;
		if (tn.valid && delta <= FTILE_TAM_CNT_MAX && delta >= FTILE_TAM_CNT_MIN)
			break;
	}
	tam_delta = tn.tam > t0.tam ? tn.tam - t0.tam : tn.tam + FTILE_BILLION_NS_FNS - t0.tam;
	ftile_wr(fp, ui_reg, (u32)div64_u64(tam_delta << 12, (u64)delta * interval));
	return 0;
}

/*
 * ptp_fw.tcl means to add the correction to a lane time that wrapped, but
 * sets a variable named after the time instead.
 */
static void ftile_fix_wrap(u64 *t, int n)
{
	u64 top = t[0];
	int i;

	for (i = 1; i < n; i++)
		top = max(top, t[i]);
	for (i = 0; i < n; i++)
		if (top - t[i] > FTILE_APULSE_ROLLOVER)
			t[i] += ((top >> 24) & 0xF) == 0xF ? 0x10000000 : 0x0A000000;
}

/*
 * ptp_max_ref_ln: a time with any bit from 31 up ranks below one without.
 * RX times are Tcl's 64-bit two's complement, and the running maximum is
 * truncated to 32 bits once replaced, as in the Tcl.
 */
static int ftile_max_ref_ln(const u64 *t, int n)
{
	u64 top = t[0];
	int ref = 0, i;

	for (i = 1; i < n; i++) {
		bool neg = t[i] >> 31, top_neg = top >> 31;

		if (neg != top_neg ? top_neg : t[i] > top) {
			ref = i;
			top = t[i] & 0xFFFFFFFF;
		}
	}
	return ref;
}

static u64 ftile_vl_offset_ui(const struct ftile_mode *m, u32 vl, bool rx)
{
	if (rx && !m->fec)
		return 2;
	return (u64)(vl / m->pl) * (m->fec ? FTILE_RS528_VL_UI : 1);
}

static void ftile_wr_vl_offsets(struct mqnic_ftile_ptp *fp, u32 reg, bool rx)
{
	const struct ftile_mode *m = fp->mode;
	u32 vl;

	for (vl = 0; vl < m->vl; vl++)
		ftile_wr(fp, m->ehip + reg + vl * 4,
			 ftile_ui_to_fns(m, ftile_vl_offset_ui(m, vl, rx), 0xFFFFFFFFFFFull));
}

static int ftile_tx_init(struct mqnic_ftile_ptp *fp)
{
	const struct ftile_mode *m = fp->mode;
	u32 c, o[FTILE_MAX_PL], w[FTILE_MAX_PL], tam, extra;
	u64 t[FTILE_MAX_PL];
	int ret, pl, ref;

	ret = ftile_wait_bit(fp, FTILE_PTP_STATUS, FTILE_PTP_TX_OFFSET_VALID);
	if (ret)
		return ret;

	c = ftile_rd(fp, FTILE_TX_CONSTDELAY);
	for (pl = 0; pl < m->pl; pl++) {
		o[pl] = ftile_rd(fp, FTILE_TX_OFFSET(pl));
		w[pl] = ftile_rd(fp, FTILE_TX_WIREDELAY(pl)) & 0xFFFFF;
		t[pl] = ftile_rd(fp, FTILE_TX_TIME(pl)) & 0x1FFFFFFF;
	}

	/*
	 * ptp_fw.tcl subtracts the 32-bit two's complement of a negative
	 * routing adjust here, adding |adj|; it is added signed, as in tam.
	 */
	ftile_fix_wrap(t, m->pl);
	for (pl = 0; pl < m->pl; pl++)
		t[pl] = (u32)(t[pl] + ftile_sign_mag(o[pl]) - w[pl] +
			      ftile_fs_to_fns(fp->tx_routing_adj_fs[pl]));
	ref = ftile_max_ref_ln(t, m->pl);

	tam = ftile_sign_mag(c) + ftile_sign_mag(o[ref]) - w[ref] +
	      ftile_fs_to_fns(fp->tx_routing_adj_fs[ref]);
	extra = (ftile_ui_to_fns(m, FTILE_TX_PMA_DELAY_UI, 0x7FFFFFFFFFFull) +
		 ftile_ps_to_fns(fp->tx_ext_delay_ps[ref])) & 0x7FFFFFFF;

	/*
	 * ptp_fw.tcl ORs the lane into REF_LANE once after reset; this flow
	 * re-runs and the lane may change, so the field is cleared first.
	 */
	ftile_wr(fp, FTILE_REF_LANE,
		 u32_replace_bits(ftile_rd(fp, FTILE_REF_LANE), ref, FTILE_REF_LANE_TX));
	if (m->vl > 1)
		ftile_wr_vl_offsets(fp, FTILE_PCS_TX_VL_OFFSET, false);
	ftile_wr(fp, m->ehip + m->regs->mac_tx_extra_lat, extra);
	ftile_wr(fp, FTILE_TX_TAM_ADJUST, tam);
	ftile_wr(fp, FTILE_TX_USER_CFG, ftile_rd(fp, FTILE_TX_USER_CFG) | 1);

	ret = ftile_measure_ui(fp, 1, FTILE_TX_TAM_INFO0, FTILE_TX_TAM_INFO1,
			       m->tx_tam_interval / m->pl, m->ehip + m->regs->mac_tx_ptp_ui);
	if (ret)
		return ret;
	return ftile_wait_bit(fp, FTILE_PTP_STATUS, FTILE_PTP_TX_READY);
}

static bool ftile_rx_link_up(struct mqnic_ftile_ptp *fp)
{
	const struct ftile_mode *m = fp->mode;

	if (m->fec && m->fl == 1) {
		if (ftile_rd(fp, m->fec_base + FTILE_FEC_LANE_RX_STAT) & BIT(1))
			return false;
	} else if (m->fec) {
		return !(ftile_rd(fp, m->fec_base + FTILE_FEC_AGGR_RX_STAT) & BIT(0));
	}
	return ftile_rd(fp, m->ehip + m->regs->pcs_rx_status) & BIT(0);
}

static u32 ftile_init_pl(struct mqnic_ftile_ptp *fp)
{
	return FTILE_XCVR_TOP_LANE - ioread32(fp->xcvr + FTILE_XCVR_CURR_LANE);
}

static u8 __iomem *ftile_xcvr_rx_lat(struct mqnic_ftile_ptp *fp, u32 pl, u32 init_pl)
{
	return fp->xcvr + FTILE_XCVR_LANE(pl) + FTILE_XCVR_RX_LAT_ASYNC0 -
	       ((pl + init_pl) % 4) * 8;
}

static void ftile_rx_fec_cw_pos(struct mqnic_ftile_ptp *fp, u32 init_pl, u32 *adj, u8 *adj_sign)
{
	const struct ftile_mode *m = fp->mode;
	u32 map = m->fl / m->pl;
	u32 cw[FTILE_MAX_FL];
	u32 pl, fl, fm;
	u8 __iomem *r;

	for (pl = 0; pl < m->pl; pl++) {
		r = ftile_xcvr_rx_lat(fp, pl, init_pl);
		iowrite32(u32_replace_bits(ioread32(r), 0, FTILE_XCVR_PULSE_ADJ), r);
	}

	for (fl = 0; fl < m->fl; fl++)
		cw[fl] = ftile_rd(fp, m->fec_base + FTILE_FEC_RX_CW_POS(fl)) & 0x7FFF;

	/* codeword position rollover between FEC lanes of one PMA lane */
	for (fl = 0; fl < m->fl; fl++) {
		fm = fl - fl % map;
		if (cw[fl] >= cw[fm] && cw[fl] - cw[fm] > FTILE_CW_ROLLOVER) {
			adj[fl] = FTILE_RS528_CW_ADJ - cw[fl];
			adj_sign[fl] = 1;
		} else if (cw[fm] > cw[fl] && cw[fm] - cw[fl] > FTILE_CW_ROLLOVER) {
			adj[fl] = FTILE_RS528_CW_ADJ + cw[fl];
			adj_sign[fl] = 0;
		} else {
			adj[fl] = cw[fl];
			adj_sign[fl] = 0;
		}
	}

	for (pl = 0; pl < m->pl; pl++) {
		r = ftile_xcvr_rx_lat(fp, pl, init_pl);
		iowrite32(u32_replace_bits(ioread32(r), adj[pl * map], FTILE_XCVR_PULSE_ADJ), r);
	}

	ftile_wr(fp, FTILE_RX_USER_CFG,
		 ftile_rd(fp, FTILE_RX_USER_CFG) | FTILE_RX_USER_CFG_PULSE_ADJ);
}

static u32 ftile_rx_fec_spulse(const struct ftile_mode *m, const u32 *adj, const u8 *adj_sign,
			       u32 fl, u8 *sign)
{
	u32 map = m->fl / m->pl;
	u32 fm = fl - fl % map;
	u32 val0 = adj[fm] & 0x1F;
	s64 n;

	if (adj_sign[fl]) {
		*sign = 1;
		/* 0x5280 - cw_pos, negative when cw_pos > 0x5280 */
		n = (s32)adj[fl];
	} else if (adj[fl] + val0 > adj[fm]) {
		*sign = 0;
		n = adj[fl] - adj[fm] + val0;
	} else {
		*sign = 1;
		n = adj[fm] - adj[fl] - val0;
	}
	return ftile_ui_to_fns(m, (u64)n * map, 0x7FFFFFFFFFFull);
}

/*
 * ptp_vl_calc.tcl gen_vl_data and calc_vl_offset at 100G: the AM position of
 * one VL, in UI. A ba_pos above 21 can make it negative; like Intel, only its
 * low 32 bits are kept.
 */
static int ftile_vl_decode(u64 raw, u8 *local_vl, u8 *local_pl, u32 *final_offset)
{
	static const u8 gb3366[4] = { 0, 0, 33, 33 };
	/* [gb_66_110 occupancy bit 2][gb_state] */
	static const u8 gb66110[2][8] = {
		{   0, 66,  22, 88,  44 },
		{ 110, 66, 132, 88, 154 },
	};
	static const u8 am_detect[8] = { 44, 66, 22, 44, 0, 22 };
	u32 blk_align = (raw >> 45) & 0x3;
	s32 ba = 21 - (s32)((raw >> 5) & 0x1F);
	u32 am_count, spare;
	s32 fo;

	*local_vl = (raw >> 24) & 0x1F;
	*local_pl = (raw >> 37) & 0x3;
	if (*local_vl >= FTILE_MAX_VL)
		return -EINVAL;

	/*
	 * ptp_vl_calc.tcl means to mask spare to its low 2 bits, but sets a
	 * variable named after its value instead; the mask is applied here.
	 */
	spare = (raw >> 29) & 0x3;
	am_count = (raw >> 10) & 0x3FFF;
	if (blk_align)
		ba += 22;
	if (blk_align == 3)
		ba += 22;

	fo = gb3366[(raw >> 54) & 0x3] + gb66110[(raw >> 53) & 0x1][raw & 0x7] +
	     5 * (ba + am_detect[(raw >> 48) & 0x7]) +
	     5 * 66 * (s32)((spare << 2) | am_count) - *local_vl % 5;
	if (fo > FTILE_AM_COUNT * 66)
		fo -= FTILE_AM_COUNT * 66;
	*final_offset = (u32)fo;
	return 0;
}

/* sync-pulse offset and local PL of each VL, indexed by local VL */
static int ftile_rx_vl_spulse(struct mqnic_ftile_ptp *fp, u64 *spulse, u8 *vl_pl)
{
	const struct ftile_mode *m = fp->mode;
	u32 i, fo, seen = 0;
	u8 vl, pl;
	u64 raw;
	int ret;

	for (i = 0; i < m->vl; i++) {
		raw = ftile_rd(fp, m->ehip + FTILE_PCS_VL_DATA_LO(i)) |
		      (u64)ftile_rd(fp, m->ehip + FTILE_PCS_VL_DATA_HI(i)) << 32;
		ret = ftile_vl_decode(raw, &vl, &pl, &fo);
		if (ret)
			return ret;
		seen |= BIT(vl);
		vl_pl[vl] = pl;
		spulse[vl] = (((s64)FTILE_AM_COUNT * 66 - fo) * (s64)m->ui) >> 12;
	}

	/* m->vl words: a duplicate VL leaves another one undecoded */
	return seen == GENMASK(m->vl - 1, 0) ? 0 : -EINVAL;
}

static int ftile_rx_init(struct mqnic_ftile_ptp *fp)
{
	const struct ftile_mode *m = fp->mode;
	u32 adj[FTILE_MAX_FL], c, o[FTILE_MAX_PL], w[FTILE_MAX_PL];
	u32 map = m->fl / m->pl, bs, slip, tam, extra;
	u8 adj_sign[FTILE_MAX_FL], spulse_sign[FTILE_MAX_VL] = { 0 }, lane_pl[FTILE_MAX_VL] = { 0 };
	u64 t[FTILE_MAX_PL], spulse[FTILE_MAX_VL], at[FTILE_MAX_VL];
	int ret, pl, ln, n = 1, ref = 0, ref_pl;

	if (!ftile_rx_link_up(fp))
		return -ENOLINK;
	if (m->fec)
		ftile_rx_fec_cw_pos(fp, ftile_init_pl(fp), adj, adj_sign);
	ret = ftile_wait_bit(fp, FTILE_PTP_STATUS, FTILE_PTP_RX_OFFSET_VALID);
	if (ret)
		return ret;

	c = ftile_rd(fp, FTILE_RX_CONSTDELAY);
	for (pl = 0; pl < m->pl; pl++) {
		o[pl] = ftile_rd(fp, FTILE_RX_OFFSET(pl));
		w[pl] = ftile_rd(fp, FTILE_RX_WIREDELAY(pl)) & 0xFFFFF;
		t[pl] = ftile_rd(fp, FTILE_RX_TIME(pl)) & 0x1FFFFFFF;
	}

	if (m->fec) {
		n = m->fl;
		for (ln = 0; ln < n; ln++) {
			spulse[ln] = ftile_rx_fec_spulse(m, adj, adj_sign, ln, &spulse_sign[ln]);
			lane_pl[ln] = ln / map;
		}
	} else if (m->vl > 1) {
		n = m->vl;
		ret = ftile_rx_vl_spulse(fp, spulse, lane_pl);
		if (ret)
			return ret;
	} else {
		bs = ftile_rd(fp, m->ehip + m->regs->pcs_rx_bitslip);
		slip = (bs & 0x7F) + ((bs >> 7) == 1 ? 33 : 0);
		spulse[0] = ftile_ui_to_fns(m, slip, 0x7FFFFFFFFull);
	}

	/* reference lane: an FEC lane, or a VL without FEC */
	if (m->pl > 1) {
		ftile_fix_wrap(t, m->pl);
		for (ln = 0; ln < n; ln++) {
			pl = lane_pl[ln];
			at[ln] = t[pl] + (s32)ftile_sign_mag(o[pl]) - w[pl] +
				 (spulse_sign[ln] ? -spulse[ln] : spulse[ln]) +
				 ftile_fs_to_fns(fp->rx_routing_adj_fs[pl]);
		}
		ref = ftile_max_ref_ln(at, n);
	}
	ref_pl = lane_pl[ref];

	tam = ftile_sign_mag(c) + ftile_sign_mag(o[ref_pl]) - w[ref_pl] +
	      (u32)(spulse_sign[ref] ? -spulse[ref] : spulse[ref]) +
	      ftile_fs_to_fns(fp->rx_routing_adj_fs[ref_pl]);
	extra = (ftile_ui_to_fns(m, FTILE_RX_PMA_DELAY_UI, 0x7FFFFFFFFFFull) +
		 ftile_ps_to_fns(fp->rx_ext_delay_ps[ref_pl])) | 0x80000000;

	ftile_wr(fp, FTILE_REF_LANE,
		 u32_replace_bits(ftile_rd(fp, FTILE_REF_LANE), ref_pl, FTILE_REF_LANE_RX));
	if (m->vl > 1)
		ftile_wr_vl_offsets(fp, FTILE_PCS_RX_VL_OFFSET, true);
	ftile_wr(fp, m->ehip + m->regs->mac_rx_extra_lat, extra);
	ftile_wr(fp, FTILE_RX_TAM_ADJUST, tam);
	ftile_wr(fp, FTILE_RX_USER_CFG, ftile_rd(fp, FTILE_RX_USER_CFG) | 1);

	ret = ftile_measure_ui(fp, 2, FTILE_RX_TAM_INFO0, FTILE_RX_TAM_INFO1,
			       m->rx_tam_interval / m->pl, m->ehip + m->regs->mac_rx_ptp_ui);
	if (ret)
		return ret;
	return ftile_wait_bit(fp, FTILE_PTP_STATUS, FTILE_PTP_RX_READY);
}

static void mqnic_ftile_ptp_check(struct mqnic_ftile_ptp *fp, struct mqnic_ftile_ptp_dir *d)
{
	const char *ip = fp->mode->regs->name;
	u32 val;
	int ret;

	if (ftile_rd(fp, FTILE_PTP_STATUS) & d->ready)
		return;

	/*
	 * After a ToD valid drop the MAC sets ptp_ready again by itself; only a
	 * reset or link loss needs the user flow.
	 */
	if (!readl_poll_timeout(fp->regs + FTILE_PTP_STATUS, val, val & d->ready,
				1000, FTILE_PTP_SETTLE_US))
		return;

	ret = d->init(fp);
	if (!ret) {
		dev_info(fp->dev, "%s %s PTP calibrated", ip, d->name);
		d->failing = false;
		return;
	}
	if (ret == -ENOLINK)
		return;

	if (!d->failing || time_after_eq(jiffies, d->last_report + FTILE_PTP_REPORT_S * HZ)) {
		dev_warn(fp->dev, "%s %s PTP calibration failed, retrying", ip, d->name);
		d->last_report = jiffies;
	}
	d->failing = true;
}

/*
 * UG 683023 4.4.3, UG 817676 15.4.2: the TX flow is redone after a TX reset,
 * the RX flow after an RX reset or link loss.
 */
static void mqnic_ftile_ptp_work(struct work_struct *work)
{
	struct mqnic_ftile_ptp *fp = container_of(to_delayed_work(work),
						  struct mqnic_ftile_ptp, work);

	mqnic_ftile_ptp_check(fp, &fp->tx);
	mqnic_ftile_ptp_check(fp, &fp->rx);

	queue_delayed_work(system_long_wq, &fp->work, msecs_to_jiffies(FTILE_PTP_CHECK_MS));
}

static int ftile_read_u32(struct mqnic_ftile_ptp *fp, const char *prop, u32 *out)
{
	struct device_node *np = fp->dev->of_node;

	if (!of_property_present(np, prop))
		return 0;

	if (of_property_read_u32(np, prop, out)) {
		dev_err(fp->dev, "Invalid property \"%s\"", prop);
		return -EINVAL;
	}
	return 0;
}

static int ftile_read_lanes(struct mqnic_ftile_ptp *fp, const char *prop, s32 *out)
{
	struct device_node *np = fp->dev->of_node;
	s32 v[FTILE_MAX_PL];
	int n;

	if (!of_property_present(np, prop))
		return 0;

	n = of_property_count_u32_elems(np, prop);
	if (n < 0) {
		dev_err(fp->dev, "Invalid property \"%s\"", prop);
		return -EINVAL;
	}
	if (!n || n > FTILE_MAX_PL || of_property_read_u32_array(np, prop, (u32 *)v, n) ||
	    ftile_expand_lanes(v, n, fp->mode->pl, out)) {
		dev_err(fp->dev, "Invalid property \"%s\": %d values for %u lanes",
			prop, n, fp->mode->pl);
		return -EINVAL;
	}
	return 0;
}

static void ftile_lanes_str(char *buf, size_t size, const s32 *v, unsigned int pl)
{
	size_t len = 0;
	unsigned int i;

	for (i = 0; i < pl; i++)
		len += scnprintf(buf + len, size - len, "%s%d", i ? " " : "", v[i]);
}

static void ftile_print_delays(struct mqnic_ftile_ptp *fp)
{
	char tx_adj[FTILE_MAX_PL * sizeof("-2147483648 ")];
	char rx_adj[sizeof(tx_adj)], tx_ext[sizeof(tx_adj)], rx_ext[sizeof(tx_adj)];
	unsigned int pl = fp->mode->pl;

	ftile_lanes_str(tx_adj, sizeof(tx_adj), fp->tx_routing_adj_fs, pl);
	ftile_lanes_str(rx_adj, sizeof(rx_adj), fp->rx_routing_adj_fs, pl);
	ftile_lanes_str(tx_ext, sizeof(tx_ext), fp->tx_ext_delay_ps, pl);
	ftile_lanes_str(rx_ext, sizeof(rx_ext), fp->rx_ext_delay_ps, pl);
	dev_info(fp->dev,
		 "F-tile PTP: routing adjust TX %s fs, RX %s fs; external delay TX %s ps, RX %s ps",
		 tx_adj, rx_adj, tx_ext, rx_ext);
}

/*
 * The routing delay adjust (UG 683023 4.4.10) differs with every compile, so
 * the build writes it after place and route into a ROM behind register block
 * MQNIC_RB_FTILE_PTP_ADJ_TYPE (an ADI type outside Corundum's numbering):
 * marker, lane count, then TX and RX per lane in signed femtoseconds.
 * Without it the timestamps miss the routing delay, which is not worth
 * refusing the port for; a lane count other than the mode's means the device
 * tree does not describe this bitstream.
 */
static int ftile_read_routing_adj(struct mqnic_ftile_ptp *fp, struct mqnic_dev *mqnic)
{
	struct mqnic_reg_block *rb_list, *rb;
	unsigned int pl = fp->mode->pl, i;
	u32 marker, lanes;
	int ret = 0;

	rb_list = mqnic_enumerate_reg_block_list(mqnic->hw_addr, 0, mqnic->hw_regs_size);
	rb = rb_list ? mqnic_find_reg_block(rb_list, MQNIC_RB_FTILE_PTP_ADJ_TYPE,
					    MQNIC_RB_FTILE_PTP_ADJ_VER, 0) : NULL;
	if (!rb) {
		dev_warn(fp->dev, "No F-tile PTP routing adjust block in the bitstream; using 0");
		goto out;
	}

	marker = ioread32(rb->regs + MQNIC_RB_FTILE_PTP_ADJ_REG_MARKER);
	lanes = ioread32(rb->regs + MQNIC_RB_FTILE_PTP_ADJ_REG_LANES);
	if (marker != MQNIC_RB_FTILE_PTP_ADJ_MARKER) {
		dev_warn(fp->dev,
			 "F-tile PTP routing adjust not set by the build (marker %08x); using 0",
			 marker);
		goto out;
	}
	if (lanes != pl) {
		dev_err(fp->dev, "F-tile PTP routing adjust is for %u lanes, the %uG mode has %u",
			lanes, fp->mode->rate, pl);
		ret = -EINVAL;
		goto out;
	}

	for (i = 0; i < pl; i++) {
		fp->tx_routing_adj_fs[i] = ioread32(rb->regs + MQNIC_RB_FTILE_PTP_ADJ_REG_TX(i));
		fp->rx_routing_adj_fs[i] = ioread32(rb->regs + MQNIC_RB_FTILE_PTP_ADJ_REG_RX(i));
	}

out:
	if (rb_list)
		mqnic_free_reg_block_list(rb_list);
	return ret;
}

int mqnic_ftile_ptp_probe(struct mqnic_dev *mqnic)
{
	struct device *dev = mqnic->dev;
	struct mqnic_ftile_ptp *fp;
	struct resource *res;
	u32 rate = 10, fec = 0;
	const char *ip;
	bool gts;
	int ret;

	res = platform_get_resource_byname(mqnic->pfdev, IORESOURCE_MEM, "ftile-eth");
	gts = !res;
	if (platform_get_resource_byname(mqnic->pfdev, IORESOURCE_MEM, "gts-eth")) {
		if (!gts) {
			dev_err(dev, "Both ftile-eth and gts-eth regions given");
			return -EINVAL;
		}
		res = platform_get_resource_byname(mqnic->pfdev, IORESOURCE_MEM, "gts-eth");
	}
	if (!res)
		return 0;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	if (gts) {
		fp->mode = &gts_mode;
	} else {
		ret = ftile_read_u32(fp, "adi,ftile-rate", &rate);
		if (!ret)
			ret = ftile_read_u32(fp, "adi,ftile-fec", &fec);
		if (ret)
			return ret;
		fp->mode = ftile_find_mode(rate, fec);
		if (!fp->mode) {
			dev_err(dev, "Unsupported F-tile Ethernet mode: %uG with FEC %u",
				rate, fec);
			return -EINVAL;
		}
	}
	ip = fp->mode->regs->name;

	if (resource_size(res) < ftile_eth_min_size(fp->mode)) {
		dev_err(dev, "%s Ethernet register region too small", ip);
		return -EINVAL;
	}

	fp->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(fp->regs)) {
		dev_err(dev, "Failed to map %s Ethernet registers", ip);
		return PTR_ERR(fp->regs);
	}

	if (!gts) {
		/* the FEC flow reads the RX latency of every lane; without FEC it is unused */
		res = platform_get_resource_byname(mqnic->pfdev, IORESOURCE_MEM, "ftile-xcvr");
		if (fp->mode->fec && (!res || resource_size(res) < fp->mode->pl * SZ_1M)) {
			dev_err(dev, "F-tile RS-FEC needs a %u MiB ftile-xcvr region",
				fp->mode->pl);
			return -EINVAL;
		}
		if (res) {
			fp->xcvr = devm_ioremap_resource(dev, res);
			if (IS_ERR(fp->xcvr)) {
				dev_err(dev, "Failed to map F-tile transceiver registers");
				return PTR_ERR(fp->xcvr);
			}
		}

		ret = ftile_read_routing_adj(fp, mqnic);
		if (ret)
			return ret;
	}

	ret = ftile_read_lanes(fp, gts ? "adi,gts-tx-ext-delay-ps" : "adi,ftile-tx-ext-delay-ps",
			       fp->tx_ext_delay_ps);
	if (!ret)
		ret = ftile_read_lanes(fp, gts ? "adi,gts-rx-ext-delay-ps" :
					   "adi,ftile-rx-ext-delay-ps", fp->rx_ext_delay_ps);
	if (ret)
		return ret;

	fp->tx.name = "TX";
	fp->tx.ready = FTILE_PTP_TX_READY;
	fp->tx.init = ftile_tx_init;
	fp->rx.name = "RX";
	fp->rx.ready = FTILE_PTP_RX_READY;
	fp->rx.init = ftile_rx_init;
	INIT_DELAYED_WORK(&fp->work, mqnic_ftile_ptp_work);

	if (gts) {
		dev_info(dev, "GTS PTP: 10GE-1, external delay TX %d ps, RX %d ps",
			 fp->tx_ext_delay_ps[0], fp->rx_ext_delay_ps[0]);
	} else {
		dev_info(dev, "F-tile PTP: %uG %s, %u lane%s", rate, fec ? "RS528" : "no FEC",
			 fp->mode->pl, fp->mode->pl > 1 ? "s" : "");
		ftile_print_delays(fp);
	}

	mqnic->ftile_ptp = fp;
	return 0;
}

void mqnic_ftile_ptp_start(struct mqnic_dev *mqnic)
{
	if (mqnic->ftile_ptp)
		queue_delayed_work(system_long_wq, &mqnic->ftile_ptp->work, 0);
}

void mqnic_ftile_ptp_stop(struct mqnic_dev *mqnic)
{
	if (mqnic->ftile_ptp)
		cancel_delayed_work_sync(&mqnic->ftile_ptp->work);
}
