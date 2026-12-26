// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm PCIe root complex driver
 *
 * Copyright (c) 2014-2015, The Linux Foundation. All rights reserved.
 * Copyright 2015 Linaro Limited.
 *
 * Author: Stanimir Varbanov <svarbanov@mm-sol.com>
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/pci-ecam.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>
#include <linux/phy/pcie.h>
#include <linux/phy/phy.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcie-qcom.h>
#include <linux/types.h>
#include <linux/units.h>

#include "../../pci.h"
#include "../pci-host-common.h"
#include "pcie-designware.h"
#include "pcie-qcom-common.h"

/* PARF registers */
#define PARF_SYS_CTRL				0x00
#define PARF_PM_CTRL				0x20
#define PARF_PCS_DEEMPH				0x34
#define PARF_PCS_SWING				0x38
#define PARF_PHY_CTRL				0x40
#define PARF_PHY_REFCLK				0x4c
#define PARF_CONFIG_BITS			0x50
#define PARF_DBI_BASE_ADDR			0x168
#define PARF_SLV_ADDR_SPACE_SIZE		0x16c
#define PARF_MHI_CLOCK_RESET_CTRL		0x174
#define PARF_AXI_MSTR_WR_ADDR_HALT		0x178
#define PARF_AXI_MSTR_WR_ADDR_HALT_V2		0x1a8
#define PARF_Q2A_FLUSH				0x1ac
#define PARF_LTSSM				0x1b0
#define PARF_SLV_DBI_ELBI			0x1b4
#define PARF_PM_STTS				0x24
#define PARF_PM_STTS_L23_READY			BIT(5)
#define PARF_INT_ALL_CLEAR			0x228
#define PARF_INT_ALL_MASK			0x22c
#define PARF_SID_OFFSET				0x234
#define PARF_BDF_TRANSLATE_CFG			0x24c
#define PARF_CLKREQ_OVERRIDE			0x2b0
#define PARF_DBI_BASE_ADDR_V2			0x350
#define PARF_DBI_BASE_ADDR_V2_HI		0x354
#define PARF_SLV_ADDR_SPACE_SIZE_V2		0x358
#define PARF_SLV_ADDR_SPACE_SIZE_V2_HI		0x35c
#define PARF_BLOCK_SLV_AXI_WR_BASE		0x360
#define PARF_BLOCK_SLV_AXI_WR_BASE_HI		0x364
#define PARF_BLOCK_SLV_AXI_WR_LIMIT		0x368
#define PARF_BLOCK_SLV_AXI_WR_LIMIT_HI		0x36c
#define PARF_BLOCK_SLV_AXI_RD_BASE		0x370
#define PARF_BLOCK_SLV_AXI_RD_BASE_HI		0x374
#define PARF_BLOCK_SLV_AXI_RD_LIMIT		0x378
#define PARF_BLOCK_SLV_AXI_RD_LIMIT_HI		0x37c
#define PARF_ECAM_BASE				0x380
#define PARF_ECAM_BASE_HI			0x384
#define PARF_NO_SNOOP_OVERRIDE			0x3d4
#define PARF_ATU_BASE_ADDR			0x634
#define PARF_ATU_BASE_ADDR_HI			0x638
#define PARF_DEVICE_TYPE			0x1000
#define PARF_BDF_TO_SID_TABLE_N			0x2000
#define PARF_BDF_TO_SID_CFG			0x2c00

/* ELBI registers */
#define ELBI_SYS_CTRL				0x04

/* DBI registers */
#define AXI_MSTR_RESP_COMP_CTRL0		0x818
#define AXI_MSTR_RESP_COMP_CTRL1		0x81c

/* MHI registers */
#define PARF_DEBUG_CNT_PM_LINKST_IN_L2		0xc04
#define PARF_DEBUG_CNT_PM_LINKST_IN_L1		0xc0c
#define PARF_DEBUG_CNT_PM_LINKST_IN_L0S		0xc10
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1	0xc84
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2	0xc88

/* PARF_SYS_CTRL register fields */
#define MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN	BIT(29)
#define PCIE_ECAM_BLOCKER_EN			BIT(26)
#define MST_WAKEUP_EN				BIT(13)
#define SLV_WAKEUP_EN				BIT(12)
#define MSTR_ACLK_CGC_DIS			BIT(10)
#define SLV_ACLK_CGC_DIS			BIT(9)
#define CORE_CLK_CGC_DIS			BIT(6)
#define AUX_PWR_DET				BIT(4)
#define L23_CLK_RMV_DIS				BIT(2)
#define L1_CLK_RMV_DIS				BIT(1)

/* PARF_PM_CTRL register fields */
#define REQ_NOT_ENTR_L1				BIT(5)

/* PARF_PCS_DEEMPH register fields */
#define PCS_DEEMPH_TX_DEEMPH_GEN1(x)		FIELD_PREP(GENMASK(21, 16), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(x)	FIELD_PREP(GENMASK(13, 8), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(x)	FIELD_PREP(GENMASK(5, 0), x)

/* PARF_PCS_SWING register fields */
#define PCS_SWING_TX_SWING_FULL(x)		FIELD_PREP(GENMASK(14, 8), x)
#define PCS_SWING_TX_SWING_LOW(x)		FIELD_PREP(GENMASK(6, 0), x)

/* PARF_PHY_CTRL register fields */
#define PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK	GENMASK(20, 16)
#define PHY_CTRL_PHY_TX0_TERM_OFFSET(x)		FIELD_PREP(PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK, x)
#define PHY_TEST_PWR_DOWN			BIT(0)

/* PARF_PHY_REFCLK register fields */
#define PHY_REFCLK_SSP_EN			BIT(16)
#define PHY_REFCLK_USE_PAD			BIT(12)

/* PARF_CONFIG_BITS register fields */
#define PHY_RX0_EQ(x)				FIELD_PREP(GENMASK(26, 24), x)

/* PARF_SLV_ADDR_SPACE_SIZE register value */
#define SLV_ADDR_SPACE_SZ			0x80000000

/* PARF_MHI_CLOCK_RESET_CTRL register fields */
#define AHB_CLK_EN				BIT(0)
#define MSTR_AXI_CLK_EN				BIT(1)
#define BYPASS					BIT(4)

/* PARF_AXI_MSTR_WR_ADDR_HALT register fields */
#define EN					BIT(31)

/* PARF_LTSSM register fields */
#define LTSSM_EN				BIT(8)

/* PARF_SLV_DBI_ELBI */
#define SLV_DBI_ELBI_ADDR_BASE			GENMASK(11, 0)

/* PARF_NO_SNOOP_OVERRIDE register fields */
#define WR_NO_SNOOP_OVERRIDE_EN			BIT(1)
#define RD_NO_SNOOP_OVERRIDE_EN			BIT(3)

/* PARF_DEVICE_TYPE register fields */
#define DEVICE_TYPE_RC				0x4

/* PARF_BDF_TO_SID_CFG fields */
#define BDF_TO_SID_BYPASS			BIT(0)

/* PARF_CLKREQ_OVERRIDE register fields */
#define PARF_CLKREQ_IN_ENABLE			BIT(1)
#define PARF_CLKREQ_IN_VALUE			BIT(3)

/* ELBI_SYS_CTRL register fields */
#define ELBI_SYS_CTRL_LT_ENABLE			BIT(0)
#define ELBI_SYS_CTRL_PME_TURNOFF_MSG		BIT(4)

/* AXI_MSTR_RESP_COMP_CTRL0 register fields */
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K	0x4
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_4K	0x5

/* AXI_MSTR_RESP_COMP_CTRL1 register fields */
#define CFG_BRIDGE_SB_INIT			BIT(0)

/* PCI_EXP_SLTCAP register fields */
#define PCIE_CAP_SLOT_POWER_LIMIT_VAL		FIELD_PREP(PCI_EXP_SLTCAP_SPLV, 250)
#define PCIE_CAP_SLOT_POWER_LIMIT_SCALE		FIELD_PREP(PCI_EXP_SLTCAP_SPLS, 1)
#define PCIE_CAP_SLOT_VAL			(PCI_EXP_SLTCAP_ABP | \
						PCI_EXP_SLTCAP_PCP | \
						PCI_EXP_SLTCAP_MRLSP | \
						PCI_EXP_SLTCAP_AIP | \
						PCI_EXP_SLTCAP_PIP | \
						PCI_EXP_SLTCAP_HPS | \
						PCI_EXP_SLTCAP_EIP | \
						PCIE_CAP_SLOT_POWER_LIMIT_VAL | \
						PCIE_CAP_SLOT_POWER_LIMIT_SCALE)

#define PERST_DELAY_US				1000

#define QCOM_PCIE_CRC8_POLYNOMIAL		(BIT(2) | BIT(1) | BIT(0))

#define QCOM_PCIE_LINK_SPEED_TO_BW(speed) \
		Mbps_to_icc(PCIE_SPEED2MBS_ENC(pcie_link_speed[speed]))

struct qcom_pcie_resources_1_0_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *core;
	struct regulator *vdda;
};

#define QCOM_PCIE_2_1_0_MAX_RESETS		6
#define QCOM_PCIE_2_1_0_MAX_SUPPLY		3
struct qcom_pcie_resources_2_1_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_1_0_MAX_RESETS];
	int num_resets;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_1_0_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_2_MAX_SUPPLY		2
struct qcom_pcie_resources_2_3_2 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_3_2_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_3_MAX_RESETS		7
struct qcom_pcie_resources_2_3_3 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data rst[QCOM_PCIE_2_3_3_MAX_RESETS];
};

#define QCOM_PCIE_2_4_0_MAX_RESETS		12
struct qcom_pcie_resources_2_4_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_4_0_MAX_RESETS];
	int num_resets;
};

#define QCOM_PCIE_2_7_0_MAX_SUPPLIES		2
struct qcom_pcie_resources_2_7_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_7_0_MAX_SUPPLIES];
	struct reset_control *rst;
};

struct qcom_pcie_resources_2_9_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
};

union qcom_pcie_resources {
	struct qcom_pcie_resources_1_0_0 v1_0_0;
	struct qcom_pcie_resources_2_1_0 v2_1_0;
	struct qcom_pcie_resources_2_3_2 v2_3_2;
	struct qcom_pcie_resources_2_3_3 v2_3_3;
	struct qcom_pcie_resources_2_4_0 v2_4_0;
	struct qcom_pcie_resources_2_7_0 v2_7_0;
	struct qcom_pcie_resources_2_9_0 v2_9_0;
};

struct qcom_pcie;

struct qcom_pcie_ops {
	int (*get_resources)(struct qcom_pcie *pcie);
	int (*init)(struct qcom_pcie *pcie);
	int (*post_init)(struct qcom_pcie *pcie);
	void (*host_post_init)(struct qcom_pcie *pcie);
	void (*deinit)(struct qcom_pcie *pcie);
	void (*ltssm_enable)(struct qcom_pcie *pcie);
	int (*config_sid)(struct qcom_pcie *pcie);
};

 /**
  * struct qcom_pcie_cfg - Per SoC config struct
  * @ops: qcom PCIe ops structure
  * @override_no_snoop: Override NO_SNOOP attribute in TLP to enable cache
  * snooping
  * @firmware_managed: Set if the Root Complex is firmware managed
  */
struct qcom_pcie_cfg {
	const struct qcom_pcie_ops *ops;
	bool override_no_snoop;
	bool firmware_managed;
	bool no_l0s;
};

struct qcom_pcie_port {
	struct list_head list;
	struct gpio_desc *reset;
	struct phy *phy;
};

struct qcom_pcie_drv_info;

struct qcom_pcie {
	struct dw_pcie *pci;
	void __iomem *parf;			/* DT parf */
	void __iomem *mhi;
	union qcom_pcie_resources res;
	struct icc_path *icc_mem;
	struct icc_path *icc_cpu;
	const struct qcom_pcie_cfg *cfg;
	struct dentry *debugfs;
	struct list_head ports;
	struct qcom_pcie_drv_info *drv;
	bool suspended;
	bool drv_suspended;
	bool use_pm_opp;
};

#define to_qcom_pcie(x)		dev_get_drvdata((x)->dev)

static void qcom_perst_assert(struct qcom_pcie *pcie, bool assert)
{
	struct qcom_pcie_port *port;
	int val = assert ? 1 : 0;

	list_for_each_entry(port, &pcie->ports, list)
		gpiod_set_value_cansleep(port->reset, val);

	usleep_range(PERST_DELAY_US, PERST_DELAY_US + 500);
}

static void qcom_ep_reset_assert(struct qcom_pcie *pcie)
{
	qcom_perst_assert(pcie, true);
}

static void qcom_ep_reset_deassert(struct qcom_pcie *pcie)
{
	/* Ensure that PERST has been asserted for at least 100 ms */
	msleep(PCIE_T_PVPERL_MS);
	qcom_perst_assert(pcie, false);
}

static void qcom_pci_config_ecam(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u64 addr, addr_end;
	u32 val;

	writel_relaxed(lower_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE);
	writel_relaxed(upper_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE_HI);

	/*
	 * The only device on the root bus is a single Root Port. If we try to
	 * access any devices other than Device/Function 00.0 on Bus 0, the TLP
	 * will go outside of the controller to the PCI bus. But with CFG Shift
	 * Feature (ECAM) enabled in iATU, there is no guarantee that the
	 * response is going to be all F's. Hence, to make sure that the
	 * requester gets all F's response for accesses other than the Root
	 * Port, configure iATU to block the transactions starting from
	 * function 1 of the root bus to the end of the root bus (i.e., from
	 * dbi_base + 4KB to dbi_base + 1MB).
	 */
	addr = pci->dbi_phys_addr + SZ_4K;
	writel_relaxed(lower_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE);
	writel_relaxed(upper_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE_HI);

	writel_relaxed(lower_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE);
	writel_relaxed(upper_32_bits(addr), pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE_HI);

	addr_end = pci->dbi_phys_addr + SZ_1M - 1;

	writel_relaxed(lower_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT);
	writel_relaxed(upper_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT_HI);

	writel_relaxed(lower_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT);
	writel_relaxed(upper_32_bits(addr_end), pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT_HI);

	val = readl_relaxed(pcie->parf + PARF_SYS_CTRL);
	val |= PCIE_ECAM_BLOCKER_EN;
	writel_relaxed(val, pcie->parf + PARF_SYS_CTRL);
}

static int qcom_pcie_start_link(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_pcie_common_set_equalization(pci);

	if (pcie_link_speed[pci->max_link_speed] == PCIE_SPEED_16_0GT)
		qcom_pcie_common_set_16gt_lane_margining(pci);

	/* Enable Link Training state machine */
	if (pcie->cfg->ops->ltssm_enable)
		pcie->cfg->ops->ltssm_enable(pcie);

	return 0;
}

static void qcom_pcie_clear_aspm_l0s(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	u32 val;

	if (!pcie->cfg->no_l0s)
		return;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	dw_pcie_dbi_ro_wr_en(pci);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPM_L0S;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_clear_hpc(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);

	val = readl(pci->dbi_base + offset + PCI_EXP_SLTCAP);
	val &= ~PCI_EXP_SLTCAP_HPC;
	writel(val, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_configure_dbi_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR register is in CPU domain and require to
		 * be programmed with CPU physical address.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
						PARF_SLV_ADDR_SPACE_SIZE);
	}
}

static void qcom_pcie_configure_dbi_atu_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR_V2 and PARF_ATU_BASE_ADDR registers are
		 * in CPU domain and require to be programmed with CPU
		 * physical addresses.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR_V2);
		writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf +
						PARF_DBI_BASE_ADDR_V2_HI);

		if (pci->atu_phys_addr) {
			writel(lower_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR);
			writel(upper_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR_HI);
		}

		writel(0x0, pcie->parf + PARF_SLV_ADDR_SPACE_SIZE_V2);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
					PARF_SLV_ADDR_SPACE_SIZE_V2_HI);
	}
}

static void qcom_pcie_2_1_0_ltssm_enable(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	if (!pci->elbi_base) {
		dev_err(pci->dev, "ELBI is not present\n");
		return;
	}
	/* enable link training */
	val = readl(pci->elbi_base + ELBI_SYS_CTRL);
	val |= ELBI_SYS_CTRL_LT_ENABLE;
	writel(val, pci->elbi_base + ELBI_SYS_CTRL);
}

static int qcom_pcie_get_resources_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_apq = of_device_is_compatible(dev->of_node, "qcom,pcie-apq8064");
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vdda_phy";
	res->supplies[2].supply = "vdda_refclk";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "pci";
	res->resets[1].id = "axi";
	res->resets[2].id = "ahb";
	res->resets[3].id = "por";
	res->resets[4].id = "phy";
	res->resets[5].id = "ext";

	/* ext is optional on APQ8016 */
	res->num_resets = is_apq ? 5 : 6;
	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	reset_control_bulk_assert(res->num_resets, res->resets);

	writel(1, pcie->parf + PARF_PHY_CTRL);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	/* reset the PCIe interface as uboot can leave it undefined state */
	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	struct device_node *node = dev->of_node;
	u32 val;
	int ret;

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret)
		return ret;

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064") ||
	    of_device_is_compatible(node, "qcom,pcie-ipq8064-v2")) {
		writel(PCS_DEEMPH_TX_DEEMPH_GEN1(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(34),
		       pcie->parf + PARF_PCS_DEEMPH);
		writel(PCS_SWING_TX_SWING_FULL(120) |
			       PCS_SWING_TX_SWING_LOW(120),
		       pcie->parf + PARF_PCS_SWING);
		writel(PHY_RX0_EQ(4), pcie->parf + PARF_CONFIG_BITS);
	}

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064")) {
		/* set TX termination offset */
		val = readl(pcie->parf + PARF_PHY_CTRL);
		val &= ~PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK;
		val |= PHY_CTRL_PHY_TX0_TERM_OFFSET(7);
		writel(val, pcie->parf + PARF_PHY_CTRL);
	}

	/* enable external reference clock */
	val = readl(pcie->parf + PARF_PHY_REFCLK);
	/* USE_PAD is required only for ipq806x */
	if (!of_device_is_compatible(node, "qcom,pcie-apq8064"))
		val &= ~PHY_REFCLK_USE_PAD;
	val |= PHY_REFCLK_SSP_EN;
	writel(val, pcie->parf + PARF_PHY_REFCLK);

	/* wait for clock acquisition */
	usleep_range(1000, 1500);

	/* Set the Max TLP size to 2K, instead of using default of 4K */
	writel(CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL0);
	writel(CFG_BRIDGE_SB_INIT,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL1);

	qcom_pcie_clear_hpc(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->vdda = devm_regulator_get(dev, "vdda");
	if (IS_ERR(res->vdda))
		return PTR_ERR(res->vdda);

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->core = devm_reset_control_get_exclusive(dev, "core");
	return PTR_ERR_OR_ZERO(res->core);
}

static void qcom_pcie_deinit_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;

	reset_control_assert(res->core);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_disable(res->vdda);
}

static int qcom_pcie_init_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_deassert(res->core);
	if (ret) {
		dev_err(dev, "cannot deassert core reset\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_reset;
	}

	ret = regulator_enable(res->vdda);
	if (ret) {
		dev_err(dev, "cannot enable vdda regulator\n");
		goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_assert_reset:
	reset_control_assert(res->core);

	return ret;
}

static int qcom_pcie_post_init_1_0_0(struct qcom_pcie *pcie)
{
	qcom_pcie_configure_dbi_base(pcie);

	if (IS_ENABLED(CONFIG_PCI_MSI)) {
		u32 val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);

		val |= EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);
	}

	qcom_pcie_clear_hpc(pcie->pci);

	return 0;
}

static void qcom_pcie_2_3_2_ltssm_enable(struct qcom_pcie *pcie)
{
	u32 val;

	/* enable link training */
	val = readl(pcie->parf + PARF_LTSSM);
	val |= LTSSM_EN;
	writel(val, pcie->parf + PARF_LTSSM);
}

static int qcom_pcie_get_resources_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static void qcom_pcie_deinit_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_3_2(struct qcom_pcie *pcie)
{
	u32 val;

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	qcom_pcie_clear_hpc(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_ipq = of_device_is_compatible(dev->of_node, "qcom,pcie-ipq4019");
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "axi_m";
	res->resets[1].id = "axi_s";
	res->resets[2].id = "axi_m_sticky";
	res->resets[3].id = "pipe_sticky";
	res->resets[4].id = "pwr";
	res->resets[5].id = "ahb";
	res->resets[6].id = "pipe";
	res->resets[7].id = "axi_m_vmid";
	res->resets[8].id = "axi_s_xpu";
	res->resets[9].id = "parf";
	res->resets[10].id = "phy";
	res->resets[11].id = "phy_ahb";

	res->num_resets = is_ipq ? 12 : 6;

	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;

	reset_control_bulk_assert(res->num_resets, res->resets);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		reset_control_bulk_assert(res->num_resets, res->resets);
		return ret;
	}

	return 0;
}

static int qcom_pcie_get_resources_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst[0].id = "axi_m";
	res->rst[1].id = "axi_s";
	res->rst[2].id = "pipe";
	res->rst[3].id = "axi_m_sticky";
	res->rst[4].id = "sticky";
	res->rst[5].id = "ahb";
	res->rst[6].id = "sleep";

	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(2000, 2500);

	ret = reset_control_bulk_deassert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	/*
	 * Don't have a way to see if the reset has completed.
	 * Wait for some time.
	 */
	usleep_range(2000, 2500);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_resets;
	}

	return 0;

err_assert_resets:
	/*
	 * Not checking for failure, will anyway return
	 * the original failure in 'ret'.
	 */
	reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);

	return ret;
}

static int qcom_pcie_post_init_2_3_3(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS
		| SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);
	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	writel(PCI_COMMAND_MASTER, pci->dbi_base + PCI_COMMAND);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
		PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	return 0;
}

static int qcom_pcie_get_resources_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static int qcom_pcie_init_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	u32 val;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret < 0)
		goto err_disable_regulators;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	usleep_range(1000, 1500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	/* Wait for reset to complete, required on SM8450 */
	usleep_range(1000, 1500);

	/* configure PCIe to RC mode */
	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);

	/* enable PCIe clocks and resets */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	if (of_device_is_compatible(dev->of_node, "qcom,pcie-sm8250")) {
		/*
		 * Match SM8250 (kona) pci-msm PARF_SYS_CTRL configuration (0x365E):
		 * BIT(3) remains set when aux_clk_sync is true, plus
		 * L1_CLK_RMV_DIS | CORE_CLK_CGC_DIS.
		 */
		val |= BIT(3) | L1_CLK_RMV_DIS | CORE_CLK_CGC_DIS;
	}
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	/* Enable L1 and L1SS */
	val = readl(pcie->parf + PARF_PM_CTRL);
	val &= ~REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	if (of_device_is_compatible(dev->of_node, "qcom,pcie-sm8250")) {
		/*
		 * Match SM8250 (kona) pci-msm PARF_INT_ALL_MASK (0x7f80d202):
		 * unmask MSI_0..7 + error/link-down/L1SS-timeout events, mask
		 * PARF_INT_ALL_LTR (BIT(5)), and clear pending status bits.
		 */
		writel(0x7f80d202, pcie->parf + PARF_INT_ALL_MASK);
		writel(0xffffffff, pcie->parf + PARF_INT_ALL_CLEAR);
	}

	pci->l1ss_support = true;

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	return 0;
err_disable_clocks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);

	return ret;
}

static int qcom_pcie_post_init_2_7_0(struct qcom_pcie *pcie)
{
	const struct qcom_pcie_cfg *pcie_cfg = pcie->cfg;

	if (pcie_cfg->override_no_snoop)
		writel(WR_NO_SNOOP_OVERRIDE_EN | RD_NO_SNOOP_OVERRIDE_EN,
				pcie->parf + PARF_NO_SNOOP_OVERRIDE);

	qcom_pcie_clear_hpc(pcie->pci);

	return 0;
}

static int qcom_pcie_enable_aspm(struct pci_dev *pdev, void *userdata)
{
	/*
	 * Downstream devices need to be in D0 state before enabling PCI PM
	 * substates.
	 */
	pci_set_power_state_locked(pdev, PCI_D0);
	pci_enable_link_state_locked(pdev, PCIE_LINK_STATE_ALL);

	return 0;
}

static void qcom_pcie_host_post_init_2_7_0(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;

	pci_walk_bus(pp->bridge->bus, qcom_pcie_enable_aspm, NULL);
}

static void qcom_pcie_deinit_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_config_sid_1_9_0(struct qcom_pcie *pcie)
{
	void __iomem *bdf_to_sid_base = pcie->parf + PARF_BDF_TO_SID_TABLE_N;
	struct device *dev = pcie->pci->dev;
	struct device_node *iommu_np;
	u8 qcom_pcie_crc8_table[CRC8_TABLE_SIZE];
	const __be32 *map;
	u32 iommu_cells, entry_cells, phandle, smmu_sid_base;
	int i, nr_cells, nr_map, size = 0;
	u32 val;

	map = of_get_property(dev->of_node, "iommu-map", &size);
	if (!map || !size)
		return 0;

	if (size % sizeof(*map)) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_cells = size / sizeof(*map);

	/*
	 * Each iommu-map entry is: rid-base (1 cell), phandle (1 cell),
	 * IOMMU specifier (#iommu-cells cells), length (1 cell). Read
	 * #iommu-cells from the IOMMU provider referenced by the first
	 * entry to compute the per-entry stride.
	 */
	phandle = be32_to_cpu(map[1]);
	iommu_np = of_find_node_by_phandle(phandle);
	if (!iommu_np) {
		dev_err(dev, "Failed to find IOMMU node in iommu-map\n");
		return -ENODEV;
	}

	if (of_property_read_u32(iommu_np, "#iommu-cells", &iommu_cells))
		iommu_cells = 1;
	of_node_put(iommu_np);

	entry_cells = 3 + iommu_cells;

	/*
	 * Retain backward compatibility with DTs that describe iommu-map
	 * with 4-cell entries against an IOMMU declaring #iommu-cells = 2,
	 * matching the fallback in drivers/of/base.c::of_check_bad_map().
	 */
	if (iommu_cells == 2 && !(nr_cells % 4)) {
		bool legacy = true;

		for (i = 0; i < nr_cells; i += 4) {
			if (be32_to_cpu(map[i + 1]) != phandle ||
			    be32_to_cpu(map[i + 3]) != 1) {
				legacy = false;
				break;
			}
		}

		if (legacy) {
			dev_warn_once(dev, "iommu-map has 1-cell entries with #iommu-cells=2, using 1-cell\n");
			entry_cells = 4;
		}
	}

	if (nr_cells % entry_cells) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_map = nr_cells / entry_cells;

	/* Enable BDF to SID translation by disabling bypass mode (default) */
	val = readl(pcie->parf + PARF_BDF_TO_SID_CFG);
	val &= ~BDF_TO_SID_BYPASS;
	writel(val, pcie->parf + PARF_BDF_TO_SID_CFG);

	crc8_populate_msb(qcom_pcie_crc8_table, QCOM_PCIE_CRC8_POLYNOMIAL);

	/* Registers need to be zero out first */
	memset_io(bdf_to_sid_base, 0, CRC8_TABLE_SIZE * sizeof(u32));

	/* Extract the SMMU SID base from the first entry of iommu-map */
	smmu_sid_base = be32_to_cpu(map[2]);

	/* Look for an available entry to hold the mapping */
	for (i = 0; i < nr_map; i++) {
		u32 bdf = be32_to_cpu(map[i * entry_cells]);
		u32 sid = be32_to_cpu(map[i * entry_cells + 2]);
		__be16 bdf_be = cpu_to_be16(bdf);
		u8 hash;

		hash = crc8(qcom_pcie_crc8_table, (u8 *)&bdf_be, sizeof(bdf_be), 0);

		val = readl(bdf_to_sid_base + hash * sizeof(u32));

		/* If the register is already populated, look for next available entry */
		while (val) {
			u8 current_hash = hash++;
			u8 next_mask = 0xff;

			/* If NEXT field is NULL then update it with next hash */
			if (!(val & next_mask)) {
				val |= (u32)hash;
				writel(val, bdf_to_sid_base + current_hash * sizeof(u32));
			}

			val = readl(bdf_to_sid_base + hash * sizeof(u32));
		}

		/* BDF [31:16] | SID [15:8] | NEXT [7:0] */
		val = bdf << 16 | (sid - smmu_sid_base) << 8 | 0;
		writel(val, bdf_to_sid_base + hash * sizeof(u32));
	}

	return 0;
}

static int qcom_pcie_get_resources_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	return 0;
}

static void qcom_pcie_deinit_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Delay periods before and after reset deassert are working values
	 * from downstream Codeaurora kernel
	 */
	usleep_range(2000, 2500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		return ret;
	}

	usleep_range(2000, 2500);

	return clk_bulk_prepare_enable(res->num_clks, res->clks);
}

static int qcom_pcie_post_init_2_9_0(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;
	int i;

	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);
	writel(BYPASS | MSTR_AXI_CLK_EN | AHB_CLK_EN,
		pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	writel(GEN3_RELATED_OFF_RXEQ_RGRDLESS_RXTS |
		GEN3_RELATED_OFF_GEN3_ZRXDC_NONCOMPL,
		pci->dbi_base + GEN3_RELATED_OFF);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS |
		SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);

	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
			PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	for (i = 0; i < 256; i++)
		writel(0, pcie->parf + PARF_BDF_TO_SID_TABLE_N + (4 * i));

	return 0;
}

static bool qcom_pcie_link_up(struct dw_pcie *pci)
{
	u16 offset;
	u16 val;

	if (READ_ONCE(pci->cfg_access_disabled))
		return false;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	val = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	return val & PCI_EXP_LNKSTA_DLLLA;
}

static void qcom_pcie_phy_power_off(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		phy_power_off(port->phy);
}

static int qcom_pcie_phy_power_on(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;
	int ret;

	list_for_each_entry(port, &pcie->ports, list) {
		ret = phy_set_mode_ext(port->phy, PHY_MODE_PCIE, PHY_MODE_PCIE_RC);
		if (ret)
			return ret;

		ret = phy_power_on(port->phy);
		if (ret) {
			qcom_pcie_phy_power_off(pcie);
			return ret;
		}
	}

	return 0;
}

static int qcom_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	int ret;

	qcom_ep_reset_assert(pcie);

	ret = pcie->cfg->ops->init(pcie);
	if (ret)
		return ret;

	if (pp->ecam_enabled) {
		/*
		 * Override ELBI when ECAM is enabled, as when ECAM is enabled,
		 * ELBI moves under the 'config' space.
		 */
		offset = FIELD_GET(SLV_DBI_ELBI_ADDR_BASE, readl(pcie->parf + PARF_SLV_DBI_ELBI));
		pci->elbi_base = pci->dbi_base + offset;

		qcom_pci_config_ecam(pp);
	}

	ret = qcom_pcie_phy_power_on(pcie);
	if (ret)
		goto err_deinit;

	if (pcie->cfg->ops->post_init) {
		ret = pcie->cfg->ops->post_init(pcie);
		if (ret)
			goto err_disable_phy;
	}

	qcom_pcie_clear_aspm_l0s(pcie->pci);

	qcom_ep_reset_deassert(pcie);

	if (pcie->cfg->ops->config_sid) {
		ret = pcie->cfg->ops->config_sid(pcie);
		if (ret)
			goto err_assert_reset;
	}

	return 0;

err_assert_reset:
	qcom_ep_reset_assert(pcie);
err_disable_phy:
	qcom_pcie_phy_power_off(pcie);
err_deinit:
	pcie->cfg->ops->deinit(pcie);

	return ret;
}

static void qcom_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_ep_reset_assert(pcie);
	qcom_pcie_phy_power_off(pcie);
	pcie->cfg->ops->deinit(pcie);
}

static void qcom_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	if (pcie->cfg->ops->host_post_init)
		pcie->cfg->ops->host_post_init(pcie);
}

static const struct dw_pcie_host_ops qcom_pcie_dw_ops = {
	.init		= qcom_pcie_host_init,
	.deinit		= qcom_pcie_host_deinit,
	.post_init	= qcom_pcie_host_post_init,
};

/* Qcom IP rev.: 2.1.0	Synopsys IP rev.: 4.01a */
static const struct qcom_pcie_ops ops_2_1_0 = {
	.get_resources = qcom_pcie_get_resources_2_1_0,
	.init = qcom_pcie_init_2_1_0,
	.post_init = qcom_pcie_post_init_2_1_0,
	.deinit = qcom_pcie_deinit_2_1_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
};

/* Qcom IP rev.: 1.0.0	Synopsys IP rev.: 4.11a */
static const struct qcom_pcie_ops ops_1_0_0 = {
	.get_resources = qcom_pcie_get_resources_1_0_0,
	.init = qcom_pcie_init_1_0_0,
	.post_init = qcom_pcie_post_init_1_0_0,
	.deinit = qcom_pcie_deinit_1_0_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
};

/* Qcom IP rev.: 2.3.2	Synopsys IP rev.: 4.21a */
static const struct qcom_pcie_ops ops_2_3_2 = {
	.get_resources = qcom_pcie_get_resources_2_3_2,
	.init = qcom_pcie_init_2_3_2,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_3_2,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.4.0	Synopsys IP rev.: 4.20a */
static const struct qcom_pcie_ops ops_2_4_0 = {
	.get_resources = qcom_pcie_get_resources_2_4_0,
	.init = qcom_pcie_init_2_4_0,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_4_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.3.3	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_3_3 = {
	.get_resources = qcom_pcie_get_resources_2_3_3,
	.init = qcom_pcie_init_2_3_3,
	.post_init = qcom_pcie_post_init_2_3_3,
	.deinit = qcom_pcie_deinit_2_3_3,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.7.0	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_7_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 1.9.0 */
static const struct qcom_pcie_ops ops_1_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
	.config_sid = qcom_pcie_config_sid_1_9_0,
};

/* Qcom IP rev.: 1.21.0  Synopsys IP rev.: 5.60a */
static const struct qcom_pcie_ops ops_1_21_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.9.0  Synopsys IP rev.: 5.00a */
static const struct qcom_pcie_ops ops_2_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_9_0,
	.init = qcom_pcie_init_2_9_0,
	.post_init = qcom_pcie_post_init_2_9_0,
	.deinit = qcom_pcie_deinit_2_9_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

static const struct qcom_pcie_cfg cfg_1_0_0 = {
	.ops = &ops_1_0_0,
};

static const struct qcom_pcie_cfg cfg_1_9_0 = {
	.ops = &ops_1_9_0,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_1_34_0 = {
	.ops = &ops_1_9_0,
	.override_no_snoop = true,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_1_0 = {
	.ops = &ops_2_1_0,
};

static const struct qcom_pcie_cfg cfg_2_3_2 = {
	.ops = &ops_2_3_2,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_3_3 = {
	.ops = &ops_2_3_3,
};

static const struct qcom_pcie_cfg cfg_2_4_0 = {
	.ops = &ops_2_4_0,
};

static const struct qcom_pcie_cfg cfg_2_7_0 = {
	.ops = &ops_2_7_0,
};

static const struct qcom_pcie_cfg cfg_2_9_0 = {
	.ops = &ops_2_9_0,
};

static const struct qcom_pcie_cfg cfg_sc8280xp = {
	.ops = &ops_1_21_0,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_fw_managed = {
	.firmware_managed = true,
};

static const struct dw_pcie_ops dw_pcie_ops = {
	.link_up = qcom_pcie_link_up,
	.start_link = qcom_pcie_start_link,
};

static int qcom_pcie_icc_init(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	int ret;

	pcie->icc_mem = devm_of_icc_get(pci->dev, "pcie-mem");
	if (IS_ERR(pcie->icc_mem))
		return PTR_ERR(pcie->icc_mem);

	pcie->icc_cpu = devm_of_icc_get(pci->dev, "cpu-pcie");
	if (IS_ERR(pcie->icc_cpu))
		return PTR_ERR(pcie->icc_cpu);
	/*
	 * Some Qualcomm platforms require interconnect bandwidth constraints
	 * to be set before enabling interconnect clocks.
	 *
	 * Set an initial peak bandwidth corresponding to single-lane Gen 1
	 * for the pcie-mem path.
	 */
	ret = icc_set_bw(pcie->icc_mem, 0, QCOM_PCIE_LINK_SPEED_TO_BW(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
			ret);
		return ret;
	}

	/*
	 * Since the CPU-PCIe path is only used for activities like register
	 * access of the host controller and endpoint Config/BAR space access,
	 * HW team has recommended to use a minimal bandwidth of 1KBps just to
	 * keep the path active.
	 */
	ret = icc_set_bw(pcie->icc_cpu, 0, kBps_to_icc(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for CPU-PCIe interconnect path: %d\n",
			ret);
		icc_set_bw(pcie->icc_mem, 0, 0);
		return ret;
	}

	return 0;
}

static void qcom_pcie_icc_opp_update(struct qcom_pcie *pcie)
{
	u32 offset, status, width, speed;
	struct dw_pcie *pci = pcie->pci;
	unsigned long freq_kbps;
	struct dev_pm_opp *opp;
	int ret, freq_mbps;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	status = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	/* Only update constraints if link is up. */
	if (!(status & PCI_EXP_LNKSTA_DLLLA))
		return;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);

	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0,
				 width * QCOM_PCIE_LINK_SPEED_TO_BW(speed));
		if (ret) {
			dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
		}
	} else if (pcie->use_pm_opp) {
		freq_mbps = pcie_dev_speed_mbps(pcie_link_speed[speed]);
		if (freq_mbps < 0)
			return;

		freq_kbps = freq_mbps * KILO;
		opp = dev_pm_opp_find_freq_exact(pci->dev, freq_kbps * width,
						 true);
		if (!IS_ERR(opp)) {
			ret = dev_pm_opp_set_opp(pci->dev, opp);
			if (ret)
				dev_err(pci->dev, "Failed to set OPP for freq (%lu): %d\n",
					freq_kbps * width, ret);
			dev_pm_opp_put(opp);
		}
	}
}

static int qcom_pcie_set_max_opp(struct device *dev)
{
	unsigned long max_freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	int ret;

	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);

	return ret;
}

static int qcom_pcie_link_transition_count(struct seq_file *s, void *data)
{
	struct qcom_pcie *pcie = (struct qcom_pcie *)dev_get_drvdata(s->private);

	seq_printf(s, "L0s transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L0S));

	seq_printf(s, "L1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L1));

	seq_printf(s, "L1.1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1));

	seq_printf(s, "L1.2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2));

	seq_printf(s, "L2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L2));

	return 0;
}

static void qcom_pcie_init_debugfs(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	char *name;

	name = devm_kasprintf(dev, GFP_KERNEL, "%pOFP", dev->of_node);
	if (!name)
		return;

	pcie->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_devm_seqfile(dev, "link_transition_count", pcie->debugfs,
				    qcom_pcie_link_transition_count);
}

static void qcom_pci_free_msi(void *ptr)
{
	struct dw_pcie_rp *pp = (struct dw_pcie_rp *)ptr;

	if (pp && pp->has_msi_ctrl)
		dw_pcie_free_msi(pp);
}

static int qcom_pcie_ecam_host_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct dw_pcie_rp *pp;
	struct dw_pcie *pci;
	int ret;

	pci = devm_kzalloc(dev, sizeof(*pci), GFP_KERNEL);
	if (!pci)
		return -ENOMEM;

	pci->dev = dev;
	pp = &pci->pp;
	pci->dbi_base = cfg->win;
	pp->num_vectors = MSI_DEF_NUM_VECTORS;

	/*
	 * dw_pcie_msi_host_init() is called directly here, bypassing
	 * dw_pcie_host_init() where pp->lock is normally initialized.
	 */
	raw_spin_lock_init(&pp->lock);

	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	pp->has_msi_ctrl = true;
	dw_pcie_msi_init(pp);

	return devm_add_action_or_reset(dev, qcom_pci_free_msi, pp);
}

static const struct pci_ecam_ops pci_qcom_ecam_ops = {
	.init		= qcom_pcie_ecam_host_init,
	.pci_ops	= {
		.map_bus	= pci_ecam_map_bus,
		.read		= pci_generic_config_read,
		.write		= pci_generic_config_write,
	}
};

static int qcom_pcie_parse_port(struct qcom_pcie *pcie, struct device_node *node)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct gpio_desc *reset;
	struct phy *phy;
	int ret;

	reset = devm_fwnode_gpiod_get(dev, of_fwnode_handle(node),
				      "reset", GPIOD_OUT_HIGH, "PERST#");
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	phy = devm_of_phy_get(dev, node, NULL);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	ret = phy_init(phy);
	if (ret)
		return ret;

	port->reset = reset;
	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

static int qcom_pcie_parse_ports(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port, *tmp;
	int ret = -ENOENT;

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		if (!of_node_is_type(of_port, "pci"))
			continue;
		ret = qcom_pcie_parse_port(pcie, of_port);
		if (ret)
			goto err_port_del;
	}

	return ret;

err_port_del:
	list_for_each_entry_safe(port, tmp, &pcie->ports, list) {
		phy_exit(port->phy);
		list_del(&port->list);
	}

	return ret;
}

static int qcom_pcie_parse_legacy_binding(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct gpio_desc *reset;
	struct phy *phy;
	int ret;

	phy = devm_phy_optional_get(dev, "pciephy");
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	reset = devm_gpiod_get_optional(dev, "perst", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	ret = phy_init(phy);
	if (ret)
		return ret;

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->reset = reset;
	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

#if IS_ENABLED(CONFIG_RPMSG)

#define QCOM_PCIE_DRV_MAJOR_VERSION		1
#define QCOM_PCIE_DRV_MINOR_VERSION		0
#define QCOM_PCIE_DRV_SEQ_RESV			0xffff
#define QCOM_PCIE_DRV_IPC_TIMEOUT_MS		250
#define QCOM_PCIE_DRV_DEFAULT_L1SS_TO_US	100000
#define QCOM_PCIE_DRV_MAX_RC			4

#define QCOM_PCIE_DRV_CMD_ENABLE		0xc0000000
#define QCOM_PCIE_DRV_CMD_DISABLE		0xc0000001

#define QCOM_PCIE_DRV_MSG_ID_ACK		0xa
#define QCOM_PCIE_DRV_MSG_ID_CMD		0xc

struct qcom_pcie_drv_header {
	u16 major_ver;
	u16 minor_ver;
	u16 msg_id;
	u16 seq;
	u16 reply_seq;
	u16 payload_size;
	u32 dev_id;
	u8 reserved[8];
} __packed;

struct qcom_pcie_drv_tre {
	u32 dword[4];
} __packed;

struct qcom_pcie_drv_msg {
	struct qcom_pcie_drv_header hdr;
	struct qcom_pcie_drv_tre pkt;
} __packed;

struct qcom_pcie_drv_info {
	struct qcom_pcie_drv_msg drv_enable;
	struct qcom_pcie_drv_msg drv_disable;
	u32 dev_id;
	u32 l1ss_timeout_us;
	u16 seq;
	u16 reply_seq;
	u32 ack_status;
	u16 saved_link_speed;
	bool logged;
	struct completion completion;
};

static struct rpmsg_device *qcom_pcie_drv_rpdev;
static struct qcom_pcie *qcom_pcie_drv_rcs[QCOM_PCIE_DRV_MAX_RC];

static bool qcom_pcie_drv_clk_is_suppressible(const char *id)
{
	return !strcmp(id, "ref") || !strcmp(id, "refgen") ||
	       !strcmp(id, "tbu") || !strcmp(id, "ddrss_sf_tbu");
}

static void qcom_pcie_drv_probe_dt(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct device_node *np = dev->of_node;
	struct qcom_pcie_drv_info *drv;
	struct qcom_pcie_drv_msg *msg;
	u32 dev_id;

	BUILD_BUG_ON(sizeof(struct qcom_pcie_drv_header) != 24);
	BUILD_BUG_ON(sizeof(struct qcom_pcie_drv_msg) != 40);

	if (!of_property_read_bool(np, "qcom,drv-supported"))
		return;

	if (pcie->cfg->ops->deinit != qcom_pcie_deinit_2_7_0)
		return;

	if (of_property_read_u32(np, "qcom,drv-dev-id", &dev_id) ||
	    dev_id >= QCOM_PCIE_DRV_MAX_RC) {
		dev_warn(dev, "Invalid or missing qcom,drv-dev-id\n");
		return;
	}

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return;

	drv->dev_id = dev_id;
	if (of_property_read_u32(np, "qcom,drv-l1ss-timeout-us",
				 &drv->l1ss_timeout_us))
		drv->l1ss_timeout_us = QCOM_PCIE_DRV_DEFAULT_L1SS_TO_US;

	msg = &drv->drv_enable;
	msg->hdr.major_ver = QCOM_PCIE_DRV_MAJOR_VERSION;
	msg->hdr.minor_ver = QCOM_PCIE_DRV_MINOR_VERSION;
	msg->hdr.msg_id = QCOM_PCIE_DRV_MSG_ID_CMD;
	msg->hdr.payload_size = sizeof(msg->pkt);
	msg->hdr.dev_id = dev_id;
	msg->pkt.dword[0] = QCOM_PCIE_DRV_CMD_ENABLE;
	msg->pkt.dword[1] = dev_id;
	msg->pkt.dword[2] = drv->l1ss_timeout_us / 1000;

	msg = &drv->drv_disable;
	msg->hdr.major_ver = QCOM_PCIE_DRV_MAJOR_VERSION;
	msg->hdr.minor_ver = QCOM_PCIE_DRV_MINOR_VERSION;
	msg->hdr.msg_id = QCOM_PCIE_DRV_MSG_ID_CMD;
	msg->hdr.payload_size = sizeof(msg->pkt);
	msg->hdr.dev_id = dev_id;
	msg->pkt.dword[0] = QCOM_PCIE_DRV_CMD_DISABLE;
	msg->pkt.dword[1] = dev_id;

	init_completion(&drv->completion);
	pcie->drv = drv;
	WRITE_ONCE(qcom_pcie_drv_rcs[dev_id], pcie);

	dev_info(dev, "PCIe DRV configured (RC%u, L1SS timeout %u us)\n",
		 dev_id, drv->l1ss_timeout_us);
}

static int qcom_pcie_drv_send_cmd(struct qcom_pcie *pcie,
				  struct qcom_pcie_drv_msg *msg)
{
	struct rpmsg_device *rpdev = READ_ONCE(qcom_pcie_drv_rpdev);
	struct qcom_pcie_drv_info *drv = pcie->drv;
	struct device *dev = pcie->pci->dev;
	unsigned long rem;
	int ret;

	if (!rpdev)
		return -ENODEV;

	reinit_completion(&drv->completion);
	drv->ack_status = ~0U;
	drv->reply_seq = drv->seq++;
	if (unlikely(drv->seq == QCOM_PCIE_DRV_SEQ_RESV))
		drv->seq = 0;
	msg->hdr.seq = drv->reply_seq;

	ret = rpmsg_trysend(rpdev->ept, msg, sizeof(*msg));
	if (ret) {
		dev_err(dev, "PCIe DRV RC%u: rpmsg_trysend failed: %d\n",
			drv->dev_id, ret);
		return ret;
	}

	rem = wait_for_completion_timeout(&drv->completion,
					  msecs_to_jiffies(QCOM_PCIE_DRV_IPC_TIMEOUT_MS));
	if (!rem) {
		dev_err(dev, "PCIe DRV RC%u: IPC timeout (cmd 0x%x)\n",
			drv->dev_id, msg->pkt.dword[0]);
		return -ETIMEDOUT;
	}

	if (drv->ack_status) {
		dev_err(dev, "PCIe DRV RC%u: IPC error status 0x%x (cmd 0x%x)\n",
			drv->dev_id, drv->ack_status, msg->pkt.dword[0]);
		return -EIO;
	}

	return 0;
}

static void qcom_pcie_drv_set_refgen_bw(struct qcom_pcie *pcie, bool high)
{
	struct qcom_pcie_port *port;
	int submode = high ? PHY_MODE_PCIE_DRV_BW_HIGH :
			     PHY_MODE_PCIE_DRV_BW_LOW;

	list_for_each_entry(port, &pcie->ports, list)
		phy_set_mode_ext(port->phy, PHY_MODE_PCIE, submode);
}

static int qcom_pcie_drv_set_link_speed(struct qcom_pcie *pcie, u16 target_speed)
{
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	u16 exp_cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 lnksta, lnkctl, lnkctl2, cur_speed, aspm_l1;
	u32 val;
	int i, ret = 0;

	if (!exp_cap)
		return -ENODEV;

	lnksta = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKSTA);
	cur_speed = lnksta & PCI_EXP_LNKSTA_CLS;
	if (cur_speed == target_speed)
		return 0;

	/*
	 * Prevent L1 (matching downstream msm_pcie_prevent_l1): clear ASPM L1,
	 * assert REQ_NOT_ENTR_L1, and confirm LTSSM reaches L0 (0x11) before
	 * triggering a link retrain.
	 */
	lnkctl = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKCTL);
	aspm_l1 = lnkctl & PCI_EXP_LNKCTL_ASPM_L1;
	if (aspm_l1)
		dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKCTL,
				   lnkctl & ~PCI_EXP_LNKCTL_ASPM_L1);

	val = readl(pcie->parf + PARF_PM_CTRL);
	val |= REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	for (i = 0; i < 1000; i++) {
		if ((readl_relaxed(pcie->parf + PARF_LTSSM) & 0x3f) == 0x11)
			break;
		udelay(100);
	}
	if (i == 1000) {
		dev_warn(dev, "PCIe DRV RC%u: timed out waiting for L0 before Gen%u->Gen%u (LTSSM=0x%08x)\n",
			 pcie->drv->dev_id, cur_speed, target_speed,
			 readl_relaxed(pcie->parf + PARF_LTSSM));
		ret = -ETIMEDOUT;
		goto allow_l1;
	}

	/*
	 * Match downstream msm_pcie_set_link_bandwidth(): when scaling UP
	 * (Gen1 -> Gen3), raise refgen to 100 MHz while the link is held in L0
	 * before initiating retrain.
	 */
	if (target_speed > cur_speed)
		qcom_pcie_drv_set_refgen_bw(pcie, true);

	lnkctl2 = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKCTL2);
	lnkctl2 = (lnkctl2 & ~PCI_EXP_LNKCTL2_TLS) | target_speed;
	dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKCTL2, lnkctl2);

	/*
	 * Clear stale LBMS (RW1C), initiate retrain, and wait for LBMS to
	 * assert with LT clear (matching downstream msm_pcie_link_retrain).
	 */
	dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKSTA, PCI_EXP_LNKSTA_LBMS);

	lnkctl = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKCTL);
	dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKCTL,
			   lnkctl | PCI_EXP_LNKCTL_RL);

	for (i = 0; i < 1000; i++) {
		lnksta = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKSTA);
		if ((lnksta & PCI_EXP_LNKSTA_LBMS) &&
		    !(lnksta & PCI_EXP_LNKSTA_LT))
			break;
		udelay(100);
	}

	lnksta = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKSTA);
	if ((lnksta & PCI_EXP_LNKSTA_CLS) != target_speed) {
		dev_warn(dev, "PCIe DRV RC%u: speed switch Gen%u->Gen%u got Gen%u (lnksta=0x%04x)\n",
			 pcie->drv->dev_id, cur_speed, target_speed,
			 lnksta & PCI_EXP_LNKSTA_CLS, lnksta);
		ret = -EIO;
	} else if (target_speed < cur_speed) {
		/*
		 * Match downstream msm_pcie_set_link_bandwidth(): once the
		 * link is downshifted to Gen1 in L0, drop refgen to 19.2 MHz
		 * (bi_tcxo_ao) before allowing L1.2 and DRV handoff.
		 */
		qcom_pcie_drv_set_refgen_bw(pcie, false);
	}

allow_l1:
	val = readl(pcie->parf + PARF_PM_CTRL);
	val &= ~REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	if (aspm_l1) {
		lnkctl = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKCTL);
		dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKCTL,
				   lnkctl | PCI_EXP_LNKCTL_ASPM_L1);
	}

	return ret;
}

static int qcom_pcie_drv_suspend(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	u16 exp_cap = dw_pcie_find_capability(pcie->pci, PCI_CAP_ID_EXP);
	int i, ret;

	if (!pcie->drv || !READ_ONCE(qcom_pcie_drv_rpdev))
		return -ENODEV;

	if (!dw_pcie_link_up(pcie->pci))
		return -ENODEV;

	/*
	 * Downstream kona (mhi_arch_drv_suspend) downshifts RC2 from Gen3 to
	 * Gen1 before DRV handoff because Gen3 requires refgen=100 MHz (gpll0)
	 * while DRV suspend drops refgen to 19.2 MHz (bi_tcxo_ao). Abort DRV
	 * suspend with -EBUSY if the downshift fails rather than dropping
	 * refgen on an active Gen3 link.
	 */
	pcie->drv->saved_link_speed = 0;
	if (exp_cap && pcie->drv->dev_id == 2) {
		u16 cur_speed = dw_pcie_readw_dbi(pcie->pci,
						  exp_cap + PCI_EXP_LNKSTA) &
				PCI_EXP_LNKSTA_CLS;

		if (cur_speed > PCI_EXP_LNKSTA_CLS_2_5GB) {
			ret = qcom_pcie_drv_set_link_speed(pcie,
							   PCI_EXP_LNKSTA_CLS_2_5GB);
			if (ret)
				return -EBUSY;
			pcie->drv->saved_link_speed = cur_speed;
		}
	}

	ret = qcom_pcie_drv_send_cmd(pcie, &pcie->drv->drv_enable);
	if (ret) {
		if (pcie->drv->saved_link_speed) {
			qcom_pcie_drv_set_link_speed(pcie,
						     pcie->drv->saved_link_speed);
			pcie->drv->saved_link_speed = 0;
		}
		return ret;
	}

	WRITE_ONCE(pcie->pci->cfg_access_disabled, true);
	smp_wmb();

	for (i = res->num_clks - 1; i >= 0; i--) {
		if (!qcom_pcie_drv_clk_is_suppressible(res->clks[i].id))
			clk_disable_unprepare(res->clks[i].clk);
	}

	list_for_each_entry(port, &pcie->ports, list)
		phy_set_mode_ext(port->phy, PHY_MODE_PCIE,
				 PHY_MODE_PCIE_DRV_SUSPEND);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);

	ret = icc_disable(pcie->icc_mem);
	if (ret)
		dev_err(dev, "PCIe DRV: failed to disable icc_mem: %d\n", ret);

	ret = icc_disable(pcie->icc_cpu);
	if (ret)
		dev_err(dev, "PCIe DRV: failed to disable icc_cpu: %d\n", ret);

	if (pcie->use_pm_opp)
		dev_pm_opp_set_opp(dev, NULL);

	pcie->drv_suspended = true;
	if (!pcie->drv->logged) {
		pcie->drv->logged = true;
		dev_info(dev, "PCIe DRV L1.2 handoff active (RC%u)\n",
			 pcie->drv->dev_id);
	}

	return 0;
}

static int qcom_pcie_drv_resume(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	u32 val;
	int i, ret;

	if (pcie->use_pm_opp) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret) {
			dev_err(dev, "PCIe DRV: failed to set max OPP: %d\n", ret);
			return ret;
		}
	}

	ret = icc_enable(pcie->icc_cpu);
	if (ret) {
		dev_err(dev, "PCIe DRV: failed to enable icc_cpu: %d\n", ret);
		return ret;
	}

	ret = icc_enable(pcie->icc_mem);
	if (ret) {
		dev_err(dev, "PCIe DRV: failed to enable icc_mem: %d\n", ret);
		goto err_icc_cpu;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret) {
		dev_err(dev, "PCIe DRV: failed to enable supplies: %d\n", ret);
		goto err_icc_mem;
	}

	list_for_each_entry(port, &pcie->ports, list) {
		ret = phy_set_mode_ext(port->phy, PHY_MODE_PCIE,
				       PHY_MODE_PCIE_DRV_RESUME);
		if (ret) {
			dev_err(dev, "PCIe DRV: failed to resume PHY: %d\n", ret);
			goto err_phy;
		}
	}

	for (i = 0; i < res->num_clks; i++) {
		if (!qcom_pcie_drv_clk_is_suppressible(res->clks[i].id)) {
			ret = clk_prepare_enable(res->clks[i].clk);
			if (ret) {
				dev_err(dev, "PCIe DRV: failed to enable clk %s: %d\n",
					res->clks[i].id, ret);
				goto err_clks;
			}
		}
	}

	if (READ_ONCE(qcom_pcie_drv_rpdev))
		qcom_pcie_drv_send_cmd(pcie, &pcie->drv->drv_disable);

	/* Always ungate CLKREQ# after DRV resume (matches downstream pci-msm) */
	val = readl_relaxed(pcie->parf + PARF_CLKREQ_OVERRIDE);
	val &= ~(PARF_CLKREQ_IN_ENABLE | PARF_CLKREQ_IN_VALUE);
	writel_relaxed(val, pcie->parf + PARF_CLKREQ_OVERRIDE);

	WRITE_ONCE(pcie->pci->cfg_access_disabled, false);
	smp_wmb();
	pcie->drv_suspended = false;

	if (pcie->drv->saved_link_speed) {
		qcom_pcie_drv_set_link_speed(pcie, pcie->drv->saved_link_speed);
		pcie->drv->saved_link_speed = 0;
	}

	qcom_pcie_icc_opp_update(pcie);

	return 0;

err_clks:
	while (--i >= 0) {
		if (!qcom_pcie_drv_clk_is_suppressible(res->clks[i].id))
			clk_disable_unprepare(res->clks[i].clk);
	}
err_phy:
	list_for_each_entry(port, &pcie->ports, list)
		phy_set_mode_ext(port->phy, PHY_MODE_PCIE,
				 PHY_MODE_PCIE_DRV_SUSPEND);
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
err_icc_mem:
	icc_disable(pcie->icc_mem);
err_icc_cpu:
	icc_disable(pcie->icc_cpu);

	return ret;
}

static int qcom_pcie_drv_rpmsg_cb(struct rpmsg_device *rpdev, void *data,
				  int len, void *priv, u32 src)
{
	while (len > 0) {
		struct qcom_pcie_drv_header *hdr;
		struct qcom_pcie *pcie;
		struct qcom_pcie_drv_info *drv;
		u32 status;

		if (len < sizeof(*hdr))
			return -EINVAL;

		hdr = data;
		data += sizeof(*hdr);
		len -= sizeof(*hdr);

		if (hdr->dev_id >= QCOM_PCIE_DRV_MAX_RC)
			return -EINVAL;

		pcie = READ_ONCE(qcom_pcie_drv_rcs[hdr->dev_id]);
		if (!pcie || !pcie->drv)
			return -ENODEV;
		drv = pcie->drv;

		if (hdr->msg_id != QCOM_PCIE_DRV_MSG_ID_ACK ||
		    hdr->payload_size != sizeof(status) ||
		    len < sizeof(status))
			return -EINVAL;

		memcpy(&status, data, sizeof(status));
		data += sizeof(status);
		len -= sizeof(status);

		if (hdr->reply_seq != drv->reply_seq) {
			dev_warn(&rpdev->dev,
				 "PCIe DRV RC%u: unexpected reply_seq %u (expected %u)\n",
				 drv->dev_id, hdr->reply_seq, drv->reply_seq);
			return -EINVAL;
		}

		drv->ack_status = status;
		complete(&drv->completion);
	}

	return 0;
}

static int qcom_pcie_drv_rpmsg_probe(struct rpmsg_device *rpdev)
{
	WRITE_ONCE(qcom_pcie_drv_rpdev, rpdev);
	dev_info(&rpdev->dev, "PCIe DRV RPMSG channel connected\n");

	return 0;
}

static void qcom_pcie_drv_rpmsg_remove(struct rpmsg_device *rpdev)
{
	WRITE_ONCE(qcom_pcie_drv_rpdev, NULL);
	dev_info(&rpdev->dev, "PCIe DRV RPMSG channel disconnected\n");
}

static const struct rpmsg_device_id qcom_pcie_drv_rpmsg_id_table[] = {
	{ .name = "pcie_drv" },
	{ },
};

static struct rpmsg_driver qcom_pcie_drv_rpmsg_driver = {
	.id_table = qcom_pcie_drv_rpmsg_id_table,
	.probe = qcom_pcie_drv_rpmsg_probe,
	.remove = qcom_pcie_drv_rpmsg_remove,
	.callback = qcom_pcie_drv_rpmsg_cb,
	.drv = {
		.name = "qcom-pcie-drv",
	},
};

#else /* !CONFIG_RPMSG */

static inline void qcom_pcie_drv_probe_dt(struct qcom_pcie *pcie) { }
static inline int qcom_pcie_drv_suspend(struct qcom_pcie *pcie) { return -ENODEV; }
static inline int qcom_pcie_drv_resume(struct qcom_pcie *pcie) { return -ENODEV; }

#endif /* CONFIG_RPMSG */

static int qcom_pcie_probe(struct platform_device *pdev)
{
	const struct qcom_pcie_cfg *pcie_cfg;
	struct qcom_pcie_port *port, *tmp;
	struct device *dev = &pdev->dev;
	struct qcom_pcie *pcie;
	struct dw_pcie_rp *pp;
	struct resource *res;
	struct dw_pcie *pci;
	int ret;

	pcie_cfg = of_device_get_match_data(dev);
	if (!pcie_cfg) {
		dev_err(dev, "No platform data\n");
		return -ENODATA;
	}

	if (!pcie_cfg->firmware_managed && !pcie_cfg->ops) {
		dev_err(dev, "No platform ops\n");
		return -ENODATA;
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_get_sync(dev);
	if (ret < 0)
		goto err_pm_runtime_put;

	if (pcie_cfg->firmware_managed) {
		struct pci_host_bridge *bridge;
		struct pci_config_window *cfg;

		bridge = devm_pci_alloc_host_bridge(dev, 0);
		if (!bridge) {
			ret = -ENOMEM;
			goto err_pm_runtime_put;
		}

		/* Parse and map our ECAM configuration space area */
		cfg = pci_host_common_ecam_create(dev, bridge,
				&pci_qcom_ecam_ops);
		if (IS_ERR(cfg)) {
			ret = PTR_ERR(cfg);
			goto err_pm_runtime_put;
		}

		bridge->sysdata = cfg;
		bridge->ops = (struct pci_ops *)&pci_qcom_ecam_ops.pci_ops;
		bridge->msi_domain = true;

		ret = pci_host_probe(bridge);
		if (ret)
			goto err_pm_runtime_put;

		return 0;
	}

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	pci = devm_kzalloc(dev, sizeof(*pci), GFP_KERNEL);
	if (!pci) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	INIT_LIST_HEAD(&pcie->ports);

	pci->dev = dev;
	pci->ops = &dw_pcie_ops;
	pp = &pci->pp;

	pcie->pci = pci;

	pcie->cfg = pcie_cfg;

	pcie->parf = devm_platform_ioremap_resource_byname(pdev, "parf");
	if (IS_ERR(pcie->parf)) {
		ret = PTR_ERR(pcie->parf);
		goto err_pm_runtime_put;
	}

	/* MHI region is optional */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mhi");
	if (res) {
		pcie->mhi = devm_ioremap_resource(dev, res);
		if (IS_ERR(pcie->mhi)) {
			ret = PTR_ERR(pcie->mhi);
			goto err_pm_runtime_put;
		}
	}

	/* OPP table is optional */
	ret = devm_pm_opp_of_add_table(dev);
	if (ret && ret != -ENODEV) {
		dev_err_probe(dev, ret, "Failed to add OPP table\n");
		goto err_pm_runtime_put;
	}

	/*
	 * Before the PCIe link is initialized, vote for highest OPP in the OPP
	 * table, so that we are voting for maximum voltage corner for the
	 * link to come up in maximum supported speed. At the end of the
	 * probe(), OPP will be updated using qcom_pcie_icc_opp_update().
	 */
	if (!ret) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret) {
			dev_err_probe(dev, ret, "Failed to set max OPP\n");
			goto err_pm_runtime_put;
		}

		pcie->use_pm_opp = true;
	} else {
		/* Skip ICC init if OPP is supported as it is handled by OPP */
		ret = qcom_pcie_icc_init(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	ret = pcie->cfg->ops->get_resources(pcie);
	if (ret)
		goto err_pm_runtime_put;

	pp->ops = &qcom_pcie_dw_ops;

	ret = qcom_pcie_parse_ports(pcie);
	if (ret) {
		if (ret != -ENOENT) {
			dev_err_probe(pci->dev, ret,
				      "Failed to parse Root Port: %d\n", ret);
			goto err_pm_runtime_put;
		}

		/*
		 * In the case of properties not populated in Root Port node,
		 * fallback to the legacy method of parsing the Host Bridge
		 * node. This is to maintain DT backwards compatibility.
		 */
		ret = qcom_pcie_parse_legacy_binding(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	platform_set_drvdata(pdev, pcie);

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "cannot initialize host\n");
		goto err_phy_exit;
	}

	qcom_pcie_icc_opp_update(pcie);

	qcom_pcie_drv_probe_dt(pcie);

	if (pcie->mhi)
		qcom_pcie_init_debugfs(pcie);

	return 0;

err_phy_exit:
	list_for_each_entry_safe(port, tmp, &pcie->ports, list) {
		phy_exit(port->phy);
		list_del(&port->list);
	}
err_pm_runtime_put:
	pm_runtime_put(dev);
	pm_runtime_disable(dev);

	return ret;
}

static int qcom_pcie_suspend_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret = 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	ret = qcom_pcie_drv_suspend(pcie);
	if (!ret)
		return 0;
	if (ret == -EBUSY)
		return ret;

	/*
	 * Set minimum bandwidth required to keep data path functional during
	 * suspend.
	 */
	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0, kBps_to_icc(1));
		if (ret) {
			dev_err(dev,
				"Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
			return ret;
		}
	}

	/*
	 * Turn OFF the resources only for controllers without active PCIe
	 * devices. For controllers with active devices, the resources are kept
	 * ON and the link is expected to be in L0/L1 (sub)states.
	 *
	 * Turning OFF the resources for controllers with active PCIe devices
	 * will trigger access violation during the end of the suspend cycle,
	 * as kernel tries to access the PCIe devices config space for masking
	 * MSIs.
	 *
	 * Also, it is not desirable to put the link into L2/L3 state as that
	 * implies VDD supply will be removed and the devices may go into
	 * powerdown state. This will affect the lifetime of the storage devices
	 * like NVMe.
	 */
	if (!dw_pcie_link_up(pcie->pci)) {
		WRITE_ONCE(pcie->pci->cfg_access_disabled, true);
		smp_wmb();
		qcom_pcie_host_deinit(&pcie->pci->pp);
		pcie->suspended = true;
	}

	/*
	 * Only disable CPU-PCIe interconnect path if the suspend is non-S2RAM.
	 * Because on some platforms, DBI access can happen very late during the
	 * S2RAM and a non-active CPU-PCIe interconnect path may lead to NoC
	 * error.
	 */
	if (pm_suspend_target_state != PM_SUSPEND_MEM) {
		ret = icc_disable(pcie->icc_cpu);
		if (ret)
			dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n", ret);

		if (pcie->use_pm_opp)
			dev_pm_opp_set_opp(pcie->pci->dev, NULL);
	}
	return ret;
}

static int qcom_pcie_resume_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	if (pcie->drv_suspended)
		return qcom_pcie_drv_resume(pcie);

	if (pm_suspend_target_state != PM_SUSPEND_MEM) {
		if (pcie->use_pm_opp) {
			ret = qcom_pcie_set_max_opp(dev);
			if (ret) {
				dev_err(dev, "Failed to set max OPP: %d\n", ret);
				return ret;
			}
		}

		ret = icc_enable(pcie->icc_cpu);
		if (ret) {
			dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n", ret);
			return ret;
		}
	}

	if (pcie->suspended) {
		ret = qcom_pcie_host_init(&pcie->pci->pp);
		if (ret)
			return ret;

		WRITE_ONCE(pcie->pci->cfg_access_disabled, false);
		smp_wmb();
		pcie->suspended = false;
	}

	qcom_pcie_icc_opp_update(pcie);

	return 0;
}

/*
 * Perform a full D3cold link cycle (D3hot -> PME_Turn_Off/L23 -> PERST# LOW +
 * PHY/clock power-off -> full RC/PHY re-init + PERST# HIGH + link retrain ->
 * restore PCI config & ASPM/L1SS).
 *
 * Required on SM8250 + SDX55 after AMSS Mission Mode entry (matching downstream
 * mhi_qcom.c mhi_force_suspend() on MHI_CB_EE_MISSION_MODE) so SDX55 firmware
 * runs pcie_enable_endpoint(), loads mission-mode PCIe PHY settings, and clears
 * its internal PARF_PM_CTRL[5] (REQ_NOT_ENTR_L1).
 */
int qcom_pcie_d3cold_cycle(struct pci_dev *pdev)
{
	struct pci_dev *rp;
	struct dw_pcie_rp *pp;
	struct dw_pcie *pci;
	struct qcom_pcie *pcie;
	u32 val = 0, id = 0xffffffff;
	u16 devctl2 = 0;
	pci_dev_flags_t saved_flags;
	int ret, l23_ret = -ENODEV, i;

	rp = pcie_find_root_port(pdev);
	if (!rp || !rp->bus || !rp->bus->sysdata)
		return -ENODEV;

	pp = rp->bus->sysdata;
	pci = to_dw_pcie_from_pp(pp);
	pcie = to_qcom_pcie(pci);

	pci_clear_master(pdev);
	ret = pci_save_state(pdev);
	if (ret)
		return ret;
	ret = pci_save_state(rp);
	if (ret)
		return ret;

	/*
	 * Clear LTR_EN on EP before writing D3hot so SDX55's D-state ISR
	 * (pcie_core_send_ltr(0)) returns immediately instead of busy-polling
	 * up to 10 ms before notifying mhi_sm to set READY_ENTR_L23.
	 * pci_restore_state() restores LTR_EN on resume.
	 */
	pcie_capability_read_word(pdev, PCI_EXP_DEVCTL2, &devctl2);
	if (devctl2 & PCI_EXP_DEVCTL2_LTR_EN)
		pcie_capability_write_word(pdev, PCI_EXP_DEVCTL2,
					   devctl2 & ~PCI_EXP_DEVCTL2_LTR_EN);

	pci_disable_device(pdev);
	/*
	 * Temporarily clear PCI_DEV_FLAGS_NO_D3 so this one-shot link cycle
	 * transitions the endpoint into D3hot before PME_Turn_Off.
	 */
	saved_flags = pdev->dev_flags;
	pdev->dev_flags &= ~PCI_DEV_FLAGS_NO_D3;
	pci_set_power_state(pdev, PCI_D3hot);
	/* Wait for SDX55's D3hot ISR + mhi_sm to assert READY_ENTR_L23. */
	msleep(50);

	WRITE_ONCE(pci->cfg_access_disabled, true);
	smp_wmb();

	if (pci->elbi_base) {
		writel_relaxed(ELBI_SYS_CTRL_PME_TURNOFF_MSG,
			       pci->elbi_base + ELBI_SYS_CTRL);
		wmb();
		l23_ret = readl_poll_timeout(pcie->parf + PARF_PM_STTS, val,
					     val & PARF_PM_STTS_L23_READY,
					     10000, 200000);
	}

	if (l23_ret) {
		/*
		 * Never drop PERST# if L23_Ready was not acknowledged: doing so
		 * on a live link triggers PCIE_LINK_DOWN -> SYSERR on SDX55.
		 */
		dev_err(pci->dev,
			"D3cold link cycle aborted: L23_Ready timeout (PM_STTS=0x%08x)\n",
			val);
		WRITE_ONCE(pci->cfg_access_disabled, false);
		smp_wmb();
		pci_set_power_state(pdev, PCI_D0);
		pdev->dev_flags = saved_flags;
		pci_restore_state(pdev);
		ret = pci_enable_device(pdev);
		if (ret)
			dev_err(pci->dev, "D3cold abort re-enable failed: %d\n", ret);
		pci_set_master(pdev);
		return l23_ret;
	}

	qcom_pcie_host_deinit(pp);
	msleep(50);

	ret = qcom_pcie_host_init(pp);
	if (ret) {
		dev_err(pci->dev, "D3cold cycle host_init failed: %d\n", ret);
		WRITE_ONCE(pci->cfg_access_disabled, false);
		smp_wmb();
		return ret;
	}

	ret = dw_pcie_setup_rc(pp);
	if (ret)
		dev_warn(pci->dev, "D3cold cycle setup_rc returned %d\n", ret);

	ret = dw_pcie_start_link(pci);
	if (ret)
		dev_warn(pci->dev, "D3cold cycle start_link returned %d\n", ret);

	/*
	 * Re-enable config/DBI access before polling dw_pcie_link_up(), since
	 * qcom_pcie_link_up() returns false whenever cfg_access_disabled is set.
	 */
	WRITE_ONCE(pci->cfg_access_disabled, false);
	smp_wmb();

	ret = -ETIMEDOUT;
	for (i = 0; i < 200; i++) {
		if (dw_pcie_link_up(pci)) {
			ret = 0;
			break;
		}
		usleep_range(5000, 6000);
	}
	if (ret)
		dev_err(pci->dev, "D3cold cycle link up timed out (LTSSM=0x%08x)\n",
			readl_relaxed(pcie->parf + PARF_LTSSM));

	for (i = 0; i < 200; i++) {
		pci_read_config_dword(pdev, PCI_VENDOR_ID, &id);
		if (id != 0xffffffff && id != 0)
			break;
		usleep_range(1000, 1500);
	}

	pci_restore_state(rp);
	pci_set_power_state(pdev, PCI_D0);
	pdev->dev_flags = saved_flags;
	pci_restore_state(pdev);
	ret = pci_enable_device(pdev);
	if (ret)
		dev_err(pci->dev, "D3cold cycle pci_enable_device failed: %d\n", ret);
	pci_set_master(pdev);

	pci_enable_link_state(pdev, PCIE_LINK_STATE_ALL);
	qcom_pcie_icc_opp_update(pcie);

	dev_info(pci->dev, "D3cold link cycle complete (id=0x%08x)\n", id);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_pcie_d3cold_cycle);

static const struct of_device_id qcom_pcie_match[] = {
	{ .compatible = "qcom,pcie-apq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-apq8084", .data = &cfg_1_0_0 },
	{ .compatible = "qcom,pcie-ipq4019", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-ipq5018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq6018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8064-v2", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8074", .data = &cfg_2_3_3 },
	{ .compatible = "qcom,pcie-ipq8074-gen3", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq9574", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-msm8996", .data = &cfg_2_3_2 },
	{ .compatible = "qcom,pcie-qcs404", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-sa8255p", .data = &cfg_fw_managed },
	{ .compatible = "qcom,pcie-sa8540p", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sa8775p", .data = &cfg_1_34_0},
	{ .compatible = "qcom,pcie-sc7280", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8180x", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8280xp", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sdm845", .data = &cfg_2_7_0 },
	{ .compatible = "qcom,pcie-sdx55", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8150", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8250", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8350", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie0", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie1", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8550", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-x1e80100", .data = &cfg_sc8280xp },
	{ }
};

static void qcom_fixup_class(struct pci_dev *dev)
{
	dev->class = PCI_CLASS_BRIDGE_PCI_NORMAL;
}
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0101, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0104, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0106, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0107, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0302, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1000, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1001, qcom_fixup_class);

static const struct dev_pm_ops qcom_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(qcom_pcie_suspend_noirq, qcom_pcie_resume_noirq)
};

static struct platform_driver qcom_pcie_driver = {
	.probe = qcom_pcie_probe,
	.driver = {
		.name = "qcom-pcie",
		.suppress_bind_attrs = true,
		.of_match_table = qcom_pcie_match,
		.pm = &qcom_pcie_pm_ops,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
static int __init qcom_pcie_init(void)
{
	int ret;

	ret = platform_driver_register(&qcom_pcie_driver);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_RPMSG)
	ret = register_rpmsg_driver(&qcom_pcie_drv_rpmsg_driver);
	if (ret)
		pr_warn("qcom-pcie: failed to register pcie_drv rpmsg driver: %d\n",
			ret);
#endif

	return 0;
}
device_initcall(qcom_pcie_init);
