/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_QCOM_PCIE_QCOM_H
#define __LINUX_SOC_QCOM_PCIE_QCOM_H

#include <linux/errno.h>

struct pci_dev;

#if IS_ENABLED(CONFIG_PCIE_QCOM)
int qcom_pcie_d3cold_cycle(struct pci_dev *pdev);
#else
static inline int qcom_pcie_d3cold_cycle(struct pci_dev *pdev)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* __LINUX_SOC_QCOM_PCIE_QCOM_H */
