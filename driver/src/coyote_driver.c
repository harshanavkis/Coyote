/*
 * Copyright (c) 2025,  Systems Group, ETH Zurich
 * All rights reserved.
 *
 * This file is part of the Coyote device driver for Linux.
 * Coyote can be found at: https://github.com/fpgasystems/Coyote
 *
 * This source code is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * The full GNU General Public License is included in this distribution in
 * the file called "COPYING". If not found, a copy of the GNU General Public  
 * License can be found <https://www.gnu.org/licenses/>.
 */

#include <linux/slab.h>
#include "coyote_driver.h"

/*
* Variables exposed to the user when inserting the driver
* These values can be (and in some cases should be, e.g. IP & MAC) modified by the user
*/

/// FPGA IP address; on the ETHZ HACC it can be obtained from hdev
char *ip_addr = "0B01D4D1";
module_param(ip_addr, charp, 0000);
MODULE_PARM_DESC(ip_addr, "FPGA IP address (hex)");

/// FPGA MAC address; on the ETHZ HACC it can be obtained from hdev
char *mac_addr = "000A35029DE5";
module_param(mac_addr, charp, 0000);
MODULE_PARM_DESC(mac_addr, "FPGA MAC address (hex)");

/// End-of-start-up time (in clock cycles); after which reconfiguration is assumed completed
/// Primarily needed on the U55C, which has no mechanism to detect when the bitstream has been loaded
long int eost = 1000000;
module_param(eost, long, 0000);
MODULE_PARM_DESC(eost, "EOS time");

/// Enable (true) unified memory, using Linux heteregenous memory management; alternative is to use shared virtual memory implemented in get_user_pages
/// NOTE: HMM has been deprecated in Coyote, but for those interested in using it, the source code can be foud in LEGACY (unlikely to work without some fixes etc.)
/// NOTE: If used, it need to be enabled both during driver comilation by passing -DHMM_KERNEL=1 and driver insertion (insmod)
bool en_hmm = false;
module_param(en_hmm, bool, 0000);
MODULE_PARM_DESC(en_hmm, "Enable HMM");

/// Only the card in this slot (e.g. 0000:a1:00.0); empty = every card of this driver's type. With two cards in a host, load one driver
/// per card (INST, Makefile): the buffer tables are indexed by vFPGA and ctid only, so one driver must not serve two cards
char *only_slot = "";
module_param_named(slot, only_slot, charp, 0444);
MODULE_PARM_DESC(slot, "PCI slot of the only card to take (dddd:bb:dd.f), default any");

/// PCIe relaxed ordering for the card's writes (default on, as before). Off: the card's writes into a GPU's memory keep their order (data before flag)
bool relaxed_ordering = true;
module_param(relaxed_ordering, bool, 0444);
MODULE_PARM_DESC(relaxed_ordering, "PCIe relaxed ordering on (1, default) or cleared (0)");

// Include the DMA Buffer mechanism to enable peer-to-peer DMA transfers between FPGAs and GPUs
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS("DMA_BUF");
#else
MODULE_IMPORT_NS(DMA_BUF);
#endif

/// Other PCIe devices (e.g. the GPUs that store into Loom's window, "0000:03:00.0,0000:25:00.0") whose relaxed ordering is cleared while this driver is loaded and set
/// again when it is removed: their writes to the card then keep their order (a flag after its data)
static char *strict_order = "";
module_param(strict_order, charp, 0444);
MODULE_PARM_DESC(strict_order, "PCI devices (dddd:bb:dd.f, comma separated) whose relaxed ordering is cleared while loaded");
#define N_STRICT 8
static struct pci_dev *strict_dev[N_STRICT];
static bool strict_was[N_STRICT];

static void strict_order_apply(void) {
    char *list = kstrdup(strict_order, GFP_KERNEL), *cur = list, *tok; int n = 0;
    if (!list) return;
    while ((tok = strsep(&cur, ",")) && n < N_STRICT) {
        unsigned int dom, bus, dev, fn; u16 ctl = 0; struct pci_dev *pd;
        if (sscanf(tok, "%x:%x:%x.%x", &dom, &bus, &dev, &fn) != 4) continue;
        pd = pci_get_domain_bus_and_slot(dom, bus, PCI_DEVFN(dev, fn));
        if (!pd) { pr_warn("strict_order: no device %s\n", tok); continue; }
        pcie_capability_read_word(pd, PCI_EXP_DEVCTL, &ctl); strict_was[n] = ctl & PCI_EXP_DEVCTL_RELAX_EN;
        pcie_capability_clear_word(pd, PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_RELAX_EN); strict_dev[n++] = pd;
        pr_info("strict_order: relaxed ordering of %s cleared (was %s)\n", tok, strict_was[n - 1] ? "on" : "off");
    }
    kfree(list);
}

static void strict_order_undo(void) {
    for (int i = 0; i < N_STRICT; i++) if (strict_dev[i]) {
        if (strict_was[i]) pcie_capability_set_word(strict_dev[i], PCI_EXP_DEVCTL, PCI_EXP_DEVCTL_RELAX_EN);
        pr_info("strict_order: relaxed ordering of %s back %s\n", pci_name(strict_dev[i]), strict_was[i] ? "on" : "off"); pci_dev_put(strict_dev[i]); strict_dev[i] = NULL;
    }
}

static int __init coyote_init(void) {
    pr_info("Loading Coyote PCIe driver...\n");
    strict_order_apply();
    return pci_init();
}

static void __exit coyote_exit(void) {
    pr_info("Removing Coyote driver...\n");
    pci_exit();
    strict_order_undo();
}

module_init(coyote_init);
module_exit(coyote_exit);
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Coyote device driver");
MODULE_AUTHOR("Systems Group, ETH Zurich <https://github.com/fpgasystems>");
