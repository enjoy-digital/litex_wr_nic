/* SPDX-License-Identifier: BSD-2-Clause
 *
 * LitePCIe WR-NIC driver
 *
 * This file is part of LiteX-WR-NIC.
 *
 * Copyright (C) 2024      / Warsaw University of Technology
 * Copyright (C) 2018-2024 / EnjoyDigital  / <enjoy-digital.fr>
 * Copyright (C) 2022      / Tongchen126   / https://github.com/tongchen126
 *
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/ioctl.h>
#include <linux/init.h>
#include <linux/errno.h>
#include <linux/mm.h>
#include <linux/fs.h>
#include <linux/mmtimer.h>
#include <linux/miscdevice.h>
#include <linux/posix-timers.h>
#include <linux/interrupt.h>
#include <linux/time.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/delay.h>
#include <linux/wait.h>
#include <linux/log2.h>
#include <linux/poll.h>
#include <linux/cdev.h>
#include <linux/of_net.h>
#include <linux/etherdevice.h>
#include <linux/rtnetlink.h>
#include <linux/dma-mapping.h>
#include <linux/random.h>
#include <linux/bitops.h>
#include <linux/platform_device.h>
#include <linux/version.h>

#if defined(__arm__) || defined(__aarch64__)
#include <linux/dma-direct.h>
#endif

#include <linux/ptp_clock_kernel.h>

#include "litepcie.h"
#include "csr.h"
#include "config.h"
#include "flags.h"
#include "soc.h"

//#define DEBUG_CSR
//#define DEBUG_MSI

#define LITEPCIE_NAME "litepcie"
#define LITEPCIE_MINOR_COUNT 32

#ifndef CSR_BASE
#define CSR_BASE 0x00000000
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 10, 0)
#error "This driver needs Linux 5.10 or later (dma_alloc_noncoherent)."
#endif

/* CHECKME: Move to FPGA/CSR ?*/
static uint8_t liteeth_mac_addr_base[] = {0x10, 0xe2, 0xd5, 0x00, 0x00, 0x00};

/* -----------------------------------------------------------------------------------------------*/
/*                                     Structs and Definitions                                    */
/* -----------------------------------------------------------------------------------------------*/

/* Structure to hold the CSR addresses for an Ethernet MAC */
struct ethmac_csr_addresses {
	uint32_t sram_writer_errors_addr;
	uint32_t sram_writer_enable_addr;
	uint32_t sram_writer_pending_slots_addr;
	uint32_t sram_writer_pending_length_addr;
	uint32_t sram_writer_pending_clear_addr;
	uint32_t sram_writer_pcie_host_addrs_addr;
	uint32_t sram_reader_ready_addr;
	uint32_t sram_reader_pending_slots_addr;
	uint32_t sram_reader_pending_clear_addr;
	uint32_t sram_reader_slot_addr;
	uint32_t sram_reader_length_addr;
	uint32_t sram_reader_pcie_host_addrs_addr;
	uint32_t sram_reader_start_addr;
	uint32_t sram_reader_level_addr;
};

/* Structure to hold the parameters for an Ethernet MAC */
struct liteeth_params {
	uint32_t slot_size;
	uint32_t rx_slots;
	uint32_t tx_slots;
	uint32_t rx_ring;
	uint32_t rx_header;
	uint8_t  rx_interrupt;
	uint8_t  tx_interrupt;
	struct ethmac_csr_addresses csrs;
};

/* RX options of the gateware, not in the headers of the images without them:
 * - RX_RING:   the RX slots are used in ring order and are only reported once written.
 * - RX_HEADER: bytes before the frame in the host buffer (length in the first 16 bits), 0: none.
 */
#ifndef ETHMAC0_RX_RING
#define ETHMAC0_RX_RING 0
#endif
#ifndef ETHMAC1_RX_RING
#define ETHMAC1_RX_RING 0
#endif
#ifndef ETHMAC2_RX_RING
#define ETHMAC2_RX_RING 0
#endif
#ifndef ETHMAC0_RX_HEADER
#define ETHMAC0_RX_HEADER 0
#endif
#ifndef ETHMAC1_RX_HEADER
#define ETHMAC1_RX_HEADER 0
#endif
#ifndef ETHMAC2_RX_HEADER
#define ETHMAC2_RX_HEADER 0
#endif

/* Define the parameters and CSR addresses of an Ethernet MAC */
#define LITEETH_PARAMS(n) {                                                                        \
	.slot_size    = ETHMAC##n##_SLOT_SIZE,                                                     \
	.rx_slots     = ETHMAC##n##_RX_SLOTS,                                                      \
	.tx_slots     = ETHMAC##n##_TX_SLOTS,                                                      \
	.rx_ring      = ETHMAC##n##_RX_RING,                                                       \
	.rx_header    = ETHMAC##n##_RX_HEADER,                                                     \
	.rx_interrupt = ETHMAC##n##_RX_INTERRUPT,                                                  \
	.tx_interrupt = ETHMAC##n##_TX_INTERRUPT,                                                  \
	.csrs = {                                                                                  \
		.sram_writer_errors_addr          = CSR_ETHMAC##n##_SRAM_WRITER_ERRORS_ADDR,          \
		.sram_writer_enable_addr          = CSR_ETHMAC##n##_SRAM_WRITER_ENABLE_ADDR,          \
		.sram_writer_pending_slots_addr   = CSR_ETHMAC##n##_SRAM_WRITER_PENDING_SLOTS_ADDR,   \
		.sram_writer_pending_length_addr  = CSR_ETHMAC##n##_SRAM_WRITER_PENDING_LENGTH_ADDR,  \
		.sram_writer_pending_clear_addr   = CSR_ETHMAC##n##_SRAM_WRITER_PENDING_CLEAR_ADDR,   \
		.sram_writer_pcie_host_addrs_addr = CSR_ETHMAC##n##_SRAM_WRITER_PCIE_HOST_ADDRS_ADDR, \
		.sram_reader_ready_addr           = CSR_ETHMAC##n##_SRAM_READER_READY_ADDR,           \
		.sram_reader_pending_slots_addr   = CSR_ETHMAC##n##_SRAM_READER_PENDING_SLOTS_ADDR,   \
		.sram_reader_pending_clear_addr   = CSR_ETHMAC##n##_SRAM_READER_PENDING_CLEAR_ADDR,   \
		.sram_reader_slot_addr            = CSR_ETHMAC##n##_SRAM_READER_SLOT_ADDR,            \
		.sram_reader_length_addr          = CSR_ETHMAC##n##_SRAM_READER_LENGTH_ADDR,          \
		.sram_reader_pcie_host_addrs_addr = CSR_ETHMAC##n##_SRAM_READER_PCIE_HOST_ADDRS_ADDR, \
		.sram_reader_start_addr           = CSR_ETHMAC##n##_SRAM_READER_START_ADDR,           \
		.sram_reader_level_addr           = CSR_ETHMAC##n##_SRAM_READER_LEVEL_ADDR,           \
	},                                                                                         \
}

static const struct liteeth_params liteeth_params[] = {
#ifdef CSR_ETHMAC0_BASE
	LITEETH_PARAMS(0),
#endif
#ifdef CSR_ETHMAC1_BASE
	LITEETH_PARAMS(1),
#endif
#ifdef CSR_ETHMAC2_BASE
	LITEETH_PARAMS(2),
#endif
};

#define NUM_ETHMACS ARRAY_SIZE(liteeth_params)

#define LITEETH_MAX_SLOTS  32  /* Slots of the gateware pending registers */
#define LITEETH_DMA_ALIGN  512 /* The gateware rounds the DMA lengths up to 512 bytes */
#define LITEETH_RX_LIGHT   1   /* More RX frames waiting than this: poll with the MSIs masked */
#define LITEETH_RX_WAIT_US 50  /* Max time for a started RX DMA to land in the host memory */

/* Structure to hold a DMA buffer, tied to one slot of the gateware for the life of the device */
struct liteeth_buffer {
	void *data;             /* CPU address */
	dma_addr_t dma;         /* DMA address (32-bit) */
	struct sk_buff *skb;    /* TX: Socket buffer being sent */
};

/* Structure to hold the LiteEth device information */
struct liteeth_device {
	struct net_device *netdev;            /* Network device */
	struct litepcie_device *litepcie_dev; /* LitePCIe device */
	struct napi_struct napi;              /* NAPI structure */
	const struct ethmac_csr_addresses *csrs; /* Pointer to CSR addresses */
	int index;                            /* Index of the Ethernet interface */
	uint32_t slot_size;                   /* Slot size */
	uint32_t irq_mask;                    /* RX + TX bits in the MSI enable register */
	uint32_t irq_seq;                     /* Number of NAPI polls started (litepcie_dev->irq_lock) */

	/* Rx (NAPI poll only) */
	uint32_t num_rx_slots;                /* Number of reception slots */
	uint32_t rx_batch;                    /* Slots handled between two reads of the pending slots */
	uint32_t rx_ring;                     /* The gateware uses the slots in ring order */
	uint32_t rx_header;                   /* Bytes before the frame in the buffers */
	uint32_t rx_free;                     /* Slots owned by the gateware, not reported pending yet */
	uint32_t rx_done;                     /* Slots handled, not given back to the gateware yet */
	uint32_t rx_next;                     /* Next slot of the ring (0 without rx_ring) */
	uint32_t rx_first;                    /* First entry of rx_queue */
	uint32_t rx_count;                    /* Entries in rx_queue */
	uint8_t  rx_queue[LITEETH_MAX_SLOTS]; /* Slots to handle, in arrival order */
	bool     rx_busy;                     /* Several frames were waiting: MSIs stay masked */
	uint64_t rx_poison;                   /* Value of the bytes not yet written by the DMA */
	struct liteeth_buffer rx_buffer[LITEETH_MAX_SLOTS];

	/* Tx: ring, tx_head - tx_tail slots are owned by the gateware */
	uint32_t num_tx_slots;                /* Number of transmission slots */
	uint32_t tx_wake;                     /* Free slots needed to wake the queue */
	struct liteeth_buffer tx_buffer[LITEETH_MAX_SLOTS];
	uint32_t tx_head ____cacheline_aligned_in_smp; /* Frames started (start_xmit) */
	uint32_t tx_head_slot;                /* Next slot to start */
	uint32_t tx_length;                   /* Last value of the length register */
	uint32_t tx_tail ____cacheline_aligned_in_smp; /* Frames completed (NAPI poll) */
	uint32_t tx_tail_slot;                /* Next slot to complete */

	uint32_t rx_missed;                   /* Last value of the errors register (no free slot) */
};

/* Structure to hold the interrupt vector information */
struct litepcie_irq {
	struct litepcie_device *litepcie_dev;
	uint32_t mask;                        /* Bits of the MSI enable register sent on this vector */
};

/* Structure to hold the LitePCIe device information */
struct litepcie_device {
	struct pci_dev *dev;                          /* PCI device */
	struct platform_device *uart;                 /* UART platform device */
	struct liteeth_device *liteeth_devs[NUM_ETHMACS]; /* LiteEth devices */
	int board_idx;                                   /* Probe order, for unique MAC addresses */
	resource_size_t bar0_size;                    /* Size of BAR0 */
	phys_addr_t bar0_phys_addr;                   /* Physical address of BAR0 */
	uint8_t __iomem *bar0_addr;                   /* Virtual address of BAR0 */
	int irqs;                                     /* Number of IRQs */
	struct litepcie_irq irq[32];                  /* IRQ vectors */
	spinlock_t irq_lock;                          /* Protects irq_enable and its register */
	uint32_t irq_enable;                          /* Shadow of the MSI enable register */

	/* PTP/PTM */
	spinlock_t tmreg_lock;
	struct ptp_clock *litepcie_ptp_clock;
	struct system_time_snapshot snapshot;
	struct ptp_clock_info ptp_caps;
	u64 t1_prev;
	u64 t4_prev;
};

static int litepcie_major;
static int litepcie_minor_idx;
static DEFINE_IDA(litepcie_board_ida); /* Board index (lowest free): gives each board its MACs. */
static struct class *litepcie_class;
static dev_t litepcie_dev_t;

/* -----------------------------------------------------------------------------------------------*/
/*                                 LitePCIe MMAP                                                  */
/* -----------------------------------------------------------------------------------------------*/

/* Function to read a 32-bit value from a LitePCIe device register */
static inline uint32_t litepcie_readl(struct litepcie_device *s, uint32_t addr)
{
	uint32_t val;

	val = readl(s->bar0_addr + addr - CSR_BASE);
#ifdef DEBUG_CSR
	dev_dbg(&s->dev->dev, "csr_read: 0x%08x @ 0x%08x", val, addr);
#endif
	return val;
}

/* Function to write a 32-bit value to a LitePCIe device register */
static inline void litepcie_writel(struct litepcie_device *s, uint32_t addr, uint32_t val)
{
#ifdef DEBUG_CSR
	dev_dbg(&s->dev->dev, "csr_write: 0x%08x @ 0x%08x", val, addr);
#endif
	writel(val, s->bar0_addr + addr - CSR_BASE);
}

/* -----------------------------------------------------------------------------------------------*/
/*                               LitePCIe Interrupts                                              */
/* -----------------------------------------------------------------------------------------------*/

/* The MSI enable register is only written through its shadow: masking or unmasking an interface costs
 * one posted write, no read. A pulse of a masked bit is lost in the gateware (no MSI, no latch): after
 * an unmask, the pending slots must be read again, which also flushes the write.
 */

/* Function to update the MSI enable register (irq_lock held) */
static void __litepcie_irq_update(struct litepcie_device *s, uint32_t clear, uint32_t set)
{
	uint32_t enable = (s->irq_enable & ~clear) | set;

	if (enable != s->irq_enable) {
		s->irq_enable = enable;
		litepcie_writel(s, CSR_PCIE_MSI_ENABLE_ADDR, enable);
	}
}

/* Function to mask the MSIs of an interface */
static void liteeth_irq_mask(struct liteeth_device *liteeth_priv)
{
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	unsigned long flags;

	spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
	__litepcie_irq_update(litepcie_dev, liteeth_priv->irq_mask, 0);
	spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);
}

/* Function to unmask the MSIs of an interface */
static void liteeth_irq_unmask(struct liteeth_device *liteeth_priv)
{
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	unsigned long flags;

	spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
	__litepcie_irq_update(litepcie_dev, 0, liteeth_priv->irq_mask);
	spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);
}

/* Function to get the MSI enable bits that are sent on a vector */
static uint32_t litepcie_vector_mask(int irqs, int vector)
{
#ifndef CSR_PCIE_MSI_CLEAR_ADDR
	uint32_t used = 0;
	int i;

	/* MSI MultiVector / MSI-X: one vector per bit (when the host gave enough of them) */
	for (i = 0; i < NUM_ETHMACS; i++)
		used |= BIT(liteeth_params[i].rx_interrupt) | BIT(liteeth_params[i].tx_interrupt);
	if (irqs >= fls(used))
		return BIT(vector);
#endif
	/* Single MSI: shared by all bits */
	return ~0;
}

/* Function to handle interrupts for LitePCIe device: no register read. With a shared vector, all the
 * unmasked interfaces are scheduled: an idle one costs one read in its poll, not more than reading the
 * vector register here would, and the masked ones (being polled) are skipped.
 */
static irqreturn_t litepcie_interrupt(int irq, void *data)
{
	struct litepcie_irq *litepcie_irq = data;
	struct litepcie_device *litepcie_dev = litepcie_irq->litepcie_dev;
	struct liteeth_device *ready[NUM_ETHMACS];
	uint32_t mask = 0;
	unsigned long flags;
	int i, n = 0;

	spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
	for (i = 0; i < NUM_ETHMACS; i++) {
		struct liteeth_device *liteeth_priv = litepcie_dev->liteeth_devs[i];

		if (!liteeth_priv || !(liteeth_priv->irq_mask & litepcie_irq->mask & litepcie_dev->irq_enable))
			continue;

		/* Already scheduled: NAPI remembers this one (it will poll again), stop the next ones */
		if (napi_schedule_prep(&liteeth_priv->napi))
			ready[n++] = liteeth_priv;
		else
			mask |= liteeth_priv->irq_mask;
	}
	__litepcie_irq_update(litepcie_dev, mask, 0);
	spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);

	for (i = 0; i < n; i++)
		__napi_schedule(&ready[i]->napi);

#ifdef DEBUG_MSI
	dev_dbg(&litepcie_dev->dev->dev, "MSI: 0x%x, %d scheduled\n", litepcie_irq->mask, n);
#endif

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------------------------*/
/*                                   LiteEth / NetDev                                             */
/* -----------------------------------------------------------------------------------------------*/

/* Each slot of the gateware has its own DMA buffer, below 4GB and mapped for the life of the device:
 * the frames are copied. The host addresses of the gateware are 32-bit and without IOMMU most of the
 * socket buffers are above: mapping them would copy too (swiotlb), and whole slots. It also means that
 * a slot always has a valid buffer, that nothing is written to the gateware to recycle it, and that
 * the 512-byte granularity of the DMAs never reaches the memory after a frame.
 */

/* Function to read a register of the interface. A failed read (device that left the bus, link error)
 * gives all ones: check with a register that is never all ones (enable is 0 or 1), then read again, as 32
 * pending slots also read all ones.
 */
static int liteeth_read(struct liteeth_device *liteeth_priv, uint32_t addr, uint32_t *value)
{
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;

	*value = litepcie_readl(litepcie_dev, addr);
	if (likely(*value != 0xffffffff))
		return 0;
	if (litepcie_readl(litepcie_dev, liteeth_priv->csrs->sram_writer_enable_addr) == 0xffffffff)
		return -ENODEV;
	*value = litepcie_readl(litepcie_dev, addr);
	return 0;
}

/* Rx --------------------------------------------------------------------------------------------- */

/* Function to fill the start of a RX buffer with the poison (see liteeth_rx_wait) */
static void liteeth_rx_poison(struct liteeth_device *liteeth_priv, uint32_t slot, uint32_t length)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];

	memset64(buffer->data, liteeth_priv->rx_poison, length / sizeof(uint64_t));
	dma_sync_single_for_device(&liteeth_priv->litepcie_dev->dev->dev, buffer->dma, length, DMA_BIDIRECTIONAL);
}

/* Function to get the number of bytes written by the DMA of a frame: rounded up by the gateware */
static uint32_t liteeth_rx_dma_length(struct liteeth_device *liteeth_priv, uint32_t length)
{
	return min((length / LITEETH_DMA_ALIGN + 1) * LITEETH_DMA_ALIGN, liteeth_priv->slot_size);
}

/* Function to wait for the end of the DMA of a slot. Depending on the image, a slot is reported pending
 * when its DMA starts or when it ends: in the first case, the last slot reported can still be in transfer.
 * The poison (random, never seen on the wire) is replaced in order: the DMA is over when the last word it
 * writes has changed. This word can be after the frame, but the slot can't be filled with the poison again
 * before.
 */
static bool liteeth_rx_wait(struct liteeth_device *liteeth_priv, uint32_t slot, uint32_t used)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];
	uint64_t *last = (uint64_t *)(buffer->data + used) - 1;
	int i;

	for (i = 0; i < LITEETH_RX_WAIT_US; i++) {
		dma_sync_single_for_cpu(&liteeth_priv->litepcie_dev->dev->dev, buffer->dma, used, DMA_BIDIRECTIONAL);
		if (READ_ONCE(*last) != liteeth_priv->rx_poison) {
			dma_rmb();
			return true;
		}
		udelay(1);
	}
	return false;
}

/* Function to get the length of the frame of a RX slot: from the header written with the frame, else
 * from the gateware (one read per frame)
 */
static int liteeth_rx_length(struct liteeth_device *liteeth_priv, uint32_t slot, uint32_t *length)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];

	if (liteeth_priv->rx_header) {
		dma_sync_single_for_cpu(&liteeth_priv->litepcie_dev->dev->dev, buffer->dma,
			liteeth_priv->rx_header, DMA_BIDIRECTIONAL);
		*length = le16_to_cpup(buffer->data);
		return 0;
	}
	return liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_length_addr + (slot << 2), length);
}

/* Function to add slots to the RX queue, lowest first */
static void liteeth_rx_push(struct liteeth_device *liteeth_priv, uint32_t slots)
{
	while (slots) {
		uint32_t slot = __ffs(slots);

		slots &= slots - 1;
		liteeth_priv->rx_queue[(liteeth_priv->rx_first + liteeth_priv->rx_count++) % LITEETH_MAX_SLOTS] = slot;
		if (liteeth_priv->rx_ring)
			liteeth_priv->rx_next = (slot + 1 == liteeth_priv->num_rx_slots) ? 0 : slot + 1;
	}
}

/* Function to give the handled slots back to the gateware.
 *
 * Without rx_ring, the gateware puts each frame in its lowest free slot. Only the slots above all the
 * free ones are given back, or all of them once no slot is free: the slots are then always filled in
 * increasing order between two reads of the pending slots, which is the arrival order. Giving a lower
 * slot back would lose it: the frame in transfer at this time, not always reported yet, is older than the
 * one put in this slot. The images that don't latch the slot of a transfer could also report this lower
 * slot in place of the one written.
 */
static void liteeth_rx_release(struct liteeth_device *liteeth_priv)
{
	uint32_t slots = liteeth_priv->rx_done;

	if (!liteeth_priv->rx_ring && liteeth_priv->rx_free)
		slots &= ~GENMASK(__fls(liteeth_priv->rx_free), 0);
	if (!slots)
		return;
	liteeth_priv->rx_done &= ~slots;
	liteeth_priv->rx_free |=  slots;
	litepcie_writel(liteeth_priv->litepcie_dev, liteeth_priv->csrs->sram_writer_pending_clear_addr, slots);
}

/* Function to queue the new pending slots, in arrival order */
static int liteeth_rx_update(struct liteeth_device *liteeth_priv)
{
	uint32_t pending, below;

	if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_slots_addr, &pending))
		return -ENODEV;

	pending &= liteeth_priv->rx_free;
	liteeth_priv->rx_free &= ~pending;
	below = pending & (BIT(liteeth_priv->rx_next) - 1);
	liteeth_rx_push(liteeth_priv, pending & ~below);
	liteeth_rx_push(liteeth_priv, below);

	return 0;
}

/* Function to handle the first frame of the RX queue */
static int liteeth_rx_frame(struct liteeth_device *liteeth_priv)
{
	struct net_device *netdev = liteeth_priv->netdev;
	uint32_t slot = liteeth_priv->rx_queue[liteeth_priv->rx_first];
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];
	uint32_t length, used;
	struct sk_buff *skb;

	if (unlikely(liteeth_rx_length(liteeth_priv, slot, &length)))
		return -ENODEV;

	/* Bytes of the buffer written by the DMA */
	used = min(length, liteeth_priv->slot_size - liteeth_priv->rx_header - 1);
	if (liteeth_priv->rx_ring)
		used += liteeth_priv->rx_header;
	else
		used = liteeth_rx_dma_length(liteeth_priv, used);

	/* With rx_ring, the read of the pending slots pushed the frame to the memory */
	if (unlikely(!liteeth_priv->rx_ring && !liteeth_rx_wait(liteeth_priv, slot, used))) {
		netdev->stats.rx_fifo_errors++;
		netdev->stats.rx_errors++;
	} else if (unlikely(length < ETH_HLEN || length >= liteeth_priv->slot_size - liteeth_priv->rx_header)) {
		netdev->stats.rx_length_errors++;
		netdev->stats.rx_errors++;
	} else {
		if (liteeth_priv->rx_ring)
			dma_sync_single_for_cpu(&liteeth_priv->litepcie_dev->dev->dev, buffer->dma, used, DMA_BIDIRECTIONAL);
		skb = napi_alloc_skb(&liteeth_priv->napi, length);
		if (likely(skb)) {
			skb_put_data(skb, buffer->data + liteeth_priv->rx_header, length);
			skb->protocol = eth_type_trans(skb, netdev);
			netdev->stats.rx_packets++;
			netdev->stats.rx_bytes += length;
			napi_gro_receive(&liteeth_priv->napi, skb);
		} else {
			netdev->stats.rx_dropped++;
		}
	}

	/* The slot is given back to the gateware by liteeth_rx_release */
	if (liteeth_priv->rx_ring)
		dma_sync_single_for_device(&liteeth_priv->litepcie_dev->dev->dev, buffer->dma, used, DMA_BIDIRECTIONAL);
	else
		liteeth_rx_poison(liteeth_priv, slot, used);
	liteeth_priv->rx_first  = (liteeth_priv->rx_first + 1) % LITEETH_MAX_SLOTS;
	liteeth_priv->rx_count -= 1;
	liteeth_priv->rx_done  |= BIT(slot);

	return 0;
}

/* Tx --------------------------------------------------------------------------------------------- */

/* Function to get the number of free TX slots */
static uint32_t liteeth_tx_free(struct liteeth_device *liteeth_priv)
{
	return liteeth_priv->num_tx_slots -
		(READ_ONCE(liteeth_priv->tx_head) - READ_ONCE(liteeth_priv->tx_tail));
}

/* Function to start transmitting a packet on the LiteEth network device: posted writes only */
static netdev_tx_t liteeth_start_xmit(struct sk_buff *skb, struct net_device *netdev)
{
	struct liteeth_device  *liteeth_priv = netdev_priv(netdev);
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	uint32_t slot   = liteeth_priv->tx_head_slot;
	uint32_t length = max_t(uint32_t, skb->len, ETH_ZLEN);
	struct liteeth_buffer *buffer = &liteeth_priv->tx_buffer[slot];

	/* Reject oversize packets */
	if (unlikely(length >= liteeth_priv->slot_size)) {
		netdev->stats.tx_dropped++;
		netdev->stats.tx_errors++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* Should not happen: the queue is stopped when the ring is full */
	if (unlikely(!liteeth_tx_free(liteeth_priv))) {
		netif_stop_queue(netdev);
		return NETDEV_TX_BUSY;
	}

	/* Copy the packet, with its checksum when the stack left it to us, and pad it */
	skb_copy_and_csum_dev(skb, buffer->data);
	if (skb->ip_summed == CHECKSUM_PARTIAL) {
		__sum16 *csum = buffer->data + skb_checksum_start_offset(skb) + skb->csum_offset;

		if (!*csum)
			*csum = CSUM_MANGLED_0; /* 0 means no checksum in UDP */
	}
	if (unlikely(skb->len < length))
		memset(buffer->data + skb->len, 0, length - skb->len);
	dma_sync_single_for_device(&litepcie_dev->dev->dev, buffer->dma, length, DMA_TO_DEVICE);

	/* Update statistics */
	netdev->stats.tx_bytes += skb->len;
	netdev->stats.tx_packets++;

	/* The packet is freed by the poll once sent: publish it before its start */
	skb_tx_timestamp(skb);
	buffer->skb = skb;
	liteeth_priv->tx_head_slot = (slot + 1 == liteeth_priv->num_tx_slots) ? 0 : slot + 1;
	smp_store_release(&liteeth_priv->tx_head, liteeth_priv->tx_head + 1);

	/* Write the necessary registers to start the transmission (the host address is already there) */
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_slot_addr, slot);
	if (length != liteeth_priv->tx_length) {
		liteeth_priv->tx_length = length;
		litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_length_addr, length);
	}
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_start_addr, 1);

	/* Stop the queue when the ring is full. The poll can have freed slots just before it was stopped:
	 * check again (barrier paired with the one of liteeth_tx_clean). */
	if (!liteeth_tx_free(liteeth_priv)) {
		netif_stop_queue(netdev);
		smp_mb__after_atomic();
		if (liteeth_tx_free(liteeth_priv))
			netif_start_queue(netdev);
	}

	return NETDEV_TX_OK;
}

/* Function to free the transmitted packets and wake the queue. The gateware sets the pending bit of a
 * slot when its frame is sent (in order), the slot can be started again once this bit is cleared.
 */
static int liteeth_tx_clean(struct liteeth_device *liteeth_priv, int budget)
{
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	struct net_device *netdev = liteeth_priv->netdev;
	uint32_t tail  = liteeth_priv->tx_tail;
	uint32_t clear = 0;
	uint32_t pending, head;
	int done = 0;

	/* Nothing in flight: no read. */
	if (tail == READ_ONCE(liteeth_priv->tx_head))
		return 0;

	if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_reader_pending_slots_addr, &pending))
		return 0;

	/* After the read: a frame reported sent was published before its start */
	head = smp_load_acquire(&liteeth_priv->tx_head);

	while (tail != head) {
		uint32_t slot = liteeth_priv->tx_tail_slot;
		struct liteeth_buffer *buffer = &liteeth_priv->tx_buffer[slot];

		if (!(pending & BIT(slot)))
			break;
		/* No packet for the frames that were in flight when the interface was stopped */
		if (likely(buffer->skb))
			napi_consume_skb(buffer->skb, budget);
		buffer->skb = NULL;
		liteeth_priv->tx_tail_slot = (slot + 1 == liteeth_priv->num_tx_slots) ? 0 : slot + 1;
		clear |= BIT(slot);
		tail++;
		done++;
	}
	if (!done)
		return 0;

	/* Clear the slots, then only offer them to liteeth_start_xmit */
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, clear);
	smp_store_release(&liteeth_priv->tx_tail, tail);

	/* Wake the queue (barrier paired with the one of liteeth_start_xmit) */
	smp_mb();
	if (netif_queue_stopped(netdev) && liteeth_tx_free(liteeth_priv) >= liteeth_priv->tx_wake &&
	    netif_running(netdev) && netif_device_present(netdev))
		netif_wake_queue(netdev);

	return done;
}

/* NAPI ------------------------------------------------------------------------------------------- */

/* NAPI poll function.
 *
 * Light load: the MSIs stay unmasked. A frame that is not in the read of the pending slots comes with
 * its MSI after it: NAPI is scheduled again, or polls again if it was not completed yet. One read of
 * the pending slots is then enough, with nothing to check after napi_complete_done.
 *
 * Heavy load (several frames waiting) or MSIs coming faster than the polls: the MSIs are masked and the
 * slots are polled. The pulses are lost meanwhile, so NAPI only completes after a read of the pending
 * slots done with the MSIs unmasked.
 */
static int liteeth_napi_poll(struct napi_struct *napi, int budget)
{
	struct liteeth_device  *liteeth_priv = container_of(napi, struct liteeth_device, napi);
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	bool unmasked = !liteeth_priv->rx_busy;
	unsigned long flags;
	uint32_t irq_seq;
	int work_done = 0, tx_done = 0, batch;

	/* Netpoll: TX only */
	if (unlikely(!budget)) {
		liteeth_tx_clean(liteeth_priv, 0);
		return 0;
	}

	spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
	irq_seq = ++liteeth_priv->irq_seq;
	if (unmasked)
		__litepcie_irq_update(litepcie_dev, 0, liteeth_priv->irq_mask);
	spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);

	for (;;) {
		/* Read the pending slots. RX first: its read flushes the unmask before the TX ring is
		 * checked, so a packet started later has its MSI. */
		if (liteeth_rx_update(liteeth_priv))
			goto gone;
		liteeth_rx_release(liteeth_priv);
		tx_done += liteeth_tx_clean(liteeth_priv, budget);

		/* Several frames waiting: mask the MSIs while polling */
		liteeth_priv->rx_busy = liteeth_priv->rx_count > LITEETH_RX_LIGHT;
		if (liteeth_priv->rx_busy && unmasked) {
			liteeth_irq_mask(liteeth_priv);
			unmasked = false;
		}

		/* Handle some frames, then give their slots back */
		batch = min3(liteeth_priv->rx_count, liteeth_priv->rx_batch, (uint32_t)(budget - work_done));
		for (; batch; batch--) {
			if (liteeth_rx_frame(liteeth_priv))
				goto gone;
			work_done++;
		}
		liteeth_rx_release(liteeth_priv);

		/* If the budget is reached, NAPI polls again (and continues the RX queue) */
		if (work_done >= budget)
			return budget;

		if (liteeth_priv->rx_busy)
			continue;

		/* Pending slots read with the MSIs unmasked and all handled: done */
		if (unmasked)
			break;
		liteeth_irq_unmask(liteeth_priv);
		unmasked = true;
	}

	/* Not completed: NAPI polls again, now (MSI received meanwhile) or later (napi_defer_hard_irqs /
	 * gro_flush_timeout). Keep the MSIs masked until then, if this poll did not start yet: the poll
	 * unmasks them. tx_done is only there to also defer the MSIs with TX traffic. */
	if (!napi_complete_done(napi, work_done + tx_done)) {
		spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
		if (irq_seq == liteeth_priv->irq_seq)
			__litepcie_irq_update(litepcie_dev, liteeth_priv->irq_mask, 0);
		spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);
	}

	return work_done;

gone:
	/* The device left the bus: stop polling it, the next poll (MSI or TX timeout) checks again */
	liteeth_priv->rx_busy = false;
	liteeth_irq_unmask(liteeth_priv);
	work_done = min(work_done, budget - 1);
	napi_complete_done(napi, work_done);
	return work_done;
}

/* NetDev ----------------------------------------------------------------------------------------- */

/* Function to schedule a poll out of an interrupt */
static void liteeth_schedule(struct liteeth_device *liteeth_priv)
{
	local_bh_disable();
	napi_schedule(&liteeth_priv->napi);
	local_bh_enable();
}

/* Function to stop the reception, drop the frames received and wait for the end of the DMAs (NAPI
 * disabled, can sleep)
 */
static void liteeth_drain(struct liteeth_device *liteeth_priv)
{
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	uint32_t pending;
	int i, idle = 0;

	/* Disable the SRAM writer: the frames already in its FIFO still come */
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_writer_enable_addr, 0);

	for (i = 0; i < 256 && idle < 3; i++) {
		if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_slots_addr, &pending))
			break;
		if (pending)
			litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_writer_pending_clear_addr, pending);
		liteeth_tx_clean(liteeth_priv, 0);
		idle = (pending || liteeth_priv->tx_tail != liteeth_priv->tx_head) ? 0 : idle + 1;
		usleep_range(50, 100);
	}

	/* The RX queue starts from empty slots at the next open */
	liteeth_priv->rx_first = 0;
	liteeth_priv->rx_count = 0;
	liteeth_priv->rx_free  = GENMASK(liteeth_priv->num_rx_slots - 1, 0);
	liteeth_priv->rx_done  = 0;
	liteeth_priv->rx_next  = 0;
	liteeth_priv->rx_busy  = false;
}

/* Function to open the LiteEth network device */
static int liteeth_open(struct net_device *netdev)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	int i;

	/* Give the buffers to the gateware */
	get_random_bytes(&liteeth_priv->rx_poison, sizeof(liteeth_priv->rx_poison));
	for (i = 0; i < liteeth_priv->num_rx_slots; i++) {
		if (!liteeth_priv->rx_ring)
			liteeth_rx_poison(liteeth_priv, i, liteeth_priv->slot_size);
		litepcie_writel(litepcie_dev,
			liteeth_priv->csrs->sram_writer_pcie_host_addrs_addr + (i << 2),
			lower_32_bits(liteeth_priv->rx_buffer[i].dma));
	}
	for (i = 0; i < liteeth_priv->num_tx_slots; i++)
		litepcie_writel(litepcie_dev,
			liteeth_priv->csrs->sram_reader_pcie_host_addrs_addr + (i << 2),
			lower_32_bits(liteeth_priv->tx_buffer[i].dma));
	liteeth_priv->tx_length = 0;

	/* No frame left in the gateware: restart the TX ring, whatever happened before. Else it goes on
	 * from the last stop: if it is still full, the poll will wake the queue. */
	if (!litepcie_readl(litepcie_dev, liteeth_priv->csrs->sram_reader_level_addr)) {
		litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, 0xffffffff);
		liteeth_priv->tx_head      = 0;
		liteeth_priv->tx_head_slot = 0;
		liteeth_priv->tx_tail      = 0;
		liteeth_priv->tx_tail_slot = 0;
	}

	/* Enable NAPI, then the interrupts and the SRAM writer */
	napi_enable(&liteeth_priv->napi);
	liteeth_irq_unmask(liteeth_priv);
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_writer_enable_addr, 1);

	/* Indicate that the carrier is on and start the queue */
	netif_carrier_on(netdev);
	if (liteeth_tx_free(liteeth_priv))
		netif_start_queue(netdev);
	liteeth_schedule(liteeth_priv);

	return 0;
}

/* Function to stop the LiteEth network device */
static int liteeth_stop(struct net_device *netdev)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	int i;

	/* Disable NAPI, then the interrupts (the poll can unmask them) */
	napi_disable(&liteeth_priv->napi);
	liteeth_irq_mask(liteeth_priv);

	/* Stop the queue (and wait for liteeth_start_xmit) after NAPI, as the poll can wake it, and indicate
	 * that the carrier is off */
	netif_tx_disable(netdev);
	netif_carrier_off(netdev);

	/* Stop the reception and wait for the DMAs */
	liteeth_drain(liteeth_priv);

	/* Free the packets of a stuck TX. Their slots stay in the ring, the buffers are ours until remove. */
	for (i = 0; i < liteeth_priv->num_tx_slots; i++) {
		if (liteeth_priv->tx_buffer[i].skb) {
			dev_kfree_skb_any(liteeth_priv->tx_buffer[i].skb);
			liteeth_priv->tx_buffer[i].skb = NULL;
			netdev->stats.tx_errors++;
		}
	}

	return 0;
}

/* Function to handle TX timeout on the LiteEth network device */
static void liteeth_tx_timeout(struct net_device *dev, unsigned int txqueue)
{
	struct liteeth_device  *liteeth_priv = netdev_priv(dev);
	struct litepcie_device *litepcie_dev = liteeth_priv->litepcie_dev;
	unsigned long flags;

	dev->stats.tx_errors++;
	netdev_warn(dev, "TX timeout: ready %u, level %u, pending 0x%x, in flight %u, MSI enable 0x%x (shadow 0x%x)\n",
		litepcie_readl(litepcie_dev, liteeth_priv->csrs->sram_reader_ready_addr),
		litepcie_readl(litepcie_dev, liteeth_priv->csrs->sram_reader_level_addr),
		litepcie_readl(litepcie_dev, liteeth_priv->csrs->sram_reader_pending_slots_addr),
		liteeth_priv->num_tx_slots - liteeth_tx_free(liteeth_priv),
		litepcie_readl(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR), litepcie_dev->irq_enable);

	/* The MSI enable register should be equal to its shadow: write it again, in case it is not */
	spin_lock_irqsave(&litepcie_dev->irq_lock, flags);
	litepcie_writel(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR, litepcie_dev->irq_enable);
	spin_unlock_irqrestore(&litepcie_dev->irq_lock, flags);

	/* The gateware can't drop the frames it was given: poll in case an MSI was lost, this frees the
	 * frames sent, unmasks the MSIs and wakes the queue. */
	napi_schedule(&liteeth_priv->napi);
	if (liteeth_tx_free(liteeth_priv))
		netif_wake_queue(dev);
}

/* Function to get the statistics, with the frames dropped by the gateware (no free slot). The device is
 * not read when the interface is down: it can be reset or reloaded.
 */
static void liteeth_get_stats64(struct net_device *netdev, struct rtnl_link_stats64 *stats)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	uint32_t errors;

	if (netif_running(netdev) && netif_device_present(netdev)) {
		errors = litepcie_readl(liteeth_priv->litepcie_dev, liteeth_priv->csrs->sram_writer_errors_addr);
		if (errors != 0xffffffff)
			WRITE_ONCE(liteeth_priv->rx_missed, errors);
	}
	netdev_stats_to_stats64(stats, &netdev->stats);
	stats->rx_missed_errors = READ_ONCE(liteeth_priv->rx_missed);
}

/* Net device operations for LiteEth */
static const struct net_device_ops liteeth_netdev_ops = {
	.ndo_open            = liteeth_open,        /* Open operation */
	.ndo_stop            = liteeth_stop,        /* Stop operation */
	.ndo_start_xmit      = liteeth_start_xmit,  /* Start transmit operation */
	.ndo_tx_timeout      = liteeth_tx_timeout,  /* TX timeout operation */
	.ndo_get_stats64     = liteeth_get_stats64, /* Statistics operation */
	.ndo_validate_addr   = eth_validate_addr,   /* MAC address check */
};

/* Function to free the DMA buffers of a LiteEth device */
static void liteeth_free_buffers(struct liteeth_device *liteeth_priv)
{
	struct device *dev = &liteeth_priv->litepcie_dev->dev->dev;
	int i;

	for (i = 0; i < LITEETH_MAX_SLOTS; i++) {
		if (liteeth_priv->rx_buffer[i].data)
			dma_free_noncoherent(dev, liteeth_priv->slot_size, liteeth_priv->rx_buffer[i].data,
				liteeth_priv->rx_buffer[i].dma, DMA_BIDIRECTIONAL);
		if (liteeth_priv->tx_buffer[i].data)
			dma_free_noncoherent(dev, liteeth_priv->slot_size, liteeth_priv->tx_buffer[i].data,
				liteeth_priv->tx_buffer[i].dma, DMA_TO_DEVICE);
		liteeth_priv->rx_buffer[i].data = NULL;
		liteeth_priv->tx_buffer[i].data = NULL;
	}
}

/* Function to allocate the DMA buffers of a LiteEth device */
static int liteeth_alloc_buffers(struct liteeth_device *liteeth_priv)
{
	struct device *dev = &liteeth_priv->litepcie_dev->dev->dev;
	int i;

	for (i = 0; i < liteeth_priv->num_rx_slots; i++) {
		struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[i];

		buffer->data = dma_alloc_noncoherent(dev, liteeth_priv->slot_size, &buffer->dma, DMA_BIDIRECTIONAL, GFP_KERNEL);
		if (!buffer->data)
			goto fail;
	}
	for (i = 0; i < liteeth_priv->num_tx_slots; i++) {
		struct liteeth_buffer *buffer = &liteeth_priv->tx_buffer[i];

		buffer->data = dma_alloc_noncoherent(dev, liteeth_priv->slot_size, &buffer->dma, DMA_TO_DEVICE, GFP_KERNEL);
		if (!buffer->data)
			goto fail;
	}
	return 0;

fail:
	liteeth_free_buffers(liteeth_priv);
	return -ENOMEM;
}

/* Function to initialize the LiteEth device */
static int liteeth_init(struct litepcie_device *litepcie_dev, int index)
{
	const struct liteeth_params *params = &liteeth_params[index];
	struct net_device *netdev;
	struct pci_dev *pdev;
	struct liteeth_device *liteeth_priv;
	int err;
	uint8_t mac_addr[ETH_ALEN];

	pdev = litepcie_dev->dev;

	if (params->rx_slots > LITEETH_MAX_SLOTS || params->tx_slots > LITEETH_MAX_SLOTS)
		return -EINVAL;

	/* Allocate and initialize the network device */
	netdev = devm_alloc_etherdev(&pdev->dev, sizeof(*liteeth_priv));
	if (!netdev)
		return -ENOMEM;

	/* Set the device structure in the network device */
	SET_NETDEV_DEV(netdev, &pdev->dev);

	/* Get the private data associated with the network device */
	liteeth_priv = netdev_priv(netdev);
	liteeth_priv->netdev = netdev;

	/* Assign index and CSR addresses */
	liteeth_priv->index = index;
	liteeth_priv->csrs  = &params->csrs;

	/* Link LiteEth and LitePCIe device structures */
	liteeth_priv->litepcie_dev = litepcie_dev;

	/* Get the IRQ vector for the device */
	netdev->irq = pci_irq_vector(litepcie_dev->dev, 0);

	/* Setup the RX and TX slots for the LiteEth device */
	liteeth_priv->num_rx_slots = params->rx_slots;
	liteeth_priv->num_tx_slots = params->tx_slots;
	liteeth_priv->slot_size    = params->slot_size;

	/* RX slots: handled by quarters (by 2 at least). TX slots: wake the queue with a quarter of them
	 * free. */
	liteeth_priv->rx_batch  = max(params->rx_slots / 4, 2u);
	liteeth_priv->rx_ring   = params->rx_ring;
	liteeth_priv->rx_header = params->rx_header;
	liteeth_priv->tx_wake   = max(params->tx_slots / 4, 1u);

	/* Allocate the DMA buffers */
	err = liteeth_alloc_buffers(liteeth_priv);
	if (err) {
		dev_err(&pdev->dev, "Failed to allocate the DMA buffers\n");
		return err;
	}

	/* Start from empty slots (images without reset) */
	liteeth_drain(liteeth_priv);
	litepcie_writel(litepcie_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, 0xffffffff);

	/* Set the hardware (MAC) address for the network device */
	memcpy(mac_addr, liteeth_mac_addr_base, ETH_ALEN);
	mac_addr[ETH_ALEN - 2] += litepcie_dev->board_idx; /* Unique per board (the first keeps the base) */
	mac_addr[ETH_ALEN - 1] += index;                   /* Unique per MAC */
	eth_hw_addr_set(netdev, mac_addr);

	/* Assign interrupt bits */
	liteeth_priv->irq_mask = BIT(params->tx_interrupt) | BIT(params->rx_interrupt);

	/* Set the network device operations and watchdog timeout */
	netdev->netdev_ops     = &liteeth_netdev_ops;
	netdev->watchdog_timeo = 5 * HZ;

	/* The packets are copied: take them in fragments and compute their checksum in the same pass. This
	 * also lets the stack segment late (GSO). */
	netdev->hw_features = NETIF_F_SG | NETIF_F_HW_CSUM;
	netdev->features    = NETIF_F_SG | NETIF_F_HW_CSUM | NETIF_F_HIGHDMA;

	/* Add NAPI to the network device */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 1, 0)
	netif_napi_add(netdev, &liteeth_priv->napi, liteeth_napi_poll, 64);
#else
	netif_napi_add(netdev, &liteeth_priv->napi, liteeth_napi_poll);
#endif
	litepcie_dev->liteeth_devs[index] = liteeth_priv;

	/* Set the network interface name */
	/* Name template: the kernel picks the next free liteethN, so several boards can coexist. */
	strscpy(netdev->name, "liteeth%d", IFNAMSIZ);

	/* Register the network device with the kernel */
	netif_carrier_off(netdev);
	err = register_netdev(netdev);
	if (err) {
		dev_err(&pdev->dev, "Failed to register netdev %d\n", err);
		/* Undo this device's setup: the probe error path only cleans registered ones. */
		litepcie_dev->liteeth_devs[index] = NULL;
		netif_napi_del(&liteeth_priv->napi);
		liteeth_free_buffers(liteeth_priv);
		return err;
	}

	/* Log information about the network device */
	netdev_info(netdev, "Ethernet MAC%d: irq %d, slots: tx %d rx %d, size %d\n",
				index, netdev->irq, liteeth_priv->num_tx_slots, liteeth_priv->num_rx_slots, liteeth_priv->slot_size);

	return 0;
}

/* Function to unregister (and stop) all the LiteEth devices */
static void liteeth_unregister_all(struct litepcie_device *litepcie_dev)
{
	int i;

	for (i = 0; i < NUM_ETHMACS; i++) {
		if (litepcie_dev->liteeth_devs[i])
			unregister_netdev(litepcie_dev->liteeth_devs[i]->netdev);
	}
}

/* Function to free all the LiteEth devices (interrupts freed and DMAs stopped) */
static void liteeth_free_all(struct litepcie_device *litepcie_dev)
{
	int i;

	for (i = 0; i < NUM_ETHMACS; i++) {
		struct liteeth_device *liteeth_priv = litepcie_dev->liteeth_devs[i];

		if (liteeth_priv) {
			litepcie_dev->liteeth_devs[i] = NULL;
			netif_napi_del(&liteeth_priv->napi);
			liteeth_free_buffers(liteeth_priv);
		}
	}
}

/* -----------------------------------------------------------------------------------------------*/
/*                                       PTP/PTM                                                  */
/* -----------------------------------------------------------------------------------------------*/
#ifdef CSR_PTM_REQUESTER_BASE

/* Time Control Register Addresses */
/* Write Time Low and High Addresses */
#define TIME_CONTROL_WRITE_TIME_L (CSR_TIME_GENERATOR_WRITE_TIME_ADDR + (4))
#define TIME_CONTROL_WRITE_TIME_H (CSR_TIME_GENERATOR_WRITE_TIME_ADDR + (0))

/* Read Time Low and High Addresses */
#define TIME_CONTROL_READ_TIME_L  (CSR_TIME_GENERATOR_READ_TIME_ADDR + (4))
#define TIME_CONTROL_READ_TIME_H  (CSR_TIME_GENERATOR_READ_TIME_ADDR + (0))

/* Time Control Register Flags */
#define TIME_CONTROL_ENABLE       (1 << CSR_TIME_GENERATOR_CONTROL_ENABLE_OFFSET)
#define TIME_CONTROL_READ         (1 << CSR_TIME_GENERATOR_CONTROL_READ_OFFSET)
#define TIME_CONTROL_WRITE        (1 << CSR_TIME_GENERATOR_CONTROL_WRITE_OFFSET)
#define TIME_CONTROL_SYNC_ENABLE  (1 << CSR_TIME_GENERATOR_CONTROL_SYNC_ENABLE_OFFSET)

/* PTM Offset in Nanoseconds (Adjust based on calibration) */
#define PTM_OFFSET_NS (-500) /* FIXME: Adjust based on calibration */

/* PTM Control Register Flags */
#define PTM_CONTROL_ENABLE  (1 << CSR_PTM_REQUESTER_CONTROL_ENABLE_OFFSET)
#define PTM_CONTROL_TRIGGER (1 << CSR_PTM_REQUESTER_CONTROL_TRIGGER_OFFSET)

/* PTM Status Register Flags */
#define PTM_STATUS_VALID    (1 << CSR_PTM_REQUESTER_STATUS_VALID_OFFSET)
#define PTM_STATUS_BUSY     (1 << CSR_PTM_REQUESTER_STATUS_BUSY_OFFSET)

/* PTM Time Registers */
/* T1 Time Low and High (Local Request Timestamp at Requester) */
#define PTM_T1_TIME_L       (CSR_PTM_REQUESTER_T1_TIME_ADDR + (4))
#define PTM_T1_TIME_H       (CSR_PTM_REQUESTER_T1_TIME_ADDR + (0))

/* T2 Time Low and High (Master Response Timestamp at Responder) */
#define PTM_MASTER_TIME_L   (CSR_PTM_REQUESTER_MASTER_TIME_ADDR + (4))
#define PTM_MASTER_TIME_H   (CSR_PTM_REQUESTER_MASTER_TIME_ADDR + (0))

/* T4 Time Low and High (Local Response Receipt Timestamp at Requester) */
#define PTM_T4_TIME_L       (CSR_PTM_REQUESTER_T4_TIME_ADDR + (4))
#define PTM_T4_TIME_H       (CSR_PTM_REQUESTER_T4_TIME_ADDR + (0))

/* Function to read a 64-bit value from two 32-bit registers */
static u64 litepcie_read64(struct litepcie_device *dev, uint32_t addr)
{
	/* Read the high and low 32-bit parts and combine them */
	return (((u64) litepcie_readl(dev, addr) << 32) |
		(litepcie_readl(dev, addr + 4) & 0xffffffff));
}

/* Function to read the current time from the device's time generator */
static int litepcie_read_time(struct litepcie_device *dev, struct timespec64 *ts)
{
	struct timespec64 rd_ts;
	s64 value;

	/* Issue a read command to the time generator */
	litepcie_writel(dev, CSR_TIME_GENERATOR_CONTROL_ADDR,
			(TIME_CONTROL_ENABLE | TIME_CONTROL_READ | TIME_CONTROL_SYNC_ENABLE));

	/* Read the high and low parts of the time value */
	value = (((s64) litepcie_readl(dev, TIME_CONTROL_READ_TIME_H) << 32) |
		(litepcie_readl(dev, TIME_CONTROL_READ_TIME_L) & 0xffffffff));

	/* Adjust the value by subtracting PTM offset */
	value = value - PTM_OFFSET_NS;

	/* Convert the value to timespec64 format */
	rd_ts = ns_to_timespec64(value);
	ts->tv_nsec = rd_ts.tv_nsec;
	ts->tv_sec = rd_ts.tv_sec;

	return 0;
}

/* Function to write a new time to the device's time generator */
static int litepcie_write_time(struct litepcie_device *dev, const struct timespec64 *ts)
{
	s64 value = timespec64_to_ns(ts);

	/* Adjust the value by adding PTM offset */
	value = value + PTM_OFFSET_NS;

	/* Write the low and high parts of the time value */
	litepcie_writel(dev, TIME_CONTROL_WRITE_TIME_L, (value >>  0) & 0xffffffff);
	litepcie_writel(dev, TIME_CONTROL_WRITE_TIME_H, (value >> 32) & 0xffffffff);

	/* Issue a write command to the time generator */
	litepcie_writel(dev, CSR_TIME_GENERATOR_CONTROL_ADDR,
			(TIME_CONTROL_ENABLE | TIME_CONTROL_WRITE | TIME_CONTROL_SYNC_ENABLE));

	return 0;
}

/* PTP clock operation: Get the current time with timestamping */
static int litepcie_ptp_gettimex64(struct ptp_clock_info *ptp,
                   struct timespec64 *ts,
                   struct ptp_system_timestamp *sts)
{
	struct litepcie_device *dev = container_of(ptp, struct litepcie_device,
							   ptp_caps);
	unsigned long flags;

	/* Acquire lock to ensure consistent time reading */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Capture system timestamps before and after reading device time */
	ptp_read_system_prets(sts);
	litepcie_read_time(dev, ts);
	ptp_read_system_postts(sts);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);

	return 0;
}

/* PTP clock operation: Set the device time */
static int litepcie_ptp_settime(struct ptp_clock_info *ptp, const struct timespec64 *ts)
{
	struct litepcie_device *dev = container_of(ptp, struct litepcie_device,
							   ptp_caps);
	unsigned long flags;

	/* Acquire lock to prevent concurrent access */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Write the new time to the device */
	litepcie_write_time(dev, ts);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);

	return 0; // Return success
}

/* PTP clock operation: Adjust the frequency by scaled parts per million */
static int litepcie_ptp_adjfine(struct ptp_clock_info *ptp, long scaled_ppm)
{
	struct litepcie_device *dev = container_of(ptp, struct litepcie_device,
							   ptp_caps);
    unsigned long flags;

    /* Acquire lock to prevent concurrent access */
    spin_lock_irqsave(&dev->tmreg_lock, flags);

    /* Convert scaled_ppm (Q16.16) → Signed ppb */
    int64_t ppb = (scaled_ppm * 1000LL) >> 16; /* *1000 / 65536 */

    /* Nominal step = 8 ns << 24 */
    uint32_t add_nom = 0x08000000U;

    /* Compute add_new = add_nom * (1 + ppb / 1e9) */
    uint64_t add_new = div64_u64((uint64_t)add_nom * (1000000000LL + ppb), 1000000000LL);

    /* Update Step with add_new */
    litepcie_writel(dev, CSR_TIME_GENERATOR_TIME_INC_ADDR, (uint32_t) add_new);

    /* Release lock */
    spin_unlock_irqrestore(&dev->tmreg_lock, flags);

    return 0;
}

/* PTP clock operation: Adjust the time by a given delta in nanoseconds */
static int litepcie_ptp_adjtime(struct ptp_clock_info *ptp, s64 delta)
{
	struct litepcie_device *dev = container_of(ptp, struct litepcie_device,
							   ptp_caps);
	struct timespec64 now, then = ns_to_timespec64(delta);
	unsigned long flags;

	/* Acquire lock to prevent concurrent access */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Read current time, add delta, and write back */
	litepcie_read_time(dev, &now);
	now = timespec64_add(now, then);
	litepcie_write_time(dev, &now);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);
	return 0; // Return success
}

/* Function to obtain a synchronized device and system timestamp */
static int litepcie_phc_get_syncdevicetime(ktime_t *device,
                          struct system_counterval_t *system,
                          void *ctx)
{
	u32 t1_curr_h, t1_curr_l;
	u32 t2_curr_h, t2_curr_l;
	u32 prop_delay;
	u32 reg;
	u64 ptm_master_time;
	struct litepcie_device *dev = ctx;
	u64 t1_curr;
	ktime_t t1, t2_curr;
	int count = 100;

	/* Get a snapshot of system clocks to use as historic value */
	ktime_get_snapshot(&dev->snapshot);

	/* Trigger a PTM request */
	litepcie_writel(dev, CSR_PTM_REQUESTER_CONTROL_ADDR,
		PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);

	/* Wait until PTM request is complete */
	do {
		reg = litepcie_readl(dev, CSR_PTM_REQUESTER_STATUS_ADDR);
		if ((reg & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	if (!count) {
		printk("Exceeded number of tries for PTM cycle\n");
		return -ETIMEDOUT;
	}

	/* Read T1 time (Local Request Timestamp at Requester) */
	t1_curr_l = litepcie_readl(dev, PTM_T1_TIME_L);
	t1_curr_h = litepcie_readl(dev, PTM_T1_TIME_H);
	t1_curr = ((u64)t1_curr_h << 32 | t1_curr_l);
	t1 = ns_to_ktime(t1_curr);

	/* Read T2 time (Master Response Timestamp at Responder) */
	t2_curr_l = litepcie_readl(dev, PTM_MASTER_TIME_L);
	t2_curr_h = litepcie_readl(dev, PTM_MASTER_TIME_H);
	t2_curr = ((u64)t2_curr_h << 32 | t2_curr_l);

	/* Read propagation delay (t3 - t2 from downstream port) */
	prop_delay = litepcie_readl(dev, CSR_PTM_REQUESTER_LINK_DELAY_ADDR);

	/* Compute PTM Master Time */
	ptm_master_time = t2_curr - (((dev->t4_prev - dev->t1_prev) - prop_delay) >> 1);

	/* Set device time */
	*device = t1;

#if IS_ENABLED(CONFIG_X86_TSC) && !defined(CONFIG_UML)
	/* Convert ART (Absolute Reference Time) to TSC (Time Stamp Counter) */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
	*system = convert_art_ns_to_tsc(ptm_master_time);
#else
	system->cycles = ptm_master_time;
	system->cs_id = CSID_X86_ART;
#endif
#else
    *system = (struct system_counterval_t) { };
#endif

	/* Store T4 and T1 for next request */
	dev->t4_prev = litepcie_read64(dev, CSR_PTM_REQUESTER_T4_TIME_ADDR);
	dev->t1_prev = t1_curr;

	return 0;
}

/* PTP clock operation: Get cross timestamp between system and device clocks */
static int litepcie_ptp_getcrosststamp(struct ptp_clock_info *ptp,
                      struct system_device_crosststamp *cts)
{
	struct litepcie_device *dev = container_of(ptp, struct litepcie_device,
                               ptp_caps);

	/* Obtain the cross timestamp using the provided helper */
	return get_device_system_crosststamp(litepcie_phc_get_syncdevicetime,
                         dev, &dev->snapshot, cts);
}

/* PTP clock operation: Enable or disable features (not supported) */
static int litepcie_ptp_enable(struct ptp_clock_info __always_unused *ptp,
                 struct ptp_clock_request __always_unused *request,
                 int __always_unused on)
{
    return -EOPNOTSUPP;
}

/* PTP clock capabilities and function pointers */
static struct ptp_clock_info litepcie_ptp_info = {
	.owner          = THIS_MODULE,
	.name           = LITEPCIE_NAME,
	.max_adj        = 1000000000,
	.n_alarm        = 0,
	.n_ext_ts       = 0,
	.n_per_out      = 0,
	.n_pins         = 0,
	.pps            = 0,
	.gettimex64     = litepcie_ptp_gettimex64,
	.settime64      = litepcie_ptp_settime,
	.adjtime        = litepcie_ptp_adjtime,
	.adjfine        = litepcie_ptp_adjfine,
	.getcrosststamp = litepcie_ptp_getcrosststamp,
	.enable         = litepcie_ptp_enable,
};
#endif

/* -----------------------------------------------------------------------------------------------*/
/*                            LitePCIe Probe / Remove / Module                                    */
/* -----------------------------------------------------------------------------------------------*/

/* Function to probe the LitePCIe PCI device */
static int litepcie_pci_probe(struct pci_dev *dev, const struct pci_device_id *id)
{
	int ret = 0;
	int irqs = 0;
	uint8_t rev_id;
	int i;
	char fpga_identifier[256];
	struct litepcie_device *litepcie_dev = NULL;
#ifdef CSR_UART_XOVER_RXTX_ADDR
	struct resource *tty_res = NULL;
#endif
#ifdef CSR_PTM_REQUESTER_BASE
	int count = 100;
#endif

	dev_info(&dev->dev, "\e[1m[Probing device]\e[0m\n");

	/* Allocate memory for the LitePCIe device structure */
	litepcie_dev = devm_kzalloc(&dev->dev, sizeof(struct litepcie_device), GFP_KERNEL);
	if (!litepcie_dev) {
		ret = -ENOMEM;
		goto fail1;
	}

	pci_set_drvdata(dev, litepcie_dev);
	litepcie_dev->dev = dev;
	spin_lock_init(&litepcie_dev->irq_lock);
#ifdef CSR_PTM_REQUESTER_BASE
	spin_lock_init(&litepcie_dev->tmreg_lock);
#endif

	/* Enable the PCI device */
	ret = pcim_enable_device(dev);
	if (ret != 0) {
		dev_err(&dev->dev, "Cannot enable device\n");
		goto fail1;
	}

	ret = -EIO;

	/* Check the device version */
	pci_read_config_byte(dev, PCI_REVISION_ID, &rev_id);
	if (rev_id != 0) {
		dev_err(&dev->dev, "Unsupported device version %d\n", rev_id);
		goto fail1;
	}

	/* Check the BAR0 configuration */
	if (!(pci_resource_flags(dev, 0) & IORESOURCE_MEM)) {
		dev_err(&dev->dev, "Invalid BAR0 configuration\n");
		goto fail1;
	}

	/* Request and map BAR0 */
	if (pcim_iomap_regions(dev, BIT(0), LITEPCIE_NAME) < 0) {
		dev_err(&dev->dev, "Could not request regions\n");
		goto fail1;
	}

	litepcie_dev->bar0_addr = pcim_iomap_table(dev)[0];
	if (!litepcie_dev->bar0_addr) {
		dev_err(&dev->dev, "Could not map BAR0\n");
		goto fail1;
	}

	/* Reset LitePCIe core */
#ifdef CSR_CTRL_RESET_ADDR
	litepcie_writel(litepcie_dev, CSR_CTRL_RESET_ADDR, 1);
	msleep(10);
#endif

	/* No MSI until an interface is opened (images without the reset above) */
	litepcie_writel(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR, 0);

	/* Read and display the FPGA identifier */
	for (i = 0; i < 256; i++)
		fpga_identifier[i] = litepcie_readl(litepcie_dev, CSR_IDENTIFIER_MEM_BASE + i * 4);
	dev_info(&dev->dev, "Version %s\n", fpga_identifier);


	/* Enable PTM */
	ret = pci_enable_ptm(dev, NULL);
	if (ret < 0)
		dev_info(&dev->dev, "PCIe PTM not supported by PCIe bus/controller\n");
	else
		dev_info(&dev->dev, "PCIe PTM supported by PCIe bus/controller\n");

	pci_set_master(dev);
	/* The host addresses of the gateware SRAMs are 32-bit, whatever DMA_ADDR_WIDTH is */
	ret = dma_set_mask_and_coherent(&dev->dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(&dev->dev, "Failed to set DMA mask\n");
		goto fail1;
	}

	/* MSI-X */
#ifdef CSR_PCIE_MSI_PBA_ADDR
	irqs = pci_alloc_irq_vectors(dev, 1, 32, PCI_IRQ_MSIX);
#else
	/* MSI Single / MultiVector */
	irqs = pci_alloc_irq_vectors(dev, 1, 32, PCI_IRQ_MSI);
#endif
	if (irqs < 0) {
		dev_err(&dev->dev, "Failed to enable MSI\n");
		ret = irqs;
		goto fail1;
	}
#ifdef CSR_PCIE_MSI_PBA_ADDR
	dev_info(&dev->dev, "%d MSI-X IRQs allocated.\n", irqs);
#else
	dev_info(&dev->dev, "%d MSI IRQs allocated.\n", irqs);
#endif

	/* Board index (lowest free, returned on remove): later failures free it at fail2. */
	ret = ida_alloc(&litepcie_board_ida, GFP_KERNEL);
	if (ret < 0) {
		pci_free_irq_vectors(dev);
		goto fail1;
	}
	litepcie_dev->board_idx = ret;

	litepcie_dev->irqs = 0;
	for (i = 0; i < irqs; i++) {
		int irq = pci_irq_vector(dev, i);

		litepcie_dev->irq[i].litepcie_dev = litepcie_dev;
		litepcie_dev->irq[i].mask         = litepcie_vector_mask(irqs, i);

		/* Request IRQ */
		ret = request_irq(irq, litepcie_interrupt, 0, LITEPCIE_NAME, &litepcie_dev->irq[i]);
		if (ret < 0) {
			dev_err(&dev->dev, " Failed to allocate IRQ %d\n", irq);
			while (--i >= 0) {
				irq = pci_irq_vector(dev, i);
				free_irq(irq, &litepcie_dev->irq[i]);
			}
			goto fail2;
		}
		litepcie_dev->irqs += 1;
	}

	/* Initialize all Ethernet interfaces */
	for (i = 0; i < NUM_ETHMACS; i++) {
		ret = liteeth_init(litepcie_dev, i);
		if (ret) {
			dev_err(&dev->dev, "Failed to initialize LiteEth device %d\n", i);
			goto fail_eth_init;
		}
	}

#ifdef CSR_UART_XOVER_RXTX_ADDR
	tty_res = devm_kzalloc(&dev->dev, sizeof(struct resource), GFP_KERNEL);
	if (!tty_res) {
		ret = -ENOMEM;
		goto fail_eth_init;
	}
	tty_res->start =
		(__force resource_size_t) litepcie_dev->bar0_addr +
		CSR_UART_XOVER_RXTX_ADDR - CSR_BASE;
	tty_res->flags = IORESOURCE_REG;
	litepcie_dev->uart = platform_device_register_simple("liteuart", litepcie_minor_idx, tty_res, 1);
	if (IS_ERR(litepcie_dev->uart)) {
		ret = PTR_ERR(litepcie_dev->uart);
		goto fail_eth_init;
	}
#endif

	/* PTP */
#ifdef CSR_PTM_REQUESTER_BASE
	litepcie_dev->ptp_caps = litepcie_ptp_info;
	litepcie_dev->litepcie_ptp_clock = ptp_clock_register(&litepcie_dev->ptp_caps, &dev->dev);
	if (IS_ERR(litepcie_dev->litepcie_ptp_clock)) {
		ret = PTR_ERR(litepcie_dev->litepcie_ptp_clock);
#ifdef CSR_UART_XOVER_RXTX_ADDR
		platform_device_unregister(litepcie_dev->uart);
#endif
		goto fail_eth_init;
	}

	/* Enable timer (time) counter */
	litepcie_writel(litepcie_dev, CSR_TIME_GENERATOR_CONTROL_ADDR, TIME_CONTROL_ENABLE | TIME_CONTROL_SYNC_ENABLE);

	/* Enable PTM control and start first request */
	litepcie_writel(litepcie_dev, CSR_PTM_REQUESTER_CONTROL_ADDR, PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);
	/* Prepare T1 & T4 for next request */
	do {
		if ((litepcie_readl(litepcie_dev, CSR_PTM_REQUESTER_STATUS_ADDR) & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	litepcie_writel(litepcie_dev, CSR_PTM_REQUESTER_CONTROL_ADDR, PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);
	count = 100;
	do {
		if ((litepcie_readl(litepcie_dev, CSR_PTM_REQUESTER_STATUS_ADDR) & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	litepcie_dev->t4_prev = litepcie_read64(litepcie_dev, CSR_PTM_REQUESTER_T4_TIME_ADDR);

	litepcie_dev->t1_prev = (((u64)litepcie_readl(litepcie_dev, PTM_T1_TIME_L) << 32) |
		litepcie_readl(litepcie_dev, PTM_T1_TIME_H));
#endif

	return 0;

fail_eth_init:
	/* Cleanup any initialized Ethernet interfaces: no DMA nor IRQ left when the buffers are freed */
	liteeth_unregister_all(litepcie_dev);
	for (i = 0; i < litepcie_dev->irqs; i++)
		free_irq(pci_irq_vector(dev, i), &litepcie_dev->irq[i]);
	pci_clear_master(dev);
	liteeth_free_all(litepcie_dev);
fail2:
	pci_free_irq_vectors(dev);
	ida_free(&litepcie_board_ida, litepcie_dev->board_idx);
fail1:
	return ret;
}

/* Function to remove the LitePCIe PCI device */
static void litepcie_pci_remove(struct pci_dev *dev)
{
	int i;
	struct litepcie_device *litepcie_dev;

	litepcie_dev = pci_get_drvdata(dev);

	dev_info(&dev->dev, "\e[1m[Removing device]\e[0m\n");

    /* Unregister PTP */
	if (litepcie_dev->litepcie_ptp_clock) {
		ptp_clock_unregister(litepcie_dev->litepcie_ptp_clock);
		litepcie_dev->litepcie_ptp_clock = NULL;
	}

	/* Unregister all Ethernet devices (stops them) */
	liteeth_unregister_all(litepcie_dev);

	/* Disable all interrupts */
	litepcie_writel(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR, 0);
	(void)litepcie_readl(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR);

	/* Free all IRQs */
	for (i = 0; i < litepcie_dev->irqs; i++)
		free_irq(pci_irq_vector(dev, i), &litepcie_dev->irq[i]);

	/* No DMA from here: the buffers can be freed */
	pci_clear_master(dev);
	liteeth_free_all(litepcie_dev);

#ifdef CSR_UART_XOVER_RXTX_ADDR
	platform_device_unregister(litepcie_dev->uart);
#endif

	pci_free_irq_vectors(dev);
	ida_free(&litepcie_board_ida, litepcie_dev->board_idx);
}

/* Function to stop the device before a reboot: reads in flight at the PCIe reset would never complete,
 * and boards whose DMAs are not reset by it then stay stuck. */
static void litepcie_pci_shutdown(struct pci_dev *dev)
{
	int i;
	struct litepcie_device *litepcie_dev = pci_get_drvdata(dev);

	if (!litepcie_dev)
		return;

	rtnl_lock();
	for (i = 0; i < NUM_ETHMACS; i++) {
		if (litepcie_dev->liteeth_devs[i]) {
			struct net_device *netdev = litepcie_dev->liteeth_devs[i]->netdev;

			netif_device_detach(netdev);
			dev_close(netdev);
		}
	}
	rtnl_unlock();

	litepcie_writel(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR, 0);
	(void)litepcie_readl(litepcie_dev, CSR_PCIE_MSI_ENABLE_ADDR);
	pci_clear_master(dev);
}

/* PCI device ID table */
static const struct pci_device_id litepcie_pci_ids[] = {
	/* Xilinx */
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_S7_GEN2_X1), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_S7_GEN2_X2), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_S7_GEN2_X4), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_S7_GEN2_X8), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_LITEX_NIC_X1), },

	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN2_X1), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN2_X2), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN2_X4), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN2_X8), },

	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN3_X1), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN3_X2), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN3_X4), },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_US_GEN3_X8), },

	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN2_X1),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN2_X2),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN2_X4),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN2_X8),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN2_X16), },

	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN3_X1),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN3_X2),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN3_X4),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN3_X8),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN3_X16), },

	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN4_X1),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN4_X2),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN4_X4),  },
	{ PCI_DEVICE(PCIE_XILINX_VENDOR_ID, PCIE_XILINX_DEVICE_ID_USP_GEN4_X8),  },

	/* Lattice */
	{ PCI_DEVICE(PCIE_LATTICE_VENDOR_ID, PCIE_LATTICE_DEVICE_ID_CPNX_GEN3_X4),  },

	/* Gowin */
	{ PCI_DEVICE(PCIE_GOWIN_VENDOR_ID, PCIE_GOWIN_DEVICE_ID_GW5AT_GEN2_X4),  },

	{ 0, }
};
MODULE_DEVICE_TABLE(pci, litepcie_pci_ids);

/* PCI driver structure */
/* PCIe error recovery: detach the interfaces of a device that hit a fatal error instead of letting
 * them read all ones from it, and report it as disconnected (no reset/resume support). */
static pci_ers_result_t litepcie_error_detected(struct pci_dev *pdev, pci_channel_state_t state)
{
	struct litepcie_device *litepcie_dev = pci_get_drvdata(pdev);
	int i;

	dev_err(&pdev->dev, "PCIe error detected (channel state %d), detaching\n", state);
	if (litepcie_dev) {
		for (i = 0; i < NUM_ETHMACS; i++) {
			if (litepcie_dev->liteeth_devs[i])
				netif_device_detach(litepcie_dev->liteeth_devs[i]->netdev);
		}
	}
	return PCI_ERS_RESULT_DISCONNECT;
}

static const struct pci_error_handlers litepcie_err_handler = {
	.error_detected = litepcie_error_detected,
};

static struct pci_driver litepcie_pci_driver = {
	.name        = LITEPCIE_NAME,
	.id_table    = litepcie_pci_ids,
	.probe       = litepcie_pci_probe,
	.remove      = litepcie_pci_remove,
	.shutdown    = litepcie_pci_shutdown,
	.err_handler = &litepcie_err_handler,
};

/* Module initialization function */
static int __init litepcie_module_init(void)
{
	int ret;

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
	litepcie_class = class_create(THIS_MODULE, LITEPCIE_NAME);
#else
	litepcie_class = class_create(LITEPCIE_NAME);
#endif
	if (IS_ERR(litepcie_class)) {
		ret = PTR_ERR(litepcie_class);
		pr_err("Failed to create class\n");
		goto fail_create_class;
	}

	ret = alloc_chrdev_region(&litepcie_dev_t, 0, LITEPCIE_MINOR_COUNT, LITEPCIE_NAME);
	if (ret < 0) {
		pr_err("Could not allocate char device\n");
		goto fail_alloc_chrdev_region;
	}
	litepcie_major = MAJOR(litepcie_dev_t);
	litepcie_minor_idx = MINOR(litepcie_dev_t);

	ret = pci_register_driver(&litepcie_pci_driver);
	if (ret < 0) {
		pr_err("Error while registering PCI driver\n");
		goto fail_register;
	}

	return 0;

fail_register:
	unregister_chrdev_region(litepcie_dev_t, LITEPCIE_MINOR_COUNT);
fail_alloc_chrdev_region:
	class_destroy(litepcie_class);
fail_create_class:
	return ret;
}

/* Module exit function */
static void __exit litepcie_module_exit(void)
{
	pci_unregister_driver(&litepcie_pci_driver);
	unregister_chrdev_region(litepcie_dev_t, LITEPCIE_MINOR_COUNT);
	class_destroy(litepcie_class);
}

module_init(litepcie_module_init);
module_exit(litepcie_module_exit);

MODULE_DESCRIPTION("LitePCIe WR-NIC driver");
MODULE_LICENSE("GPL");
