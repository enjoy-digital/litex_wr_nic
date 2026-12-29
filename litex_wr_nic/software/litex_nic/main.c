/* SPDX-License-Identifier: BSD-2-Clause
 *
 * LiteX NIC driver: one driver for the NIC gateware of all the boards, at all the link speeds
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
#include <linux/init.h>
#include <linux/errno.h>
#include <linux/mm.h>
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
#include <linux/of_net.h>
#include <linux/etherdevice.h>
#include <linux/rtnetlink.h>
#include <linux/ethtool.h>
#include <linux/workqueue.h>
#include <linux/dma-mapping.h>
#include <linux/bitops.h>
#include <linux/platform_device.h>
#include <linux/version.h>
#include <linux/crc32.h>
#include <linux/ctype.h>

#if defined(__arm__) || defined(__aarch64__)
#include <linux/dma-direct.h>
#endif

#include <linux/ptp_clock_kernel.h>


//#define DEBUG_CSR
//#define DEBUG_MSI

#define LITEX_NIC_NAME KBUILD_MODNAME

/* PCI IDs of the NIC gateware (see NIC_PCI_DEVICE_ID in gateware/driver_table.py): not the ones of the
 * LitePCIe designs, so that no other driver takes a NIC, and this one nothing else.
 */
#define PCI_VENDOR_ID_LITEX_NIC_XILINX 0x10ee
#define PCI_VENDOR_ID_LITEX_NIC_GOWIN  0x22c2
#define PCI_DEVICE_ID_LITEX_NIC        0xe021

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 10, 0)
#error "This driver needs Linux 5.10 or later (dma_alloc_noncoherent)."
#endif

/* Function to compute the CRC of the table of the board */
static uint32_t litex_nic_table_crc(const uint32_t *words, uint32_t count)
{
	uint32_t crc = ~0;

	while (count--) {
		__le32 word = cpu_to_le32(*words++);

		crc = crc32_le(crc, (const u8 *)&word, sizeof(word));
	}
	return ~crc;
}

#include "table.h"

/* CHECKME: Move to FPGA/CSR ? Then the board and the port (10:e2:d5:00:00:xx: litepcie's boards) */
static uint8_t liteeth_mac_addr_base[] = {0x10, 0xe2, 0xd5, 0x01, 0x00, 0x00};

/* -----------------------------------------------------------------------------------------------*/
/*                                     Structs and Definitions                                    */
/* -----------------------------------------------------------------------------------------------*/

/* Boards and link speeds (Mb/s) supported, all without them:
 * make BOARDS="sqrl_acorn" SPEEDS="1000" */
#ifdef LITEX_NIC_BOARDS
static const char * const litex_nic_boards[] = { LITEX_NIC_BOARDS };
#endif
#ifdef LITEX_NIC_SPEEDS
static const uint32_t litex_nic_speeds[] = { LITEX_NIC_SPEEDS };
#endif

#define LITEETH_RX_LIGHT   1   /* More RX frames waiting than this: poll with the MSIs masked */
#define LITEETH_RX_USECS   10  /* Events: default delay of the RX interrupts (ethtool -C rx-usecs) */
#define LITEETH_RX_IDLE    64  /* Events: polls without a frame before the pending slots are checked */

/* Link status register (see gateware/nic/link.py) */
#define LINK_STATUS_UP          (1 << 0)
#define LINK_STATUS_FULL_DUPLEX (1 << 1)
#define LINK_STATUS_AUTONEG     (1 << 2)
#define LINK_STATUS_SPEED(s)    ((s) >> 16) /* Mb/s */

#define LITEETH_LINK_POLL       HZ  /* Time between two reads of the link status */

/* Events: TX status written by the gateware to the host memory */
struct liteeth_status {
	__le32 tx_count;        /* Frames sent */
	__le32 reserved[3];
};

/* Structure to hold a DMA buffer, tied to one slot of the gateware for the life of the device */
struct liteeth_buffer {
	void *data;             /* CPU address */
	dma_addr_t dma;         /* DMA address (32-bit) */
	struct sk_buff *skb;    /* TX: Socket buffer being sent */
};

/* Structure to hold the LiteEth device information */
struct liteeth_device {
	struct net_device *netdev;            /* Network device */
	struct litex_nic_device *litex_nic_dev; /* LitePCIe device */
	struct napi_struct napi;              /* NAPI structure */
	const struct ethmac_csr_addresses *csrs; /* Pointer to CSR addresses */
	int index;                            /* Index of the Ethernet interface */
	uint32_t slot_size;                   /* Slot size */
	uint32_t irq_mask;                    /* RX + TX bits in the MSI enable register */
	uint32_t irq_seq;                     /* Number of NAPI polls started (litex_nic_dev->irq_lock) */

	/* Rx (NAPI poll only) */
	uint32_t num_rx_slots;                /* Number of reception slots */
	uint32_t rx_batch;                    /* Slots handled between two reads of the pending slots */
	uint32_t rx_header;                   /* Bytes before the frame in the buffers */
	uint32_t rx_free;                     /* Slots owned by the gateware, not reported pending yet */
	uint32_t rx_done;                     /* Slots handled, not given back to the gateware yet */
	uint32_t rx_next;                     /* Next slot of the ring */
	uint32_t rx_first;                    /* First entry of rx_queue */
	uint32_t rx_count;                    /* Entries in rx_queue */
	uint8_t  rx_queue[LITEETH_MAX_SLOTS]; /* Slots to handle, in arrival order */
	bool     rx_busy;                     /* Several frames were waiting: MSIs stay masked */
	struct liteeth_buffer rx_buffer[LITEETH_MAX_SLOTS];

	/* Events (see liteeth_events_poll) */
	uint32_t events;                      /* Interrupts on request, TX status in the host memory */
	uint32_t rx_seq;                      /* Sequence number of the next RX frame */
	uint32_t rx_idle;                     /* Polls without a frame since the last one */
	uint32_t rx_usecs;                    /* Max delay of the RX interrupts */
	uint32_t rx_frames;                   /* RX frames waiting that end this delay */
	int      irq_armed;                   /* Interrupt requested: the next one schedules NAPI */
	struct liteeth_status *status;        /* TX status */
	dma_addr_t status_dma;

	/* Tx: ring, tx_head - tx_tail slots are owned by the gateware */
	uint32_t num_tx_slots;                /* Number of transmission slots */
	uint32_t tx_wake;                     /* Free slots needed to wake the queue */
	struct liteeth_buffer tx_buffer[LITEETH_MAX_SLOTS];
	uint32_t tx_head ____cacheline_aligned_in_smp; /* Frames started (start_xmit) */
	uint32_t tx_head_slot;                /* Next slot to start */
	uint32_t tx_length;                   /* Last value of the length register */
	uint32_t tx_tail ____cacheline_aligned_in_smp; /* Frames completed (NAPI poll, start_xmit with events) */
	uint32_t tx_tail_slot;                /* Next slot to complete */

	uint32_t rx_missed;                   /* Last value of the errors register (no free slot) */

	uint32_t link_status;                 /* Last value of the link status register, 0 when stopped */
	struct delayed_work link_work;        /* Link status polling */
};

/* Structure to hold the interrupt vector information */
struct litex_nic_irq {
	struct litex_nic_device *litex_nic_dev;
	uint32_t mask;                        /* Bits of the MSI enable register sent on this vector */
};

/* Structure to hold the LitePCIe device information */
struct litex_nic_device {
	struct pci_dev *dev;                          /* PCI device */
	struct litex_nic_board board;                  /* Registers and options of the board */
	struct platform_device *uart;                 /* UART platform device */
	struct liteeth_device *liteeth_devs[LITEETH_MAX_MACS]; /* LiteEth devices */
	int board_idx;                                   /* Probe order, for unique MAC addresses */
	resource_size_t bar0_size;                    /* Size of BAR0 */
	phys_addr_t bar0_phys_addr;                   /* Physical address of BAR0 */
	uint8_t __iomem *bar0_addr;                   /* Virtual address of BAR0 */
	int irqs;                                     /* Number of IRQs */
	struct litex_nic_irq irq[32];                  /* IRQ vectors */
	spinlock_t irq_lock;                          /* Protects irq_enable and its register */
	uint32_t irq_enable;                          /* Shadow of the MSI enable register */

	/* PTP/PTM */
	spinlock_t tmreg_lock;
	struct ptp_clock *litex_nic_ptp_clock;
	struct system_time_snapshot snapshot;
	struct ptp_clock_info ptp_caps;
	u64 t1_prev;
	u64 t4_prev;
};

static DEFINE_IDA(litex_nic_board_ida); /* Board index (lowest free): gives each board its MACs. */

/* -----------------------------------------------------------------------------------------------*/
/*                                 LitePCIe MMAP                                                  */
/* -----------------------------------------------------------------------------------------------*/

/* Function to read a 32-bit value from a LitePCIe device register */
static inline uint32_t litex_nic_readl(struct litex_nic_device *s, uint32_t addr)
{
	uint32_t val;

	val = readl(s->bar0_addr + addr);
#ifdef DEBUG_CSR
	dev_dbg(&s->dev->dev, "csr_read: 0x%08x @ 0x%08x", val, addr);
#endif
	return val;
}

/* Function to write a 32-bit value to a LitePCIe device register */
static inline void litex_nic_writel(struct litex_nic_device *s, uint32_t addr, uint32_t val)
{
#ifdef DEBUG_CSR
	dev_dbg(&s->dev->dev, "csr_write: 0x%08x @ 0x%08x", val, addr);
#endif
	writel(val, s->bar0_addr + addr);
}

/* -----------------------------------------------------------------------------------------------*/
/*                               LitePCIe Interrupts                                              */
/* -----------------------------------------------------------------------------------------------*/

/* The MSI enable register is only written through its shadow: masking or unmasking an interface costs
 * one posted write, no read. A pulse of a masked bit is lost in the gateware (no MSI, no latch): after
 * an unmask, the pending slots must be read again, which also flushes the write.
 */

/* Function to update the MSI enable register (irq_lock held) */
static void __litex_nic_irq_update(struct litex_nic_device *s, uint32_t clear, uint32_t set)
{
	uint32_t enable = (s->irq_enable & ~clear) | set;

	if (enable != s->irq_enable) {
		s->irq_enable = enable;
		litex_nic_writel(s, s->board.csrs.pcie_msi_enable, enable);
	}
}

/* Function to mask the MSIs of an interface */
static void liteeth_irq_mask(struct liteeth_device *liteeth_priv)
{
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	unsigned long flags;

	spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
	__litex_nic_irq_update(litex_nic_dev, liteeth_priv->irq_mask, 0);
	spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);
}

/* Function to unmask the MSIs of an interface */
static void liteeth_irq_unmask(struct liteeth_device *liteeth_priv)
{
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	unsigned long flags;

	spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
	__litex_nic_irq_update(litex_nic_dev, 0, liteeth_priv->irq_mask);
	spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);
}

/* Function to get the MSI enable bits that are sent on a vector */
static uint32_t litex_nic_vector_mask(const struct litex_nic_board *board, int irqs, int vector)
{
	uint32_t used = 0;
	int i;

	/* MSI MultiVector / MSI-X: one vector per bit (when the host gave enough of them) */
	if (board->csrs.pcie_msi_clear == LITEX_NIC_NO_REG) {
		for (i = 0; i < board->num_macs; i++)
			used |= BIT(board->macs[i].rx_interrupt) | BIT(board->macs[i].tx_interrupt);
		if (irqs >= fls(used))
			return BIT(vector);
	}
	/* Single MSI: shared by all bits */
	return ~0;
}

/* Function to handle interrupts for LitePCIe device: no register read. With a shared vector, all the
 * unmasked interfaces are scheduled: an idle one costs one read in its poll, not more than reading the
 * vector register here would, and the masked ones (being polled) are skipped.
 */
static irqreturn_t litex_nic_interrupt(int irq, void *data)
{
	struct litex_nic_irq *litex_nic_irq = data;
	struct litex_nic_device *litex_nic_dev = litex_nic_irq->litex_nic_dev;
	struct liteeth_device *ready[LITEETH_MAX_MACS];
	uint32_t mask = 0;
	unsigned long flags;
	int i, n = 0, others = 0;

	/* Events: an interrupt received while none is requested is for another interface, or its frames are
	 * seen by the next request, at the end of the current poll */
	for (i = 0; i < LITEETH_MAX_MACS; i++) {
		struct liteeth_device *liteeth_priv = litex_nic_dev->liteeth_devs[i];

		if (!liteeth_priv || !(liteeth_priv->irq_mask & litex_nic_irq->mask))
			continue;
		if (!liteeth_priv->events)
			others++;
		else if (xchg(&liteeth_priv->irq_armed, 0))
			napi_schedule(&liteeth_priv->napi);
	}
	if (!others)
		return IRQ_HANDLED;

	spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
	for (i = 0; i < LITEETH_MAX_MACS; i++) {
		struct liteeth_device *liteeth_priv = litex_nic_dev->liteeth_devs[i];

		if (!liteeth_priv || liteeth_priv->events || !(liteeth_priv->irq_mask & litex_nic_irq->mask & litex_nic_dev->irq_enable))
			continue;

		/* Already scheduled: NAPI remembers this one (it will poll again), stop the next ones */
		if (napi_schedule_prep(&liteeth_priv->napi))
			ready[n++] = liteeth_priv;
		else
			mask |= liteeth_priv->irq_mask;
	}
	__litex_nic_irq_update(litex_nic_dev, mask, 0);
	spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);

	for (i = 0; i < n; i++)
		__napi_schedule(&ready[i]->napi);

#ifdef DEBUG_MSI
	dev_dbg(&litex_nic_dev->dev->dev, "MSI: 0x%x, %d scheduled\n", litex_nic_irq->mask, n);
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
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;

	*value = litex_nic_readl(litex_nic_dev, addr);
	if (likely(*value != 0xffffffff))
		return 0;
	if (litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_writer_enable_addr) == 0xffffffff)
		return -ENODEV;
	*value = litex_nic_readl(litex_nic_dev, addr);
	return 0;
}

/* Rx --------------------------------------------------------------------------------------------- */

/* Function to get the length of the frame of a RX slot: from the header written with the frame, else
 * from the gateware (one read per frame)
 */
static int liteeth_rx_length(struct liteeth_device *liteeth_priv, uint32_t slot, uint32_t *length)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];

	if (liteeth_priv->rx_header) {
		dma_sync_single_for_cpu(&liteeth_priv->litex_nic_dev->dev->dev, buffer->dma,
			liteeth_priv->rx_header, DMA_BIDIRECTIONAL);
		*length = le16_to_cpup(buffer->data);
		return 0;
	}
	return liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_length_addr + (slot << 2), length);
}

/* Function to add slots to the RX queue, lowest first. The gateware uses them in ring order. */
static void liteeth_rx_push(struct liteeth_device *liteeth_priv, uint32_t slots)
{
	while (slots) {
		uint32_t slot = __ffs(slots);

		slots &= slots - 1;
		liteeth_priv->rx_queue[(liteeth_priv->rx_first + liteeth_priv->rx_count++) % LITEETH_MAX_SLOTS] = slot;
		liteeth_priv->rx_next = (slot + 1 == liteeth_priv->num_rx_slots) ? 0 : slot + 1;
	}
}

/* Function to give the handled slots back to the gateware */
static void liteeth_rx_release(struct liteeth_device *liteeth_priv)
{
	uint32_t slots = liteeth_priv->rx_done;

	if (!slots)
		return;
	liteeth_priv->rx_done  = 0;
	liteeth_priv->rx_free |=  slots;
	litex_nic_writel(liteeth_priv->litex_nic_dev, liteeth_priv->csrs->sram_writer_pending_clear_addr, slots);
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

/* Function to copy a frame of the DMA buffers and give it to the network stack */
static void liteeth_rx_skb(struct liteeth_device *liteeth_priv, void *data, uint32_t length)
{
	struct net_device *netdev = liteeth_priv->netdev;
	struct sk_buff *skb;

	skb = napi_alloc_skb(&liteeth_priv->napi, length);
	if (unlikely(!skb)) {
		netdev->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, data, length);
	skb->protocol = eth_type_trans(skb, netdev);
	netdev->stats.rx_packets++;
	netdev->stats.rx_bytes += length;
	napi_gro_receive(&liteeth_priv->napi, skb);
}

/* Function to handle the first frame of the RX queue */
static int liteeth_rx_frame(struct liteeth_device *liteeth_priv)
{
	struct net_device *netdev = liteeth_priv->netdev;
	uint32_t slot = liteeth_priv->rx_queue[liteeth_priv->rx_first];
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[slot];
	uint32_t length, used;

	if (unlikely(liteeth_rx_length(liteeth_priv, slot, &length)))
		return -ENODEV;

	/* Bytes of the buffer written by the DMA */
	used = min(length, liteeth_priv->slot_size - liteeth_priv->rx_header - 1) + liteeth_priv->rx_header;

	/* The read of the pending slots pushed the frame to the memory */
	if (unlikely(length < ETH_HLEN || length >= liteeth_priv->slot_size - liteeth_priv->rx_header)) {
		netdev->stats.rx_length_errors++;
		netdev->stats.rx_errors++;
	} else {
		dma_sync_single_for_cpu(&liteeth_priv->litex_nic_dev->dev->dev, buffer->dma, used, DMA_BIDIRECTIONAL);
		liteeth_rx_skb(liteeth_priv, buffer->data + liteeth_priv->rx_header, length);
	}

	/* The slot is given back to the gateware by liteeth_rx_release */
	dma_sync_single_for_device(&liteeth_priv->litex_nic_dev->dev->dev, buffer->dma, used, DMA_BIDIRECTIONAL);
	liteeth_priv->rx_first  = (liteeth_priv->rx_first + 1) % LITEETH_MAX_SLOTS;
	liteeth_priv->rx_count -= 1;
	liteeth_priv->rx_done  |= BIT(slot);

	return 0;
}

/* Tx --------------------------------------------------------------------------------------------- */

/* Function to get the number of frames sent */
static uint32_t liteeth_tx_done(struct liteeth_device *liteeth_priv)
{
	if (liteeth_priv->events)
		return le32_to_cpu(READ_ONCE(liteeth_priv->status->tx_count));
	return READ_ONCE(liteeth_priv->tx_tail);
}

/* Function to get the number of free TX slots */
static uint32_t liteeth_tx_free(struct liteeth_device *liteeth_priv)
{
	return liteeth_priv->num_tx_slots - (READ_ONCE(liteeth_priv->tx_head) - liteeth_tx_done(liteeth_priv));
}

/* Function to know if the TX ring is full (liteeth_start_xmit). The TX status is only read when its last
 * value says that the ring is full: the gateware writes it often.
 */
static bool liteeth_tx_full(struct liteeth_device *liteeth_priv)
{
	if (liteeth_priv->events) {
		if (likely(liteeth_priv->tx_head - liteeth_priv->tx_tail < liteeth_priv->num_tx_slots))
			return false;
		liteeth_priv->tx_tail = liteeth_tx_done(liteeth_priv);
		dma_rmb();
	}
	return !liteeth_tx_free(liteeth_priv);
}

/* Function to request the TX interrupt that wakes the queue: sent at once if the slots are already free */
static void liteeth_events_arm_tx(struct liteeth_device *liteeth_priv)
{
	litex_nic_writel(liteeth_priv->litex_nic_dev, liteeth_priv->csrs->sram_events_tx_arm_addr,
		READ_ONCE(liteeth_priv->tx_head) - liteeth_priv->num_tx_slots + liteeth_priv->tx_wake);
}

/* Function to stop the queue when the ring is full. The poll can have freed slots just before it was
 * stopped: check again (barrier paired with the one of liteeth_tx_clean).
 */
static void liteeth_tx_stop(struct liteeth_device *liteeth_priv)
{
	struct net_device *netdev = liteeth_priv->netdev;

	smp_mb__before_atomic();
	netif_stop_queue(netdev);
	smp_mb__after_atomic();
	if (!liteeth_tx_full(liteeth_priv))
		netif_start_queue(netdev);
	else if (liteeth_priv->events)
		liteeth_events_arm_tx(liteeth_priv);
}

/* Function to start transmitting a packet on the LiteEth network device: posted writes only */
static netdev_tx_t liteeth_start_xmit(struct sk_buff *skb, struct net_device *netdev)
{
	struct liteeth_device  *liteeth_priv = netdev_priv(netdev);
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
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
	if (unlikely(liteeth_tx_full(liteeth_priv))) {
		liteeth_tx_stop(liteeth_priv);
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
	dma_sync_single_for_device(&litex_nic_dev->dev->dev, buffer->dma, length, DMA_TO_DEVICE);

	/* Update statistics */
	netdev->stats.tx_bytes += skb->len;
	netdev->stats.tx_packets++;

	/* The packet is freed by the poll once sent: publish it before its start. With events, there is no
	 * interrupt for each frame: free it now, as it is copied. At most the frames of the ring are then not
	 * seen by the socket limits (TCP small queues), the next ones wait in the qdisc. */
	skb_tx_timestamp(skb);
	if (liteeth_priv->events)
		dev_consume_skb_any(skb);
	else
		buffer->skb = skb;
	liteeth_priv->tx_head_slot = (slot + 1 == liteeth_priv->num_tx_slots) ? 0 : slot + 1;
	smp_store_release(&liteeth_priv->tx_head, liteeth_priv->tx_head + 1);

	/* Write the necessary registers to start the transmission (the host address is already there) */
	if (liteeth_priv->events) {
		litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_command_addr, (slot << 16) | length);
	} else {
		litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_slot_addr, slot);
		if (length != liteeth_priv->tx_length) {
			liteeth_priv->tx_length = length;
			litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_length_addr, length);
		}
		litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_start_addr, 1);
	}

	/* Stop the queue when the ring is full */
	if (liteeth_tx_full(liteeth_priv))
		liteeth_tx_stop(liteeth_priv);

	return NETDEV_TX_OK;
}

/* Function to wake the queue when enough slots are free. Returns true if they are not yet. */
static bool liteeth_tx_wake(struct liteeth_device *liteeth_priv)
{
	struct net_device *netdev = liteeth_priv->netdev;

	/* Barrier paired with the ones of liteeth_tx_stop */
	smp_mb();
	if (!netif_queue_stopped(netdev))
		return false;
	smp_rmb();
	if (liteeth_tx_free(liteeth_priv) < liteeth_priv->tx_wake)
		return true;
	if (netif_running(netdev) && netif_device_present(netdev))
		netif_wake_queue(netdev);
	return false;
}

/* Function to free the transmitted packets and wake the queue. The gateware sets the pending bit of a
 * slot when its frame is sent (in order), the slot can be started again once this bit is cleared.
 */
static int liteeth_tx_clean(struct liteeth_device *liteeth_priv, int budget)
{
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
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
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, clear);
	smp_store_release(&liteeth_priv->tx_tail, tail);

	liteeth_tx_wake(liteeth_priv);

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
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	bool unmasked = !liteeth_priv->rx_busy;
	unsigned long flags;
	uint32_t irq_seq;
	int work_done = 0, tx_done = 0, batch;

	/* Netpoll: TX only */
	if (unlikely(!budget)) {
		liteeth_tx_clean(liteeth_priv, 0);
		return 0;
	}

	spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
	irq_seq = ++liteeth_priv->irq_seq;
	if (unmasked)
		__litex_nic_irq_update(litex_nic_dev, 0, liteeth_priv->irq_mask);
	spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);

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
		spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
		if (irq_seq == liteeth_priv->irq_seq)
			__litex_nic_irq_update(litex_nic_dev, liteeth_priv->irq_mask, 0);
		spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);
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

/* Events ----------------------------------------------------------------------------------------- */

/* With the events (ETHMACn_EVENTS), no register is read to receive and send:
 * - RX: a frame is in the next slot of the ring when the header of this slot has the next sequence number.
 * - TX: the gateware writes the number of frames sent to the host memory.
 * - Interrupts: the driver requests each one, with the next frame it waits for. It is sent at once if this
 *   frame is already written: a frame can't be missed between the last check and the request.
 * An MSI can overtake the frame it signals. The poll then sees nothing and makes the same request again,
 * which gives another MSI. There is no MSI between an interrupt and the next request: nothing to mask.
 */

/* Function to check if the next RX frame is in the host memory, and get its length */
static bool liteeth_events_rx_ready(struct liteeth_device *liteeth_priv, uint32_t *length)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[liteeth_priv->rx_next];
	uint64_t header;

	dma_sync_single_for_cpu(&liteeth_priv->litex_nic_dev->dev->dev, buffer->dma, liteeth_priv->rx_header,
		DMA_BIDIRECTIONAL);
	/* Length (16-bit), flags (16-bit, bit 0: valid), sequence number (32-bit) */
	header = le64_to_cpu(READ_ONCE(*(__le64 *)buffer->data));
	if (!(header & BIT(16)) || (header >> 32) != liteeth_priv->rx_seq)
		return false;
	dma_rmb();
	*length = header & 0xffff;
	return true;
}

/* Function to go to the next RX slot. The slots are given back by quarters: the headers stay as they are,
 * their sequence numbers are old ones.
 */
static void liteeth_events_rx_next(struct liteeth_device *liteeth_priv)
{
	liteeth_priv->rx_done |= BIT(liteeth_priv->rx_next);
	liteeth_priv->rx_next  = (liteeth_priv->rx_next + 1 == liteeth_priv->num_rx_slots) ? 0 : liteeth_priv->rx_next + 1;
	liteeth_priv->rx_seq++;
	if (!(liteeth_priv->rx_next % liteeth_priv->rx_batch))
		liteeth_rx_release(liteeth_priv);
}

/* Function to receive the next frame, if any */
static bool liteeth_events_rx(struct liteeth_device *liteeth_priv)
{
	struct liteeth_buffer *buffer = &liteeth_priv->rx_buffer[liteeth_priv->rx_next];
	struct device *dev = &liteeth_priv->litex_nic_dev->dev->dev;
	struct net_device *netdev = liteeth_priv->netdev;
	uint32_t length;

	if (!liteeth_events_rx_ready(liteeth_priv, &length))
		return false;

	if (unlikely(length < ETH_HLEN || length > liteeth_priv->slot_size - liteeth_priv->rx_header)) {
		netdev->stats.rx_length_errors++;
		netdev->stats.rx_errors++;
	} else {
		dma_sync_single_for_cpu(dev, buffer->dma, liteeth_priv->rx_header + length, DMA_BIDIRECTIONAL);
		liteeth_rx_skb(liteeth_priv, buffer->data + liteeth_priv->rx_header, length);
		dma_sync_single_for_device(dev, buffer->dma, liteeth_priv->rx_header + length, DMA_BIDIRECTIONAL);
	}
	liteeth_events_rx_next(liteeth_priv);
	return true;
}

/* Function to check that a frame written is seen, after many polls without one: a header that never comes
 * (failed write) would give interrupts without end. The read also pushes the frame to the host memory.
 */
static void liteeth_events_rx_check(struct liteeth_device *liteeth_priv)
{
	uint32_t pending, length;

	if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_slots_addr, &pending))
		return;
	if (!(pending & BIT(liteeth_priv->rx_next)) || liteeth_events_rx_ready(liteeth_priv, &length))
		return;
	netdev_warn_once(liteeth_priv->netdev, "RX slot %u without its header, dropped\n", liteeth_priv->rx_next);
	liteeth_priv->netdev->stats.rx_fifo_errors++;
	liteeth_priv->netdev->stats.rx_errors++;
	liteeth_events_rx_next(liteeth_priv);
}

/* NAPI poll function, with events */
static int liteeth_events_poll(struct napi_struct *napi, int budget)
{
	struct liteeth_device  *liteeth_priv = container_of(napi, struct liteeth_device, napi);
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	uint32_t seq;
	int work_done = 0;

	liteeth_tx_wake(liteeth_priv);

	/* Netpoll: TX only */
	if (unlikely(!budget))
		return 0;

	while (work_done < budget && liteeth_events_rx(liteeth_priv))
		work_done++;
	if (work_done) {
		liteeth_priv->rx_idle = 0;
	} else if (unlikely(++liteeth_priv->rx_idle >= LITEETH_RX_IDLE)) {
		liteeth_priv->rx_idle = 0;
		liteeth_events_rx_check(liteeth_priv);
	}
	liteeth_rx_release(liteeth_priv);
	if (work_done >= budget)
		return budget;

	/* Not completed: NAPI polls again, now or later (napi_defer_hard_irqs / gro_flush_timeout) */
	seq = liteeth_priv->rx_seq;
	if (!napi_complete_done(napi, work_done))
		return work_done;

	/* Request the next interrupt. Another poll can already run (on another CPU): its own request comes
	 * then after this one, or this one only gives an interrupt too early. */
	xchg(&liteeth_priv->irq_armed, 1);
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_rx_arm_addr, seq);

	/* A TX interrupt received before irq_armed was set has been ignored: request it again */
	if (liteeth_tx_wake(liteeth_priv))
		liteeth_events_arm_tx(liteeth_priv);

	return work_done;
}

/* Function to set the moderation of the RX interrupts */
static void liteeth_events_set_coalesce(struct liteeth_device *liteeth_priv)
{
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;

	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_rx_usecs_addr,  liteeth_priv->rx_usecs);
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_rx_frames_addr, liteeth_priv->rx_frames);
}

/* Function to prepare the events (NAPI, interrupts and reception disabled) */
static void liteeth_events_open(struct liteeth_device *liteeth_priv)
{
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	int i;

	/* The sequence numbers restart from 0: remove the ones of the last time */
	for (i = 0; i < liteeth_priv->num_rx_slots; i++) {
		memset(liteeth_priv->rx_buffer[i].data, 0, liteeth_priv->rx_header);
		dma_sync_single_for_device(&litex_nic_dev->dev->dev, liteeth_priv->rx_buffer[i].dma,
			liteeth_priv->rx_header, DMA_BIDIRECTIONAL);
	}
	liteeth_priv->rx_seq    = 0;
	liteeth_priv->rx_idle   = 0;
	liteeth_priv->irq_armed = 0;

	/* The gateware counts the TX frames since its reset */
	liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_events_tx_count_addr, &liteeth_priv->tx_tail);
	WRITE_ONCE(liteeth_priv->status->tx_count, cpu_to_le32(liteeth_priv->tx_tail));

	liteeth_events_set_coalesce(liteeth_priv);
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_status_addr_addr, lower_32_bits(liteeth_priv->status_dma));
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_enable_addr, 1);
}

/* Function to repair the TX status when its last write is missing (TX timeout): nothing else would write it
 * again while the queue is stopped. A write of the gateware can come at the same time: keep it.
 */
static void liteeth_events_tx_repair(struct liteeth_device *liteeth_priv)
{
	uint32_t count;
	__le32 status;

	/* The read of the register pushes the status written before it to the host memory */
	if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_events_tx_count_addr, &count))
		return;
	status = READ_ONCE(liteeth_priv->status->tx_count);
	netdev_warn(liteeth_priv->netdev, "TX timeout: %u frames sent, %u in the TX status\n", count, le32_to_cpu(status));
	if ((int32_t)(count - le32_to_cpu(status)) > 0)
		cmpxchg(&liteeth_priv->status->tx_count, status, cpu_to_le32(count));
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
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	uint32_t pending, level;
	int i, idle = 0;

	/* Disable the SRAM writer: the frames already in its FIFO still come */
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_writer_enable_addr, 0);

	for (i = 0; i < 256 && idle < 3; i++) {
		if (liteeth_read(liteeth_priv, liteeth_priv->csrs->sram_writer_pending_slots_addr, &pending))
			break;
		if (pending)
			litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_writer_pending_clear_addr, pending);
		if (liteeth_priv->events) {
			level = litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_reader_level_addr);
		} else {
			liteeth_tx_clean(liteeth_priv, 0);
			level = liteeth_priv->tx_head - liteeth_priv->tx_tail;
		}
		idle = (pending || level) ? 0 : idle + 1;
		usleep_range(50, 100);
	}

	/* No TX status anymore */
	if (liteeth_priv->events)
		litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_events_enable_addr, 0);

	/* The RX queue starts from empty slots at the next open */
	liteeth_priv->rx_first = 0;
	liteeth_priv->rx_count = 0;
	liteeth_priv->rx_free  = GENMASK(liteeth_priv->num_rx_slots - 1, 0);
	liteeth_priv->rx_done  = 0;
	liteeth_priv->rx_next  = 0;
	liteeth_priv->rx_busy  = false;
}

/* Function to check if the board reports the state of the link of an interface */
static bool liteeth_has_link_status(struct liteeth_device *liteeth_priv)
{
	return liteeth_priv->csrs->link_status_addr != LITEX_NIC_NO_REG;
}

/* Function to give the state of the link to the network stack */
static void liteeth_link_update(struct liteeth_device *liteeth_priv)
{
	struct net_device *netdev = liteeth_priv->netdev;
	uint32_t status;

	status = litex_nic_readl(liteeth_priv->litex_nic_dev, liteeth_priv->csrs->link_status_addr);
	/* Board that left the bus (all ones), or link down: the other fields have no meaning */
	if (status == 0xffffffff || !(status & LINK_STATUS_UP))
		status = 0;
	if (status == liteeth_priv->link_status)
		return;

	/* Also between two speeds: the link went down since the last read */
	if (netif_carrier_ok(netdev)) {
		netif_carrier_off(netdev);
		if (!status)
			netdev_info(netdev, "Link is down\n");
	}
	WRITE_ONCE(liteeth_priv->link_status, status);
	if (status) {
		netif_carrier_on(netdev);
		netdev_info(netdev, "Link is up, %u Mb/s, %s duplex\n", LINK_STATUS_SPEED(status),
			(status & LINK_STATUS_FULL_DUPLEX) ? "full" : "half");
	}
}

/* Function to poll the state of the link, from the opening of the interface to its stop */
static void liteeth_link_work(struct work_struct *work)
{
	struct liteeth_device *liteeth_priv = container_of(to_delayed_work(work), struct liteeth_device, link_work);

	/* Detached after a fatal PCIe error: the device is not read any more */
	if (!netif_device_present(liteeth_priv->netdev))
		return;
	liteeth_link_update(liteeth_priv);
	queue_delayed_work(system_power_efficient_wq, &liteeth_priv->link_work, LITEETH_LINK_POLL);
}

/* Function to open the LiteEth network device */
static int liteeth_open(struct net_device *netdev)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	uint32_t level;
	int i;

	/* Give the buffers to the gateware */
	for (i = 0; i < liteeth_priv->num_rx_slots; i++) {
		litex_nic_writel(litex_nic_dev,
			liteeth_priv->csrs->sram_writer_pcie_host_addrs_addr + (i << 2),
			lower_32_bits(liteeth_priv->rx_buffer[i].dma));
	}
	for (i = 0; i < liteeth_priv->num_tx_slots; i++)
		litex_nic_writel(litex_nic_dev,
			liteeth_priv->csrs->sram_reader_pcie_host_addrs_addr + (i << 2),
			lower_32_bits(liteeth_priv->tx_buffer[i].dma));
	liteeth_priv->tx_length = 0;

	/* Read the level before the TX count (liteeth_events_open): frames of a stuck TX can still be sent
	 * now, and the count is only the final one when no frame was left before it is read. */
	level = litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_reader_level_addr);
	if (liteeth_priv->events)
		liteeth_events_open(liteeth_priv);

	/* No frame left in the gateware: restart the TX ring, whatever happened before. Else it goes on
	 * from the last stop: if it is still full, the poll will wake the queue. */
	if (!level) {
		litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, 0xffffffff);
		if (!liteeth_priv->events)
			liteeth_priv->tx_tail = 0;
		liteeth_priv->tx_head      = liteeth_priv->tx_tail;
		liteeth_priv->tx_head_slot = 0;
		liteeth_priv->tx_tail_slot = 0;
	}

	/* Enable NAPI, then the interrupts and the SRAM writer */
	napi_enable(&liteeth_priv->napi);
	liteeth_irq_unmask(liteeth_priv);
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_writer_enable_addr, 1);

	/* Start the queue, and indicate that the carrier is on: when the link is up, or always if the board
	 * doesn't report it */
	if (liteeth_tx_free(liteeth_priv))
		netif_start_queue(netdev);
	if (liteeth_has_link_status(liteeth_priv)) {
		liteeth_link_update(liteeth_priv);
		queue_delayed_work(system_power_efficient_wq, &liteeth_priv->link_work, LITEETH_LINK_POLL);
	} else {
		netif_carrier_on(netdev);
	}
	liteeth_schedule(liteeth_priv);

	return 0;
}

/* Function to stop the LiteEth network device */
static int liteeth_stop(struct net_device *netdev)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	int i;

	/* Before the carrier is off: the polling can put it on */
	cancel_delayed_work_sync(&liteeth_priv->link_work);
	WRITE_ONCE(liteeth_priv->link_status, 0);

	/* Disable NAPI, then the interrupts (the poll can unmask them) */
	napi_disable(&liteeth_priv->napi);
	liteeth_irq_mask(liteeth_priv);
	WRITE_ONCE(liteeth_priv->irq_armed, 0);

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
	struct litex_nic_device *litex_nic_dev = liteeth_priv->litex_nic_dev;
	unsigned long flags;

	dev->stats.tx_errors++;
	netdev_warn(dev, "TX timeout: ready %u, level %u, pending 0x%x, in flight %u, MSI enable 0x%x (shadow 0x%x)\n",
		litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_reader_ready_addr),
		litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_reader_level_addr),
		litex_nic_readl(litex_nic_dev, liteeth_priv->csrs->sram_reader_pending_slots_addr),
		liteeth_priv->num_tx_slots - liteeth_tx_free(liteeth_priv),
		litex_nic_readl(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable), litex_nic_dev->irq_enable);

	/* The MSI enable register should be equal to its shadow: write it again, in case it is not */
	spin_lock_irqsave(&litex_nic_dev->irq_lock, flags);
	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable, litex_nic_dev->irq_enable);
	spin_unlock_irqrestore(&litex_nic_dev->irq_lock, flags);

	if (liteeth_priv->events)
		liteeth_events_tx_repair(liteeth_priv);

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
		errors = litex_nic_readl(liteeth_priv->litex_nic_dev, liteeth_priv->csrs->sram_writer_errors_addr);
		if (errors != 0xffffffff)
			WRITE_ONCE(liteeth_priv->rx_missed, errors);
	}
	netdev_stats_to_stats64(stats, &netdev->stats);
	stats->rx_missed_errors = READ_ONCE(liteeth_priv->rx_missed);
}

/* Functions to get and set the moderation of the RX interrupts (events) */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 15, 0)
#define LITEETH_COALESCE_ARGS struct net_device *netdev, struct ethtool_coalesce *ec
#else
#define LITEETH_COALESCE_ARGS struct net_device *netdev, struct ethtool_coalesce *ec, \
	struct kernel_ethtool_coalesce *kernel_ec, struct netlink_ext_ack *extack
#endif

static int liteeth_get_coalesce(LITEETH_COALESCE_ARGS)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);

	ec->rx_coalesce_usecs       = liteeth_priv->rx_usecs;
	ec->rx_max_coalesced_frames = liteeth_priv->rx_frames;
	return 0;
}

static int liteeth_set_coalesce(LITEETH_COALESCE_ARGS)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);

	/* 10-bit register. Half of the slots stay free for the frames received during the interrupt. */
	if (ec->rx_coalesce_usecs > 1000)
		return -EINVAL;
	liteeth_priv->rx_usecs  = ec->rx_coalesce_usecs;
	liteeth_priv->rx_frames = clamp(ec->rx_max_coalesced_frames, 1u, max(liteeth_priv->num_rx_slots / 2, 1u));
	if (netif_running(netdev))
		liteeth_events_set_coalesce(liteeth_priv);
	return 0;
}

/* Function to get the speed and the duplex of the link: the ones of the last read, as the carrier */
static int liteeth_get_link_ksettings(struct net_device *netdev, struct ethtool_link_ksettings *cmd)
{
	struct liteeth_device *liteeth_priv = netdev_priv(netdev);
	uint32_t status = READ_ONCE(liteeth_priv->link_status);

	if (!liteeth_has_link_status(liteeth_priv))
		return -EOPNOTSUPP;

	cmd->base.port    = PORT_OTHER;
	cmd->base.speed   = SPEED_UNKNOWN;
	cmd->base.duplex  = DUPLEX_UNKNOWN;
	cmd->base.autoneg = AUTONEG_ENABLE;
	if (status) {
		cmd->base.speed   = LINK_STATUS_SPEED(status);
		cmd->base.duplex  = (status & LINK_STATUS_FULL_DUPLEX) ? DUPLEX_FULL : DUPLEX_HALF;
		cmd->base.autoneg = (status & LINK_STATUS_AUTONEG) ? AUTONEG_ENABLE : AUTONEG_DISABLE;
	}
	return 0;
}

/* Ethtool operations for LiteEth */
static const struct ethtool_ops liteeth_ethtool_ops = {
	.get_link                  = ethtool_op_get_link,
	.get_link_ksettings        = liteeth_get_link_ksettings,
};

/* Ethtool operations for LiteEth (events) */
static const struct ethtool_ops liteeth_events_ethtool_ops = {
	.supported_coalesce_params = ETHTOOL_COALESCE_RX_USECS | ETHTOOL_COALESCE_RX_MAX_FRAMES,
	.get_link                  = ethtool_op_get_link,
	.get_link_ksettings        = liteeth_get_link_ksettings,
	.get_coalesce              = liteeth_get_coalesce,
	.set_coalesce              = liteeth_set_coalesce,
};

/* Net device operations for LiteEth */
static const struct net_device_ops liteeth_netdev_ops = {
	.ndo_open            = liteeth_open,        /* Open operation */
	.ndo_stop            = liteeth_stop,        /* Stop operation */
	.ndo_start_xmit      = liteeth_start_xmit,  /* Start transmit operation */
	.ndo_tx_timeout      = liteeth_tx_timeout,  /* TX timeout operation */
	.ndo_get_stats64     = liteeth_get_stats64, /* Statistics operation */
	.ndo_validate_addr   = eth_validate_addr,   /* MAC address check */
	.ndo_set_mac_address = eth_mac_addr,        /* MAC address change (no filter in the gateware) */
};

/* Function to free the DMA buffers of a LiteEth device */
static void liteeth_free_buffers(struct liteeth_device *liteeth_priv)
{
	struct device *dev = &liteeth_priv->litex_nic_dev->dev->dev;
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
	if (liteeth_priv->status)
		dma_free_coherent(dev, sizeof(*liteeth_priv->status), liteeth_priv->status, liteeth_priv->status_dma);
	liteeth_priv->status = NULL;
}

/* Function to allocate the DMA buffers of a LiteEth device */
static int liteeth_alloc_buffers(struct liteeth_device *liteeth_priv)
{
	struct device *dev = &liteeth_priv->litex_nic_dev->dev->dev;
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
	if (liteeth_priv->events) {
		liteeth_priv->status = dma_alloc_coherent(dev, sizeof(*liteeth_priv->status), &liteeth_priv->status_dma, GFP_KERNEL);
		if (!liteeth_priv->status)
			goto fail;
	}
	return 0;

fail:
	liteeth_free_buffers(liteeth_priv);
	return -ENOMEM;
}

/* Function to initialize the LiteEth device */
static int liteeth_init(struct litex_nic_device *litex_nic_dev, int index)
{
	const struct liteeth_params *params = &litex_nic_dev->board.macs[index];
	struct net_device *netdev;
	struct pci_dev *pdev;
	struct liteeth_device *liteeth_priv;
	int err;
	uint8_t mac_addr[ETH_ALEN];

	pdev = litex_nic_dev->dev;

	/* Allocate and initialize the network device */
	netdev = devm_alloc_etherdev(&pdev->dev, sizeof(*liteeth_priv));
	if (!netdev)
		return -ENOMEM;

	/* Set the device structure in the network device */
	SET_NETDEV_DEV(netdev, &pdev->dev);

	/* Port number: without it, udev wants the same name for all the ports of a board */
	netdev->dev_port = index;

	/* Get the private data associated with the network device */
	liteeth_priv = netdev_priv(netdev);
	liteeth_priv->netdev = netdev;

	/* Assign index and CSR addresses */
	liteeth_priv->index = index;
	liteeth_priv->csrs  = &params->csrs;

	/* Link LiteEth and LitePCIe device structures */
	liteeth_priv->litex_nic_dev = litex_nic_dev;

	/* Get the IRQ vector for the device */
	netdev->irq = pci_irq_vector(litex_nic_dev->dev, 0);

	/* Setup the RX and TX slots for the LiteEth device */
	liteeth_priv->num_rx_slots = params->rx_slots;
	liteeth_priv->num_tx_slots = params->tx_slots;
	liteeth_priv->slot_size    = params->slot_size;

	/* RX slots: handled by quarters (by 2 at least). TX slots: wake the queue with a quarter of them
	 * free. */
	liteeth_priv->rx_batch  = max(params->rx_slots / 4, 2u);
	liteeth_priv->rx_header = params->rx_header;
	liteeth_priv->tx_wake   = max(params->tx_slots / 4, 1u);

	/* Events: wake the TX queue with half of the slots free (one interrupt per wake), interrupt when half
	 * of the RX slots are used at the latest */
	liteeth_priv->events    = params->events;
	liteeth_priv->rx_usecs  = LITEETH_RX_USECS;
	liteeth_priv->rx_frames = max(params->rx_slots / 2, 1u);
	if (liteeth_priv->events)
		liteeth_priv->tx_wake = max(params->tx_slots / 2, 1u);

	/* Allocate the DMA buffers */
	err = liteeth_alloc_buffers(liteeth_priv);
	if (err) {
		dev_err(&pdev->dev, "Failed to allocate the DMA buffers\n");
		return err;
	}

	/* Start from empty slots (images without reset) */
	liteeth_drain(liteeth_priv);
	litex_nic_writel(litex_nic_dev, liteeth_priv->csrs->sram_reader_pending_clear_addr, 0xffffffff);

	/* Set the hardware (MAC) address for the network device */
	memcpy(mac_addr, liteeth_mac_addr_base, ETH_ALEN);
	mac_addr[ETH_ALEN - 2] += litex_nic_dev->board_idx; /* Unique per board (the first keeps the base) */
	mac_addr[ETH_ALEN - 1] += index;                   /* Unique per MAC */
	eth_hw_addr_set(netdev, mac_addr);
	netdev->priv_flags |= IFF_LIVE_ADDR_CHANGE;

	/* Assign interrupt bits */
	liteeth_priv->irq_mask = BIT(params->tx_interrupt) | BIT(params->rx_interrupt);

	/* Set the network device operations and watchdog timeout */
	netdev->netdev_ops     = &liteeth_netdev_ops;
	netdev->watchdog_timeo = 5 * HZ;
	netdev->ethtool_ops    = liteeth_priv->events ? &liteeth_events_ethtool_ops : &liteeth_ethtool_ops;
	INIT_DELAYED_WORK(&liteeth_priv->link_work, liteeth_link_work);

	/* The packets are copied: take them in fragments and compute their checksum in the same pass. This
	 * also lets the stack segment late (GSO). */
	netdev->hw_features = NETIF_F_SG | NETIF_F_HW_CSUM;
	netdev->features    = NETIF_F_SG | NETIF_F_HW_CSUM | NETIF_F_HIGHDMA;

	/* Add NAPI to the network device */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 1, 0)
	netif_napi_add(netdev, &liteeth_priv->napi, liteeth_priv->events ? liteeth_events_poll : liteeth_napi_poll, 64);
#else
	netif_napi_add(netdev, &liteeth_priv->napi, liteeth_priv->events ? liteeth_events_poll : liteeth_napi_poll);
#endif
	litex_nic_dev->liteeth_devs[index] = liteeth_priv;

	/* Set the network interface name */
	/* Name template: the kernel picks the next free liteethN, so several boards can coexist. */
	strscpy(netdev->name, "litexnic%d", IFNAMSIZ); /* Not liteeth%d: litepcie needs these ones */

	/* Register the network device with the kernel */
	netif_carrier_off(netdev);
	err = register_netdev(netdev);
	if (err) {
		dev_err(&pdev->dev, "Failed to register netdev %d\n", err);
		/* Undo this device's setup: the probe error path only cleans registered ones. */
		litex_nic_dev->liteeth_devs[index] = NULL;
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
static void liteeth_unregister_all(struct litex_nic_device *litex_nic_dev)
{
	int i;

	for (i = 0; i < LITEETH_MAX_MACS; i++) {
		if (litex_nic_dev->liteeth_devs[i])
			unregister_netdev(litex_nic_dev->liteeth_devs[i]->netdev);
	}
}

/* Function to free all the LiteEth devices (interrupts freed and DMAs stopped) */
static void liteeth_free_all(struct litex_nic_device *litex_nic_dev)
{
	int i;

	for (i = 0; i < LITEETH_MAX_MACS; i++) {
		struct liteeth_device *liteeth_priv = litex_nic_dev->liteeth_devs[i];

		if (liteeth_priv) {
			litex_nic_dev->liteeth_devs[i] = NULL;
			netif_napi_del(&liteeth_priv->napi);
			liteeth_free_buffers(liteeth_priv);
		}
	}
}

/* -----------------------------------------------------------------------------------------------*/
/*                                       PTP/PTM                                                  */
/* -----------------------------------------------------------------------------------------------*/

/* Time Control Register Addresses */
/* Write Time Low and High Addresses */
#define TIME_CONTROL_WRITE_TIME_L(dev) ((dev)->board.csrs.time_generator_write_time + (4))
#define TIME_CONTROL_WRITE_TIME_H(dev) ((dev)->board.csrs.time_generator_write_time + (0))

/* Read Time Low and High Addresses */
#define TIME_CONTROL_READ_TIME_L(dev) ((dev)->board.csrs.time_generator_read_time + (4))
#define TIME_CONTROL_READ_TIME_H(dev) ((dev)->board.csrs.time_generator_read_time + (0))

/* Time Control Register Flags (checked by the build of the gateware, as the next ones) */
#define TIME_CONTROL_ENABLE       (1 << 0)
#define TIME_CONTROL_READ         (1 << 1)
#define TIME_CONTROL_WRITE        (1 << 2)
#define TIME_CONTROL_SYNC_ENABLE  (1 << 3)

/* PTM Offset in Nanoseconds (Adjust based on calibration) */
#define PTM_OFFSET_NS (-500) /* FIXME: Adjust based on calibration */

/* PTM Control Register Flags */
#define PTM_CONTROL_ENABLE  (1 << 0)
#define PTM_CONTROL_TRIGGER (1 << 1)

/* PTM Status Register Flags */
#define PTM_STATUS_VALID    (1 << 0)
#define PTM_STATUS_BUSY     (1 << 1)

/* PTM Time Registers */
/* T1 Time Low and High (Local Request Timestamp at Requester) */
#define PTM_T1_TIME_L(dev) ((dev)->board.csrs.ptm_requester_t1_time + (4))
#define PTM_T1_TIME_H(dev) ((dev)->board.csrs.ptm_requester_t1_time + (0))

/* T2 Time Low and High (Master Response Timestamp at Responder) */
#define PTM_MASTER_TIME_L(dev) ((dev)->board.csrs.ptm_requester_master_time + (4))
#define PTM_MASTER_TIME_H(dev) ((dev)->board.csrs.ptm_requester_master_time + (0))

/* T4 Time Low and High (Local Response Receipt Timestamp at Requester) */
#define PTM_T4_TIME_L(dev) ((dev)->board.csrs.ptm_requester_t4_time + (4))
#define PTM_T4_TIME_H(dev) ((dev)->board.csrs.ptm_requester_t4_time + (0))

/* Function to read a 64-bit value from two 32-bit registers */
static u64 litex_nic_read64(struct litex_nic_device *dev, uint32_t addr)
{
	/* Read the high and low 32-bit parts and combine them */
	return (((u64) litex_nic_readl(dev, addr) << 32) |
		(litex_nic_readl(dev, addr + 4) & 0xffffffff));
}

/* Function to read the current time from the device's time generator */
static int litex_nic_read_time(struct litex_nic_device *dev, struct timespec64 *ts)
{
	struct timespec64 rd_ts;
	s64 value;

	/* Issue a read command to the time generator */
	litex_nic_writel(dev, dev->board.csrs.time_generator_control,
			(TIME_CONTROL_ENABLE | TIME_CONTROL_READ | TIME_CONTROL_SYNC_ENABLE));

	/* Read the high and low parts of the time value */
	value = (((s64) litex_nic_readl(dev, TIME_CONTROL_READ_TIME_H(dev)) << 32) |
		(litex_nic_readl(dev, TIME_CONTROL_READ_TIME_L(dev)) & 0xffffffff));

	/* Adjust the value by subtracting PTM offset */
	value = value - PTM_OFFSET_NS;

	/* Convert the value to timespec64 format */
	rd_ts = ns_to_timespec64(value);
	ts->tv_nsec = rd_ts.tv_nsec;
	ts->tv_sec = rd_ts.tv_sec;

	return 0;
}

/* Function to write a new time to the device's time generator */
static int litex_nic_write_time(struct litex_nic_device *dev, const struct timespec64 *ts)
{
	s64 value = timespec64_to_ns(ts);

	/* Adjust the value by adding PTM offset */
	value = value + PTM_OFFSET_NS;

	/* Write the low and high parts of the time value */
	litex_nic_writel(dev, TIME_CONTROL_WRITE_TIME_L(dev), (value >>  0) & 0xffffffff);
	litex_nic_writel(dev, TIME_CONTROL_WRITE_TIME_H(dev), (value >> 32) & 0xffffffff);

	/* Issue a write command to the time generator */
	litex_nic_writel(dev, dev->board.csrs.time_generator_control,
			(TIME_CONTROL_ENABLE | TIME_CONTROL_WRITE | TIME_CONTROL_SYNC_ENABLE));

	return 0;
}

/* PTP clock operation: Get the current time with timestamping */
static int litex_nic_ptp_gettimex64(struct ptp_clock_info *ptp,
                   struct timespec64 *ts,
                   struct ptp_system_timestamp *sts)
{
	struct litex_nic_device *dev = container_of(ptp, struct litex_nic_device,
							   ptp_caps);
	unsigned long flags;

	/* Acquire lock to ensure consistent time reading */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Capture system timestamps before and after reading device time */
	ptp_read_system_prets(sts);
	litex_nic_read_time(dev, ts);
	ptp_read_system_postts(sts);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);

	return 0;
}

/* PTP clock operation: Set the device time */
static int litex_nic_ptp_settime(struct ptp_clock_info *ptp, const struct timespec64 *ts)
{
	struct litex_nic_device *dev = container_of(ptp, struct litex_nic_device,
							   ptp_caps);
	unsigned long flags;

	/* Acquire lock to prevent concurrent access */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Write the new time to the device */
	litex_nic_write_time(dev, ts);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);

	return 0; // Return success
}

/* PTP clock operation: Adjust the frequency by scaled parts per million */
static int litex_nic_ptp_adjfine(struct ptp_clock_info *ptp, long scaled_ppm)
{
	struct litex_nic_device *dev = container_of(ptp, struct litex_nic_device,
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
    litex_nic_writel(dev, dev->board.csrs.time_generator_time_inc, (uint32_t) add_new);

    /* Release lock */
    spin_unlock_irqrestore(&dev->tmreg_lock, flags);

    return 0;
}

/* PTP clock operation: Adjust the time by a given delta in nanoseconds */
static int litex_nic_ptp_adjtime(struct ptp_clock_info *ptp, s64 delta)
{
	struct litex_nic_device *dev = container_of(ptp, struct litex_nic_device,
							   ptp_caps);
	struct timespec64 now, then = ns_to_timespec64(delta);
	unsigned long flags;

	/* Acquire lock to prevent concurrent access */
	spin_lock_irqsave(&dev->tmreg_lock, flags);

	/* Read current time, add delta, and write back */
	litex_nic_read_time(dev, &now);
	now = timespec64_add(now, then);
	litex_nic_write_time(dev, &now);

	/* Release lock */
	spin_unlock_irqrestore(&dev->tmreg_lock, flags);
	return 0; // Return success
}

/* Function to obtain a synchronized device and system timestamp */
static int litex_nic_phc_get_syncdevicetime(ktime_t *device,
                          struct system_counterval_t *system,
                          void *ctx)
{
	u32 t1_curr_h, t1_curr_l;
	u32 t2_curr_h, t2_curr_l;
	u32 prop_delay;
	u32 reg;
	u64 ptm_master_time;
	struct litex_nic_device *dev = ctx;
	u64 t1_curr;
	ktime_t t1, t2_curr;
	int count = 100;

	/* Get a snapshot of system clocks to use as historic value */
	ktime_get_snapshot(&dev->snapshot);

	/* Trigger a PTM request */
	litex_nic_writel(dev, dev->board.csrs.ptm_requester_control,
		PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);

	/* Wait until PTM request is complete */
	do {
		reg = litex_nic_readl(dev, dev->board.csrs.ptm_requester_status);
		if ((reg & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	if (!count) {
		printk("Exceeded number of tries for PTM cycle\n");
		return -ETIMEDOUT;
	}

	/* Read T1 time (Local Request Timestamp at Requester) */
	t1_curr_l = litex_nic_readl(dev, PTM_T1_TIME_L(dev));
	t1_curr_h = litex_nic_readl(dev, PTM_T1_TIME_H(dev));
	t1_curr = ((u64)t1_curr_h << 32 | t1_curr_l);
	t1 = ns_to_ktime(t1_curr);

	/* Read T2 time (Master Response Timestamp at Responder) */
	t2_curr_l = litex_nic_readl(dev, PTM_MASTER_TIME_L(dev));
	t2_curr_h = litex_nic_readl(dev, PTM_MASTER_TIME_H(dev));
	t2_curr = ((u64)t2_curr_h << 32 | t2_curr_l);

	/* Read propagation delay (t3 - t2 from downstream port) */
	prop_delay = litex_nic_readl(dev, dev->board.csrs.ptm_requester_link_delay);

	/* Compute PTM Master Time */
	ptm_master_time = t2_curr - (((dev->t4_prev - dev->t1_prev) - prop_delay) >> 1);

	/* Set device time */
	*device = t1;

#if IS_ENABLED(CONFIG_X86_TSC) && !defined(CONFIG_UML)
	/* Convert ART (Absolute Reference Time) to TSC (Time Stamp Counter) */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
	*system = convert_art_ns_to_tsc(ptm_master_time);
#else
	system->cycles = ptm_master_time;
	system->cs_id = CSID_X86_ART;
	system->use_nsecs = true;
#endif
#else
    *system = (struct system_counterval_t) { };
#endif

	/* Store T4 and T1 for next request */
	dev->t4_prev = litex_nic_read64(dev, dev->board.csrs.ptm_requester_t4_time);
	dev->t1_prev = t1_curr;

	return 0;
}

/* PTP clock operation: Get cross timestamp between system and device clocks */
static int litex_nic_ptp_getcrosststamp(struct ptp_clock_info *ptp,
                      struct system_device_crosststamp *cts)
{
	struct litex_nic_device *dev = container_of(ptp, struct litex_nic_device,
                               ptp_caps);

	/* Obtain the cross timestamp using the provided helper */
	return get_device_system_crosststamp(litex_nic_phc_get_syncdevicetime,
                         dev, &dev->snapshot, cts);
}

/* PTP clock operation: Enable or disable features (not supported) */
static int litex_nic_ptp_enable(struct ptp_clock_info __always_unused *ptp,
                 struct ptp_clock_request __always_unused *request,
                 int __always_unused on)
{
    return -EOPNOTSUPP;
}

/* PTP clock capabilities and function pointers */
static struct ptp_clock_info litex_nic_ptp_info = {
	.owner          = THIS_MODULE,
	.name           = LITEX_NIC_NAME,
	.max_adj        = 1000000000,
	.n_alarm        = 0,
	.n_ext_ts       = 0,
	.n_per_out      = 0,
	.n_pins         = 0,
	.pps            = 0,
	.gettimex64     = litex_nic_ptp_gettimex64,
	.settime64      = litex_nic_ptp_settime,
	.adjtime        = litex_nic_ptp_adjtime,
	.adjfine        = litex_nic_ptp_adjfine,
	.getcrosststamp = litex_nic_ptp_getcrosststamp,
	.enable         = litex_nic_ptp_enable,
};

/* Function to tell if the board has a time generator and a PTM requester */
static bool litex_nic_has_ptm(const struct litex_nic_csrs *csrs)
{
	return csrs->ptm_requester_control != LITEX_NIC_NO_REG && csrs->ptm_requester_status != LITEX_NIC_NO_REG &&
		csrs->ptm_requester_master_time != LITEX_NIC_NO_REG && csrs->ptm_requester_link_delay != LITEX_NIC_NO_REG &&
		csrs->ptm_requester_t1_time != LITEX_NIC_NO_REG && csrs->ptm_requester_t4_time != LITEX_NIC_NO_REG &&
		csrs->time_generator_control != LITEX_NIC_NO_REG && csrs->time_generator_write_time != LITEX_NIC_NO_REG &&
		csrs->time_generator_read_time != LITEX_NIC_NO_REG && csrs->time_generator_time_inc != LITEX_NIC_NO_REG;
}

/* Function to register the PTP clock and to start the PTM requests */
static int litex_nic_ptp_init(struct litex_nic_device *litex_nic_dev)
{
	int count = 100;

	litex_nic_dev->ptp_caps = litex_nic_ptp_info;
	litex_nic_dev->litex_nic_ptp_clock = ptp_clock_register(&litex_nic_dev->ptp_caps, &litex_nic_dev->dev->dev);
	if (IS_ERR(litex_nic_dev->litex_nic_ptp_clock)) {
		int ret = PTR_ERR(litex_nic_dev->litex_nic_ptp_clock);

		litex_nic_dev->litex_nic_ptp_clock = NULL;
		return ret;
	}

	/* Enable timer (time) counter */
	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.time_generator_control, TIME_CONTROL_ENABLE | TIME_CONTROL_SYNC_ENABLE);

	/* Enable PTM control and start first request */
	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_control, PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);
	/* Prepare T1 & T4 for next request */
	do {
		if ((litex_nic_readl(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_status) & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_control, PTM_CONTROL_ENABLE | PTM_CONTROL_TRIGGER);
	count = 100;
	do {
		if ((litex_nic_readl(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_status) & PTM_STATUS_BUSY) == 0)
			break;
	} while (--count);

	litex_nic_dev->t4_prev = litex_nic_read64(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_t4_time);

	litex_nic_dev->t1_prev = litex_nic_read64(litex_nic_dev, litex_nic_dev->board.csrs.ptm_requester_t1_time);
	return 0;
}

/* -----------------------------------------------------------------------------------------------*/
/*                            LitePCIe Probe / Remove / Module                                    */
/* -----------------------------------------------------------------------------------------------*/

/* Function to tell if this driver was built for a board (see BOARDS in the Makefile) */
static bool litex_nic_board_enabled(const struct litex_nic_board *board)
{
#ifdef LITEX_NIC_BOARDS
	int i;

	for (i = 0; i < ARRAY_SIZE(litex_nic_boards); i++) {
		if (!strcmp(board->name, litex_nic_boards[i]))
			return true;
	}
	return false;
#else
	return true;
#endif
}

/* Function to tell if this driver was built for a link speed (see SPEEDS in the Makefile) */
static bool litex_nic_speed_enabled(uint32_t speed)
{
#ifdef LITEX_NIC_SPEEDS
	int i;

	for (i = 0; i < ARRAY_SIZE(litex_nic_speeds); i++) {
		if (speed == litex_nic_speeds[i])
			return true;
	}
	return false;
#else
	return true;
#endif
}

/* Function to read and check the identifier and the table of the board. Many boards share their PCI IDs:
 * nothing is written to a board before this check, and the ones without a table are left alone.
 */
static int litex_nic_read_board(struct litex_nic_device *litex_nic_dev)
{
	struct device *dev = &litex_nic_dev->dev->dev;
	struct litex_nic_board *board = &litex_nic_dev->board;
	const char *error;
	char identifier[256];
	uint32_t *words;
	int i, ports = 0;

	if (litex_nic_dev->bar0_size < LITEX_NIC_IDENTIFIER_ADDR + 4 * LITEX_NIC_IDENTIFIER_WORDS)
		return -ENODEV;

	words = kmalloc_array(LITEX_NIC_IDENTIFIER_WORDS, sizeof(*words), GFP_KERNEL);
	if (!words)
		return -ENOMEM;
	for (i = 0; i < LITEX_NIC_IDENTIFIER_WORDS; i++)
		words[i] = litex_nic_readl(litex_nic_dev, LITEX_NIC_IDENTIFIER_ADDR + 4 * i);

	for (i = 0; i < sizeof(identifier) - 1 && words[i]; i++)
		identifier[i] = isprint(words[i] & 0xff) ? words[i] : '?';
	identifier[i] = 0;
	dev_info(dev, "Version %s\n", identifier);

	error = litex_nic_table_parse(words, min_t(resource_size_t, litex_nic_dev->bar0_size, U32_MAX), board);
	kfree(words);
	if (error) {
		dev_info(dev, "Board not used: %s\n", error);
		return -ENODEV;
	}

	if (!litex_nic_board_enabled(board)) {
		dev_info(dev, "Board not used: driver built without %s\n", board->name);
		return -ENODEV;
	}
	for (i = 0; i < board->num_macs; i++)
		ports += litex_nic_speed_enabled(board->macs[i].link_speed);
	if (!ports) {
		dev_info(dev, "Board not used: driver built without the speed of its links (%u Mb/s)\n",
			board->macs[0].link_speed);
		return -ENODEV;
	}
	dev_info(dev, "Board %s, %d Ethernet port%s\n", board->name, board->num_macs, board->num_macs > 1 ? "s" : "");
	return 0;
}

/* Function to probe the LitePCIe PCI device */
static int litex_nic_pci_probe(struct pci_dev *dev, const struct pci_device_id *id)
{
	int ret = 0;
	int irqs = 0;
	uint8_t rev_id;
	int i;
	struct litex_nic_device *litex_nic_dev = NULL;
	bool msix;

	dev_info(&dev->dev, "\e[1m[Probing device]\e[0m\n");

	/* Allocate memory for the LitePCIe device structure */
	litex_nic_dev = devm_kzalloc(&dev->dev, sizeof(struct litex_nic_device), GFP_KERNEL);
	if (!litex_nic_dev) {
		ret = -ENOMEM;
		goto fail1;
	}

	pci_set_drvdata(dev, litex_nic_dev);
	litex_nic_dev->dev = dev;
	spin_lock_init(&litex_nic_dev->irq_lock);
	spin_lock_init(&litex_nic_dev->tmreg_lock);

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
	if (pcim_iomap_regions(dev, BIT(0), LITEX_NIC_NAME) < 0) {
		dev_err(&dev->dev, "Could not request regions\n");
		goto fail1;
	}

	litex_nic_dev->bar0_addr = pcim_iomap_table(dev)[0];
	if (!litex_nic_dev->bar0_addr) {
		dev_err(&dev->dev, "Could not map BAR0\n");
		goto fail1;
	}

	litex_nic_dev->bar0_size = pci_resource_len(dev, 0);

	/* Read the registers and options of the board (before any write to it) */
	ret = litex_nic_read_board(litex_nic_dev);
	if (ret)
		goto fail1;

	/* Reset LitePCIe core */
	if (litex_nic_dev->board.csrs.ctrl_reset != LITEX_NIC_NO_REG) {
		litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.ctrl_reset, 1);
		msleep(10);
	}

	/* No MSI until an interface is opened (images without the reset above) */
	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable, 0);

	/* No DMA to the buffers of a previous driver, on all the ports: also the ones that SPEEDS leaves out */
	for (i = 0; i < litex_nic_dev->board.num_macs; i++) {
		const struct liteeth_params *mac = &litex_nic_dev->board.macs[i];

		litex_nic_writel(litex_nic_dev, mac->csrs.sram_writer_enable_addr, 0);
		if (mac->events)
			litex_nic_writel(litex_nic_dev, mac->csrs.sram_events_enable_addr, 0);
	}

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

	/* MSI-X, or MSI Single / MultiVector */
	msix = litex_nic_dev->board.csrs.pcie_msi_pba != LITEX_NIC_NO_REG;
	irqs = pci_alloc_irq_vectors(dev, 1, 32, msix ? PCI_IRQ_MSIX : PCI_IRQ_MSI);
	if (irqs < 0) {
		dev_err(&dev->dev, "Failed to enable MSI\n");
		ret = irqs;
		goto fail1;
	}
	dev_info(&dev->dev, "%d %s IRQs allocated.\n", irqs, msix ? "MSI-X" : "MSI");

	/* Board index (lowest free, returned on remove): later failures free it at fail2. */
	ret = ida_alloc(&litex_nic_board_ida, GFP_KERNEL);
	if (ret < 0) {
		pci_free_irq_vectors(dev);
		goto fail1;
	}
	litex_nic_dev->board_idx = ret;

	litex_nic_dev->irqs = 0;
	for (i = 0; i < irqs; i++) {
		int irq = pci_irq_vector(dev, i);

		litex_nic_dev->irq[i].litex_nic_dev = litex_nic_dev;
		litex_nic_dev->irq[i].mask         = litex_nic_vector_mask(&litex_nic_dev->board, irqs, i);

		/* Request IRQ */
		ret = request_irq(irq, litex_nic_interrupt, 0, LITEX_NIC_NAME, &litex_nic_dev->irq[i]);
		if (ret < 0) {
			dev_err(&dev->dev, " Failed to allocate IRQ %d\n", irq);
			while (--i >= 0) {
				irq = pci_irq_vector(dev, i);
				free_irq(irq, &litex_nic_dev->irq[i]);
			}
			goto fail2;
		}
		litex_nic_dev->irqs += 1;
	}

	/* Initialize all Ethernet interfaces */
	for (i = 0; i < litex_nic_dev->board.num_macs; i++) {
		uint32_t speed = litex_nic_dev->board.macs[i].link_speed;

		if (!litex_nic_speed_enabled(speed)) {
			dev_info(&dev->dev, "Port %d not used: driver built without %u Mb/s\n", i, speed);
			continue;
		}
		ret = liteeth_init(litex_nic_dev, i);
		if (ret) {
			dev_err(&dev->dev, "Failed to initialize LiteEth device %d\n", i);
			goto fail_eth_init;
		}
	}

	if (litex_nic_dev->board.csrs.uart_xover_rxtx != LITEX_NIC_NO_REG) {
		struct resource tty_res = {
			.start = (__force resource_size_t) litex_nic_dev->bar0_addr + litex_nic_dev->board.csrs.uart_xover_rxtx,
			.flags = IORESOURCE_REG,
		};

		litex_nic_dev->uart = platform_device_register_simple("liteuart", PLATFORM_DEVID_AUTO, &tty_res, 1);
		if (IS_ERR(litex_nic_dev->uart)) {
			ret = PTR_ERR(litex_nic_dev->uart);
			goto fail_eth_init;
		}
	}

	/* PTP */
	if (litex_nic_has_ptm(&litex_nic_dev->board.csrs)) {
		ret = litex_nic_ptp_init(litex_nic_dev);
		if (ret) {
			if (litex_nic_dev->uart)
				platform_device_unregister(litex_nic_dev->uart);
			goto fail_eth_init;
		}
	}

	return 0;

fail_eth_init:
	/* Cleanup any initialized Ethernet interfaces: no DMA nor IRQ left when the buffers are freed */
	liteeth_unregister_all(litex_nic_dev);
	for (i = 0; i < litex_nic_dev->irqs; i++)
		free_irq(pci_irq_vector(dev, i), &litex_nic_dev->irq[i]);
	pci_clear_master(dev);
	liteeth_free_all(litex_nic_dev);
fail2:
	pci_free_irq_vectors(dev);
	ida_free(&litex_nic_board_ida, litex_nic_dev->board_idx);
fail1:
	return ret;
}

/* Function to remove the LitePCIe PCI device */
static void litex_nic_pci_remove(struct pci_dev *dev)
{
	int i;
	struct litex_nic_device *litex_nic_dev;

	litex_nic_dev = pci_get_drvdata(dev);

	dev_info(&dev->dev, "\e[1m[Removing device]\e[0m\n");

    /* Unregister PTP */
	if (litex_nic_dev->litex_nic_ptp_clock) {
		ptp_clock_unregister(litex_nic_dev->litex_nic_ptp_clock);
		litex_nic_dev->litex_nic_ptp_clock = NULL;
	}

	/* Unregister all Ethernet devices (stops them) */
	liteeth_unregister_all(litex_nic_dev);

	/* Disable all interrupts */
	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable, 0);
	(void)litex_nic_readl(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable);

	/* Free all IRQs */
	for (i = 0; i < litex_nic_dev->irqs; i++)
		free_irq(pci_irq_vector(dev, i), &litex_nic_dev->irq[i]);

	/* No DMA from here: the buffers can be freed */
	pci_clear_master(dev);
	liteeth_free_all(litex_nic_dev);

	if (litex_nic_dev->uart)
		platform_device_unregister(litex_nic_dev->uart);

	pci_free_irq_vectors(dev);
	ida_free(&litex_nic_board_ida, litex_nic_dev->board_idx);
}

/* Function to stop the device before a reboot: reads in flight at the PCIe reset would never complete,
 * and boards whose DMAs are not reset by it then stay stuck. */
static void litex_nic_pci_shutdown(struct pci_dev *dev)
{
	int i;
	struct litex_nic_device *litex_nic_dev = pci_get_drvdata(dev);

	if (!litex_nic_dev)
		return;

	rtnl_lock();
	for (i = 0; i < LITEETH_MAX_MACS; i++) {
		if (litex_nic_dev->liteeth_devs[i]) {
			struct net_device *netdev = litex_nic_dev->liteeth_devs[i]->netdev;

			netif_device_detach(netdev);
			dev_close(netdev);
		}
	}
	rtnl_unlock();

	litex_nic_writel(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable, 0);
	(void)litex_nic_readl(litex_nic_dev, litex_nic_dev->board.csrs.pcie_msi_enable);
	pci_clear_master(dev);
}

/* PCI device ID table */
static const struct pci_device_id litex_nic_pci_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_LITEX_NIC_XILINX, PCI_DEVICE_ID_LITEX_NIC), },
	{ PCI_DEVICE(PCI_VENDOR_ID_LITEX_NIC_GOWIN,  PCI_DEVICE_ID_LITEX_NIC), },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, litex_nic_pci_ids);

/* PCIe error recovery: detach the interfaces of a device that hit a fatal error instead of letting
 * them read all ones from it, and report it as disconnected (no reset/resume support). The device still
 * works after a non-fatal error, which can also come from another device of the same port: go on. */
static pci_ers_result_t litex_nic_error_detected(struct pci_dev *pdev, pci_channel_state_t state)
{
	struct litex_nic_device *litex_nic_dev = pci_get_drvdata(pdev);
	int i;

	if (state == pci_channel_io_normal) {
		dev_warn(&pdev->dev, "PCIe non-fatal error detected\n");
		return PCI_ERS_RESULT_CAN_RECOVER;
	}

	dev_err(&pdev->dev, "PCIe error detected (channel state %d), detaching\n", state);
	if (litex_nic_dev) {
		for (i = 0; i < LITEETH_MAX_MACS; i++) {
			if (litex_nic_dev->liteeth_devs[i])
				netif_device_detach(litex_nic_dev->liteeth_devs[i]->netdev);
		}
	}
	return PCI_ERS_RESULT_DISCONNECT;
}

static const struct pci_error_handlers litex_nic_err_handler = {
	.error_detected = litex_nic_error_detected,
};

/* PCI driver structure */
static struct pci_driver litex_nic_pci_driver = {
	.name        = LITEX_NIC_NAME,
	.id_table    = litex_nic_pci_ids,
	.probe       = litex_nic_pci_probe,
	.remove      = litex_nic_pci_remove,
	.shutdown    = litex_nic_pci_shutdown,
	.err_handler = &litex_nic_err_handler,
};

module_pci_driver(litex_nic_pci_driver);

MODULE_DESCRIPTION("LiteX NIC driver");
MODULE_LICENSE("GPL");
#ifdef LITEX_NIC_BOARDS
MODULE_INFO(boards, __stringify((LITEX_NIC_BOARDS)));
#endif
#ifdef LITEX_NIC_SPEEDS
MODULE_INFO(speeds, __stringify((LITEX_NIC_SPEEDS)));
#endif
