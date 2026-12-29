/* SPDX-License-Identifier: BSD-2-Clause
 *
 * LiteX NIC driver: table of the registers and options of the board
 *
 * This file is part of LiteX-WR-NIC.
 *
 * Copyright (C) 2026 / Olivier Hault
 *
 */

#ifndef __LITEX_NIC_TABLE_H
#define __LITEX_NIC_TABLE_H

/* The gateware has the addresses of its registers and its options in its identifier memory, after the
 * identifier and its final 0 (see gateware/driver_table.py):
 *
 *   magic, version << 16 | entries, entries (id << 24 | value), CRC32 of the previous words
 */

#define LITEX_NIC_IDENTIFIER_ADDR  0x800 /* The same on all the boards */
#define LITEX_NIC_IDENTIFIER_WORDS 512

#define LITEX_NIC_TABLE_MAGIC   0x4c4e4943 /* "LNIC" */
#define LITEX_NIC_TABLE_VERSION 1

#define LITEETH_MAX_MACS   4
#define LITEETH_MAX_SLOTS  32   /* Slots of the gateware pending registers */
#define LITEETH_SLOT_SIZE  2048 /* Only size of the gateware slots */

#define LITEX_NIC_BOARD_NAME_LENGTH 30

#define LITEX_NIC_NO_REG    0xffffffff /* Register that the board does not have */

/* Registers of the board */
struct litex_nic_csrs {
	uint32_t ctrl_reset;
	uint32_t pcie_msi_enable;
	uint32_t pcie_msi_clear;
	uint32_t pcie_msi_pba;
	uint32_t uart_xover_rxtx;
	uint32_t ptm_requester_control;
	uint32_t ptm_requester_status;
	uint32_t ptm_requester_master_time;
	uint32_t ptm_requester_link_delay;
	uint32_t ptm_requester_t1_time;
	uint32_t ptm_requester_t4_time;
	uint32_t time_generator_control;
	uint32_t time_generator_write_time;
	uint32_t time_generator_read_time;
	uint32_t time_generator_time_inc;
};

/* Registers of an Ethernet MAC */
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
	uint32_t link_status_addr; /* Only when the PHY reports its link */
	/* Only with the events */
	uint32_t sram_reader_command_addr;
	uint32_t sram_events_enable_addr;
	uint32_t sram_events_status_addr_addr;
	uint32_t sram_events_rx_arm_addr;
	uint32_t sram_events_tx_arm_addr;
	uint32_t sram_events_rx_usecs_addr;
	uint32_t sram_events_rx_frames_addr;
	uint32_t sram_events_tx_count_addr;
};

/* Parameters of an Ethernet MAC. Options of the gateware, 0 without them:
 * - rx_ring:   the RX slots are used in ring order and are only reported once written (required).
 * - rx_header: bytes before the frame in the host buffer (length in the first 16 bits).
 * - events:    interrupts on request, TX status in the host memory (with rx_ring and rx_header).
 */
struct liteeth_params {
	uint32_t slot_size;
	uint32_t rx_slots;
	uint32_t tx_slots;
	uint32_t rx_interrupt;
	uint32_t tx_interrupt;
	uint32_t rx_ring;
	uint32_t rx_header;
	uint32_t events;
	uint32_t link_speed; /* Mb/s */
	struct ethmac_csr_addresses csrs;
};

/* Registers and options of a board */
struct litex_nic_board {
	struct litex_nic_csrs csrs;
	char name[LITEX_NIC_BOARD_NAME_LENGTH + 1];
	int num_macs;
	struct liteeth_params macs[LITEETH_MAX_MACS];
};

/* Entries: id, field of the structure */
struct litex_nic_table_entry {
	uint8_t  id;
	uint8_t  flags;
	uint16_t offset;
};

#define LITEX_NIC_TABLE_REG      0x1 /* Address of a register */
#define LITEX_NIC_TABLE_REQUIRED 0x2
#define LITEX_NIC_TABLE_EVENTS   0x4 /* Required with the events */
#define LITEX_NIC_TABLE_SLOTS    0x8 /* One register per slot (at most LITEETH_MAX_SLOTS) */

#define LITEX_NIC_TABLE_BOARD_NAME 0x20 /* 3 characters of the name of the board */
#define LITEX_NIC_TABLE_MAC        0x40 /* First entry of an Ethernet MAC */

#define BOARD_REG(id, name, flags) \
	{ id, LITEX_NIC_TABLE_REG | (flags), offsetof(struct litex_nic_csrs, name) }
#define MAC_PARAM(id, name, flags) \
	{ id, flags, offsetof(struct liteeth_params, name) }
#define MAC_REG(id, name, flags) \
	{ id, LITEX_NIC_TABLE_REG | (flags), offsetof(struct liteeth_params, csrs.name##_addr) }

static const struct litex_nic_table_entry litex_nic_board_entries[] = {
	BOARD_REG(0x01, ctrl_reset,                0),
	BOARD_REG(0x02, pcie_msi_enable,           LITEX_NIC_TABLE_REQUIRED),
	BOARD_REG(0x03, pcie_msi_clear,            0),
	BOARD_REG(0x04, pcie_msi_pba,              0),
	BOARD_REG(0x05, uart_xover_rxtx,           0),
	BOARD_REG(0x10, ptm_requester_control,     0),
	BOARD_REG(0x11, ptm_requester_status,      0),
	BOARD_REG(0x12, ptm_requester_master_time, 0),
	BOARD_REG(0x13, ptm_requester_link_delay,  0),
	BOARD_REG(0x14, ptm_requester_t1_time,     0),
	BOARD_REG(0x15, ptm_requester_t4_time,     0),
	BOARD_REG(0x18, time_generator_control,    0),
	BOARD_REG(0x19, time_generator_write_time, 0),
	BOARD_REG(0x1a, time_generator_read_time,  0),
	BOARD_REG(0x1b, time_generator_time_inc,   0),
};

static const struct litex_nic_table_entry litex_nic_mac_entries[] = {
	MAC_PARAM(0x41, slot_size,    LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x42, rx_slots,     LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x43, tx_slots,     LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x44, rx_interrupt, LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x45, tx_interrupt, LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x46, rx_ring,      LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x47, rx_header,    LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x48, events,       LITEX_NIC_TABLE_REQUIRED),
	MAC_PARAM(0x49, link_speed,   LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x50, sram_writer_errors,          LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x51, sram_writer_enable,          LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x52, sram_writer_pending_slots,   LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x53, sram_writer_pending_length,  LITEX_NIC_TABLE_REQUIRED | LITEX_NIC_TABLE_SLOTS),
	MAC_REG(0x54, sram_writer_pending_clear,   LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x55, sram_writer_pcie_host_addrs, LITEX_NIC_TABLE_REQUIRED | LITEX_NIC_TABLE_SLOTS),
	MAC_REG(0x56, sram_reader_ready,           LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x57, sram_reader_pending_slots,   LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x58, sram_reader_pending_clear,   LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x59, sram_reader_slot,            LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x5a, sram_reader_length,          LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x5b, sram_reader_pcie_host_addrs, LITEX_NIC_TABLE_REQUIRED | LITEX_NIC_TABLE_SLOTS),
	MAC_REG(0x5c, sram_reader_start,           LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x5d, sram_reader_level,           LITEX_NIC_TABLE_REQUIRED),
	MAC_REG(0x5e, link_status,                 0),
	MAC_REG(0x60, sram_reader_command,         LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x61, sram_events_enable,          LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x62, sram_events_status_addr,     LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x63, sram_events_rx_arm,          LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x64, sram_events_tx_arm,          LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x65, sram_events_rx_usecs,        LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x66, sram_events_rx_frames,       LITEX_NIC_TABLE_EVENTS),
	MAC_REG(0x67, sram_events_tx_count,        LITEX_NIC_TABLE_EVENTS),
};

/* Function to set the field of an entry, false when a register is out of BAR0 */
static bool litex_nic_table_set(void *base, const struct litex_nic_table_entry *entries, int count,
	uint32_t id, uint32_t value, uint32_t bar0_size)
{
	int i;

	for (i = 0; i < count; i++) {
		if (entries[i].id != id)
			continue;
		if (entries[i].flags & LITEX_NIC_TABLE_REG) {
			/* 64-bit registers and arrays: the next words too */
			uint32_t size = (entries[i].flags & LITEX_NIC_TABLE_SLOTS) ? 4 * LITEETH_MAX_SLOTS : 8;

			if ((value & 3) || bar0_size < size || value > bar0_size - size)
				return false;
		}
		*(uint32_t *)((char *)base + entries[i].offset) = value;
		return true;
	}
	return true; /* Newer gateware: not used by this driver */
}

/* Function to check that the required entries of a structure have been set */
static bool litex_nic_table_complete(const void *base, const struct litex_nic_table_entry *entries, int count,
	uint32_t required)
{
	int i;

	for (i = 0; i < count; i++) {
		if ((entries[i].flags & required) &&
		    *(const uint32_t *)((const char *)base + entries[i].offset) == LITEX_NIC_NO_REG)
			return false;
	}
	return true;
}

/* Function to check the parameters of an Ethernet MAC */
static bool liteeth_params_valid(const struct liteeth_params *mac)
{
	uint32_t required = LITEX_NIC_TABLE_REQUIRED | (mac->events ? LITEX_NIC_TABLE_EVENTS : 0);

	return litex_nic_table_complete(mac, litex_nic_mac_entries, ARRAY_SIZE(litex_nic_mac_entries), required) &&
		mac->slot_size == LITEETH_SLOT_SIZE &&
		mac->rx_slots >= 1 && mac->rx_slots <= LITEETH_MAX_SLOTS &&
		mac->tx_slots >= 1 && mac->tx_slots <= LITEETH_MAX_SLOTS &&
		mac->rx_interrupt < 32 && mac->tx_interrupt < 32 &&
		mac->rx_ring && (mac->rx_header == 0 || mac->rx_header == 16) &&
		(!mac->events || mac->rx_header);
}

/* Function to read the table in the words of the identifier memory. Returns NULL, or why the board can't
 * be used.
 */
static const char *litex_nic_table_parse(const uint32_t *words, uint32_t bar0_size, struct litex_nic_board *board)
{
	const uint32_t *end = words + LITEX_NIC_IDENTIFIER_WORDS;
	struct liteeth_params *mac = NULL;
	uint32_t count, i, n = 0;

	/* Registers and parameters: not set */
	memset(board, 0, sizeof(*board));
	memset(&board->csrs, 0xff, sizeof(board->csrs));
	memset(board->macs, 0xff, sizeof(board->macs));

	/* After the identifier */
	while (words < end && *words)
		words++;
	words++;
	if (end - words < 3 || words[0] != LITEX_NIC_TABLE_MAGIC)
		return "no register table (gateware of another project, or older than this driver)";
	if (words[1] >> 16 != LITEX_NIC_TABLE_VERSION)
		return "register table of another version: update the driver";
	count = words[1] & 0xffff;
	if (count > end - words - 3)
		return "register table too long";
	if (litex_nic_table_crc(words, count + 2) != words[count + 2])
		return "register table with a bad CRC";

	for (i = 0; i < count; i++) {
		uint32_t id    = words[2 + i] >> 24;
		uint32_t value = words[2 + i] & 0xffffff;
		bool valid;

		if (id == LITEX_NIC_TABLE_BOARD_NAME) {
			if (n + 3 > LITEX_NIC_BOARD_NAME_LENGTH)
				return "name of the board too long";
			board->name[n++] = value;
			board->name[n++] = value >> 8;
			board->name[n++] = value >> 16;
			continue;
		}
		if (id == LITEX_NIC_TABLE_MAC) {
			if (board->num_macs == LITEETH_MAX_MACS)
				return "too many Ethernet ports";
			mac = &board->macs[board->num_macs++];
			continue;
		}
		if (id < LITEX_NIC_TABLE_MAC)
			valid = litex_nic_table_set(&board->csrs, litex_nic_board_entries,
				ARRAY_SIZE(litex_nic_board_entries), id, value, bar0_size);
		else
			valid = mac && litex_nic_table_set(mac, litex_nic_mac_entries,
				ARRAY_SIZE(litex_nic_mac_entries), id, value, bar0_size);
		if (!valid)
			return "register table with a bad entry";
	}

	if (!board->num_macs || !litex_nic_table_complete(&board->csrs, litex_nic_board_entries,
	    ARRAY_SIZE(litex_nic_board_entries), LITEX_NIC_TABLE_REQUIRED))
		return "register table not complete";
	for (i = 0; i < board->num_macs; i++) {
		if (!liteeth_params_valid(&board->macs[i]))
			return "Ethernet port not supported by this driver";
	}
	return NULL;
}

#endif /* __LITEX_NIC_TABLE_H */
