// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2023 Cai Huoqing
 * Synopsys DesignWare HDMA v0 core
 */

#include <linux/bitfield.h>
#include <linux/irqreturn.h>
#include <linux/io-64-nonatomic-lo-hi.h>

#include "dw-edma-core.h"
#include "dw-hdma-v0-core.h"
#include "dw-hdma-v0-regs.h"
#include "dw-hdma-v0-debugfs.h"

enum dw_hdma_control {
	DW_HDMA_V0_CB					= BIT(0),
	DW_HDMA_V0_TCB					= BIT(1),
	DW_HDMA_V0_LLP					= BIT(2),
	DW_HDMA_V0_LWIE					= BIT(3),
	DW_HDMA_V0_RWIE					= BIT(4),
	DW_HDMA_V0_CCS					= BIT(8),
	DW_HDMA_V0_LLE					= BIT(9),
};

/* Return the iomapped base of the HDMA register block (in BAR). */
static inline struct dw_hdma_v0_regs __iomem *__dw_regs(struct dw_edma *dw)
{
	return dw->chip->reg_base;
}

/* Return the per-channel register block for the given direction (wr or rd). */
static inline struct dw_hdma_v0_ch_regs __iomem *
__dw_ch_regs(struct dw_edma *dw, enum dw_edma_dir dir, u16 ch)
{
	if (dir == EDMA_DIR_WRITE)
		return &(__dw_regs(dw)->ch[ch].wr);
	else
		return &(__dw_regs(dw)->ch[ch].rd);
}

#define SET_CH_32(dw, dir, ch, name, value) \
	writel(value, &(__dw_ch_regs(dw, dir, ch)->name))

#define GET_CH_32(dw, dir, ch, name) \
	readl(&(__dw_ch_regs(dw, dir, ch)->name))

#define SET_BOTH_CH_32(dw, ch, name, value) \
	do {					\
		writel(value, &(__dw_ch_regs(dw, EDMA_DIR_WRITE, ch)->name));	\
		writel(value, &(__dw_ch_regs(dw, EDMA_DIR_READ, ch)->name));	\
	} while (0)

/* HDMA management callbacks */

/*
 * Disable all HDMA channels: mask stop/abort interrupts, clear any pending
 * status, and clear CH_EN. Used at probe time and on driver teardown.
 */
static void dw_hdma_v0_core_off(struct dw_edma *dw)
{
	int id;

	for (id = 0; id < HDMA_V0_MAX_NR_CH; id++) {
		SET_BOTH_CH_32(dw, id, int_setup,
			       HDMA_V0_STOP_INT_MASK | HDMA_V0_ABORT_INT_MASK);
		SET_BOTH_CH_32(dw, id, int_clear,
			       HDMA_V0_STOP_INT_MASK | HDMA_V0_ABORT_INT_MASK);
		SET_BOTH_CH_32(dw, id, ch_en, 0);
	}
}

/*
 * Report the maximum channel count for this IP. HDMA hardware doesn't expose
 * its actual configured channel count (unlike legacy eDMA's count register),
 * so the platform glue must clamp this via wr_ch_cnt/rd_ch_cnt in chip data.
 */
static u16 dw_hdma_v0_core_ch_count(struct dw_edma *dw, enum dw_edma_dir dir)
{
	/*
	 * The HDMA IP have no way to know the number of hardware channels
	 * available, we set it to maximum channels and let the platform
	 * set the right number of channels.
	 */
	return HDMA_V0_MAX_NR_CH;
}

/*
 * Read the channel's STATUS field (HDMA_STATUS_OFF.STATUS) and translate it
 * to the dmaengine status enum. STATUS=1 → Running (IN_PROGRESS),
 * STATUS=3 → Stopped (COMPLETE), other values treated as ERROR.
 */
static enum dma_status dw_hdma_v0_core_ch_status(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;
	u32 tmp;

	tmp = FIELD_GET(HDMA_V0_CH_STATUS_MASK,
			GET_CH_32(dw, chan->id, chan->dir, ch_stat));

	if (tmp == 1)
		return DMA_IN_PROGRESS;
	else if (tmp == 3)
		return DMA_COMPLETE;
	else
		return DMA_ERROR;
}

/*
 * Acknowledge the channel's Stop (done) interrupt by writing 1 to the STOP
 * bit of INT_CLEAR. Required after handling the IRQ; otherwise the sticky
 * status bit blocks future Stop MSIs from firing.
 */
static void dw_hdma_v0_core_clear_done_int(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;

	SET_CH_32(dw, chan->dir, chan->id, int_clear, HDMA_V0_STOP_INT_MASK);
}

/*
 * Acknowledge the channel's Abort interrupt by writing 1 to the ABORT bit
 * of INT_CLEAR. Same purpose as the done-clear: re-arms future Abort MSIs.
 */
static void dw_hdma_v0_core_clear_abort_int(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;

	SET_CH_32(dw, chan->dir, chan->id, int_clear, HDMA_V0_ABORT_INT_MASK);
}

/*
 * Read the per-channel INT_STATUS register. Returns the raw 32-bit value;
 * the caller uses FIELD_GET on STOP_INT_MASK / ABORT_INT_MASK bits to demux
 * which event(s) fired (required because HDMA's single-MSI design collapses
 * all event types into one vector).
 */
static u32 dw_hdma_v0_core_status_int(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;

	return GET_CH_32(dw, chan->dir, chan->id, int_stat);
}

/*
 * Top-level ISR helper for HDMA. Iterates over the channels owned by this
 * IRQ vector (per wr_mask/rd_mask), reads each channel's INT_STATUS, and
 * dispatches to the supplied done/abort handlers. Clears the status bits
 * after dispatch. Note: watermark is not handled — upstream HDMA driver
 * doesn't enable watermark interrupts.
 */
static irqreturn_t
dw_hdma_v0_core_handle_int(struct dw_edma_irq *dw_irq, enum dw_edma_dir dir,
			   dw_edma_handler_t done, dw_edma_handler_t abort)
{
	struct dw_edma *dw = dw_irq->dw;
	unsigned long total, pos, val;
	irqreturn_t ret = IRQ_NONE;
	struct dw_edma_chan *chan;
	unsigned long off, mask;

	if (dir == EDMA_DIR_WRITE) {
		total = dw->wr_ch_cnt;
		off = 0;
		mask = dw_irq->wr_mask;
	} else {
		total = dw->rd_ch_cnt;
		off = dw->wr_ch_cnt;
		mask = dw_irq->rd_mask;
	}

	for_each_set_bit(pos, &mask, total) {
		chan = &dw->chan[pos + off];

		val = dw_hdma_v0_core_status_int(chan);
		if (FIELD_GET(HDMA_V0_STOP_INT_MASK, val)) {
			dw_hdma_v0_core_clear_done_int(chan);
			done(chan);

			ret = IRQ_HANDLED;
		}

		if (FIELD_GET(HDMA_V0_ABORT_INT_MASK, val)) {
			dw_hdma_v0_core_clear_abort_int(chan);
			abort(chan);

			ret = IRQ_HANDLED;
		}
	}

	return ret;
}

/*
 * Write one data LL element (slot i) into the chain's ll_region. Uses
 * direct struct stores when the chain is in local SoC memory
 * (DW_EDMA_CHIP_LOCAL), or writel/writeq MMIO when the chain is in
 * remote-side memory accessed through a BAR.
 */
static void dw_hdma_v0_write_ll_data(struct dw_edma_chunk *chunk, int i,
				     u32 control, u32 size, u64 sar, u64 dar)
{
	ptrdiff_t ofs = i * sizeof(struct dw_hdma_v0_lli);

	if (chunk->chan->dw->chip->flags & DW_EDMA_CHIP_LOCAL) {
		struct dw_hdma_v0_lli *lli = chunk->ll_region.vaddr.mem + ofs;

		lli->control = control;
		lli->transfer_size = size;
		lli->sar.reg = sar;
		lli->dar.reg = dar;
	} else {
		struct dw_hdma_v0_lli __iomem *lli = chunk->ll_region.vaddr.io + ofs;

		writel(control, &lli->control);
		writel(size, &lli->transfer_size);
		writeq(sar, &lli->sar.reg);
		writeq(dar, &lli->dar.reg);
	}
}

/*
 * Write one link LL element (slot i) terminating the current block. The
 * pointer field is the address of the next chain segment; when paired with
 * TCB=1 in control, traversal also toggles the engine's CCS phase.
 */
static void dw_hdma_v0_write_ll_link(struct dw_edma_chunk *chunk,
				     int i, u32 control, u64 pointer)
{
	ptrdiff_t ofs = i * sizeof(struct dw_hdma_v0_lli);

	if (chunk->chan->dw->chip->flags & DW_EDMA_CHIP_LOCAL) {
		struct dw_hdma_v0_llp *llp = chunk->ll_region.vaddr.mem + ofs;

		llp->control = control;
		llp->llp.reg = pointer;
	} else {
		struct dw_hdma_v0_llp __iomem *llp = chunk->ll_region.vaddr.io + ofs;

		writel(control, &llp->control);
		writeq(pointer, &llp->llp.reg);
	}
}

/*
 * Materialize a chunk's worth of descriptors into the channel's ll_region.
 *
 * Terminology clarification:
 *
 *   dw_edma_desc   = top-level dmaengine descriptor for a single transfer
 *                    request (e.g., one dmaengine_prep_slave_sg call).
 *   dw_edma_chunk  = a software-side grouping of bursts that fits into the
 *                    channel's fixed-size LL region in one round. If the
 *                    transfer needs more bursts than the LL region can hold,
 *                    the driver splits it into multiple chunks processed
 *                    sequentially (chunk N -> doorbell -> wait for Stop ->
 *                    overwrite same SRAM with chunk N+1 with toggled CB).
 *   dw_edma_burst  = one sg-list entry; becomes one data LL element in SRAM.
 *
 * This is NOT the same as the databook's "prefetch block" — that's a
 * hardware concept (ELEMENT_PREFETCH+1 descriptors fetched per PCIe burst).
 * The chunk is purely a software refill unit.
 *
 * Operation:
 *   1. Pick CB value for this round (chunk->cb alternates each round).
 *   2. Walk chunk->burst->list, writing each burst as a data LL element
 *      with the chosen CB at its slot in the channel's ll_region.
 *   3. After the last data element, write a link LL element (LLP|TCB)
 *      that points back to the chain base — making this a self-looping
 *      ring so the engine wraps and stalls on CB mismatch when the round
 *      is exhausted (waiting for the next chunk write).
 *
 * The TCB on the link causes the engine to toggle its CCS on wrap, which
 * is why the next chunk uses inverted CB to match the new CCS phase.
 *
 * Called from dw_hdma_v0_core_ll_start before the doorbell is rung.
 */
static void dw_hdma_v0_core_write_chunk(struct dw_edma_chunk *chunk)
{
	struct dw_edma_burst *child;
	u32 control = 0, i = 0;

	if (chunk->cb)
		control = DW_HDMA_V0_CB;

	list_for_each_entry(child, &chunk->burst->list, list)
		dw_hdma_v0_write_ll_data(chunk, i++, control, child->sz,
					 child->sar, child->dar);

	control = DW_HDMA_V0_LLP | DW_HDMA_V0_TCB;
	if (!chunk->cb)
		control |= DW_HDMA_V0_CB;

	dw_hdma_v0_write_ll_link(chunk, i, control, chunk->ll_region.paddr);
}

/*
 * Memory-ordering fence between the LL writes and the doorbell. When the LL
 * chain lives in remote (BAR-accessed) memory, the writel/writeq calls in
 * write_chunk are posted PCIe writes — they may not have landed by the time
 * we ring the doorbell. A dummy read forces a completion round-trip, which
 * cannot return until prior writes to the same path have ordered ahead of it.
 */
static void dw_hdma_v0_sync_ll_data(struct dw_edma_chunk *chunk)
{
	/*
	 * In case of remote HDMA engine setup, the DW PCIe RP/EP internal
	 * configuration registers and application memory are normally accessed
	 * over different buses. Ensure LL-data reaches the memory before the
	 * doorbell register is toggled by issuing the dummy-read from the remote
	 * LL memory in a hope that the MRd TLP will return only after the
	 * last MWr TLP is completed
	 */
	if (!(chunk->chan->dw->chip->flags & DW_EDMA_CHIP_LOCAL))
		readl(chunk->ll_region.vaddr.io);
}

/*
 * Start (or refill) the channel in linked-list mode for one chunk.
 *
 * On the first start of a channel (first == true): performs full channel
 * setup — enables the engine, unmasks and enables stop/abort interrupts
 * (remote variants enabled for non-DW_EDMA_CHIP_LOCAL chips), sets LLEN in
 * control1, programs LLP register pair to the chain base, and initializes
 * cycle_sync (CCS).
 *
 * On subsequent starts (first == false): only re-rings the doorbell to
 * wake the engine after a CB-mismatch stall.
 *
 * Always: writes the chunk's descriptors via write_chunk, syncs memory
 * ordering, then rings the doorbell.
 */
static void dw_hdma_v0_core_ll_start(struct dw_edma_chunk *chunk, bool first)
{
	struct dw_edma_chan *chan = chunk->chan;
	struct dw_edma *dw = chan->dw;
	u32 tmp;

	dw_hdma_v0_core_write_chunk(chunk);

	if (first) {
		/* Enable engine */
		SET_CH_32(dw, chan->dir, chan->id, ch_en, BIT(0));
		/* Interrupt unmask - stop, abort */
		tmp = GET_CH_32(dw, chan->dir, chan->id, int_setup);
		tmp &= ~(HDMA_V0_STOP_INT_MASK | HDMA_V0_ABORT_INT_MASK);
		/* Interrupt enable - stop, abort */
		tmp |= HDMA_V0_LOCAL_STOP_INT_EN | HDMA_V0_LOCAL_ABORT_INT_EN;
		if (!(dw->chip->flags & DW_EDMA_CHIP_LOCAL))
			tmp |= HDMA_V0_REMOTE_STOP_INT_EN | HDMA_V0_REMOTE_ABORT_INT_EN;
		SET_CH_32(dw, chan->dir, chan->id, int_setup, tmp);
		/* Channel control */
		SET_CH_32(dw, chan->dir, chan->id, control1, HDMA_V0_LINKLIST_EN);
		/* Linked list */
		/* llp is not aligned on 64bit -> keep 32bit accesses */
		SET_CH_32(dw, chan->dir, chan->id, llp.lsb,
			  lower_32_bits(chunk->ll_region.paddr));
		SET_CH_32(dw, chan->dir, chan->id, llp.msb,
			  upper_32_bits(chunk->ll_region.paddr));
		/* Set consumer cycle */
		SET_CH_32(dw, chan->dir, chan->id, cycle_sync,
			HDMA_V0_CONSUMER_CYCLE_STAT | HDMA_V0_CONSUMER_CYCLE_BIT);
	}

	dw_hdma_v0_sync_ll_data(chunk);

	/* Doorbell */
	SET_CH_32(dw, chan->dir, chan->id, doorbell, HDMA_V0_DOORBELL_START);
}

/*
 * Start the channel in non-LL mode for a single burst transfer.
 *
 * Used when chan->non_ll is set (e.g., Xilinx MDB without LL memory). The
 * channel registers (SAR, DAR, transfer_size) are programmed directly with
 * the first burst's values — no descriptor chain in memory. Each transfer
 * requires its own driver-mediated reconfiguration and doorbell ring, so
 * this path is far less efficient than LL mode for multi-burst workloads.
 *
 * Also explicitly clears LINKLIST_EN in control1 to force the engine into
 * register-driven (non-LL) operation.
 */
static void dw_hdma_v0_core_non_ll_start(struct dw_edma_chunk *chunk)
{
	struct dw_edma_chan *chan = chunk->chan;
	struct dw_edma *dw = chan->dw;
	struct dw_edma_burst *child;
	u32 val;

	child = list_first_entry_or_null(&chunk->burst->list,
					 struct dw_edma_burst, list);
	if (!child)
		return;

	SET_CH_32(dw, chan->dir, chan->id, ch_en, HDMA_V0_CH_EN);

	/* Source address */
	SET_CH_32(dw, chan->dir, chan->id, sar.lsb,
		  lower_32_bits(child->sar));
	SET_CH_32(dw, chan->dir, chan->id, sar.msb,
		  upper_32_bits(child->sar));

	/* Destination address */
	SET_CH_32(dw, chan->dir, chan->id, dar.lsb,
		  lower_32_bits(child->dar));
	SET_CH_32(dw, chan->dir, chan->id, dar.msb,
		  upper_32_bits(child->dar));

	/* Transfer size */
	SET_CH_32(dw, chan->dir, chan->id, transfer_size, child->sz);

	/* Interrupt setup */
	val = GET_CH_32(dw, chan->dir, chan->id, int_setup) |
			HDMA_V0_STOP_INT_MASK |
			HDMA_V0_ABORT_INT_MASK |
			HDMA_V0_LOCAL_STOP_INT_EN |
			HDMA_V0_LOCAL_ABORT_INT_EN;

	if (!(dw->chip->flags & DW_EDMA_CHIP_LOCAL)) {
		val |= HDMA_V0_REMOTE_STOP_INT_EN |
		       HDMA_V0_REMOTE_ABORT_INT_EN;
	}

	SET_CH_32(dw, chan->dir, chan->id, int_setup, val);

	/* Channel control setup */
	val = GET_CH_32(dw, chan->dir, chan->id, control1);
	val &= ~HDMA_V0_LINKLIST_EN;
	SET_CH_32(dw, chan->dir, chan->id, control1, val);

	SET_CH_32(dw, chan->dir, chan->id, doorbell,
		  HDMA_V0_DOORBELL_START);
}

/*
 * Vtable entry point: dispatch to LL or non-LL start path based on the
 * channel's configured mode. Invoked by the core when a chunk is ready
 * to be handed to hardware.
 */
static void dw_hdma_v0_core_start(struct dw_edma_chunk *chunk, bool first)
{
	struct dw_edma_chan *chan = chunk->chan;

	if (chan->non_ll)
		dw_hdma_v0_core_non_ll_start(chunk);
	else
		dw_hdma_v0_core_ll_start(chunk, first);
}

/*
 * Program the channel's IMWr (interrupt write) address and data registers
 * with the MSI vector allocated by the host kernel. The same address is
 * programmed for both stop and abort events — required by the MSI spec
 * (one address per function) and reflected in HDMA's design (single MSI
 * data register per channel). The watermark MSI address is intentionally
 * NOT programmed because the upstream driver doesn't use watermarks.
 *
 * Called once per channel during dmaengine setup, before any transfer.
 */
static void dw_hdma_v0_core_ch_config(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;

	/* MSI done addr - low, high */
	SET_CH_32(dw, chan->dir, chan->id, msi_stop.lsb, chan->msi.address_lo);
	SET_CH_32(dw, chan->dir, chan->id, msi_stop.msb, chan->msi.address_hi);
	/* MSI abort addr - low, high */
	SET_CH_32(dw, chan->dir, chan->id, msi_abort.lsb, chan->msi.address_lo);
	SET_CH_32(dw, chan->dir, chan->id, msi_abort.msb, chan->msi.address_hi);
	/* config MSI data */
	SET_CH_32(dw, chan->dir, chan->id, msi_msgdata, chan->msi.data);
}

/* HDMA debugfs callbacks */

/* Trampoline to expose HDMA register state via debugfs. */
static void dw_hdma_v0_core_debugfs_on(struct dw_edma *dw)
{
	dw_hdma_v0_debugfs_on(dw);
}

/*
 * Doorbell BAR offset used by interrupt-emulation glue (for setups where
 * a remote write to a doorbell substitutes for an MSI). HDMA path currently
 * returns ~0 (sentinel "not available") — this disables the emulated-IRQ
 * facility for HDMA until a real offset is wired up.
 */
static resource_size_t dw_hdma_v0_core_db_offset(struct dw_edma *dw)
{
	/* Implement once the correct offset is known. */
	return ~0;
}

static const struct dw_edma_core_ops dw_hdma_v0_core = {
	.off = dw_hdma_v0_core_off,
	.ch_count = dw_hdma_v0_core_ch_count,
	.ch_status = dw_hdma_v0_core_ch_status,
	.handle_int = dw_hdma_v0_core_handle_int,
	.start = dw_hdma_v0_core_start,
	.ch_config = dw_hdma_v0_core_ch_config,
	.debugfs_on = dw_hdma_v0_core_debugfs_on,
	.db_offset = dw_hdma_v0_core_db_offset,
};

/*
 * Attach the HDMA-specific vtable to the dw_edma instance. Called by the
 * bus-agnostic core during probe when the chip's map format indicates HDMA
 * (EDMA_MF_HDMA_NATIVE). After this, all hardware operations dispatch
 * through dw->core->* to the HDMA implementations defined above.
 */
void dw_hdma_v0_core_register(struct dw_edma *dw)
{
	dw->core = &dw_hdma_v0_core;
}
