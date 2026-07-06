// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018-2019 Synopsys, Inc. and/or its affiliates.
 * Synopsys DesignWare eDMA core driver
 *
 * Author: Gustavo Pimentel <gustavo.pimentel@synopsys.com>
 *
 * IP-agnostic dmaengine glue for Synopsys DesignWare eDMA (legacy) and
 * HDMA (Hyper DMA). HW-specific behavior is dispatched through the
 * dw_edma_core_ops vtable, attached by either dw_edma_v0_core_register()
 * (legacy eDMA) or dw_hdma_v0_core_register() (HDMA).
 *
 * Most of this file is shared between both IPs. The few eDMA-only or
 * HDMA-only parts are tagged in the per-function comments below:
 *   [shared]    — used by both eDMA and HDMA
 *   [eDMA only] — invoked only on the legacy eDMA path
 *   [HDMA only] — invoked only on the HDMA path
 *
 * Notable HDMA-specific bits:
 *   - dw_edma_chan.non_ll              (non-LL mode flag)
 *   - peripheral_config handling in    (slave_config extension for non-LL)
 *     dw_edma_device_config()
 *
 * Notable eDMA-only bits:
 *   - dw_edma.lock                     (legacy register access serialization)
 *   - dw_edma_emul_irq_*               (emulated-doorbell IRQ — HDMA's
 *                                       db_offset/ack_emulated_irq are stubs)
 */

#include <linux/module.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/dmaengine.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/dma/edma.h>
#include <linux/dma-mapping.h>
#include <linux/string_choices.h>

#include "dw-edma-core.h"
#include "dw-edma-v0-core.h"
#include "dw-hdma-v0-core.h"
#include "../dmaengine.h"
#include "../virt-dma.h"

/* Recover the dw_edma_desc that embeds the given virt_dma_desc. */
static inline
struct dw_edma_desc *vd2dw_edma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct dw_edma_desc, vd);
}

/*
 * Translate a CPU physical address to a PCIe bus address using the
 * platform-specific hook (if provided). Used when programming SAR/DAR in
 * descriptors — these must be the address the device will put on the wire,
 * which may differ from CPU physical on some platforms (e.g., with iATU).
 * Falls through to identity mapping when no platform hook exists.
 */
static inline
u64 dw_edma_get_pci_address(struct dw_edma_chan *chan, phys_addr_t cpu_addr)
{
	struct dw_edma_chip *chip = chan->dw->chip;

	if (chip->ops->pci_address)
		return chip->ops->pci_address(chip->dev, cpu_addr);

	return cpu_addr;
}

/*
 * Allocate a new burst (one sg-entry's worth of metadata) and link it into
 * the given chunk's burst list. First burst becomes the list head; subsequent
 * bursts are appended. Returns NULL on allocation failure.
 */
static struct dw_edma_burst *dw_edma_alloc_burst(struct dw_edma_chunk *chunk)
{
	struct dw_edma_burst *burst;

	burst = kzalloc_obj(*burst, GFP_NOWAIT);
	if (unlikely(!burst))
		return NULL;

	INIT_LIST_HEAD(&burst->list);
	if (chunk->burst) {
		/* Create and add new element into the linked list */
		chunk->bursts_alloc++;
		list_add_tail(&burst->list, &chunk->burst->list);
	} else {
		/* List head */
		chunk->bursts_alloc = 0;
		chunk->burst = burst;
	}

	return burst;
}

/*
 * Allocate a new chunk and link it into the given desc's chunk list.
 *
 * Each chunk represents one round of refilling the channel's fixed LL region.
 * The chunk's `cb` (Cycle Bit) alternates per chunk so consecutive chunks
 * have inverted CB phases — matching the engine's CCS toggle on link wrap.
 *
 * The chunk's ll_region is set to point at the channel's pre-allocated LL
 * memory (the same SRAM region every chunk overwrites). First chunk becomes
 * the head; subsequent chunks are appended.
 */
static struct dw_edma_chunk *dw_edma_alloc_chunk(struct dw_edma_desc *desc)
{
	struct dw_edma_chip *chip = desc->chan->dw->chip;
	struct dw_edma_chan *chan = desc->chan;
	struct dw_edma_chunk *chunk;

	chunk = kzalloc_obj(*chunk, GFP_NOWAIT);
	if (unlikely(!chunk))
		return NULL;

	INIT_LIST_HEAD(&chunk->list);
	chunk->chan = chan;
	/* Toggling change bit (CB) in each chunk, this is a mechanism to
	 * inform the eDMA HW block that this is a new linked list ready
	 * to be consumed.
	 *  - Odd chunks originate CB equal to 0
	 *  - Even chunks originate CB equal to 1
	 */
	chunk->cb = !(desc->chunks_alloc % 2);
	if (chan->dir == EDMA_DIR_WRITE) {
		chunk->ll_region.paddr = chip->ll_region_wr[chan->id].paddr;
		chunk->ll_region.vaddr = chip->ll_region_wr[chan->id].vaddr;
	} else {
		chunk->ll_region.paddr = chip->ll_region_rd[chan->id].paddr;
		chunk->ll_region.vaddr = chip->ll_region_rd[chan->id].vaddr;
	}

	if (desc->chunk) {
		/* Create and add new element into the linked list */
		if (!dw_edma_alloc_burst(chunk)) {
			kfree(chunk);
			return NULL;
		}
		desc->chunks_alloc++;
		list_add_tail(&chunk->list, &desc->chunk->list);
	} else {
		/* List head */
		chunk->burst = NULL;
		desc->chunks_alloc = 0;
		desc->chunk = chunk;
	}

	return chunk;
}

/*
 * Allocate a top-level desc (one transfer request) with its first chunk.
 * Caller will populate bursts via dw_edma_alloc_burst() and may create
 * additional chunks if the transfer spans more bursts than the LL region holds.
 */
static struct dw_edma_desc *dw_edma_alloc_desc(struct dw_edma_chan *chan)
{
	struct dw_edma_desc *desc;

	desc = kzalloc_obj(*desc, GFP_NOWAIT);
	if (unlikely(!desc))
		return NULL;

	desc->chan = chan;
	if (!dw_edma_alloc_chunk(desc)) {
		kfree(desc);
		return NULL;
	}

	return desc;
}

/* Free all bursts attached to a chunk. Called when a chunk is dispatched
 * (descriptors already in SRAM) or when teardown is required. */
static void dw_edma_free_burst(struct dw_edma_chunk *chunk)
{
	struct dw_edma_burst *child, *_next;

	/* Remove all the list elements */
	list_for_each_entry_safe(child, _next, &chunk->burst->list, list) {
		list_del(&child->list);
		kfree(child);
		chunk->bursts_alloc--;
	}

	/* Remove the list head */
	kfree(child);
	chunk->burst = NULL;
}

/* Free all chunks attached to a desc and their bursts. */
static void dw_edma_free_chunk(struct dw_edma_desc *desc)
{
	struct dw_edma_chunk *child, *_next;

	if (!desc->chunk)
		return;

	/* Remove all the list elements */
	list_for_each_entry_safe(child, _next, &desc->chunk->list, list) {
		dw_edma_free_burst(child);
		list_del(&child->list);
		kfree(child);
		desc->chunks_alloc--;
	}

	/* Remove the list head */
	kfree(child);
	desc->chunk = NULL;
}

/* Free the entire desc tree (chunks + bursts + desc itself). */
static void dw_edma_free_desc(struct dw_edma_desc *desc)
{
	dw_edma_free_chunk(desc);
	kfree(desc);
}

/* vchan callback: free a desc that the vchan framework is releasing. */
static void vchan_free_desc(struct virt_dma_desc *vdesc)
{
	dw_edma_free_desc(vd2dw_edma_desc(vdesc));
}

/*
 * Push the next chunk of the next-pending desc to hardware.
 *
 * Pulls the next desc from vchan, takes its first chunk, calls into
 * dw_edma_core_start() which writes descriptors into the channel's LL
 * region and rings the doorbell. After dispatch, the chunk is freed
 * (descriptors now live in SRAM, not kernel heap).
 *
 * Returns 1 if a chunk was dispatched, 0 if no pending work.
 * Called from issue_pending and from done IRQ when more chunks remain.
 */
static int dw_edma_start_transfer(struct dw_edma_chan *chan)
{
	struct dw_edma *dw = chan->dw;
	struct dw_edma_chunk *child;
	struct dw_edma_desc *desc;
	struct virt_dma_desc *vd;

	vd = vchan_next_desc(&chan->vc);
	if (!vd)
		return 0;

	desc = vd2dw_edma_desc(vd);
	if (!desc)
		return 0;

	child = list_first_entry_or_null(&desc->chunk->list,
					 struct dw_edma_chunk, list);
	if (!child)
		return 0;

	dw_edma_core_start(dw, child, !desc->xfer_sz);
	desc->xfer_sz += child->ll_region.sz;
	dw_edma_free_burst(child);
	list_del(&child->list);
	kfree(child);
	desc->chunks_alloc--;

	return 1;
}

/*
 * dmaengine callback: report channel capabilities to clients. Sets the
 * supported direction(s) for this channel based on its wr/rd nature and
 * whether the engine is locally controlled (CHIP_LOCAL) or remote.
 */
static void dw_edma_device_caps(struct dma_chan *dchan,
				struct dma_slave_caps *caps)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);

	if (chan->dw->chip->flags & DW_EDMA_CHIP_LOCAL) {
		if (chan->dir == EDMA_DIR_READ)
			caps->directions = BIT(DMA_DEV_TO_MEM);
		else
			caps->directions = BIT(DMA_MEM_TO_DEV);
	} else {
		if (chan->dir == EDMA_DIR_WRITE)
			caps->directions = BIT(DMA_DEV_TO_MEM);
		else
			caps->directions = BIT(DMA_MEM_TO_DEV);
	}
}

/*
 * [shared, HDMA-aware] dmaengine callback: apply slave configuration from the client.
 *
 * For HDMA, optionally also handles a "peripheral_config" extension that
 * lets the client force non-LL mode (eDMA always uses LL — no such option).
 * Validates that non-LL is only requested when the chip supports it, then
 * caches the slave_config in the channel. Marks the channel as configured —
 * required before any prep_*/issue_pending.
 */
static int dw_edma_device_config(struct dma_chan *dchan,
				 struct dma_slave_config *config)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	bool cfg_non_ll;
	int non_ll = 0;

	chan->non_ll = false;
	if (chan->dw->chip->mf == EDMA_MF_HDMA_NATIVE) {
		if (config->peripheral_config &&
		    config->peripheral_size != sizeof(int)) {
			dev_err(dchan->device->dev,
				"config param peripheral size mismatch\n");
			return -EINVAL;
		}

		/*
		 * When there is no valid LLP base address available then the
		 * default DMA ops will use the non-LL mode.
		 *
		 * Cases where LL mode is enabled and client wants to use the
		 * non-LL mode then also client can do so via providing the
		 * peripheral_config param.
		 */
		cfg_non_ll = chan->dw->chip->cfg_non_ll;
		if (config->peripheral_config) {
			non_ll = *(int *)config->peripheral_config;

			if (cfg_non_ll && !non_ll) {
				dev_err(dchan->device->dev, "invalid configuration\n");
				return -EINVAL;
			}
		}

		if (cfg_non_ll || non_ll)
			chan->non_ll = true;
	} else if (config->peripheral_config) {
		dev_err(dchan->device->dev,
			"peripheral config param applicable only for HDMA\n");
		return -EINVAL;
	}

	memcpy(&chan->config, config, sizeof(*config));
	chan->configured = true;

	return 0;
}

/*
 * dmaengine callback: pause an active channel. Sets EDMA_REQ_PAUSE which
 * is honored by dw_edma_done_interrupt when the current chunk completes.
 * Pause is not immediate — the engine finishes its current chunk first.
 */
static int dw_edma_device_pause(struct dma_chan *dchan)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	int err = 0;

	if (!chan->configured)
		err = -EPERM;
	else if (chan->status != EDMA_ST_BUSY)
		err = -EPERM;
	else if (chan->request != EDMA_REQ_NONE)
		err = -EPERM;
	else
		chan->request = EDMA_REQ_PAUSE;

	return err;
}

/*
 * dmaengine callback: resume a paused channel. Returns to EDMA_ST_BUSY
 * and kicks the next chunk via dw_edma_start_transfer.
 */
static int dw_edma_device_resume(struct dma_chan *dchan)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	int err = 0;

	if (!chan->configured) {
		err = -EPERM;
	} else if (chan->status != EDMA_ST_PAUSE) {
		err = -EPERM;
	} else if (chan->request != EDMA_REQ_NONE) {
		err = -EPERM;
	} else {
		chan->status = EDMA_ST_BUSY;
		dw_edma_start_transfer(chan);
	}

	return err;
}

/*
 * dmaengine callback: terminate all in-flight transfers on this channel.
 * Handles various pre-existing channel states (PAUSE, IDLE, false-BUSY)
 * cleanly. Requests EDMA_REQ_STOP if active, which is honored by the ISR
 * on next interrupt. Releases all pending descriptors.
 */
static int dw_edma_device_terminate_all(struct dma_chan *dchan)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	int err = 0;

	if (!chan->configured) {
		/* Do nothing */
	} else if (chan->status == EDMA_ST_PAUSE) {
		chan->status = EDMA_ST_IDLE;
		chan->configured = false;
	} else if (chan->status == EDMA_ST_IDLE) {
		chan->configured = false;
	} else if (dw_edma_core_ch_status(chan) == DMA_COMPLETE) {
		/*
		 * The channel is in a false BUSY state, probably didn't
		 * receive or lost an interrupt
		 */
		chan->status = EDMA_ST_IDLE;
		chan->configured = false;
	} else if (chan->request > EDMA_REQ_PAUSE) {
		err = -EPERM;
	} else {
		chan->request = EDMA_REQ_STOP;
	}

	return err;
}

/*
 * dmaengine callback: hand all submitted descriptors to vchan's issued
 * queue and kick the engine if idle. This is the trigger that moves
 * client-submitted descriptors into hardware execution.
 */
static void dw_edma_device_issue_pending(struct dma_chan *dchan)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	unsigned long flags;

	if (!chan->configured)
		return;

	spin_lock_irqsave(&chan->vc.lock, flags);
	if (vchan_issue_pending(&chan->vc) && chan->request == EDMA_REQ_NONE &&
	    chan->status == EDMA_ST_IDLE) {
		chan->status = EDMA_ST_BUSY;
		dw_edma_start_transfer(chan);
	}
	spin_unlock_irqrestore(&chan->vc.lock, flags);
}

/*
 * dmaengine callback: report transfer status (cookie progress + residue).
 * Computes remaining bytes from desc->alloc_sz - desc->xfer_sz when a
 * matching descriptor is still in vchan.
 */
static enum dma_status
dw_edma_device_tx_status(struct dma_chan *dchan, dma_cookie_t cookie,
			 struct dma_tx_state *txstate)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);
	struct dw_edma_desc *desc;
	struct virt_dma_desc *vd;
	unsigned long flags;
	enum dma_status ret;
	u32 residue = 0;

	ret = dma_cookie_status(dchan, cookie, txstate);
	if (ret == DMA_COMPLETE)
		return ret;

	if (ret == DMA_IN_PROGRESS && chan->status == EDMA_ST_PAUSE)
		ret = DMA_PAUSED;

	if (!txstate)
		goto ret_residue;

	spin_lock_irqsave(&chan->vc.lock, flags);
	vd = vchan_find_desc(&chan->vc, cookie);
	if (vd) {
		desc = vd2dw_edma_desc(vd);
		if (desc)
			residue = desc->alloc_sz - desc->xfer_sz;
	}
	spin_unlock_irqrestore(&chan->vc.lock, flags);

ret_residue:
	dma_set_residue(txstate, residue);

	return ret;
}

/*
 * Core transfer builder — called by prep_slave_sg / prep_cyclic / prep_interleaved.
 *
 * Validates direction matches the channel, then for each burst in the requested
 * transfer:
 *   - allocates a dw_edma_burst (kzalloc) with SAR/DAR/size
 *   - when current chunk reaches ll_max (or 1 in non-LL mode), allocates a new chunk
 *
 * Returns the dmaengine descriptor handle for the client to submit.
 *
 * Address handling: for direction-vs-channel mismatch interpretation, see the
 * "Local Root Port/End-point vs Remote End-point" ASCII diagram below — the
 * driver supports two role models depending on whether eDMA is at the host or
 * endpoint side.
 */
static struct dma_async_tx_descriptor *
dw_edma_device_transfer(struct dw_edma_transfer *xfer)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(xfer->dchan);
	enum dma_transfer_direction dir = xfer->direction;
	struct scatterlist *sg = NULL;
	struct dw_edma_chunk *chunk;
	struct dw_edma_burst *burst;
	struct dw_edma_desc *desc;
	u64 src_addr, dst_addr;
	size_t fsz = 0;
	u32 bursts_max;
	u32 cnt = 0;
	int i;

	if (!chan->configured)
		return NULL;

	/*
	 * Local Root Port/End-point              Remote End-point
	 * +-----------------------+ PCIe bus +----------------------+
	 * |                       |    +-+   |                      |
	 * |    DEV_TO_MEM   Rx Ch <----+ +---+ Tx Ch  DEV_TO_MEM    |
	 * |                       |    | |   |                      |
	 * |    MEM_TO_DEV   Tx Ch +----+ +---> Rx Ch  MEM_TO_DEV    |
	 * |                       |    +-+   |                      |
	 * +-----------------------+          +----------------------+
	 *
	 * 1. Normal logic:
	 * If eDMA is embedded into the DW PCIe RP/EP and controlled from the
	 * CPU/Application side, the Rx channel (EDMA_DIR_READ) will be used
	 * for the device read operations (DEV_TO_MEM) and the Tx channel
	 * (EDMA_DIR_WRITE) - for the write operations (MEM_TO_DEV).
	 *
	 * 2. Inverted logic:
	 * If eDMA is embedded into a Remote PCIe EP and is controlled by the
	 * MWr/MRd TLPs sent from the CPU's PCIe host controller, the Tx
	 * channel (EDMA_DIR_WRITE) will be used for the device read operations
	 * (DEV_TO_MEM) and the Rx channel (EDMA_DIR_READ) - for the write
	 * operations (MEM_TO_DEV).
	 *
	 * It is the client driver responsibility to choose a proper channel
	 * for the DMA transfers.
	 */
	if (chan->dw->chip->flags & DW_EDMA_CHIP_LOCAL) {
		if ((chan->dir == EDMA_DIR_READ && dir != DMA_DEV_TO_MEM) ||
		    (chan->dir == EDMA_DIR_WRITE && dir != DMA_MEM_TO_DEV))
			return NULL;
	} else {
		if ((chan->dir == EDMA_DIR_WRITE && dir != DMA_DEV_TO_MEM) ||
		    (chan->dir == EDMA_DIR_READ && dir != DMA_MEM_TO_DEV))
			return NULL;
	}

	if (xfer->type == EDMA_XFER_CYCLIC) {
		if (!xfer->xfer.cyclic.len || !xfer->xfer.cyclic.cnt)
			return NULL;
	} else if (xfer->type == EDMA_XFER_SCATTER_GATHER) {
		if (xfer->xfer.sg.len < 1)
			return NULL;
	} else if (xfer->type == EDMA_XFER_INTERLEAVED) {
		if (!xfer->xfer.il->numf || xfer->xfer.il->frame_size < 1)
			return NULL;
		if (!xfer->xfer.il->src_inc || !xfer->xfer.il->dst_inc)
			return NULL;
	} else {
		return NULL;
	}

	/*
	 * For non-LL mode, only a single burst can be handled
	 * in a single chunk unlike LL mode where multiple bursts
	 * can be configured in a single chunk.
	 */
	bursts_max = chan->non_ll ? 1 : chan->ll_max;

	desc = dw_edma_alloc_desc(chan);
	if (unlikely(!desc))
		goto err_alloc;

	chunk = dw_edma_alloc_chunk(desc);
	if (unlikely(!chunk))
		goto err_alloc;

	if (xfer->type == EDMA_XFER_INTERLEAVED) {
		src_addr = xfer->xfer.il->src_start;
		dst_addr = xfer->xfer.il->dst_start;
	} else {
		src_addr = chan->config.src_addr;
		dst_addr = chan->config.dst_addr;
	}

	if (dir == DMA_DEV_TO_MEM)
		src_addr = dw_edma_get_pci_address(chan, (phys_addr_t)src_addr);
	else
		dst_addr = dw_edma_get_pci_address(chan, (phys_addr_t)dst_addr);

	if (xfer->type == EDMA_XFER_CYCLIC) {
		cnt = xfer->xfer.cyclic.cnt;
	} else if (xfer->type == EDMA_XFER_SCATTER_GATHER) {
		cnt = xfer->xfer.sg.len;
		sg = xfer->xfer.sg.sgl;
	} else if (xfer->type == EDMA_XFER_INTERLEAVED) {
		cnt = xfer->xfer.il->numf * xfer->xfer.il->frame_size;
		fsz = xfer->xfer.il->frame_size;
	}

	for (i = 0; i < cnt; i++) {
		if (xfer->type == EDMA_XFER_SCATTER_GATHER && !sg)
			break;

		if (chunk->bursts_alloc == bursts_max) {
			chunk = dw_edma_alloc_chunk(desc);
			if (unlikely(!chunk))
				goto err_alloc;
		}

		burst = dw_edma_alloc_burst(chunk);
		if (unlikely(!burst))
			goto err_alloc;

		if (xfer->type == EDMA_XFER_CYCLIC)
			burst->sz = xfer->xfer.cyclic.len;
		else if (xfer->type == EDMA_XFER_SCATTER_GATHER)
			burst->sz = sg_dma_len(sg);
		else if (xfer->type == EDMA_XFER_INTERLEAVED)
			burst->sz = xfer->xfer.il->sgl[i % fsz].size;

		chunk->ll_region.sz += burst->sz;
		desc->alloc_sz += burst->sz;

		if (dir == DMA_DEV_TO_MEM) {
			burst->sar = src_addr;
			if (xfer->type == EDMA_XFER_CYCLIC) {
				burst->dar = xfer->xfer.cyclic.paddr;
			} else if (xfer->type == EDMA_XFER_SCATTER_GATHER) {
				src_addr += sg_dma_len(sg);
				burst->dar = sg_dma_address(sg);
				/* Unlike the typical assumption by other
				 * drivers/IPs the peripheral memory isn't
				 * a FIFO memory, in this case, it's a
				 * linear memory and that why the source
				 * and destination addresses are increased
				 * by the same portion (data length)
				 */
			} else if (xfer->type == EDMA_XFER_INTERLEAVED) {
				burst->dar = dst_addr;
			}
		} else {
			burst->dar = dst_addr;
			if (xfer->type == EDMA_XFER_CYCLIC) {
				burst->sar = xfer->xfer.cyclic.paddr;
			} else if (xfer->type == EDMA_XFER_SCATTER_GATHER) {
				dst_addr += sg_dma_len(sg);
				burst->sar = sg_dma_address(sg);
				/* Unlike the typical assumption by other
				 * drivers/IPs the peripheral memory isn't
				 * a FIFO memory, in this case, it's a
				 * linear memory and that why the source
				 * and destination addresses are increased
				 * by the same portion (data length)
				 */
			}  else if (xfer->type == EDMA_XFER_INTERLEAVED) {
				burst->sar = src_addr;
			}
		}

		if (xfer->type == EDMA_XFER_SCATTER_GATHER) {
			sg = sg_next(sg);
		} else if (xfer->type == EDMA_XFER_INTERLEAVED) {
			struct dma_interleaved_template *il = xfer->xfer.il;
			struct data_chunk *dc = &il->sgl[i % fsz];

			src_addr += burst->sz;
			if (il->src_sgl)
				src_addr += dmaengine_get_src_icg(il, dc);

			dst_addr += burst->sz;
			if (il->dst_sgl)
				dst_addr += dmaengine_get_dst_icg(il, dc);
		}
	}

	return vchan_tx_prep(&chan->vc, &desc->vd, xfer->flags);

err_alloc:
	if (desc)
		dw_edma_free_desc(desc);

	return NULL;
}

/* dmaengine callback: build a scatter-gather transfer from a sg-list. */
static struct dma_async_tx_descriptor *
dw_edma_device_prep_slave_sg(struct dma_chan *dchan, struct scatterlist *sgl,
			     unsigned int len,
			     enum dma_transfer_direction direction,
			     unsigned long flags, void *context)
{
	struct dw_edma_transfer xfer;

	xfer.dchan = dchan;
	xfer.direction = direction;
	xfer.xfer.sg.sgl = sgl;
	xfer.xfer.sg.len = len;
	xfer.flags = flags;
	xfer.type = EDMA_XFER_SCATTER_GATHER;

	return dw_edma_device_transfer(&xfer);
}

/*
 * dmaengine callback: build a cyclic transfer (audio-style, where the same
 * region is filled repeatedly until terminated).
 */
static struct dma_async_tx_descriptor *
dw_edma_device_prep_dma_cyclic(struct dma_chan *dchan, dma_addr_t paddr,
			       size_t len, size_t count,
			       enum dma_transfer_direction direction,
			       unsigned long flags)
{
	struct dw_edma_transfer xfer;

	xfer.dchan = dchan;
	xfer.direction = direction;
	xfer.xfer.cyclic.paddr = paddr;
	xfer.xfer.cyclic.len = len;
	xfer.xfer.cyclic.cnt = count;
	xfer.flags = flags;
	xfer.type = EDMA_XFER_CYCLIC;

	return dw_edma_device_transfer(&xfer);
}

/*
 * dmaengine callback: build an interleaved transfer with optional
 * inter-chunk gap (ICG). Used for 2D-like DMA patterns.
 */
static struct dma_async_tx_descriptor *
dw_edma_device_prep_interleaved_dma(struct dma_chan *dchan,
				    struct dma_interleaved_template *ilt,
				    unsigned long flags)
{
	struct dw_edma_transfer xfer;

	xfer.dchan = dchan;
	xfer.direction = ilt->dir;
	xfer.xfer.il = ilt;
	xfer.flags = flags;
	xfer.type = EDMA_XFER_INTERLEAVED;

	return dw_edma_device_transfer(&xfer);
}

/*
 * Populate the dmaengine tx_result with success/failure and residue bytes,
 * to be reported via the client's callback_result. Computed from the
 * desc's alloc_sz minus xfer_sz at the time of callback.
 */
static void dw_hdma_set_callback_result(struct virt_dma_desc *vd,
					enum dmaengine_tx_result result)
{
	u32 residue = 0;
	struct dw_edma_desc *desc;
	struct dmaengine_result *res;

	if (!vd->tx.callback_result)
		return;

	desc = vd2dw_edma_desc(vd);
	if (desc)
		residue = desc->alloc_sz - desc->xfer_sz;

	res = &vd->tx_result;
	res->result = result;
	res->residue = residue;
}

/*
 * Done-IRQ handler for one channel.
 *
 * Pulls the active desc from vchan and decides next step based on the
 * channel's pending request and chunks remaining:
 *   - REQ_NONE: if more chunks → start next chunk. Otherwise complete the
 *     desc (vchan_cookie_complete fires the client callback).
 *   - REQ_STOP: complete the desc as terminated, mark channel idle.
 *   - REQ_PAUSE: leave desc in queue, mark channel paused.
 *
 * Called from dw_edma_v0_core_handle_int / dw_hdma_v0_core_handle_int
 * after the HW-specific ISR demuxes the channel.
 */
static void dw_edma_done_interrupt(struct dw_edma_chan *chan)
{
	struct dw_edma_desc *desc;
	struct virt_dma_desc *vd;
	unsigned long flags;

	spin_lock_irqsave(&chan->vc.lock, flags);
	vd = vchan_next_desc(&chan->vc);
	if (vd) {
		switch (chan->request) {
		case EDMA_REQ_NONE:
			desc = vd2dw_edma_desc(vd);
			if (!desc->chunks_alloc) {
				dw_hdma_set_callback_result(vd,
							    DMA_TRANS_NOERROR);
				list_del(&vd->node);
				vchan_cookie_complete(vd);
			}

			/* Continue transferring if there are remaining chunks or issued requests.
			 */
			chan->status = dw_edma_start_transfer(chan) ? EDMA_ST_BUSY : EDMA_ST_IDLE;
			break;

		case EDMA_REQ_STOP:
			list_del(&vd->node);
			vchan_cookie_complete(vd);
			chan->request = EDMA_REQ_NONE;
			chan->status = EDMA_ST_IDLE;
			break;

		case EDMA_REQ_PAUSE:
			chan->request = EDMA_REQ_NONE;
			chan->status = EDMA_ST_PAUSE;
			break;

		default:
			break;
		}
	}
	spin_unlock_irqrestore(&chan->vc.lock, flags);
}

/*
 * Abort-IRQ handler for one channel. Treats the active desc as failed
 * (DMA_TRANS_ABORTED), completes its vchan cookie so the client is
 * notified, and resets channel state to IDLE.
 */
static void dw_edma_abort_interrupt(struct dw_edma_chan *chan)
{
	struct virt_dma_desc *vd;
	unsigned long flags;

	spin_lock_irqsave(&chan->vc.lock, flags);
	vd = vchan_next_desc(&chan->vc);
	if (vd) {
		dw_hdma_set_callback_result(vd, DMA_TRANS_ABORTED);
		list_del(&vd->node);
		vchan_cookie_complete(vd);
	}
	spin_unlock_irqrestore(&chan->vc.lock, flags);
	chan->request = EDMA_REQ_NONE;
	chan->status = EDMA_ST_IDLE;
}

/*
 * [eDMA-relevant, HDMA no-op] Emulated-doorbell IRQ ack callback.
 *
 * Used in setups where a remote doorbell write substitutes for an MSI
 * (e.g., simple PCIe glue or QEMU device model). Calls into HW-specific
 * ack_emulated_irq op to deassert the underlying source.
 *
 * HDMA doesn't implement ack_emulated_irq, so this path is unused for HDMA
 * (the allocation function returns early when the op is NULL).
 */
static void dw_edma_emul_irq_ack(struct irq_data *d)
{
	struct dw_edma *dw = irq_data_get_irq_chip_data(d);

	dw_edma_core_ack_emulated_irq(dw);
}

/*
 * irq_chip implementation for interrupt-emulation doorbells.
 *
 * The emulated source has no mask/unmask mechanism. With handle_level_irq(),
 * the flow is therefore:
 *   1) .irq_ack() deasserts the source
 *   2) registered handlers (if any) are dispatched
 * Since deassertion is already done in .irq_ack(), handlers do not need to take
 * care of it, hence IRQCHIP_ONESHOT_SAFE.
 */
static struct irq_chip dw_edma_emul_irqchip = {
	.name		= "dw-edma-emul",
	.irq_ack	= dw_edma_emul_irq_ack,
	.flags		= IRQCHIP_ONESHOT_SAFE | IRQCHIP_SKIP_SET_WAKE,
};

/*
 * [eDMA-relevant, HDMA no-op] Allocate a virtual IRQ for the emulated
 * doorbell mechanism. Only valid if the HW-specific layer provides
 * ack_emulated_irq (HDMA's vtable leaves it NULL, so this function returns
 * early as a no-op for HDMA). The returned virq is exposed via chip->db_irq
 * so non-MSI setups can wire up a handler.
 */
static int dw_edma_emul_irq_alloc(struct dw_edma *dw)
{
	struct dw_edma_chip *chip = dw->chip;
	int virq;

	chip->db_irq = 0;
	chip->db_offset = ~0;

	/*
	 * Only meaningful when the core provides the deassert sequence
	 * for interrupt emulation.
	 */
	if (!dw->core->ack_emulated_irq)
		return 0;

	/*
	 * Allocate a single, requestable Linux virtual IRQ number.
	 * Use >= 1 so that 0 can remain a "not available" sentinel.
	 */
	virq = irq_alloc_desc(NUMA_NO_NODE);
	if (virq < 0)
		return virq;

	irq_set_chip_and_handler(virq, &dw_edma_emul_irqchip, handle_level_irq);
	irq_set_chip_data(virq, dw);
	irq_set_noprobe(virq);

	chip->db_irq = virq;
	chip->db_offset = dw_edma_core_db_offset(dw);

	return 0;
}

/* Release the emulated-IRQ virq allocated by dw_edma_emul_irq_alloc. */
static void dw_edma_emul_irq_free(struct dw_edma *dw)
{
	struct dw_edma_chip *chip = dw->chip;

	if (!chip)
		return;
	if (chip->db_irq <= 0)
		return;

	irq_free_descs(chip->db_irq, 1);
	chip->db_irq = 0;
	chip->db_offset = ~0;
}

/* Generic ISR helper for the emulated-doorbell IRQ path. */
static inline irqreturn_t dw_edma_interrupt_emulated(void *data)
{
	struct dw_edma_irq *dw_irq = data;
	struct dw_edma *dw = dw_irq->dw;
	int db_irq = dw->chip->db_irq;

	if (db_irq > 0) {
		/*
		 * Interrupt emulation may assert the IRQ line without updating the
		 * normal DONE/ABORT status bits. With a shared IRQ handler we
		 * cannot reliably detect such events by status registers alone, so
		 * always perform the core-specific deassert sequence.
		 */
		generic_handle_irq(db_irq);
		return IRQ_HANDLED;
	}
	return IRQ_NONE;
}

/* ISR helper specialized to write-direction channels. */
static inline irqreturn_t dw_edma_interrupt_write_inner(int irq, void *data)
{
	struct dw_edma_irq *dw_irq = data;

	return dw_edma_core_handle_int(dw_irq, EDMA_DIR_WRITE,
				       dw_edma_done_interrupt,
				       dw_edma_abort_interrupt);
}

/* ISR helper specialized to read-direction channels. */
static inline irqreturn_t dw_edma_interrupt_read_inner(int irq, void *data)
{
	struct dw_edma_irq *dw_irq = data;

	return dw_edma_core_handle_int(dw_irq, EDMA_DIR_READ,
				       dw_edma_done_interrupt,
				       dw_edma_abort_interrupt);
}

/* Top-level ISR for a write-direction-only IRQ vector (multi-vector mode). */
static inline irqreturn_t dw_edma_interrupt_write(int irq, void *data)
{
	irqreturn_t ret = IRQ_NONE;

	ret |= dw_edma_interrupt_write_inner(irq, data);
	ret |= dw_edma_interrupt_emulated(data);

	return ret;
}

/* Top-level ISR for a read-direction-only IRQ vector (multi-vector mode). */
static inline irqreturn_t dw_edma_interrupt_read(int irq, void *data)
{
	irqreturn_t ret = IRQ_NONE;

	ret |= dw_edma_interrupt_read_inner(irq, data);
	ret |= dw_edma_interrupt_emulated(data);

	return ret;
}

/*
 * Top-level ISR for the single-IRQ-vector case (e.g., snps_edda_data,
 * xilinx_mdb_data both use irqs=1). Handles all channels' write + read
 * interrupts plus the emulated-doorbell path in one entry point.
 */
static inline irqreturn_t dw_edma_interrupt_common(int irq, void *data)
{
	irqreturn_t ret = IRQ_NONE;

	ret |= dw_edma_interrupt_write_inner(irq, data);
	ret |= dw_edma_interrupt_read_inner(irq, data);
	ret |= dw_edma_interrupt_emulated(data);

	return ret;
}

/*
 * dmaengine callback: per-client channel resource allocation. This driver
 * has no per-client setup beyond what device_config does, so it's a no-op.
 */
static int dw_edma_alloc_chan_resources(struct dma_chan *dchan)
{
	struct dw_edma_chan *chan = dchan2dw_edma_chan(dchan);

	if (chan->status != EDMA_ST_IDLE)
		return -EBUSY;

	return 0;
}

/*
 * dmaengine callback: per-client resource release. Frees any descriptors
 * still in the vchan queue when the client detaches.
 */
static void dw_edma_free_chan_resources(struct dma_chan *dchan)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(5000);
	int ret;

	while (time_before(jiffies, timeout)) {
		ret = dw_edma_device_terminate_all(dchan);
		if (!ret)
			break;

		if (time_after_eq(jiffies, timeout))
			return;

		cpu_relax();
	}
}

/*
 * Initialize all channels and register the dma_device with the dmaengine
 * subsystem.
 *
 * For each channel:
 *   - assign id/direction (wr first, then rd)
 *   - compute ll_max (descriptors that fit in this channel's LL region)
 *   - distribute IRQ vector ownership (which vector serves this channel)
 *   - set wr_mask/rd_mask on the assigned dw_edma_irq
 *   - copy MSI address+data from the IRQ vector into chan->msi
 *   - attach dt_region to chan->vc.chan.private (for client-side device buf)
 *   - call HW-specific ch_config to program the MSI registers
 *
 * Then publishes the dma_device with its caps (DMA_SLAVE, DMA_CYCLIC,
 * DMA_PRIVATE, DMA_INTERLEAVE) and registers it via dma_async_device_register.
 *
 * After this call, clients can dma_request_chan() and use this device.
 */
static int dw_edma_channel_setup(struct dw_edma *dw, u32 wr_alloc, u32 rd_alloc)
{
	struct dw_edma_chip *chip = dw->chip;
	struct device *dev = chip->dev;
	struct dw_edma_chan *chan;
	struct dw_edma_irq *irq;
	struct dma_device *dma;
	u32 i, ch_cnt;
	u32 pos;

	/*
	 * Total dmaengine channels = write + read channels. The driver
	 * exposes each direction as a separate dmaengine channel even
	 * though HDMA's hardware pairs wr/rd register blocks.
	 */
	ch_cnt = dw->wr_ch_cnt + dw->rd_ch_cnt;
	dma = &dw->dma;

	/* dmaengine requires a clean channel list before registration. */
	INIT_LIST_HEAD(&dma->channels);

	/* ───────────────── Per-channel initialization ───────────────── */
	for (i = 0; i < ch_cnt; i++) {
		chan = &dw->chan[i];

		/* Back-pointer so channel can reach IP-wide state. */
		chan->dw = dw;

		/*
		 * Channel layout in dw->chan[]:
		 *   indices [0 .. wr_ch_cnt - 1]            → write channels
		 *   indices [wr_ch_cnt .. ch_cnt - 1]       → read channels
		 *
		 * chan->id is the per-direction index (0..wr_ch_cnt-1 for
		 * write channels, 0..rd_ch_cnt-1 for read channels) — used
		 * to index into the hardware's per-direction register blocks
		 * and into chip->ll_region_{wr,rd}[].
		 */
		if (i < dw->wr_ch_cnt) {
			chan->id = i;
			chan->dir = EDMA_DIR_WRITE;
		} else {
			chan->id = i - dw->wr_ch_cnt;
			chan->dir = EDMA_DIR_READ;
		}

		/* Initial software state — no config, no pending requests, idle. */
		chan->configured = false;
		chan->request = EDMA_REQ_NONE;
		chan->status = EDMA_ST_IDLE;

		/*
		 * ll_max = number of LL slots in this channel's SRAM region
		 *          minus 1 (the last slot is reserved for the link
		 *          element that wraps the chain back to the start).
		 *
		 * Each LL element is 24 bytes (EDMA_LL_SZ), so the slot count
		 * is region.sz / EDMA_LL_SZ. With 2 KB regions (default in
		 * snps_edda_data) → 85 slots → 84 usable data slots.
		 *
		 * This limit determines when transfer_device() needs to split
		 * a transfer into multiple chunks.
		 */
		if (chan->dir == EDMA_DIR_WRITE)
			chan->ll_max = (chip->ll_region_wr[chan->id].sz / EDMA_LL_SZ);
		else
			chan->ll_max = (chip->ll_region_rd[chan->id].sz / EDMA_LL_SZ);
		chan->ll_max -= 1;

		dev_vdbg(dev, "L. List:\tChannel %s[%u] max_cnt=%u\n",
			 str_write_read(chan->dir == EDMA_DIR_WRITE),
			 chan->id, chan->ll_max);

		/*
		 * ───── Channel → IRQ vector assignment ─────
		 *
		 * Decide which dw->irq[] vector context this channel uses.
		 *
		 *   - Single-vector mode: everything goes to irq[0].
		 *   - Multi-vector mode:
		 *       write channels round-robin across irq[0..wr_alloc-1]
		 *       read  channels round-robin across irq[wr_alloc..wr_alloc+rd_alloc-1]
		 *
		 * The modulo arithmetic distributes channels evenly when the
		 * channel count is not a multiple of the vector count.
		 */
		if (dw->nr_irqs == 1)
			pos = 0;
		else if (chan->dir == EDMA_DIR_WRITE)
			pos = chan->id % wr_alloc;
		else
			pos = wr_alloc + chan->id % rd_alloc;

		irq = &dw->irq[pos];

		/*
		 * Record this channel's ownership in the vector's bitmask.
		 * The ISR uses wr_mask/rd_mask to know which channels to
		 * iterate over when this IRQ fires (filtering out channels
		 * owned by other vectors).
		 *
		 * Note: BIT(chan->id) uses the per-direction channel ID,
		 * not the global channel array index — wr_mask and rd_mask
		 * are independent direction-specific bitmaps.
		 */
		if (chan->dir == EDMA_DIR_WRITE)
			irq->wr_mask |= BIT(chan->id);
		else
			irq->rd_mask |= BIT(chan->id);

		/* Back-pointer used by handle_int in the ISR. */
		irq->dw = dw;

		/*
		 * Copy the MSI message (address + data) from the IRQ vector
		 * into the channel. ch_config below uses chan->msi to program
		 * the HDMA/eDMA channel's IMWr address/data registers, telling
		 * hardware where to send completion/abort IMWrs.
		 *
		 * Since multiple channels can share a vector, multiple channels
		 * may end up with the same chan->msi. Their events demux via
		 * the INT_STATUS register in the ISR.
		 */
		memcpy(&chan->msi, &irq->msi, sizeof(chan->msi));

		dev_vdbg(dev, "MSI:\t\tChannel %s[%u] addr=0x%.8x%.8x, data=0x%.8x\n",
			 str_write_read(chan->dir == EDMA_DIR_WRITE),
			 chan->id,
			 chan->msi.address_hi, chan->msi.address_lo,
			 chan->msi.data);

		/*
		 * vchan setup — register the desc free callback and embed
		 * this channel into the dmaengine framework.
		 *
		 * chan->vc.chan.private is set to the per-channel data region
		 * (BAR-resident device memory). This is what a dmaengine client
		 * gets via chan->private — used for client-visible device-side
		 * buffer addressing.
		 */
		chan->vc.desc_free = vchan_free_desc;
		chan->vc.chan.private = chan->dir == EDMA_DIR_WRITE ?
					&dw->chip->dt_region_wr[chan->id] :
					&dw->chip->dt_region_rd[chan->id];

		/* Register this channel with vchan; pushes it into dma->channels list. */
		vchan_init(&chan->vc, dma);

		/*
		 * HW-specific one-time channel programming. For HDMA, this
		 * writes msi_stop, msi_abort, and msi_msgdata registers with
		 * the values captured above. For eDMA, programs the equivalent
		 * IMWr registers.
		 */
		dw_edma_core_ch_config(chan);
	}

	/* ───────────────── dma_device capability declaration ───────────────── */

	/*
	 * Advertise what transfer modes this device supports so dmaengine
	 * clients can filter for compatible channels.
	 *   DMA_SLAVE      — sg-list transfers (most clients)
	 *   DMA_CYCLIC     — repeated buffer transfers (audio-style)
	 *   DMA_PRIVATE    — channels not auto-assigned to clients (must dma_request_chan)
	 *   DMA_INTERLEAVE — 2D-like transfers with inter-chunk gaps
	 */
	dma_cap_zero(dma->cap_mask);
	dma_cap_set(DMA_SLAVE, dma->cap_mask);
	dma_cap_set(DMA_CYCLIC, dma->cap_mask);
	dma_cap_set(DMA_PRIVATE, dma->cap_mask);
	dma_cap_set(DMA_INTERLEAVE, dma->cap_mask);

	/*
	 * Both directions supported globally — per-channel direction is
	 * reported separately by dw_edma_device_caps().
	 */
	dma->directions = BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV);

	/* 4-byte slave bus width — descriptors handle alignment internally. */
	dma->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dma->dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);

	/*
	 * Residue is reported at descriptor (chunk) granularity — clients
	 * polling tx_status see remaining bytes accurate to chunk boundary,
	 * not byte-precise during an in-flight chunk.
	 */
	dma->residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;

	/* ───────────────── dma_device callback wiring ───────────────── */

	/*
	 * Connect dmaengine subsystem callbacks to driver implementations.
	 * These are invoked by clients via the standard dmaengine API
	 * (dma_request_chan, dmaengine_prep_*, dmaengine_submit, etc.).
	 */
	dma->dev = chip->dev;
	dma->device_alloc_chan_resources = dw_edma_alloc_chan_resources;
	dma->device_free_chan_resources = dw_edma_free_chan_resources;
	dma->device_caps = dw_edma_device_caps;
	dma->device_config = dw_edma_device_config;
	dma->device_pause = dw_edma_device_pause;
	dma->device_resume = dw_edma_device_resume;
	dma->device_terminate_all = dw_edma_device_terminate_all;
	dma->device_issue_pending = dw_edma_device_issue_pending;
	dma->device_tx_status = dw_edma_device_tx_status;
	dma->device_prep_slave_sg = dw_edma_device_prep_slave_sg;
	dma->device_prep_dma_cyclic = dw_edma_device_prep_dma_cyclic;
	dma->device_prep_interleaved_dma = dw_edma_device_prep_interleaved_dma;

	/*
	 * Max segment size — HDMA/eDMA can handle up to 4 GB per transfer
	 * (transfer_size is 32-bit), so cap at U32_MAX to expose the full
	 * hardware capability to clients.
	 */
	dma_set_max_seg_size(dma->dev, U32_MAX);

	/*
	 * Publish to the dmaengine subsystem — after this call, clients
	 * can dma_request_chan(this device) and use it for transfers.
	 * Returns 0 on success, negative errno on registration failure.
	 */
	return dma_async_device_register(dma);
}

/*
 * Helper for IRQ distribution: increment per-direction allocation count
 * (*alloc) by one, consuming one IRQ vector from the budget (*nr_irqs),
 * subject to the cap of cnt channels. Used in a round-robin pattern to
 * split available IRQ vectors evenly between wr and rd directions.
 */
static inline void dw_edma_dec_irq_alloc(int *nr_irqs, u32 *alloc, u16 cnt)
{
	if (*nr_irqs && *alloc < cnt) {
		(*alloc)++;
		(*nr_irqs)--;
	}
}

/* Helper: compute ceil(cnt / alloc) = number of channels per IRQ vector. */
static inline void dw_edma_add_irq_mask(u32 *mask, u32 alloc, u16 cnt)
{
	while (*mask * alloc < cnt)
		(*mask)++;
}

/*
 * Allocate and register IRQ handlers for the IP.
 *
 * Two paths based on chip->nr_irqs:
 *   - 1 IRQ:  single ISR (dw_edma_interrupt_common) handles all channels
 *             and both directions. wr_alloc/rd_alloc both implicitly 1.
 *   - N IRQs: distribute vectors across wr/rd channels round-robin via
 *             dw_edma_dec_irq_alloc, register direction-specific ISRs.
 *
 * For each registered IRQ, captures the MSI address+data via
 * get_cached_msi_msg into dw->irq[i].msi — these are later programmed
 * into the channel context registers by dw_edma_core_ch_config.
 *
 * Returns the resulting wr_alloc/rd_alloc via output pointers.
 */
static int dw_edma_irq_request(struct dw_edma *dw,
			       u32 *wr_alloc, u32 *rd_alloc)
{
	struct dw_edma_chip *chip = dw->chip;
	struct device *dev = dw->chip->dev;
	struct msi_desc *msi_desc;
	u32 wr_mask = 1;
	u32 rd_mask = 1;
	int i, err = 0;
	u32 ch_cnt;
	int irq;

	/* Total dmaengine channels across both directions. */
	ch_cnt = dw->wr_ch_cnt + dw->rd_ch_cnt;

	/*
	 * Sanity: the chip must report at least 1 IRQ vector and provide a
	 * platform hook to translate vector index -> Linux IRQ number
	 * (e.g., dw_edma_pcie_irq_vector wraps pci_irq_vector).
	 */
	if (chip->nr_irqs < 1 || !chip->ops->irq_vector)
		return -EINVAL;

	/*
	 * Allocate the per-vector context array. One dw_edma_irq per IRQ
	 * vector, used to: pass cookie back to ISR, hold this vector's
	 * captured MSI msg (address+data), and track which channels this
	 * vector services (wr_mask/rd_mask, set later in channel_setup).
	 */
	dw->irq = devm_kcalloc(dev, chip->nr_irqs, sizeof(*dw->irq), GFP_KERNEL);
	if (!dw->irq)
		return -ENOMEM;

	if (chip->nr_irqs == 1) {
		/*
		 * Single-IRQ path — all channels share one vector.
		 *
		 * This is what both snps_edda_data and xilinx_mdb_data use
		 * (irqs=1). One ISR (dw_edma_interrupt_common) processes
		 * write + read events for all channels in one entry. ISR
		 * must read INT_STATUS per channel to demux.
		 */

		/* Resolve vector 0 to a Linux IRQ number. */
		irq = chip->ops->irq_vector(dev, 0);

		/*
		 * Register the common ISR. IRQF_SHARED allows other devices
		 * to share this IRQ (rare in practice). Cookie &dw->irq[0]
		 * is what the ISR receives as context.
		 */
		err = request_irq(irq, dw_edma_interrupt_common,
				  IRQF_SHARED, dw->name, &dw->irq[0]);
		if (err) {
			dw->nr_irqs = 0;
			return err;
		}

		/*
		 * Capture the MSI message the kernel programmed into the
		 * PCIe MSI capability for this vector. We need its address
		 * and data so HDMA/eDMA can emit IMWrs to the same target.
		 * These values are later written into channel registers by
		 * dw_edma_core_ch_config.
		 */
		if (irq_get_msi_desc(irq))
			get_cached_msi_msg(irq, &dw->irq[0].msi);

		dw->nr_irqs = 1;
	} else {
		/*
		 * Multi-IRQ path — distribute vectors across channels so
		 * each vector handles a subset, enabling per-vector ISR
		 * affinity and parallel completion handling.
		 *
		 * Distribution policy:
		 *   - First *wr_alloc vectors → write-direction ISRs
		 *   - Next  *rd_alloc vectors → read-direction ISRs
		 *   - Channels mod (alloc count) → assigned vector
		 *     (channel-to-vector mapping happens later in
		 *      dw_edma_channel_setup, here we just decide counts)
		 */
		int tmp = chip->nr_irqs;

		/*
		 * Decide wr/rd vector split. Loop alternately gives one
		 * vector to wr, one to rd, until either we run out of
		 * vectors or every channel has at least one vector.
		 * Result: vectors as evenly split as possible.
		 */
		while (tmp && (*wr_alloc + *rd_alloc) < ch_cnt) {
			dw_edma_dec_irq_alloc(&tmp, wr_alloc, dw->wr_ch_cnt);
			dw_edma_dec_irq_alloc(&tmp, rd_alloc, dw->rd_ch_cnt);
		}

		/*
		 * Compute channels-per-vector (ceil division) used later
		 * for the channel→vector assignment via modulo arithmetic.
		 * Stored in wr_mask/rd_mask locals (slight naming abuse).
		 */
		dw_edma_add_irq_mask(&wr_mask, *wr_alloc, dw->wr_ch_cnt);
		dw_edma_add_irq_mask(&rd_mask, *rd_alloc, dw->rd_ch_cnt);

		/* Register an ISR for each of the (wr_alloc + rd_alloc) vectors. */
		for (i = 0; i < (*wr_alloc + *rd_alloc); i++) {
			irq = chip->ops->irq_vector(dev, i);

			/*
			 * First *wr_alloc vectors get the write-only ISR;
			 * remaining vectors get the read-only ISR. The ISRs
			 * use wr_mask/rd_mask on their dw_edma_irq context
			 * to know which channels to scan.
			 */
			err = request_irq(irq,
					  i < *wr_alloc ?
						dw_edma_interrupt_write :
						dw_edma_interrupt_read,
					  IRQF_SHARED, dw->name,
					  &dw->irq[i]);
			if (err)
				goto err_irq_free;

			/*
			 * Capture this vector's MSI address+data for later
			 * programming into HDMA/eDMA channel registers.
			 */
			msi_desc = irq_get_msi_desc(irq);
			if (msi_desc) {
				get_cached_msi_msg(irq, &dw->irq[i].msi);

				/*
				 * MSI quirk: standard PCIe MSI uses one
				 * address per function with consecutive
				 * data values (vector 0 = base, vector 1
				 * = base+1, etc.). Only vector 0's data
				 * is reported by get_cached_msi_msg, so
				 * synthesize subsequent vectors' data
				 * values by adding the vector index.
				 *
				 * MSI-X is exempt — each entry has fully
				 * independent address+data already stored
				 * in the MSI-X table.
				 */
				if (!msi_desc->pci.msi_attrib.is_msix)
					dw->irq[i].msi.data = dw->irq[0].msi.data + i;
			}
		}

		/* Record how many IRQs we successfully registered. */
		dw->nr_irqs = i;
	}

	return 0;

err_irq_free:
	/*
	 * Roll back any IRQs registered so far on the multi-IRQ path. We
	 * decrement i first because the loop above already incremented past
	 * the failing index.
	 */
	for  (i--; i >= 0; i--) {
		irq = chip->ops->irq_vector(dev, i);
		free_irq(irq, &dw->irq[i]);
	}

	return err;
}

/*
 * Bus-agnostic core probe — called by the bus glue (dw_edma_pcie_probe
 * or any other platform driver) after the chip struct is fully populated
 * with BAR mappings, IRQ counts, channel counts, and region descriptors.
 *
 * Steps:
 *   1. Allocate dw_edma instance and link it to the chip.
 *   2. Register HW-specific vtable (HDMA-v0 for HDMA_NATIVE map format,
 *      eDMA-v0 for legacy).
 *   3. Discover channel counts (min of chip config, HW-reported count,
 *      and compile-time EDMA_MAX_*_CH).
 *   4. Allocate dw_edma_chan array.
 *   5. Disable HW (off) for clean initial state.
 *   6. Request IRQ vectors via dw_edma_irq_request.
 *   7. Allocate emulated-IRQ if HW supports it.
 *   8. Configure channels and register dma_device via dw_edma_channel_setup.
 *   9. Turn on debugfs.
 *
 * Returns 0 on success or negative errno on failure.
 *
 * Public symbol — exported for use by platform drivers (see edma.h).
 */
int dw_edma_probe(struct dw_edma_chip *chip)
{
	struct device *dev;
	struct dw_edma *dw;
	u32 wr_alloc = 0;
	u32 rd_alloc = 0;
	int i, err;

	if (!chip)
		return -EINVAL;

	dev = chip->dev;
	if (!dev || !chip->ops)
		return -EINVAL;

	dw = devm_kzalloc(dev, sizeof(*dw), GFP_KERNEL);
	if (!dw)
		return -ENOMEM;

	dw->chip = chip;

	if (dw->chip->mf == EDMA_MF_HDMA_NATIVE)
		dw_hdma_v0_core_register(dw);
	else
		dw_edma_v0_core_register(dw);

	raw_spin_lock_init(&dw->lock);

	dw->wr_ch_cnt = min_t(u16, chip->ll_wr_cnt,
			      dw_edma_core_ch_count(dw, EDMA_DIR_WRITE));
	dw->wr_ch_cnt = min_t(u16, dw->wr_ch_cnt, EDMA_MAX_WR_CH);

	dw->rd_ch_cnt = min_t(u16, chip->ll_rd_cnt,
			      dw_edma_core_ch_count(dw, EDMA_DIR_READ));
	dw->rd_ch_cnt = min_t(u16, dw->rd_ch_cnt, EDMA_MAX_RD_CH);

	if (!dw->wr_ch_cnt && !dw->rd_ch_cnt)
		return -EINVAL;

	dev_vdbg(dev, "Channels:\twrite=%d, read=%d\n",
		 dw->wr_ch_cnt, dw->rd_ch_cnt);

	/* Allocate channels */
	dw->chan = devm_kcalloc(dev, dw->wr_ch_cnt + dw->rd_ch_cnt,
				sizeof(*dw->chan), GFP_KERNEL);
	if (!dw->chan)
		return -ENOMEM;

	snprintf(dw->name, sizeof(dw->name), "dw-edma-core:%s",
		 dev_name(chip->dev));

	/* Disable eDMA, only to establish the ideal initial conditions */
	dw_edma_core_off(dw);

	/* Request IRQs */
	err = dw_edma_irq_request(dw, &wr_alloc, &rd_alloc);
	if (err)
		return err;

	/* Allocate a dedicated virtual IRQ for interrupt-emulation doorbells */
	err = dw_edma_emul_irq_alloc(dw);
	if (err)
		dev_warn(dev, "Failed to allocate emulation IRQ: %d\n", err);

	/* Setup write/read channels */
	err = dw_edma_channel_setup(dw, wr_alloc, rd_alloc);
	if (err)
		goto err_irq_free;

	/* Turn debugfs on */
	dw_edma_core_debugfs_on(dw);

	chip->dw = dw;

	return 0;

err_irq_free:
	for (i = (dw->nr_irqs - 1); i >= 0; i--)
		free_irq(chip->ops->irq_vector(dev, i), &dw->irq[i]);
	dw_edma_emul_irq_free(dw);

	return err;
}
EXPORT_SYMBOL_GPL(dw_edma_probe);

/*
 * Bus-agnostic core teardown — counterpart of dw_edma_probe.
 *
 * Disables HW, frees IRQs, unregisters dma_device from dmaengine, and
 * releases the emulated-IRQ if it was allocated. The chip itself
 * (BAR mappings, etc.) is freed by the bus-specific remove that called us.
 *
 * Public symbol — exported for use by platform drivers (see edma.h).
 */
int dw_edma_remove(struct dw_edma_chip *chip)
{
	struct dw_edma_chan *chan, *_chan;
	struct device *dev = chip->dev;
	struct dw_edma *dw = chip->dw;
	int i;

	/* Skip removal if no private data found */
	if (!dw)
		return -ENODEV;

	/* Disable eDMA */
	dw_edma_core_off(dw);

	/* Free irqs */
	for (i = (dw->nr_irqs - 1); i >= 0; i--)
		free_irq(chip->ops->irq_vector(dev, i), &dw->irq[i]);
	dw_edma_emul_irq_free(dw);

	/* Deregister eDMA device */
	dma_async_device_unregister(&dw->dma);
	list_for_each_entry_safe(chan, _chan, &dw->dma.channels,
				 vc.chan.device_node) {
		tasklet_kill(&chan->vc.task);
		list_del(&chan->vc.chan.device_node);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(dw_edma_remove);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Synopsys DesignWare eDMA controller core driver");
MODULE_AUTHOR("Gustavo Pimentel <gustavo.pimentel@synopsys.com>");
