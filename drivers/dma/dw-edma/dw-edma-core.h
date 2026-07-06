/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2018-2019 Synopsys, Inc. and/or its affiliates.
 * Synopsys DesignWare eDMA core driver
 *
 * Author: Gustavo Pimentel <gustavo.pimentel@synopsys.com>
 */

#ifndef _DW_EDMA_CORE_H
#define _DW_EDMA_CORE_H

#include <linux/msi.h>
#include <linux/dma/edma.h>

#include "../virt-dma.h"

/* [shared eDMA/HDMA] Size in bytes of one LL element (data or link) in device memory. */
#define EDMA_LL_SZ					24

/* Channel direction — write moves data out (MEM_TO_DEV typically), read moves in. */
enum dw_edma_dir {
	EDMA_DIR_WRITE = 0,
	EDMA_DIR_READ
};

/* Driver-side request flags used to coordinate stop/pause across submit and ISR. */
enum dw_edma_request {
	EDMA_REQ_NONE = 0,
	EDMA_REQ_STOP,
	EDMA_REQ_PAUSE
};

/* Software-visible channel state (separate from hardware STATUS register). */
enum dw_edma_status {
	EDMA_ST_IDLE = 0,
	EDMA_ST_PAUSE,
	EDMA_ST_BUSY
};

/* Type of dmaengine transfer the client requested. */
enum dw_edma_xfer_type {
	EDMA_XFER_SCATTER_GATHER = 0,
	EDMA_XFER_CYCLIC,
	EDMA_XFER_INTERLEAVED
};

struct dw_edma_chan;
struct dw_edma_chunk;

/*
 * One sg-list entry — becomes one data LL element in device memory.
 * Holds SAR/DAR/size for the single transfer this descriptor describes.
 */
struct dw_edma_burst {
	struct list_head		list;
	u64				sar;
	u64				dar;
	u32				sz;
};

/*
 * One "chunk" — the software-side grouping of bursts that fits in the
 * channel's fixed LL region in one round. A transfer larger than the LL
 * region capacity is split into multiple chunks processed sequentially,
 * each overwriting the same SRAM region with toggled CB phase.
 */
struct dw_edma_chunk {
	struct list_head		list;
	struct dw_edma_chan		*chan;
	struct dw_edma_burst		*burst;		/* head of bursts list */

	u32				bursts_alloc;	/* count of bursts in this chunk */

	u8				cb;		/* Cycle Bit value for this chunk's descriptors */
	struct dw_edma_region		ll_region;	/* points to the channel's LL SRAM region */
};

/*
 * Top-level dmaengine descriptor for one transfer request (e.g., one
 * dmaengine_prep_slave_sg call). Contains a list of chunks that together
 * cover all bursts of the transfer. Embeds virt_dma_desc for vchan integration.
 */
struct dw_edma_desc {
	struct virt_dma_desc		vd;
	struct dw_edma_chan		*chan;
	struct dw_edma_chunk		*chunk;		/* head of chunks list */

	u32				chunks_alloc;	/* remaining chunks not yet sent to HW */

	u32				alloc_sz;	/* total bytes requested by client */
	u32				xfer_sz;	/* bytes transferred so far */
};

/*
 * Per-channel runtime state.
 *
 * One instance per dmaengine channel — there are (wr_ch_cnt + rd_ch_cnt)
 * of these. Embeds virt_dma_chan for vchan framework integration.
 */
struct dw_edma_chan {
	struct virt_dma_chan		vc;		/* [shared] vchan integration */
	struct dw_edma			*dw;		/* [shared] back-pointer to IP instance */
	int				id;		/* [shared] channel index in direction */
	enum dw_edma_dir		dir;		/* [shared] WRITE or READ */

	u32				ll_max;		/* [shared] max bursts that fit in this channel's LL region */

	struct msi_msg			msi;		/* [shared] MSI address+data assigned to this channel */

	enum dw_edma_request		request;	/* [shared] pending stop/pause request */
	enum dw_edma_status		status;		/* [shared] software-visible state */
	u8				configured;	/* [shared] device_config() has been called */

	struct dma_slave_config		config;		/* [shared] slave config from client */
	bool				non_ll;		/* [HDMA only] non-LL mode flag — eDMA always uses LL */
};

/*
 * Per-IRQ-vector context. When multiple IRQ vectors are allocated, channels
 * are distributed across them; wr_mask/rd_mask are bitmasks of which channels
 * this particular vector serves. Used by handle_int to know which channels
 * to demux when its IRQ fires.
 */
struct dw_edma_irq {
	struct msi_msg                  msi;		/* MSI message for this vector */
	u32				wr_mask;	/* bitmask of write channels owned by this vector */
	u32				rd_mask;	/* bitmask of read channels owned by this vector */
	struct dw_edma			*dw;
};

/*
 * Top-level eDMA/HDMA IP instance. One per dw_edma_chip after probe.
 * Owns all channels, IRQ vectors, the dma_device registered with dmaengine,
 * and the vtable pointer to the HW-specific ops (eDMA-v0 or HDMA-v0).
 */
struct dw_edma {
	char				name[32];

	struct dma_device		dma;		/* [shared] registered with dmaengine subsystem */

	u16				wr_ch_cnt;	/* [shared] actual write channel count for this IP */
	u16				rd_ch_cnt;	/* [shared] actual read channel count */

	struct dw_edma_irq		*irq;		/* [shared] array of nr_irqs IRQ vector contexts */
	int				nr_irqs;	/* [shared] IRQ vectors actually allocated */

	struct dw_edma_chan		*chan;		/* [shared] array of (wr_ch_cnt + rd_ch_cnt) channels */

	raw_spinlock_t			lock;		/* [eDMA only] legacy-engine register access lock */

	struct dw_edma_chip             *chip;		/* [shared] back-pointer to chip-level config */

	const struct dw_edma_core_ops	*core;		/* [shared] HW-specific vtable (eDMA-v0 or HDMA-v0) */
};

/* Done/abort handler signature used by handle_int to dispatch back to the core. */
typedef void (*dw_edma_handler_t)(struct dw_edma_chan *);

/*
 * Vtable bridging IP-agnostic core to HW-specific implementation.
 * Set by dw_edma_v0_core_register() (legacy eDMA) or
 *        dw_hdma_v0_core_register() (HDMA) during probe.
 */
struct dw_edma_core_ops {
	void (*off)(struct dw_edma *dw);				/* [shared] disable all channels */
	u16 (*ch_count)(struct dw_edma *dw, enum dw_edma_dir dir);	/* [shared] report HW channel count */
	enum dma_status (*ch_status)(struct dw_edma_chan *chan);	/* [shared] runtime status of channel */
	irqreturn_t (*handle_int)(struct dw_edma_irq *dw_irq, enum dw_edma_dir dir,
				  dw_edma_handler_t done, dw_edma_handler_t abort);
								/* [shared] ISR helper — demux + dispatch */
	void (*start)(struct dw_edma_chunk *chunk, bool first);		/* [shared] program HW for a chunk */
	void (*ch_config)(struct dw_edma_chan *chan);			/* [shared] one-time per-channel HW config */
	void (*debugfs_on)(struct dw_edma *dw);				/* [shared] attach debugfs entries */
	void (*ack_emulated_irq)(struct dw_edma *dw);			/* [eDMA only] clear emulated-doorbell IRQ
									 *   (HDMA: NULL — not implemented) */
	resource_size_t (*db_offset)(struct dw_edma *dw);		/* [shared] doorbell BAR offset for emul-IRQ
									 *   (HDMA returns ~0 sentinel) */
};

/* Scatter-gather transfer parameters (one of three union members in dw_edma_transfer). */
struct dw_edma_sg {
	struct scatterlist		*sgl;
	unsigned int			len;
};

/* Cyclic transfer parameters — single buffer repeatedly filled. */
struct dw_edma_cyclic {
	dma_addr_t			paddr;
	size_t				len;
	size_t				cnt;
};

/*
 * Transfer request passed to dw_edma_device_transfer(). Union dispatch on
 * `type` selects which transfer-specific parameters apply.
 */
struct dw_edma_transfer {
	struct dma_chan			*dchan;
	union dw_edma_xfer {
		struct dw_edma_sg		sg;
		struct dw_edma_cyclic		cyclic;
		struct dma_interleaved_template *il;
	} xfer;
	enum dma_transfer_direction	direction;
	unsigned long			flags;
	enum dw_edma_xfer_type		type;
};

/* Recover the dw_edma_chan that embeds the given virt_dma_chan. */
static inline
struct dw_edma_chan *vc2dw_edma_chan(struct virt_dma_chan *vc)
{
	return container_of(vc, struct dw_edma_chan, vc);
}

/* Recover the dw_edma_chan from the dmaengine-facing dma_chan handle. */
static inline
struct dw_edma_chan *dchan2dw_edma_chan(struct dma_chan *dchan)
{
	return vc2dw_edma_chan(to_virt_chan(dchan));
}

/*
 * Below are inline trampolines that dispatch core->* vtable calls.
 * They exist so callers can write dw_edma_core_foo(dw, ...) without
 * caring whether the underlying IP is eDMA-v0 or HDMA-v0.
 */

/* Disable all channels (mask interrupts and clear CH_EN). Called at teardown. */
static inline
void dw_edma_core_off(struct dw_edma *dw)
{
	dw->core->off(dw);
}

/* Discover the HW's actual channel count for the given direction. */
static inline
u16 dw_edma_core_ch_count(struct dw_edma *dw, enum dw_edma_dir dir)
{
	return dw->core->ch_count(dw, dir);
}

/* Read the channel's runtime STATUS register and return dmaengine status. */
static inline
enum dma_status dw_edma_core_ch_status(struct dw_edma_chan *chan)
{
	return chan->dw->core->ch_status(chan);
}

/*
 * Top-level ISR helper. Called from the IRQ thread; reads each owned
 * channel's INT_STATUS, demuxes stop/abort, and dispatches to the supplied
 * done/abort callbacks (dw_edma_done_interrupt / dw_edma_abort_interrupt).
 */
static inline irqreturn_t
dw_edma_core_handle_int(struct dw_edma_irq *dw_irq, enum dw_edma_dir dir,
			dw_edma_handler_t done, dw_edma_handler_t abort)
{
	return dw_irq->dw->core->handle_int(dw_irq, dir, done, abort);
}

/*
 * Program the channel with one chunk's descriptors and ring the doorbell.
 * `first` indicates whether this is the initial start (do full channel
 * configuration) or a subsequent refill (just descriptors + doorbell).
 */
static inline
void dw_edma_core_start(struct dw_edma *dw, struct dw_edma_chunk *chunk, bool first)
{
	dw->core->start(chunk, first);
}

/*
 * Apply one-time per-channel HW config (MSI addresses, etc.). Called once
 * per channel during dmaengine setup, before any transfer is started.
 */
static inline
void dw_edma_core_ch_config(struct dw_edma_chan *chan)
{
	chan->dw->core->ch_config(chan);
}

/* Attach debugfs entries for this IP instance. */
static inline
void dw_edma_core_debugfs_on(struct dw_edma *dw)
{
	dw->core->debugfs_on(dw);
}

/*
 * Acknowledge an emulated-doorbell IRQ. Used in setups where a remote
 * doorbell write substitutes for a real MSI. Returns -EOPNOTSUPP if the
 * HW-specific layer doesn't support emulation.
 */
static inline int dw_edma_core_ack_emulated_irq(struct dw_edma *dw)
{
	if (!dw->core->ack_emulated_irq)
		return -EOPNOTSUPP;

	dw->core->ack_emulated_irq(dw);
	return 0;
}

/* Doorbell BAR offset used by the emulated-IRQ glue. */
static inline resource_size_t
dw_edma_core_db_offset(struct dw_edma *dw)
{
	return dw->core->db_offset(dw);
}

#endif /* _DW_EDMA_CORE_H */
