/*
 * Copyright (c) 2025 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <soc.h>
#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/irq.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/ethernet.h>
#include <ethernet/eth_stats.h>
#include "eth_renesas_ra_rmac.h"
#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
#include "eth_renesas_ra_rmac_shaper.h"
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/net/phy.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>
#include "r_rmac.h"
#include "r_layer3_switch.h"
#include "eth.h"

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
#include <zephyr/drivers/ptp_clock.h>
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

LOG_MODULE_REGISTER(eth_renesas_ra, CONFIG_ETHERNET_LOG_LEVEL);

/* At this time , HAL only support single descriptor, set fixed buffer length */
#define ETH_BUF_SIZE (1536)

#if defined(CONFIG_NOCACHE_MEMORY)
#define __eth_renesas_desc __nocache __aligned(32)
#define __eth_renesas_buf  __nocache __aligned(32)
#else /* CONFIG_NOCACHE_MEMORY */
#define __eth_renesas_desc
#define __eth_renesas_buf
#endif /* CONFIG_NOCACHE_MEMORY */

#define ETHPHYCLK_25MHZ MHZ(25)
#define ETHPHYCLK_50MHZ MHZ(50)

#define NET_BUF_TIMEOUT K_MSEC(100)
#define RMAC_TX_TIMEOUT K_MSEC(1)
/* Wait for FSP to finish with a TX buffer, a shaped traffic class can hold them for long */
#define RMAC_TX_BUF_TIMEOUT K_MSEC(100)

/* ETHA TX queues, one per IPV, sharing 512 descriptors */
#define ETH_ETHA_QUEUE_NUM BSP_FEATURE_ESWM_ETHA_IPV_QUEUE_NUM

/* Switch frame buffer slot size in byte, shared by TX, RX and every port */
#define ETH_SWITCH_SLOT_SIZE (128U)

BUILD_ASSERT(ETH_BUF_SIZE >= RMAC_SEND_BUFFER_SIZE_WITH_CTRL_TAG,
	     "TX buffers must hold the FSP send control tag");

/* Error events counted in the Ethernet statistics, see eth_renesas_ra_stats_update() */
#define ETH_STATS_RX_ALLOC_FAILED BIT(0)
#define ETH_STATS_TX_DROPPED      BIT(1)

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
/* TX timestamp queue length, including the LINKFIX descriptor */
#define ETH_TS_QUEUE_LEN (16U)

/* The max number of TX frame waiting for Timestamp */
#define ETH_TS_PENDING_NUM (8U)

/* FSP builds the TSUN from a 6-bit sequence number and the port in bits 7:6 */
#define ETH_TS_TSUN_SEQ_MASK (0x3FU)
#define ETH_TS_TSUN_PORT_POS (6U)

/* Descriptor DIE bit: writing back the descriptor raises the TSDI interrupt */
#define ETH_TS_DESC_DIE_ENABLE (1U)
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

struct eswm_renesas_ra_data {
	layer3_switch_instance_ctrl_t *fsp_ctrl;
	ether_switch_cfg_t *fsp_cfg;
};

struct eswm_renesas_ra_config {
	const struct device *gwcaclk_dev;
	const struct device *pclk_dev;
	const struct device *eswclk_dev;
	const struct device *eswphyclk_dev;
	const struct device *ethphyclk_dev;
	struct clock_control_ra_subsys_cfg pclk_subsys;
	struct clock_control_ra_subsys_cfg ethphyclk_subsys;
	const bool ethphyclk_enable;
	const struct pinctrl_dev_config *pin_cfg;
	void (*en_irq)(void);
};

struct eth_renesas_ra_buf_header {
	uint8_t *buf;
};

struct eth_renesas_ra_data {
	struct net_if *iface;
	uint8_t mac_addr[NET_ETH_ADDR_LEN];
	/* DMA buffer header */
	struct eth_renesas_ra_buf_header *tx_buf_header;
	uint8_t tx_buf_idx;
	uint8_t tx_buf_num;
	struct k_thread rx_thread;

	K_KERNEL_STACK_MEMBER(rx_thread_stack, CONFIG_ETH_RENESAS_RA_RX_THREAD_STACK_SIZE);
	struct k_sem rx_sem;
	/* Serializes TX, one TX thread per traffic class can send */
	struct k_mutex tx_lock;
	/*
	 * Zero-copy: counts the TX buffers FSP does not hold. FSP returns them in the order they
	 * were written, so the next buffer in turn is free when the count is not zero.
	 * Copy mode: signals that FSP freed one of its own TX buffers.
	 */
	struct k_sem tx_free_sem;
#if !defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	/* FSP copies frames from and to these buffers */
	uint8_t tx_copy_buf[ETH_BUF_SIZE];
	uint8_t rx_copy_buf[ETH_BUF_SIZE];
#endif /* !CONFIG_ETH_RENESAS_RA_ZEROCOPY */
#if defined(CONFIG_ETH_RENESAS_RA_USE_HW_WRITEBACK)
	struct k_sem tx_sem;
#endif
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	struct net_stats_eth stats;
#endif
	rmac_instance_ctrl_t fsp_ctrl;
	ether_cfg_t fsp_cfg;
	ether_callback_args_t fsp_cb;
	bool phy_link_up;
	/* Serializes link changes, RX filter changes and shaper changes */
	struct k_mutex link_lock;
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	rmac_timestamp_t rx_timestamp;
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	struct eth_renesas_ra_shaper shaper;
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */
};

struct eth_renesas_ra_config {
	struct net_eth_mac_config mcfg;
	uint8_t phy_conn_type;
	const struct pinctrl_dev_config *pin_cfg;
	const struct device *phy_dev;
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	const struct device *ptp_clock;
	/* gPTP timer number of ptp_clock */
	uint8_t ptp_timer;
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
#if defined(CONFIG_ETH_RENESAS_RA_QBU)
	void (*easi_irq_init)(void);
#endif /* CONFIG_ETH_RENESAS_RA_QBU */
};

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
/* TX timestamp descriptors per gPTP timer, shared by the ports using that timer */
static layer3_switch_ts_reception_process_descriptor_t
	eth_ts_desc_array[BSP_FEATURE_ESWM_GPTP_TIMER_NUM][ETH_TS_QUEUE_LEN] __eth_renesas_desc;

BUILD_ASSERT((sizeof(eth_ts_desc_array[0]) % 32U) == 0U,
	     "TX timestamp queue size must be a multiple of 32 bytes");

/* FSP takes the TX timestamp queue of each gPTP timer from the ESWM configuration */
static layer3_switch_descriptor_queue_cfg_t eth_ts_queue_cfg[] = {
	{.array_length = ETH_TS_QUEUE_LEN, .p_ts_descriptor_array = eth_ts_desc_array[0]},
	{.array_length = ETH_TS_QUEUE_LEN, .p_ts_descriptor_array = eth_ts_desc_array[1]},
};

BUILD_ASSERT(ARRAY_SIZE(eth_ts_queue_cfg) == BSP_FEATURE_ESWM_GPTP_TIMER_NUM,
	     "one TX timestamp queue per gPTP timer");

BUILD_ASSERT(BSP_FEATURE_ESWM_GPTP_TIMER_NUM == 2, "TSDI interrupts are set up for 2 timers");

struct eth_ts_pending {
	/* point to tx packet that need timestamp, NULL if free */
	struct net_pkt *pkt;
	/* After this the timestamp is lost, and the packet is released */
	uint32_t deadline;
	uint8_t port;
	uint8_t tsun;
};

struct eth_ts_ring {
	struct k_spinlock lock;
	struct k_work_delayable work;
	struct eth_ts_pending pending[ETH_TS_PENDING_NUM];
	const struct device *ptp_clock;
	IRQn_Type irq;
	uint8_t timer;
};

static struct eth_ts_ring eth_ts_rings[BSP_FEATURE_ESWM_GPTP_TIMER_NUM];
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
static void eth_renesas_ra_tx_timestamp_release_port(const struct device *dev);
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

extern void layer3_switch_gwdi_isr(void);
extern void rmac_init_buffers(rmac_instance_ctrl_t *const p_instance_ctrl);
extern void rmac_init_descriptors(rmac_instance_ctrl_t *const p_instance_ctrl);
extern void rmac_configure_reception_filter(rmac_instance_ctrl_t const *const p_instance_ctrl);
extern void r_rmac_disable_reception(rmac_instance_ctrl_t *p_instance_ctrl);
extern fsp_err_t rmac_do_link(rmac_instance_ctrl_t *const p_instance_ctrl,
			      const layer3_switch_magic_packet_detection_t mode);

/* MRAFC bits that FSP sets for promiscuous reception only */
#define ETH_MRAFC_PROMISC_ONLY                                                                     \
	(R_RMAC0_MRAFC_UCENE_Msk | R_RMAC0_MRAFC_UCENP_Msk | R_RMAC0_MRAFC_BCACE_Msk |             \
	 R_RMAC0_MRAFC_BCACP_Msk | R_RMAC0_MRAFC_NDAREE_Msk | R_RMAC0_MRAFC_NDAREP_Msk |           \
	 R_RMAC0_MRAFC_SDSFREE_Msk | R_RMAC0_MRAFC_SDSFREP_Msk | R_RMAC0_MRAFC_NSAREE_Msk |        \
	 R_RMAC0_MRAFC_NSAREP_Msk)

static void eth_renesas_ra_rx_filter_set(struct eth_renesas_ra_data *data)
{
	/* FSP leaves the promiscuous bits set when promiscuous mode is off, clear them */
	if (data->fsp_cfg.promiscuous == ETHER_PROMISCUOUS_DISABLE) {
		data->fsp_ctrl.p_reg_rmac->MRAFC &= ~ETH_MRAFC_PROMISC_ONLY;
	}

	rmac_configure_reception_filter(&data->fsp_ctrl);
}

static void eth_renesas_ra_etha_config(const struct device *dev, enum phy_link_speed speed)
{
	struct eth_renesas_ra_data *data = dev->data;
	R_ETHA0_Type *etha = r_rmac_etha_reg(data->fsp_cfg.channel);

	for (uint8_t q = 0U; q < ETH_ETHA_QUEUE_NUM; q++) {
		/* Queue depths reset to 0, a frame for a full queue is dropped */
		(&etha->EATDQDC0)[q] = CONFIG_ETH_RENESAS_RA_ETHA_QUEUE_DEPTH;
		/* The largest frame the driver sends, TAS keeps gates open long enough for it */
		(&etha->EATMFSC0)[q] = ETH_BUF_SIZE;
	}

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	eth_renesas_ra_shaper_link_config(&data->shaper, speed);
#else
	ARG_UNUSED(speed);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */
}

static void eth_renesas_ra_tx_buf_reset(struct eth_renesas_ra_data *data)
{
	k_sem_reset(&data->tx_free_sem);

#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	for (uint8_t i = 0U; i < data->tx_buf_num; i++) {
		k_sem_give(&data->tx_free_sem);
	}
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */
}

/* Returns the buffer for the next TX frame, NULL when FSP holds all of them */
static uint8_t *eth_renesas_ra_tx_buf_get(struct eth_renesas_ra_data *data)
{
#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	if (k_sem_take(&data->tx_free_sem, RMAC_TX_BUF_TIMEOUT) != 0) {
		return NULL;
	}

	return data->tx_buf_header[data->tx_buf_idx].buf;
#else
	return data->tx_copy_buf;
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */
}

/* After a TX attempt: a written buffer stays with FSP until it is sent, others are free again */
static void eth_renesas_ra_tx_buf_put(struct eth_renesas_ra_data *data, bool written)
{
#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	if (written) {
		data->tx_buf_idx = (data->tx_buf_idx + 1U) % data->tx_buf_num;
	} else {
		k_sem_give(&data->tx_free_sem);
	}
#else
	ARG_UNUSED(data);
	ARG_UNUSED(written);
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */
}

/* From the TX complete interrupt, after FSP has reclaimed the sent descriptors */
static void eth_renesas_ra_tx_buf_reclaim(struct eth_renesas_ra_data *data)
{
#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	uint8_t *sent_buf;

	/* Each sent buffer holds an FSP buffer node until it is returned here */
	while (R_RMAC_TxStatusGet(&data->fsp_ctrl, &sent_buf) == FSP_SUCCESS) {
		__ASSERT(k_sem_count_get(&data->tx_free_sem) < data->tx_buf_num,
			 "TX buffer returned twice");
		k_sem_give(&data->tx_free_sem);
	}
#else
	/* FSP put its sent buffers back on its free list */
	k_sem_give(&data->tx_free_sem);
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */
}

/* Hands the frame in tx_buf to FSP */
static fsp_err_t eth_renesas_ra_tx_write(struct eth_renesas_ra_data *data, uint8_t *tx_buf,
					 uint32_t len)
{
	fsp_err_t fsp_err = R_RMAC_Write(&data->fsp_ctrl, tx_buf, len);

#if !defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	/* FSP has no free buffer to copy the frame into, wait until it sent one */
	while ((fsp_err == FSP_ERR_ETHER_ERROR_TRANSMIT_BUFFER_FULL) &&
	       (k_sem_take(&data->tx_free_sem, RMAC_TX_BUF_TIMEOUT) == 0)) {
		fsp_err = R_RMAC_Write(&data->fsp_ctrl, tx_buf, len);
	}
#endif /* !CONFIG_ETH_RENESAS_RA_ZEROCOPY */

	return fsp_err;
}

static void eth_renesas_ra_link_change(const struct device *dev, struct phy_link_state *state)
{
	struct eth_renesas_ra_data *data = dev->data;
	fsp_err_t fsp_err = FSP_SUCCESS;

	if (!state->is_up) {
		if (data->phy_link_up == true) {
			/* phy state change from up to down */
			r_rmac_disable_reception(&data->fsp_ctrl);
			data->phy_link_up = false;

			data->fsp_ctrl.link_establish_status = ETHER_LINK_ESTABLISH_STATUS_DOWN;

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
			eth_renesas_ra_tx_timestamp_release_port(dev);
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
			eth_renesas_ra_shaper_link_down(&data->shaper);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

			net_eth_carrier_off(data->iface);
		}
		return;
	}

	data->fsp_ctrl.link_establish_status = ETHER_LINK_ESTABLISH_STATUS_UP;

	/* Change ETHA to config mode */
	r_rmac_phy_set_operation_mode(data->fsp_cfg.channel, RENESAS_RA_ETHA_DISABLE_MODE);
	r_rmac_phy_set_operation_mode(data->fsp_cfg.channel, RENESAS_RA_ETHA_CONFIG_MODE);

	switch (state->speed) {
	case LINK_HALF_10BASE:
		__fallthrough;
	case LINK_FULL_10BASE:
		data->fsp_ctrl.p_reg_rmac->MPIC_b.LSC = RENESAS_RA_MPIC_LSC_10;
		break;
	case LINK_HALF_100BASE:
		__fallthrough;
	case LINK_FULL_100BASE:
		data->fsp_ctrl.p_reg_rmac->MPIC_b.LSC = RENESAS_RA_MPIC_LSC_100;
		break;
	case LINK_HALF_1000BASE:
		__fallthrough;
	case LINK_FULL_1000BASE:
		data->fsp_ctrl.p_reg_rmac->MPIC_b.LSC = RENESAS_RA_MPIC_LSC_1000;
		break;
	default:
		LOG_DBG("Phy link speed is not supported");
		break;
	}

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	/* RX timestamp timer, MTRC is only writable in CONFIG mode */
	data->fsp_ctrl.p_reg_rmac->MTRC_b.DTN =
		((const struct eth_renesas_ra_config *)dev->config)->ptp_timer;
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	eth_renesas_ra_etha_config(dev, state->speed);

	/* Change ETHA to operate mode */
	r_rmac_phy_set_operation_mode(data->fsp_cfg.channel, RENESAS_RA_ETHA_DISABLE_MODE);
	r_rmac_phy_set_operation_mode(data->fsp_cfg.channel, RENESAS_RA_ETHA_OPERATION_MODE);

	/* FSP drops the TX buffers it still held, so all of them are free again */
	(void)k_mutex_lock(&data->tx_lock, K_FOREVER);
	rmac_init_buffers(&data->fsp_ctrl);
	rmac_init_descriptors(&data->fsp_ctrl);
	eth_renesas_ra_tx_buf_reset(data);
	(void)k_mutex_unlock(&data->tx_lock);
	eth_renesas_ra_rx_filter_set(data);

	fsp_err = rmac_do_link(&data->fsp_ctrl, LAYER3_SWITCH_MAGIC_PACKET_DETECTION_DISABLE);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("Link MAC failed, err=%d", fsp_err);
		return;
	}

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	/* The shapers depend on the link speed */
	eth_renesas_ra_shaper_link_up(&data->shaper);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

	net_eth_carrier_on(data->iface);
	data->phy_link_up = true;
}

static void phy_link_cb(const struct device *phy_dev, struct phy_link_state *state, void *eth_dev)
{
	const struct device *dev = eth_dev;
	struct eth_renesas_ra_data *data = dev->data;

	ARG_UNUSED(phy_dev);

	(void)k_mutex_lock(&data->link_lock, K_FOREVER);
	eth_renesas_ra_link_change(dev, state);
	(void)k_mutex_unlock(&data->link_lock);
}

static void eth_rmac_cb(ether_callback_args_t *args)
{
	struct device *eth_dev = (struct device *)args->p_context;
	struct eth_renesas_ra_data *data = eth_dev->data;

	switch (args->event) {
	case ETHER_EVENT_TX_COMPLETE:
		eth_renesas_ra_tx_buf_reclaim(data);
#if defined(CONFIG_ETH_RENESAS_RA_USE_HW_WRITEBACK)
		/* tx frame written */
		k_sem_give(&data->tx_sem);
#endif
		break;
	case ETHER_EVENT_RX_MESSAGE_LOST:
	case ETHER_EVENT_RX_COMPLETE:
		/* new rx frame is ready to read */
		k_sem_give(&data->rx_sem);
		break;
	default:
		break;
	}
}

static void eth_switch_cb(ether_switch_callback_args_t *args)
{
	/* Do nothing */
	ARG_UNUSED(args);
}

static void phy_type_setting(const struct device *dev)
{
	struct eth_renesas_ra_data *data = dev->data;
	const struct eth_renesas_ra_config *config = dev->config;
	volatile uint32_t *p_miicr_register;

	/* Configure pins for MII or RMII. Set PHYMODE0 if MII is selected. */
	R_PMISC->PFENET = (uint8_t)((0 == config->phy_conn_type)
				    << (R_PMISC_PFENET_PHYMODE0_Pos + data->fsp_cfg.channel));

	/* Get pointer to a MIICRn register. */
	p_miicr_register = &(R_ESWM->MIICR0) + data->fsp_cfg.channel;

	/* Configure ESWM as MII, RMII, or RGMII. */
	switch (config->phy_conn_type) {
	case 1: /* RMII */
		*p_miicr_register = 2;
		break;

	case 3: /* RGMII */
		*p_miicr_register = (R_ESWM_MIICR0_TXCIDE_Msk | 1);

		/* Enable TXC generation.  */
		R_ESWM->MIIRR =
			R_ESWM->MIIRR | (1 << (R_ESWM_MIIRR_RGRST_Pos + data->fsp_cfg.channel));
		break;

	default:
		/* MII or GMII. */
		*p_miicr_register = 0;
		break;
	}
}

void eth_renesas_ra_link_lock(const struct device *dev)
{
	struct eth_renesas_ra_data *data = dev->data;

	(void)k_mutex_lock(&data->link_lock, K_FOREVER);
}

void eth_renesas_ra_link_unlock(const struct device *dev)
{
	struct eth_renesas_ra_data *data = dev->data;

	(void)k_mutex_unlock(&data->link_lock);
}

static enum ethernet_hw_caps eth_renesas_ra_get_capabilities(const struct device *dev,
							     struct net_if *iface __unused)
{
	enum ethernet_hw_caps caps = ETHERNET_LINK_10BASE | ETHERNET_LINK_100BASE |
				     ETHERNET_LINK_1000BASE | ETHERNET_HW_VLAN;

	if (IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE)) {
		caps |= ETHERNET_PROMISC_MODE;
	}

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	caps |= eth_renesas_ra_shaper_caps_get(&((struct eth_renesas_ra_data *)dev->data)->shaper);
#else
	ARG_UNUSED(dev);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

	return caps;
}

static int eth_renesas_ra_set_config(const struct device *dev, struct net_if *iface __unused,
				     enum ethernet_config_type type,
				     const struct ethernet_config *config)
{
	struct eth_renesas_ra_data *data = dev->data;

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	int ret;

	(void)k_mutex_lock(&data->link_lock, K_FOREVER);
	ret = eth_renesas_ra_shaper_set_config(&data->shaper, type, config);
	(void)k_mutex_unlock(&data->link_lock);

	if (ret != -ENOTSUP) {
		return ret;
	}
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

	if (!IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE) ||
	    (type != ETHERNET_CONFIG_TYPE_PROMISC_MODE)) {
		return -ENOTSUP;
	}

	(void)k_mutex_lock(&data->link_lock, K_FOREVER);

	data->fsp_cfg.promiscuous =
		config->promisc_mode ? ETHER_PROMISCUOUS_ENABLE : ETHER_PROMISCUOUS_DISABLE;

	if (data->phy_link_up) {
		eth_renesas_ra_rx_filter_set(data);
	}

	(void)k_mutex_unlock(&data->link_lock);

	return 0;
}

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
static int eth_renesas_ra_get_config(const struct device *dev, struct net_if *iface __unused,
				     enum ethernet_config_type type, struct ethernet_config *config)
{
	struct eth_renesas_ra_data *data = dev->data;
	int ret;

	(void)k_mutex_lock(&data->link_lock, K_FOREVER);
	ret = eth_renesas_ra_shaper_get_config(&data->shaper, type, config);
	(void)k_mutex_unlock(&data->link_lock);

	return ret;
}
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
static const struct device *eth_renesas_ra_get_ptp_dev(const struct device *dev,
							 struct net_if *iface __unused)
{
	const struct eth_renesas_ra_config *config = dev->config;

	return config->ptp_clock;
}

/* The timestamp has only the lower 32 bits of seconds, take the upper bits from now */
static void eth_renesas_ra_ptp_time(const rmac_timestamp_t *ts, const struct net_ptp_time *now,
				    struct net_ptp_time *tm)
{
	uint64_t second = (now->second & ~(uint64_t)UINT32_MAX) | ts->sec_lower;

	if ((second > now->second) && (second > UINT32_MAX)) {
		second -= (uint64_t)UINT32_MAX + 1U;
	}

	tm->second = second;
	tm->nanosecond = ts->ns;
}

static void eth_renesas_ra_timestamp_rx_pkt(const struct device *dev, struct net_pkt *pkt)
{
	const struct eth_renesas_ra_config *config = dev->config;
	struct eth_renesas_ra_data *data = dev->data;
	const rmac_timestamp_t *ts = &data->rx_timestamp;
	struct net_ptp_time now;
	struct net_ptp_time tm;

	/* FSP returns 0 when the descriptor has no valid timestamp */
	if ((config->ptp_clock == NULL) || ((ts->sec_lower == 0U) && (ts->ns == 0U))) {
		return;
	}

	if (ptp_clock_get(config->ptp_clock, &now) != 0) {
		return;
	}

	eth_renesas_ra_ptp_time(ts, &now, &tm);
	net_pkt_set_timestamp(pkt, &tm);
	net_pkt_set_rx_timestamping(pkt, true);
}

/* Passes the TX timestamp of pkt to the network stack */
static void eth_renesas_ra_tx_timestamp_deliver(const struct device *ptp_clock,
						struct net_pkt *pkt, const rmac_timestamp_t *ts)
{
	struct net_ptp_time now;
	struct net_ptp_time tm;

	if (ptp_clock_get(ptp_clock, &now) != 0) {
		return;
	}

	eth_renesas_ra_ptp_time(ts, &now, &tm);
	net_pkt_set_timestamp(pkt, &tm);
	net_if_add_tx_timestamp(pkt);
}

/*
 * TX timestamps
 *
 * send() registers a frame as pending before writing it. When the frame leaves the port, the
 * TSDI interrupt runs a work item that process timestamp queue, passes it up and
 * frees the descriptor. The same work item runs at the earliest deadline and releases the frames
 * whose timestamp is lost
 */

static inline bool eth_ts_is_expired(uint32_t deadline, uint32_t now)
{
	return (int32_t)(now - deadline) >= 0;
}


/*
 * Picks the slot for a new frame. In order of preference:
 * - the entry with the same port and TSUN: TSUN wrapped around, that frame is stale
 * - a free slot
 * - an entry past its deadline
 * Returns NULL when every slot holds a frame within its deadline.
 */
static struct eth_ts_pending *eth_ts_pending_alloc(struct eth_ts_ring *ring, uint8_t port,
						   uint8_t tsun, uint32_t now)
{
	struct eth_ts_pending *free_slot = NULL;
	struct eth_ts_pending *expired = NULL;

	for (size_t i = 0U; i < ETH_TS_PENDING_NUM; i++) {
		struct eth_ts_pending *p = &ring->pending[i];

		if (p->pkt == NULL) {
			if (free_slot == NULL) {
				free_slot = p;
			}
		} else if ((p->port == port) && (p->tsun == tsun)) {
			return p;
		} else if ((expired == NULL) && eth_ts_is_expired(p->deadline, now)) {
			expired = p;
		}
	}

	return (free_slot != NULL) ? free_slot : expired;
}

static void eth_ts_desc_free(layer3_switch_ts_reception_process_descriptor_t *desc)
{
  /* DIE is set again, in case the hardware write-back cleared it */
	desc->ts_reception_descriptor_basic.die = ETH_TS_DESC_DIE_ENABLE;
	desc->ts_reception_descriptor_basic.dt = LAYER3_SWITCH_DESCRIPTOR_TYPE_FEMPTY_ND;
}

/* Find a tx frame waiting for timestamp that match param */
static struct net_pkt *eth_ts_get_pending_ts_tx(struct eth_ts_ring *ring, uint8_t port, uint8_t tsun)
{
	struct net_pkt *pkt = NULL;
	k_spinlock_key_t key;

	key = k_spin_lock(&ring->lock);

	for (size_t i = 0U; i < ETH_TS_PENDING_NUM; i++) {
		struct eth_ts_pending *p = &ring->pending[i];

		if ((p->pkt != NULL) && (p->port == port) && (p->tsun == tsun)) {
			pkt = p->pkt;
			p->pkt = NULL;
			break;
		}
	}

	k_spin_unlock(&ring->lock, key);

	return pkt;
}

static void eth_ts_ring_process(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct eth_ts_ring *ring = CONTAINER_OF(dwork, struct eth_ts_ring, work);
	layer3_switch_ts_reception_process_descriptor_t *desc = eth_ts_desc_array[ring->timer];
	int32_t next = INT32_MAX;
	k_spinlock_key_t key;
	uint32_t now;

	/* Skip the last one, it is the LINKFIX. */
	for (size_t i = 0U; i < (ETH_TS_QUEUE_LEN - 1U); i++) {
		struct st_ts_reception_descriptor_result *res =
			&desc[i].ts_reception_descriptor_result;
		rmac_timestamp_t ts = {0};
		struct net_pkt *pkt;
		uint8_t tsun;

		if (res->dt == LAYER3_SWITCH_DESCRIPTOR_TYPE_FEMPTY_ND) {
			continue;
		}

		ts.sec_lower = res->tss;
		ts.ns = res->tsns;
		tsun = res->tsun;
		pkt = eth_ts_get_pending_ts_tx(ring, res->dpn, tsun);
		eth_ts_desc_free(&desc[i]);

		if (pkt != NULL) {
			eth_renesas_ra_tx_timestamp_deliver(ring->ptp_clock, pkt, &ts);
			net_pkt_unref(pkt);
		} else {
			/* Its frame was released at the deadline */
			LOG_DBG("Dropped late TX timestamp, tsun %u", tsun);
		}
	}

	/* Release the frames past their deadline, then run again at the next deadline */
	now = (uint32_t)k_uptime_ticks();
	key = k_spin_lock(&ring->lock);

	for (size_t i = 0U; i < ETH_TS_PENDING_NUM; i++) {
		struct eth_ts_pending *p = &ring->pending[i];

		if (p->pkt == NULL) {
			continue;
		}

		if (eth_ts_is_expired(p->deadline, now)) {
			LOG_DBG("No TX timestamp for pkt %p", p->pkt);
			net_pkt_unref(p->pkt);
			p->pkt = NULL;
		} else {
			next = MIN(next, (int32_t)(p->deadline - now));
		}
	}

	k_spin_unlock(&ring->lock, key);

	if (next != INT32_MAX) {
		(void)k_work_reschedule(&ring->work, K_TICKS(next));
	}
}

static void __maybe_unused eth_ts_isr(const void *arg)
{
	struct eth_ts_ring *ring = &eth_ts_rings[(uintptr_t)arg];

	R_GWCA0->GWTSDIS = BIT(ring->timer);
	R_BSP_IrqStatusClear(ring->irq);

	/* Run now, before any deadline the work is scheduled for */
	(void)k_work_reschedule(&ring->work, K_NO_WAIT);
}

static void eth_ts_ring_init(uint8_t timer)
{
	eth_ts_rings[timer].timer = timer;
	k_work_init_delayable(&eth_ts_rings[timer].work, eth_ts_ring_process);
}

/* At init, after R_RMAC_Open() set up the timestamp queue */
static void eth_renesas_ra_tx_timestamp_init(const struct device *dev)
{
	const struct eth_renesas_ra_config *config = dev->config;

	if (config->ptp_clock == NULL) {
		return;
	}

	eth_ts_rings[config->ptp_timer].ptp_clock = config->ptp_clock;
	R_GWCA0->GWTSDIE |= BIT(config->ptp_timer);
}

/*
 * Before pkt is written: sets *tx_ts when a TX timestamp is requested for pkt, and registers pkt
 * in the pending table, so that its timestamp cannot arrive first. Returns -ENOBUFS when no slot
 * is free.
 */
static int eth_renesas_ra_tx_timestamp_start(const struct device *dev, struct net_pkt *pkt,
					     bool *tx_ts)
{
	const struct eth_renesas_ra_config *config = dev->config;
	struct eth_renesas_ra_data *data = dev->data;

	*tx_ts = false;

	if ((config->ptp_clock == NULL) || !net_pkt_is_tx_timestamping(pkt)) {
		return 0;
	}

	struct eth_ts_ring *ring = &eth_ts_rings[config->ptp_timer];
	/* FSP puts this TSUN in the descriptor of the next frame, under tx_lock */
	uint8_t tsun = (uint8_t)((data->fsp_cfg.channel << ETH_TS_TSUN_PORT_POS) |
				 (data->fsp_ctrl.tx_timestamp_seq_num & ETH_TS_TSUN_SEQ_MASK));
	uint32_t timeout = k_ms_to_ticks_ceil32(CONFIG_ETH_RENESAS_RA_PTP_TX_TIMESTAMP_TIMEOUT);
	uint32_t now = (uint32_t)k_uptime_ticks();
	struct eth_ts_pending *slot;
	struct net_pkt *old_pkt = NULL;
	k_spinlock_key_t key;

	key = k_spin_lock(&ring->lock);

	slot = eth_ts_pending_alloc(ring, data->fsp_cfg.channel, tsun, now);
	if (slot != NULL) {
		old_pkt = slot->pkt;
		slot->pkt = net_pkt_ref(pkt);
		slot->deadline = now + timeout;
		slot->port = data->fsp_cfg.channel;
		slot->tsun = tsun;
	}

	k_spin_unlock(&ring->lock, key);
  /* This slot is an expired slot, so unref the packet */
	if (old_pkt != NULL) {
		LOG_DBG("No TX timestamp for pkt %p", old_pkt);
		net_pkt_unref(old_pkt);
	}

	if (slot == NULL) {
		LOG_WRN("No free TX timestamp slot");
		return -ENOBUFS;
	}

	/* Deadlines only grow, so a deadline already scheduled is the earlier one */
	(void)k_work_schedule(&ring->work, K_TICKS(timeout));

	*tx_ts = true;

	return 0;
}

static void eth_renesas_ra_tx_timestamp_cancel(const struct device *dev, struct net_pkt *pkt)
{
	const struct eth_renesas_ra_config *config = dev->config;
	struct eth_ts_ring *ring = &eth_ts_rings[config->ptp_timer];
	k_spinlock_key_t key;

	key = k_spin_lock(&ring->lock);

	for (size_t i = 0U; i < ETH_TS_PENDING_NUM; i++) {
		if (ring->pending[i].pkt == pkt) {
			net_pkt_unref(pkt);
			ring->pending[i].pkt = NULL;
			break;
		}
	}

	k_spin_unlock(&ring->lock, key);
}

/* When Phy is down, release(unref) all pending tx frame 
 * that is waiting for timestamp 
 */
static void eth_renesas_ra_tx_timestamp_release_port(const struct device *dev)
{
	const struct eth_renesas_ra_config *config = dev->config;
	struct eth_renesas_ra_data *data = dev->data;
	struct eth_ts_ring *ring;
	k_spinlock_key_t key;

	if (config->ptp_clock == NULL) {
		return;
	}

	ring = &eth_ts_rings[config->ptp_timer];
	key = k_spin_lock(&ring->lock);

	for (size_t i = 0U; i < ETH_TS_PENDING_NUM; i++) {
		struct eth_ts_pending *p = &ring->pending[i];

		if ((p->pkt != NULL) && (p->port == data->fsp_cfg.channel)) {
			net_pkt_unref(p->pkt);
			p->pkt = NULL;
		}
	}

	k_spin_unlock(&ring->lock, key);
}
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

/* Counts the driver events in events, a mask of ETH_STATS_* */
static inline void eth_renesas_ra_stats_update(struct eth_renesas_ra_data *data, uint32_t events)
{
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	if ((events & ETH_STATS_RX_ALLOC_FAILED) != 0U) {
		data->stats.error_details.rx_buf_alloc_failed++;
	}

	if ((events & ETH_STATS_TX_DROPPED) != 0U) {
		data->stats.tx_dropped++;
	}
#else
	ARG_UNUSED(data);
	ARG_UNUSED(events);
#endif /* CONFIG_NET_STATISTICS_ETHERNET */
}

/*
 * Zero-copy: rx_buf points into the FSP buffer, which FSP holds until it is released.
 * Copy mode: FSP copies the frame into the driver buffer.
 */
static fsp_err_t eth_renesas_ra_rx_read(struct eth_renesas_ra_data *data, uint8_t **rx_buf,
					size_t *len)
{
	uint32_t rx_len = ETH_BUF_SIZE;
	fsp_err_t fsp_err;

#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	fsp_err = R_RMAC_Read(&data->fsp_ctrl, rx_buf, &rx_len);
#else
	*rx_buf = data->rx_copy_buf;
	fsp_err = R_RMAC_Read(&data->fsp_ctrl, data->rx_copy_buf, &rx_len);
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */

	*len = rx_len;

	return fsp_err;
}

/*
 * Sets the priority of a received VLAN frame from its PCP, so that the network stack handles it
 * in the matching RX traffic class.
 */
static void eth_renesas_ra_rx_priority_set(struct net_pkt *pkt, const uint8_t *frame, size_t len)
{
	uint16_t tci;

	if (!IS_ENABLED(CONFIG_NET_VLAN) || (len < sizeof(struct net_eth_vlan_hdr)) ||
	    (sys_get_be16(&frame[offsetof(struct net_eth_vlan_hdr, vlan.tpid)]) !=
	     NET_ETH_PTYPE_VLAN)) {
		return;
	}

	tci = sys_get_be16(&frame[offsetof(struct net_eth_vlan_hdr, vlan.tci)]);
	net_pkt_set_priority(pkt, net_vlan2priority(net_eth_vlan_get_pcp(tci)));
}

/* Zero-copy: gives the FSP buffer back for reception. Copy mode: FSP did it in the read */
static void eth_renesas_ra_rx_buf_release(struct eth_renesas_ra_data *data)
{
#if defined(CONFIG_ETH_RENESAS_RA_ZEROCOPY)
	if (R_RMAC_BufferRelease(&data->fsp_ctrl) != FSP_SUCCESS) {
		LOG_DBG("Failed to release RX buffer");
	}
#else
	ARG_UNUSED(data);
#endif /* CONFIG_ETH_RENESAS_RA_ZEROCOPY */
}

static bool renesas_ra_eth_rx(const struct device *dev)
{
	struct eth_renesas_ra_data *data = dev->data;
	struct net_pkt *pkt = NULL;
	size_t len = 0;
	fsp_err_t fsp_err = FSP_SUCCESS;
	int ret = 0;
	uint8_t *rx_buf;
	bool rx_buf_held = false;

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	data->rx_timestamp = (rmac_timestamp_t){0};
	/* This function just saves the pointer, so R_RMAC_Read() can store the timestamp */
	(void)R_RMAC_GetRxTimestamp(&data->fsp_ctrl, &data->rx_timestamp);
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	fsp_err = eth_renesas_ra_rx_read(data, &rx_buf, &len);

	if (fsp_err == FSP_SUCCESS) {
		rx_buf_held = true;
	}

	if (fsp_err == FSP_ERR_ETHER_ERROR_NO_DATA) {
		/* Nothing to receive, all desc in queue was read */
		return false;
	} else if (fsp_err != FSP_SUCCESS) {
		LOG_DBG("Failed to read from FIFO");
		ret = -EIO;
		goto rx_end;
	}

	pkt = net_pkt_rx_alloc_with_buffer(data->iface, (size_t)len, NET_AF_UNSPEC, 0,
					   NET_BUF_TIMEOUT);
	if (pkt == NULL) {
		if (rx_buf_held) {
			eth_renesas_ra_rx_buf_release(data);
		}
		LOG_DBG("Failed to obtain RX buffer");
		if (IS_ENABLED(CONFIG_NET_STATISTICS_ETHERNET)) {
			eth_renesas_ra_stats_update(data, ETH_STATS_RX_ALLOC_FAILED);
		}
		ret = -ENOMEM;
		goto rx_end;
	}

	ret = net_pkt_write(pkt, rx_buf, len);
	if (ret < 0) {
		if (rx_buf_held) {
			eth_renesas_ra_rx_buf_release(data);
		}
		LOG_DBG("Failed to append RX buffer to packet");
		net_pkt_unref(pkt);
		goto rx_end;
	}

	eth_renesas_ra_rx_priority_set(pkt, rx_buf, len);
	eth_renesas_ra_rx_buf_release(data);

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	eth_renesas_ra_timestamp_rx_pkt(dev, pkt);
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	ret = net_recv_data(net_pkt_iface(pkt), pkt);
	if (ret < 0) {
		LOG_DBG("Failed to push pkt to network stack");
		net_pkt_unref(pkt);
	}

rx_end:
	if (ret < 0) {
		eth_stats_update_errors_rx(data->iface);
	}

	return true;
}

static void eth_rx_thread(void *arg1, void *unused1, void *unused2)
{
	const struct device *dev = (const struct device *)arg1;
	struct eth_renesas_ra_data *data = dev->data;

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);

	while (1) {
		k_sem_take(&data->rx_sem, K_FOREVER);
		while (renesas_ra_eth_rx(dev)) {
		}
	}
}

static void eth_renesas_ra_init_iface(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct eth_renesas_ra_data *data = dev->data;
	const struct eth_renesas_ra_config *config = dev->config;

	net_if_set_link_addr(iface, data->mac_addr, sizeof(data->mac_addr), NET_LINK_ETHERNET);

	if (data->iface == NULL) {
		data->iface = iface;
	}

	if (!device_is_ready(config->phy_dev)) {
		LOG_DBG("Phy is not ready");
		return;
	}

	ethernet_init(iface);

	net_if_carrier_off(data->iface);

	phy_link_callback_set(config->phy_dev, &phy_link_cb, (void *)dev);

	k_thread_create(&data->rx_thread, data->rx_thread_stack,
			K_KERNEL_STACK_SIZEOF(data->rx_thread_stack), eth_rx_thread, (void *)dev,
			NULL, NULL, K_PRIO_COOP(CONFIG_ETH_RENESAS_RA_RX_THREAD_PRIORITY), 0,
			K_NO_WAIT);

	k_thread_name_set(&data->rx_thread, "eth_renesas_ra_rx");
}

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
static void eth_renesas_ra_stats_hw_update(struct eth_renesas_ra_data *data)
{
	R_RMAC0_Type *rmac = data->fsp_ctrl.p_reg_rmac;
	struct net_stats_eth *stats = &data->stats;
	/* Frames with an FCS error, including the bad undersize and oversize frames */
	uint32_t crc = rmac->MRFMEFC;
	uint32_t phy = rmac->MRPEFC + rmac->MRNEFC;
	uint32_t undersize_good = rmac->MRGUEFC;
	uint32_t undersize = undersize_good + rmac->MRBUEFC;
	uint32_t oversize_good = rmac->MRGOEFC;
	uint32_t oversize = oversize_good + rmac->MRBOEFC;
	uint32_t overflow = rmac->MROVFC;

	stats->error_details.rx_crc_errors += crc;
	stats->error_details.rx_frame_errors += phy;
	stats->error_details.rx_short_length_errors += undersize;
	stats->error_details.rx_long_length_errors += oversize;
	stats->error_details.rx_length_errors += undersize + oversize;
	stats->error_details.rx_over_errors += overflow;
	stats->errors.rx += crc + phy + undersize_good + oversize_good + overflow;
	stats->errors.tx += rmac->MTEFC;
}

/*
 * The network stack asks for the common statistics on every frame it counts, the RMAC counters
 * are read only when all statistics are requested.
 */
static struct net_stats_eth *eth_renesas_ra_get_stats_type(const struct device *dev,
							   struct net_if *iface __unused,
							   uint32_t type)
{
	struct eth_renesas_ra_data *data = dev->data;

	if (type != ETHERNET_STATS_TYPE_COMMON) {
		eth_renesas_ra_stats_hw_update(data);
	}

	return &data->stats;
}

static void eth_renesas_ra_stats_init(struct eth_renesas_ra_data *data)
{
	eth_renesas_ra_stats_hw_update(data);
	memset(&data->stats, 0, sizeof(data->stats));
}
#endif /* CONFIG_NET_STATISTICS_ETHERNET */

const struct device *eth_renesas_ra_get_phy(const struct device *dev, struct net_if *iface __unused)
{
	const struct eth_renesas_ra_config *config = dev->config;

	return config->phy_dev;
}

/*
 * Check if:
 *  + The etha queue(q) not full.
 *  + The switch own buffer still has enough room.
 *  + The queue holds no more of the switch buffer than stays free, so a backlogged
 *    queue always leaves room for the others.
 *
 * The last check is the dynamic threshold of Choudhury and Hahne, "Dynamic Queue
 * Length Thresholds for Shared-Memory Packet Switches" (IEEE/ACM ToN, 1998), with
 * alpha = 1: N backlogged queues each settle at 1/(N + 1) of the buffer above the
 * reserve, and the rest stays free for the others.
 */
static bool eth_renesas_ra_tx_has_room(struct eth_renesas_ra_data *data, uint8_t q, size_t len)
{
	R_ETHA0_Type *etha = r_rmac_etha_reg(data->fsp_cfg.channel);
	uint32_t queued = (&etha->EATDQM0)[q] & R_ETHA0_EATDQM0_DNQ_Msk;
	uint32_t free_slots = R_COMA->CABPPCM & R_COMA_CABPPCM_RPC_Msk;
	uint32_t slots = DIV_ROUND_UP(len, ETH_SWITCH_SLOT_SIZE);

	if ((queued >= CONFIG_ETH_RENESAS_RA_ETHA_QUEUE_DEPTH) ||
	    (free_slots < CONFIG_ETH_RENESAS_RA_RX_RESERVE)) {
		return false;
	}

	return ((queued + 1U) * slots) <= (free_slots - CONFIG_ETH_RENESAS_RA_RX_RESERVE);
}

static int eth_renesas_ra_tx(const struct device *dev, struct net_pkt *pkt)
{
	struct eth_renesas_ra_data *data = dev->data;
	size_t len = net_pkt_get_len(pkt);
	uint8_t tc = (uint8_t)net_tx_priority2tc(net_pkt_priority(pkt));
	fsp_err_t fsp_err = FSP_ERR_NOT_INITIALIZED;
	int ret = 0;
	uint8_t *tx_buf = NULL;
	rmac_write_cfg_t write_cfg = {0};
	rmac_send_ctrl_tag_t *ctrl_tag;
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	bool tx_ts = false;
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	(void)k_mutex_lock(&data->tx_lock, K_FOREVER);

	if (!eth_renesas_ra_tx_has_room(data, tc, len)) {
		ret = -ENOBUFS;
		LOG_DBG("No room in the switch for TX frame of traffic class %u", tc);
		goto tx_end;
	}

	tx_buf = eth_renesas_ra_tx_buf_get(data);
	if (tx_buf == NULL) {
		ret = -ENOBUFS;
		LOG_DBG("No free TX buffer");
		goto tx_end;
	}

#if defined(CONFIG_ETH_RENESAS_RA_USE_HW_WRITEBACK)
	k_sem_reset(&data->tx_sem);
#endif

	ret = net_pkt_read(pkt, tx_buf, len);
	if (ret < 0) {
		LOG_DBG("Failed to read TX packet");
		goto tx_end;
	}

	/* FSP reads the send control tag right after the largest frame it sends */
	if ((len > NET_ETH_MAX_FRAME_SIZE) || (len > RMAC_SEND_CTRL_TAG_POS)) {
		ret = -EINVAL;
		LOG_DBG("TX packet too large");
		goto tx_end;
	}

	/* Traffic class uses ETHA queue and TAS gate */
	ctrl_tag = (rmac_send_ctrl_tag_t *)&tx_buf[RMAC_SEND_CTRL_TAG_POS];
	ctrl_tag->ipv_enable = true;
	ctrl_tag->ipv = tc;

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	ret = eth_renesas_ra_tx_timestamp_start(dev, pkt, &tx_ts);
	if (ret != 0) {
		goto tx_end;
	}

	write_cfg.tx_timestamp_enable = tx_ts ? 1U : 0U;
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	fsp_err = R_RMAC_SetWriteConfig(&data->fsp_ctrl, &write_cfg);
	if (fsp_err == FSP_SUCCESS) {
		fsp_err = eth_renesas_ra_tx_write(data, tx_buf, (uint32_t)len);
	}

	if (fsp_err != FSP_SUCCESS) {
		ret = (fsp_err == FSP_ERR_ETHER_ERROR_TRANSMIT_BUFFER_FULL) ? -ENOBUFS : -EIO;
		LOG_DBG("Write to FIFO failed, err=%d", fsp_err);
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
		if (tx_ts) {
			eth_renesas_ra_tx_timestamp_cancel(dev, pkt);
		}
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
	}

tx_end:
	if (tx_buf != NULL) {
		eth_renesas_ra_tx_buf_put(data, fsp_err == FSP_SUCCESS);
	}

	if (IS_ENABLED(CONFIG_NET_STATISTICS_ETHERNET) && (ret == -ENOBUFS)) {
		eth_renesas_ra_stats_update(data, ETH_STATS_TX_DROPPED);
	}

#if defined(CONFIG_ETH_RENESAS_RA_USE_HW_WRITEBACK)
	if (fsp_err == FSP_SUCCESS) {
		/* wait descriptor write back complete */
		ret = k_sem_take(&data->tx_sem, RMAC_TX_TIMEOUT);
	}
#endif

	(void)k_mutex_unlock(&data->tx_lock);

	return ret;
}

static int renesas_ra_eswm_init(const struct device *dev)
{
	struct eswm_renesas_ra_data *data = dev->data;
	const struct eswm_renesas_ra_config *config = dev->config;
	uint32_t gwcaclk, pclk, eswclk, eswphyclk, ethphyclk, phy_ref_rate;
	fsp_err_t fsp_err = FSP_SUCCESS;
	int ret = 0;

	clock_control_get_rate(config->gwcaclk_dev, NULL, &gwcaclk);
	clock_control_get_rate(config->pclk_dev, NULL, &pclk);
	clock_control_get_rate(config->eswclk_dev, NULL, &eswclk);
	clock_control_get_rate(config->eswphyclk_dev, NULL, &eswphyclk);
	clock_control_get_rate(config->ethphyclk_dev, NULL, &ethphyclk);

	if (config->ethphyclk_enable) {
		clock_control_get_rate(config->ethphyclk_dev, NULL, &phy_ref_rate);

		/* Internal phy clock should be 25/50 MHz */
		if (phy_ref_rate != ETHPHYCLK_25MHZ && phy_ref_rate != ETHPHYCLK_50MHZ) {
			LOG_DBG("Internal PHY clock %d differ from 25/50 MHz", phy_ref_rate);
		}
	}

	/* Clock restrictions for eswm on HM */
	if ((gwcaclk * 1.5 < eswclk) || (eswclk <= pclk) || (gwcaclk <= pclk)) {
		LOG_ERR("ESWM clock invalid");
		return -EIO;
	}

#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	eth_renesas_ra_shaper_clk_set_rate(eswclk);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */

	fsp_err = R_LAYER3_SWITCH_Open(data->fsp_ctrl, data->fsp_cfg);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("ESWM open failed, err=%d", fsp_err);
		return -EIO;
	}

	if (config->ethphyclk_enable) {
		ret = pinctrl_apply_state(config->pin_cfg, PINCTRL_STATE_DEFAULT);
		if (ret) {
			return ret;
		}

		ret = clock_control_on(config->ethphyclk_dev,
				       (clock_control_subsys_t)&config->ethphyclk_subsys);
		if (ret) {
			LOG_DBG("failed to start eth phy clock, err=%d", ret);
		}
	} else {
		(void)clock_control_off(config->ethphyclk_dev,
					(clock_control_subsys_t)&config->ethphyclk_subsys);
	}

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	for (uint8_t t = 0U; t < BSP_FEATURE_ESWM_GPTP_TIMER_NUM; t++) {
		eth_ts_ring_init(t);
	}
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	config->en_irq();

	return 0;
}

static int renesas_ra_eth_init(const struct device *dev)
{
	struct eth_renesas_ra_data *data = dev->data;
	const struct eth_renesas_ra_config *config = dev->config;
	fsp_err_t fsp_err = FSP_SUCCESS;
	int ret = 0;

	ret = pinctrl_apply_state(config->pin_cfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	(void)net_eth_mac_load(&config->mcfg, data->mac_addr);

	data->fsp_cfg.p_mac_address = data->mac_addr;

	if (data->fsp_ctrl.open != 0) {
		R_RMAC_Close(&data->fsp_ctrl);
	}

	fsp_err = R_RMAC_Open(&data->fsp_ctrl, &data->fsp_cfg);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("RMAC open failed, err=%d", fsp_err);
		return -EIO;
	}

	phy_type_setting(dev);

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	eth_renesas_ra_stats_init(data);
#endif /* CONFIG_NET_STATISTICS_ETHERNET */

	fsp_err = R_RMAC_CallbackSet(&data->fsp_ctrl, (void *)&eth_rmac_cb, (void *)dev,
				     &data->fsp_cb);
	if (fsp_err != FSP_SUCCESS) {
		LOG_ERR("RMAC set cb failed, err=%d", fsp_err);
		return -EIO;
	}

	k_sem_init(&data->rx_sem, 0, K_SEM_MAX_LIMIT);
	k_mutex_init(&data->tx_lock);
	k_mutex_init(&data->link_lock);
	k_sem_init(&data->tx_free_sem, 0U,
		   IS_ENABLED(CONFIG_ETH_RENESAS_RA_ZEROCOPY) ? data->tx_buf_num : 1U);
	eth_renesas_ra_tx_buf_reset(data);
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	eth_renesas_ra_tx_timestamp_init(dev);
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	eth_renesas_ra_shaper_init(
		&data->shaper,
		((const rmac_extended_cfg_t *)data->fsp_cfg.p_extend)->p_ether_switch->p_ctrl,
		data->fsp_cfg.channel,
		COND_CODE_1(CONFIG_ETH_RENESAS_RA_PTP, (config->ptp_clock), (NULL)),
		COND_CODE_1(CONFIG_ETH_RENESAS_RA_PTP, (config->ptp_timer), (0U)), dev);
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */
#if defined(CONFIG_ETH_RENESAS_RA_QBU)
	config->easi_irq_init();
#endif /* CONFIG_ETH_RENESAS_RA_QBU */
#if defined(CONFIG_ETH_RENESAS_RA_USE_HW_WRITEBACK)
	k_sem_init(&data->tx_sem, 0, 1);
#endif

	return 0;
}

static DEVICE_API(ethernet, eth_renesas_ra_api) = {
	.iface_api.init = eth_renesas_ra_init_iface,
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats_type = eth_renesas_ra_get_stats_type,
#endif /* CONFIG_NET_STATISTICS_ETHERNET */
	.get_capabilities = eth_renesas_ra_get_capabilities,
	.set_config = eth_renesas_ra_set_config,
#if defined(CONFIG_ETH_RENESAS_RA_SHAPER)
	.get_config = eth_renesas_ra_get_config,
#endif /* CONFIG_ETH_RENESAS_RA_SHAPER */
	.get_phy = eth_renesas_ra_get_phy,
	.send = eth_renesas_ra_tx,
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	.get_ptp_clock = eth_renesas_ra_get_ptp_dev,
#endif /* CONFIG_ETH_RENESAS_RA_PTP */
};

#define DT_DRV_COMPAT renesas_ra_eswm

#define ETH_USE_INTERNAL_PHY_CLK(id)                                                               \
	UTIL_AND(DT_NODE_HAS_COMPAT(id, renesas_ra_ethernet_rmac),                                 \
		 DT_ENUM_HAS_VALUE(id, phy_clock_type, internal))

/* gPTP timer number from the ptp-clock property, 0 if there is none */
#define ETH_PTP_TIMER_OF_CLOCK(clock_id)                                                           \
	COND_CODE_1(DT_NODE_HAS_COMPAT(clock_id, renesas_ra_gptp_timer), (DT_REG_ADDR(clock_id)),  \
		    (0))
#define ETH_NODE_PTP_TIMER(id)                                                                     \
	COND_CODE_1(DT_NODE_HAS_PROP(id, ptp_clock),                                               \
		    (ETH_PTP_TIMER_OF_CLOCK(DT_PHANDLE(id, ptp_clock))), (0))

#define ETH_GPTP_TIMER_NUMBER_ENTRY(id)                                                            \
	IF_ENABLED(DT_NODE_HAS_COMPAT(id, renesas_ra_ethernet_rmac),                               \
		   ([DT_PROP(id, channel)] = ETH_NODE_PTP_TIMER(id),))

PINCTRL_DT_INST_DEFINE(0);

#if defined(CONFIG_ETH_RENESAS_RA_PTP)
/* Timestamp data interrupt of gPTP timer t, needed when a port uses that timer */
#define ETH_TS_IRQ_INIT(t)                                                                         \
	IF_ENABLED(DT_INST_IRQ_HAS_NAME(0, tsdi##t),                                               \
		   (R_ICU->IELSR_b[DT_INST_IRQ_BY_NAME(0, tsdi##t, irq)].IELS =                    \
			    BSP_PRV_IELS_ENUM(EVENT_ETHER_TSDI##t);                                \
		    eth_ts_rings[t].irq = DT_INST_IRQ_BY_NAME(0, tsdi##t, irq);                    \
		    IRQ_CONNECT(DT_INST_IRQ_BY_NAME(0, tsdi##t, irq),                              \
				DT_INST_IRQ_BY_NAME(0, tsdi##t, priority), eth_ts_isr,             \
				(const void *)(uintptr_t)t, 0);                                    \
		    irq_enable(DT_INST_IRQ_BY_NAME(0, tsdi##t, irq));))
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

static void renesas_ra_eswm_init_irq(void)
{
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
	ETH_TS_IRQ_INIT(0)
	ETH_TS_IRQ_INIT(1)
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

	R_ICU->IELSR_b[DT_INST_IRQ_BY_NAME(0, gwdi, irq)].IELS =
		BSP_PRV_IELS_ENUM(EVENT_ETHER_GWDI0);
	IRQ_CONNECT(DT_INST_IRQ_BY_NAME(0, gwdi, irq), DT_INST_IRQ_BY_NAME(0, gwdi, priority),
		    layer3_switch_gwdi_isr, DEVICE_DT_INST_GET(0), 0);
	irq_enable(DT_INST_IRQ_BY_NAME(0, gwdi, irq));
}

static layer3_switch_extended_cfg_t eswm_ext_cfg = {
	.p_ether_phy_instances = {NULL, NULL},
	.forwarding_target_port_masks = {LAYER3_SWITCH_PORT_BITMASK_PORT2,
					 LAYER3_SWITCH_PORT_BITMASK_PORT2},
	.gptp_timer_numbers = {DT_INST_FOREACH_CHILD_STATUS_OKAY(0, ETH_GPTP_TIMER_NUMBER_ENTRY)},
	IF_ENABLED(CONFIG_ETH_RENESAS_RA_PTP,
		   (.p_ts_descriptor_arrays = {&eth_ts_queue_cfg[0], &eth_ts_queue_cfg[1]},))
	.vlan_egress_mode_list = {LAYER3_SWITCH_VLAN_EGRESS_MODE_SC_TAG,
				  LAYER3_SWITCH_VLAN_EGRESS_MODE_SC_TAG,
				  LAYER3_SWITCH_VLAN_EGRESS_MODE_SC_TAG},
};
static layer3_switch_instance_ctrl_t eswm_ctrl __nocache_load = {0};
static ether_switch_cfg_t eswm_cfg = {
	.channel = 0,
	.p_extend = &eswm_ext_cfg,
	.p_callback = &eth_switch_cb,
	.p_context = (void *)DEVICE_DT_INST_GET(0),
	.irq = DT_INST_IRQ_BY_NAME(0, gwdi, irq),
	.ipl = DT_INST_IRQ_BY_NAME(0, gwdi, priority),
};
static ether_switch_instance_t eswm_inst = {
	.p_ctrl = (ether_switch_ctrl_t *)&eswm_ctrl,
	.p_cfg = (ether_switch_cfg_t *)&eswm_cfg,
	.p_api = (ether_switch_api_t *)&g_ether_switch_on_layer3_switch,
};
static struct eswm_renesas_ra_data eswm_data = {
	.fsp_ctrl = &eswm_ctrl,
	.fsp_cfg = &eswm_cfg,
};
static struct eswm_renesas_ra_config eswm_config = {
	.gwcaclk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, gwcaclk)),
	.pclk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, pclk)),
	.eswclk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, eswclk)),
	.eswphyclk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, eswphyclk)),
	.ethphyclk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, ethphyclk)),
	.pclk_subsys.mstp = (uint32_t)DT_INST_CLOCKS_CELL_BY_NAME(0, pclk, mstp),
	.pclk_subsys.stop_bit = DT_INST_CLOCKS_CELL_BY_NAME(0, pclk, stop_bit),
	.ethphyclk_subsys.mstp = (uint32_t)DT_INST_CLOCKS_CELL_BY_NAME(0, ethphyclk, mstp),
	.ethphyclk_subsys.stop_bit = DT_INST_CLOCKS_CELL_BY_NAME(0, ethphyclk, stop_bit),
	.ethphyclk_enable =
		DT_INST_FOREACH_CHILD_STATUS_OKAY_SEP(0, ETH_USE_INTERNAL_PHY_CLK, (||)),
	.pin_cfg = PINCTRL_DT_INST_DEV_CONFIG_GET(0),
	.en_irq = &renesas_ra_eswm_init_irq,
};
DEVICE_DT_INST_DEFINE(0, renesas_ra_eswm_init, NULL, &eswm_data, &eswm_config, POST_KERNEL,
		      CONFIG_ETH_INIT_PRIORITY, NULL);

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT renesas_ra_ethernet_rmac

#define ETH_TX_QUEUE_NUM(n) DT_INST_PROP(n, txq_num)
#define ETH_RX_QUEUE_NUM(n) DT_INST_PROP(n, rxq_num)
#define ETH_TX_QUEUE_LEN(n) DT_INST_PROP(n, txq_len)
#define ETH_RX_QUEUE_LEN(n) DT_INST_PROP(n, rxq_len)
#define ETH_TX_BUF_NUM(n)   DT_INST_PROP(n, txb_num)
#define ETH_RX_BUF_NUM(n)   DT_INST_PROP(n, rxb_num)
#define ETH_BUF_NUM(n)      (ETH_TX_BUF_NUM(n) + ETH_RX_BUF_NUM(n))
#define ETH_DESC_NUM(n)                                                                            \
	(ETH_TX_QUEUE_NUM(n) * (ETH_TX_QUEUE_LEN(n) - 1) +                                         \
	 (ETH_RX_QUEUE_NUM(n) * (ETH_RX_QUEUE_LEN(n) - 1)))

#define ETH_PTP_CLOCK_NODE(n) DT_INST_PHANDLE(n, ptp_clock)

#define ETH_PTP_CLOCK_DEV(n)                                                                       \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ptp_clock),                                           \
		    (DEVICE_DT_GET_OR_NULL(ETH_PTP_CLOCK_NODE(n))), (NULL))

/* ptp-clock must point to a gPTP timer of the parent ESWM */
#define ETH_PTP_CLOCK_CHECK_ESWM(n)                                                                \
	BUILD_ASSERT(DT_SAME_NODE(DT_PARENT(DT_PARENT(ETH_PTP_CLOCK_NODE(n))), DT_INST_PARENT(n)), \
		     "ptp-clock must be a gPTP timer of the same ESWM");

#define ETH_PTP_CLOCK_CHECK_COMPAT(n)                                                              \
	COND_CODE_1(DT_NODE_HAS_COMPAT(ETH_PTP_CLOCK_NODE(n), renesas_ra_gptp_timer),              \
		    (ETH_PTP_CLOCK_CHECK_ESWM(n)),                                                 \
		    (BUILD_ASSERT(0, "ptp-clock must point to a renesas,ra-gptp-timer node");))

#define ETH_PTP_CLOCK_CHECK(n)                                                                     \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ptp_clock), (ETH_PTP_CLOCK_CHECK_COMPAT(n)), ())

#define ETH_PHY_CLOCK_TYPE(n)                                                                      \
	DT_INST_ENUM_HAS_VALUE(n, phy_clock_type, xtal) ? ETH_PHY_REF_CLK_XTAL                     \
							: ETH_PHY_REF_CLK_INTERNAL

/* Buffers declare */
#define ETH_TX_BUF_DECLARE(idx, n)                                                                 \
	static uint8_t eth##n##_tx_buf##idx[ETH_BUF_SIZE] __eth_renesas_buf;
#define ETH_RX_BUF_DECLARE(idx, n)                                                                 \
	static uint8_t eth##n##_rx_buf##idx[ETH_BUF_SIZE] __eth_renesas_buf;
#define ETH_TX_BUF_PTR_DECLARE(idx, n) (uint8_t *)&eth##n##_tx_buf##idx[0]
#define ETH_RX_BUF_PTR_DECLARE(idx, n) (uint8_t *)&eth##n##_rx_buf##idx[0]

/* Descriptors declare */
#define ETH_TX_DESC_DECLARE(idx, n)                                                                \
	static layer3_switch_tx_descriptor_t                                                       \
		eth##n##_tx_desc_array##idx[ETH_TX_BUF_NUM(n)] __eth_renesas_desc;
#define ETH_RX_DESC_DECLARE(idx, n)                                                                \
	static layer3_switch_rx_descriptor_t                                                       \
		eth##n##_rx_desc_array##idx[ETH_RX_BUF_NUM(n)] __eth_renesas_desc;

/* GWCA descriptor parts, see the GWDCCi.EDE and GWDCCi.ETS descriptor formats */
#define ETH_DESC_BASIC_SIZE 8U /* DIE, DT, DS, INFO0, PTR */
#define ETH_DESC_EXT_SIZE   8U /* INFO1, GWDCCi.EDE = 1 */
#define ETH_DESC_TS_SIZE    8U /* TSNS, TSS, GWDCCi.ETS = 1 */

/* GWDCCi.ETS adds the timestamp to RX descriptors only, TX descriptors have none */
#if defined(CONFIG_ETH_RENESAS_RA_PTP)
#define ETH_RX_TIMESTAMP_STORAGE LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_ENABLE
#define ETH_RX_DESC_SIZE         (ETH_DESC_BASIC_SIZE + ETH_DESC_EXT_SIZE + ETH_DESC_TS_SIZE)
#else
#define ETH_RX_TIMESTAMP_STORAGE LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE
#define ETH_RX_DESC_SIZE         (ETH_DESC_BASIC_SIZE + ETH_DESC_EXT_SIZE)
#endif /* CONFIG_ETH_RENESAS_RA_PTP */

BUILD_ASSERT(sizeof(layer3_switch_tx_descriptor_t) == (ETH_DESC_BASIC_SIZE + ETH_DESC_EXT_SIZE),
	     "TX descriptor size does not match the extended descriptor format");
BUILD_ASSERT(sizeof(layer3_switch_rx_descriptor_t) == ETH_RX_DESC_SIZE,
	     "RX descriptor size does not match the GWDCCi.ETS setting");

/* TX timestamps need the TSDI interrupt of the port's gPTP timer */
#define ETH_TS_IRQ_CHECK(n)                                                                        \
	BUILD_ASSERT(!DT_INST_NODE_HAS_PROP(n, ptp_clock) ||                                       \
			     ((ETH_NODE_PTP_TIMER(DT_DRV_INST(n)) == 0)                            \
				      ? DT_IRQ_HAS_NAME(DT_INST_PARENT(n), tsdi0)                  \
				      : DT_IRQ_HAS_NAME(DT_INST_PARENT(n), tsdi1)),                \
		     "PTP needs the tsdi0 or tsdi1 interrupt of the port's gPTP timer in the "     \
		     "ESWM node");

/* FSP only uses descriptor_format and ports here, the descriptors come from eth_ts_queue_cfg */
#define ETH_TS_QUEUE_DECLARE(n)                                                                    \
	BUILD_ASSERT(ETH_NODE_PTP_TIMER(DT_DRV_INST(n)) < BSP_FEATURE_ESWM_GPTP_TIMER_NUM,         \
		     "ptp-clock is not a gPTP timer of this device");                              \
	ETH_TS_IRQ_CHECK(n)                                                                        \
	static rmac_queue_info_t eth##n##_ts_queue = {                                             \
		.queue_cfg =                                                                       \
			{                                                                          \
				.array_length = ETH_TS_QUEUE_LEN,                                  \
				.p_descriptor_array = NULL,                                        \
				.p_ts_descriptor_array =                                           \
					eth_ts_desc_array[ETH_NODE_PTP_TIMER(DT_DRV_INST(n))],     \
				.ports = BIT(DT_INST_PROP(n, channel)),                            \
				.type = LAYER3_SWITCH_QUEUE_TYPE_RX,                               \
				.descriptor_format =                                               \
					LAYER3_SWITCH_DISCRIPTOR_FORMTAT_TX_TIMESTAMP,             \
			},                                                                         \
	};

/* Queues declare */
#define ETH_TX_QUEUE_DECLARE(idx, n)                                                               \
	{                                                                                          \
		.queue_cfg =                                                                       \
			{                                                                          \
				.array_length = ETH_TX_QUEUE_LEN(n),                               \
				.p_descriptor_array = eth##n##_tx_desc_array##idx,                 \
				.p_ts_descriptor_array = NULL,                                     \
				.ports = BIT(DT_INST_PROP(n, channel)),                            \
				.type = LAYER3_SWITCH_QUEUE_TYPE_TX,                               \
				.write_back_mode = LAYER3_SWITCH_WRITE_BACK_MODE_FULL,             \
				.descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_EXTENDED,    \
				.rx_timestamp_storage =                                            \
					LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE,                \
			},                                                                         \
	}
#define ETH_RX_QUEUE_DECLARE(idx, n)                                                               \
	{                                                                                          \
		.queue_cfg =                                                                       \
			{                                                                          \
				.array_length = ETH_RX_QUEUE_LEN(n),                               \
				.p_descriptor_array = eth##n##_rx_desc_array##idx,                 \
				.p_ts_descriptor_array = NULL,                                     \
				.ports = BIT(DT_INST_PROP(n, channel)),                            \
				.type = LAYER3_SWITCH_QUEUE_TYPE_RX,                               \
				.write_back_mode = LAYER3_SWITCH_WRITE_BACK_MODE_FULL,             \
				.descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_EXTENDED,    \
				.rx_timestamp_storage = ETH_RX_TIMESTAMP_STORAGE,                  \
			},                                                                         \
	}

/* Buffer configuration for device data */
#define ETH_TX_BUF_HEADER_DECLARE(idx, n)                                                          \
	{                                                                                          \
		.buf = ETH_TX_BUF_PTR_DECLARE(idx, n),                                             \
	}
#define ETH_RENESAS_RA_DATA_BUF_DECLARE(n)                                                         \
	struct eth_renesas_ra_buf_header eth##n##_tx_buf_header[] = {                              \
		LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_HEADER_DECLARE, (,), n),                     \
	}
#define ETH_RENESAS_RA_DATA_BUF_PROP_DECLARE(n)                                                    \
	.tx_buf_header = eth##n##_tx_buf_header, .tx_buf_idx = 0, .tx_buf_num = ETH_TX_BUF_NUM(n)

#if defined(CONFIG_ETH_RENESAS_RA_QBU)
/* The link verification needs the ETHA status interrupt of the port */
#define ETH_EASI_NAME(n) UTIL_CAT(easi, DT_INST_PROP(n, channel))

#define ETH_EASI_IRQ_DEFINE(n)                                                                     \
	BUILD_ASSERT(DT_IRQ_HAS_NAME(DT_INST_PARENT(n), ETH_EASI_NAME(n)),                         \
		     "Frame preemption needs the easi0 or easi1 interrupt of the port in the "     \
		     "ESWM node");                                                                 \
	static void eth##n##_easi_irq_init(void)                                                   \
	{                                                                                          \
		R_ICU->IELSR_b[DT_IRQ_BY_NAME(DT_INST_PARENT(n), ETH_EASI_NAME(n), irq)].IELS =    \
			UTIL_CAT(ELC_EVENT_ETHER_EASI, DT_INST_PROP(n, channel));                  \
		IRQ_CONNECT(DT_IRQ_BY_NAME(DT_INST_PARENT(n), ETH_EASI_NAME(n), irq),              \
			    DT_IRQ_BY_NAME(DT_INST_PARENT(n), ETH_EASI_NAME(n), priority),         \
			    eth_renesas_ra_shaper_verify_isr,                                      \
			    &eth##n##_renesas_ra_data.shaper, 0);                                  \
		irq_enable(DT_IRQ_BY_NAME(DT_INST_PARENT(n), ETH_EASI_NAME(n), irq));              \
	}
#endif /* CONFIG_ETH_RENESAS_RA_QBU */

#define ETH_RENESAS_RA_INIT(n)                                                                     \
	BUILD_ASSERT(DT_INST_PROP(n, channel) <= BSP_FEATURE_ETHER_NUM_CHANNELS);                  \
	BUILD_ASSERT(                                                                              \
		(ETH_TX_QUEUE_NUM(n) + ETH_RX_QUEUE_NUM(n) <=                                      \
		 LAYER3_SWITCH_CFG_AVAILABLE_QUEUE_NUM) &&                                         \
			(LAYER3_SWITCH_CFG_AVAILABLE_QUEUE_NUM < BSP_FEATURE_ESWM_MAX_QUEUE_NUM),  \
		"invalid queue settings");                                                         \
	BUILD_ASSERT(ETH_DESC_NUM(n) <= ETH_BUF_NUM(n), "invalid buffer settings");                \
	ETH_PTP_CLOCK_CHECK(n)                                                                     \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	LISTIFY(ETH_RX_BUF_NUM(n), ETH_RX_BUF_DECLARE, (), n);                                     \
	LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_DECLARE, (), n);                                     \
	static uint8_t *eth##n##_pp_buffers[] = {                                                  \
		LISTIFY(ETH_RX_BUF_NUM(n), ETH_RX_BUF_PTR_DECLARE, (,), n),                        \
				       LISTIFY(ETH_TX_BUF_NUM(n), ETH_TX_BUF_PTR_DECLARE, (,), n), \
	};                                                                                         \
                                                                                                   \
	LISTIFY(ETH_RX_QUEUE_NUM(n), ETH_RX_DESC_DECLARE, (), n);                                  \
	LISTIFY(ETH_TX_QUEUE_NUM(n), ETH_TX_DESC_DECLARE, (), n);                                  \
	static rmac_queue_info_t eth##n##_rx_queue_list[ETH_RX_QUEUE_NUM(n)] = {                   \
		LISTIFY(ETH_RX_QUEUE_NUM(n), ETH_RX_QUEUE_DECLARE, (,), n),                        \
	};                                                                                         \
	static rmac_queue_info_t eth##n##_tx_queue_list[ETH_TX_QUEUE_NUM(n)] = {                   \
		LISTIFY(ETH_TX_QUEUE_NUM(n), ETH_TX_QUEUE_DECLARE, (,), n),                        \
	};                                                                                         \
	static rmac_buffer_node_t eth##n##_buffer_node_list[ETH_BUF_NUM(n)];                       \
	ETH_RENESAS_RA_DATA_BUF_DECLARE(n);                                                        \
	IF_ENABLED(CONFIG_ETH_RENESAS_RA_PTP, (ETH_TS_QUEUE_DECLARE(n)))                           \
                                                                                                   \
	static rmac_extended_cfg_t eth##n##_ext_cfg = {                                            \
		.p_ether_switch = &eswm_inst,                                                      \
		IF_ENABLED(CONFIG_ETH_RENESAS_RA_PTP, (.p_ts_queue = &eth##n##_ts_queue,))         \
		.tx_queue_num = ETH_TX_QUEUE_NUM(n),                                               \
		.rx_queue_num = ETH_RX_QUEUE_NUM(n),                                               \
		.p_tx_queue_list = eth##n##_tx_queue_list,                                         \
		.p_rx_queue_list = eth##n##_rx_queue_list,                                         \
		.p_buffer_node_list = eth##n##_buffer_node_list,                                   \
		.buffer_node_num = ETH_BUF_NUM(n),                                                 \
		.rmpi_irq = FSP_INVALID_VECTOR,                                                    \
		.rmpi_ipl = BSP_IRQ_DISABLED,                                                      \
		.transmission_descriptor_format = RMAC_TRANSMISSION_DESCRIPTOR_FORMAT_DIRECT,      \
	};                                                                                         \
	static struct eth_renesas_ra_data eth##n##_renesas_ra_data = {                             \
		.fsp_cfg =                                                                         \
			{                                                                          \
				.channel = DT_INST_PROP(n, channel),                               \
				.num_tx_descriptors = ETH_TX_BUF_NUM(n),                           \
				.num_rx_descriptors = ETH_RX_BUF_NUM(n),                           \
				.pp_ether_buffers = eth##n##_pp_buffers,                           \
				.ether_buffer_size = ETH_BUF_SIZE,                                 \
				.padding = ETHER_PADDING_DISABLE,                                  \
				.zerocopy = IS_ENABLED(CONFIG_ETH_RENESAS_RA_ZEROCOPY)             \
						    ? ETHER_ZEROCOPY_ENABLE                        \
						    : ETHER_ZEROCOPY_DISABLE,                      \
				.multicast = ETHER_MULTICAST_ENABLE,                               \
				.promiscuous = ETHER_PROMISCUOUS_DISABLE,                          \
				.flow_control = ETHER_FLOW_CONTROL_DISABLE,                        \
				.p_callback = &eth_rmac_cb,                                        \
				.p_context = (void *)DEVICE_DT_INST_GET(n),                        \
				.p_extend = &eth##n##_ext_cfg,                                     \
			},                                                                         \
		ETH_RENESAS_RA_DATA_BUF_PROP_DECLARE(n)};                                          \
	IF_ENABLED(CONFIG_ETH_RENESAS_RA_QBU, (ETH_EASI_IRQ_DEFINE(n)))                            \
	static struct eth_renesas_ra_config eth##n##_renesas_ra_config = {                         \
		.mcfg = NET_ETH_MAC_DT_INST_CONFIG_INIT(n),                                        \
		.phy_conn_type = DT_INST_ENUM_IDX(n, phy_connection_type),                         \
		.pin_cfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                      \
		.phy_dev = DEVICE_DT_GET(DT_INST_PHANDLE(n, phy_handle)),                          \
		IF_ENABLED(CONFIG_ETH_RENESAS_RA_PTP,                                              \
			   (.ptp_clock = ETH_PTP_CLOCK_DEV(n),                                     \
			    .ptp_timer = ETH_NODE_PTP_TIMER(DT_DRV_INST(n)),))                     \
		IF_ENABLED(CONFIG_ETH_RENESAS_RA_QBU,                                              \
			   (.easi_irq_init = eth##n##_easi_irq_init,))                             \
	};                                                                                         \
	ETH_NET_DEVICE_DT_INST_DEFINE(n, renesas_ra_eth_init, NULL, &eth##n##_renesas_ra_data,     \
				      &eth##n##_renesas_ra_config, CONFIG_ETH_INIT_PRIORITY,       \
				      &eth_renesas_ra_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(ETH_RENESAS_RA_INIT);
