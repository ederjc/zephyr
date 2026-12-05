/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_psoc6_usbfs

#include "udc_common.h"

#include <string.h>

#include <zephyr/drivers/clock_control/clock_control_ifx_cat1.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usb_ch9.h>

#include <cy_usbfs_dev_drv.h>

LOG_MODULE_REGISTER(udc_infineon_usbfs, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define USBFS_EP_COUNT 9U
#define USBFS_EP0_MPS 8U
#define USBFS_DATA_EP_COUNT 8U
#define USBFS_OUT_EP_FIRST 1U
#define USBFS_OUT_EP_LAST 4U
#define USBFS_IN_EP_FIRST 5U
#define USBFS_IN_EP_LAST 8U
#define USBFS_SETUP_QUEUE_SIZE 4U
#define USBFS_SETUP_SIZE 8U

#define USBFS_EVT_SETUP BIT(0)
#define USBFS_EVT_XFER_NEW BIT(1)
#define USBFS_EVT_XFER_DONE BIT(2)
#define USBFS_EVT_ALL (USBFS_EVT_SETUP | USBFS_EVT_XFER_NEW | USBFS_EVT_XFER_DONE)

struct udc_infineon_usbfs_config {
	USBFS_Type *base;
	const struct pinctrl_dev_config *pcfg;
	const struct device *reset_clock_dev;
	struct ifx_cat1_clock reset_clock;
	void (*irq_config_func)(void);
	uint32_t irq_num;
};

struct udc_infineon_usbfs_data {
	const struct device *dev;
	struct k_thread thread;
	struct k_event events;
	struct k_msgq setup_queue;
	uint8_t setup_queue_data[USBFS_SETUP_QUEUE_SIZE][USBFS_SETUP_SIZE];
	cy_stc_usbfs_dev_drv_context_t pdl_context;
	uint8_t ep0_packet[USBFS_EP0_MPS];
	atomic_t xfer_new;
	atomic_t xfer_done;
	atomic_t last_sof_ms;
	atomic_t sof_seen;
	int32_t ep_error[USBFS_EP_COUNT];
	uint8_t ep0_in_packet_len;
	bool initialized;
};

K_THREAD_STACK_DEFINE(udc_infineon_usbfs_stack,
		      CONFIG_UDC_INFINEON_USBFS_STACK_SIZE);
static struct udc_ep_config udc_infineon_usbfs_ep_cfg_in[USBFS_EP_COUNT];
static struct udc_ep_config udc_infineon_usbfs_ep_cfg_out[USBFS_EP_COUNT];

static inline uint8_t usbfs_ep_to_bit(const uint8_t ep)
{
	return (USB_EP_DIR_IS_IN(ep) ? 16U : 0U) + USB_EP_GET_IDX(ep);
}

static inline uint8_t usbfs_bit_to_ep(const uint8_t bit)
{
	return bit >= 16U ? (USB_EP_DIR_IN | (bit - 16U)) : bit;
}

static void usbfs_post_xfer_event(struct udc_infineon_usbfs_data *priv,
				  const uint8_t ep, const bool completed)
{
	atomic_set_bit(completed ? &priv->xfer_done : &priv->xfer_new,
		       usbfs_ep_to_bit(ep));
	k_event_post(&priv->events, completed ? USBFS_EVT_XFER_DONE : USBFS_EVT_XFER_NEW);
}

static void usbfs_clear_xfer_events(struct udc_infineon_usbfs_data *priv, uint8_t ep)
{
	atomic_clear_bit(&priv->xfer_new, usbfs_ep_to_bit(ep));
	atomic_clear_bit(&priv->xfer_done, usbfs_ep_to_bit(ep));
	priv->ep_error[USB_EP_GET_IDX(ep)] = 0;
}

static void usbfs_setup_callback(USBFS_Type *base,
				 cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);
	uint8_t setup[USBFS_SETUP_SIZE];

	atomic_clear_bit(&priv->xfer_new, usbfs_ep_to_bit(USB_CONTROL_EP_OUT));
	atomic_clear_bit(&priv->xfer_new, usbfs_ep_to_bit(USB_CONTROL_EP_IN));
	atomic_clear_bit(&priv->xfer_done, usbfs_ep_to_bit(USB_CONTROL_EP_OUT));
	atomic_clear_bit(&priv->xfer_done, usbfs_ep_to_bit(USB_CONTROL_EP_IN));
	Cy_USBFS_Dev_Drv_Ep0GetSetup(base, setup, context);
	if (k_msgq_put(&priv->setup_queue, setup, K_NO_WAIT) != 0) {
		LOG_ERR("Setup queue full");
		(void)udc_submit_event(priv->dev, UDC_EVT_ERROR, -ENOBUFS);
		return;
	}

	k_event_post(&priv->events, USBFS_EVT_SETUP);
}

static void usbfs_bus_reset_callback(USBFS_Type *base,
				     cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);
	uint8_t setup[USBFS_SETUP_SIZE];

	atomic_clear(&priv->xfer_new);
	atomic_clear(&priv->xfer_done);
	atomic_clear(&priv->sof_seen);
	udc_set_suspended(priv->dev, false);
	priv->ep0_in_packet_len = 0U;
	memset(priv->ep_error, 0, sizeof(priv->ep_error));
	while (k_msgq_get(&priv->setup_queue, setup, K_NO_WAIT) == 0) {
	}
	(void)udc_submit_event(priv->dev, UDC_EVT_RESET, 0);
}

static void usbfs_ep0_write_packet(const struct device *dev, struct net_buf *buf,
				   uint32_t len)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	unsigned int key = irq_lock();
	bool final_packet = (len == buf->len) && !udc_ep_buf_has_zlp(buf);

	priv->ep0_in_packet_len = len;
	if (Cy_USBFS_Dev_Drv_Ep0Write(config->base, buf->data, len,
				    &priv->pdl_context) != len) {
		priv->ep_error[0] = -EIO;
		usbfs_post_xfer_event(priv, USB_CONTROL_EP_IN, true);
		irq_unlock(key);
		return;
	}

	/* PDL must know this is the final packet before its IN acknowledgment. */
	if (final_packet) {
		Cy_USBFS_Dev_Drv_Ep0Read(config->base, NULL, 0U, &priv->pdl_context);
	}
	irq_unlock(key);
}

static void usbfs_ep0_in_callback(USBFS_Type *base,
				  cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);
	const struct device *dev = priv->dev;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
	struct net_buf *buf = udc_buf_peek(cfg);
	struct udc_buf_info *bi;
	uint32_t len;

	if (buf == NULL) {
		LOG_ERR("No request for control IN completion");
		(void)udc_submit_event(dev, UDC_EVT_ERROR, -ENOBUFS);
		return;
	}

	bi = udc_get_buf_info(buf);
	if (!bi->data) {
		return;
	}

	net_buf_pull(buf, priv->ep0_in_packet_len);
	if (buf->len > 0U) {
		len = MIN(USBFS_EP0_MPS, buf->len);
		usbfs_ep0_write_packet(dev, buf, len);
		return;
	}

	if (udc_ep_buf_has_zlp(buf)) {
		udc_ep_buf_clear_zlp(buf);
		usbfs_ep0_write_packet(dev, buf, 0U);
		return;
	}
}

static void usbfs_ep0_out_callback(USBFS_Type *base,
				   cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);
	const struct device *dev = priv->dev;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT);
	struct net_buf *buf = udc_buf_peek(cfg);
	struct udc_buf_info *bi;
	uint32_t len;

	if (buf == NULL) {
		LOG_ERR("No request for control OUT packet");
		(void)udc_submit_event(dev, UDC_EVT_ERROR, -ENOBUFS);
		return;
	}

	bi = udc_get_buf_info(buf);
	if (!bi->data) {
		return;
	}

	len = Cy_USBFS_Dev_Drv_Ep0ReadResult(base, context);
	if (len > net_buf_tailroom(buf)) {
		priv->ep_error[0] = -ENOBUFS;
		usbfs_post_xfer_event(priv, USB_CONTROL_EP_OUT, true);
		return;
	}

	net_buf_add_mem(buf, priv->ep0_packet, len);
	if ((len < USBFS_EP0_MPS) || (net_buf_tailroom(buf) == 0U)) {
		usbfs_post_xfer_event(priv, USB_CONTROL_EP_OUT, true);
		return;
	}

	Cy_USBFS_Dev_Drv_Ep0Read(base, priv->ep0_packet,
				 MIN(USBFS_EP0_MPS, net_buf_tailroom(buf)), context);
}

static void usbfs_sof_callback(USBFS_Type *base,
			       cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);

	atomic_set(&priv->last_sof_ms, (atomic_val_t)k_uptime_get_32());
	atomic_set(&priv->sof_seen, 1);
	if (udc_is_suspended(priv->dev)) {
		udc_set_suspended(priv->dev, false);
		(void)udc_submit_event(priv->dev, UDC_EVT_RESUME, 0);
	}
}

static void usbfs_ep_callback(USBFS_Type *base, uint32_t endpoint,
			      uint32_t error_type,
			      cy_stc_usbfs_dev_drv_context_t *context)
{
	struct udc_infineon_usbfs_data *priv =
		Cy_USBFS_Dev_Drv_GetDevContext(base, context);
	uint8_t ep = (uint8_t)endpoint;

	if (error_type != 0U) {
		priv->ep_error[USB_EP_GET_IDX(ep)] = -EIO;
	}

	usbfs_post_xfer_event(priv, ep, true);
}

static void usbfs_interrupt_handler(const struct device *dev)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	uint32_t cause = Cy_USBFS_Dev_Drv_GetInterruptCauseLo(config->base);
	cy_en_usbfs_dev_drv_ep0_ctrl_state_t old_state = priv->pdl_context.ep0CtrlState;

	Cy_USBFS_Dev_Drv_Interrupt(config->base, cause, &priv->pdl_context);

	if ((cause & USBFS_USBLPM_INTR_CAUSE_LO_RESUME_INTR_Msk) != 0U &&
	    udc_is_suspended(dev)) {
		udc_set_suspended(dev, false);
		(void)udc_submit_event(dev, UDC_EVT_RESUME, 0);
	}

	if (((cause & USBFS_USBLPM_INTR_CAUSE_LO_BUS_RESET_INTR_Msk) == 0U) &&
	    (old_state == CY_USBFS_DEV_DRV_EP0_CTRL_STATE_STATUS_OUT) &&
	    (priv->pdl_context.ep0CtrlState == CY_USBFS_DEV_DRV_EP0_CTRL_STATE_IDLE)) {
		struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
		struct net_buf *buf = udc_buf_peek(cfg);

		if (buf != NULL) {
			net_buf_pull(buf, priv->ep0_in_packet_len);
			usbfs_post_xfer_event(priv, USB_CONTROL_EP_IN, true);
		}
	}

	if (((cause & USBFS_USBLPM_INTR_CAUSE_LO_BUS_RESET_INTR_Msk) == 0U) &&
	    (old_state == CY_USBFS_DEV_DRV_EP0_CTRL_STATE_STATUS_IN) &&
	    (priv->pdl_context.ep0CtrlState == CY_USBFS_DEV_DRV_EP0_CTRL_STATE_IDLE)) {
		usbfs_post_xfer_event(priv, USB_CONTROL_EP_IN, true);
	}
}

static void usbfs_irq_handler(const void *arg)
{
	usbfs_interrupt_handler(arg);
}

static int usbfs_setup_data_endpoint(const struct device *dev,
				     struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	cy_stc_usb_dev_ep_config_t pdl_cfg = {
		.enableEndpoint = true,
		.allocBuffer = true,
		.maxPacketSize = cfg->mps,
		.bufferSize = cfg->mps,
		.endpointAddr = cfg->addr,
		.attributes = cfg->attributes,
	};
	cy_en_usbfs_dev_drv_status_t status;

	status = Cy_USBFS_Dev_Drv_AddEndpoint(config->base, &pdl_cfg,
					      &((struct udc_infineon_usbfs_data *)
						udc_get_private(dev))->pdl_context);
	if (status != CY_USBFS_DEV_DRV_SUCCESS) {
		LOG_ERR("Failed to add endpoint 0x%02x (%d)", cfg->addr, status);
		return -EIO;
	}

	return 0;
}

static int udc_infineon_usbfs_ep_enqueue(const struct device *dev,
					struct udc_ep_config *cfg,
					struct net_buf *buf)
{
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);

	udc_buf_put(cfg, buf);
	if (!cfg->stat.halted) {
		usbfs_post_xfer_event(priv, cfg->addr, false);
	}

	return 0;
}

static int udc_infineon_usbfs_ep_dequeue(const struct device *dev,
					 struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);
	cy_en_usbfs_dev_drv_status_t status;
	unsigned int key = irq_lock();

	if (ep_idx != 0U) {
		status = Cy_USBFS_Dev_Drv_Abort(config->base, ep_idx, &priv->pdl_context);
		if (status != CY_USBFS_DEV_DRV_SUCCESS) {
			irq_unlock(key);
			LOG_ERR("Failed to abort endpoint 0x%02x (%d)", cfg->addr, status);
			return -EIO;
		}
	}

	usbfs_clear_xfer_events(priv, cfg->addr);
	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);
	irq_unlock(key);
	return 0;
}

static int udc_infineon_usbfs_ep_set_halt(const struct device *dev,
					  struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	cy_en_usbfs_dev_drv_status_t status;

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		Cy_USBFS_Dev_Drv_Ep0Stall(config->base);
		return 0;
	}

	status = Cy_USBFS_Dev_Drv_StallEndpoint(config->base,
						USB_EP_GET_IDX(cfg->addr),
						&((struct udc_infineon_usbfs_data *)
						  udc_get_private(dev))->pdl_context);
	if (status != CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}
	cfg->stat.halted = true;
	return 0;
}

static int udc_infineon_usbfs_ep_clear_halt(const struct device *dev,
					    struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	cy_en_usbfs_dev_drv_status_t status;

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return 0;
	}

	status = Cy_USBFS_Dev_Drv_UnStallEndpoint(config->base,
						  USB_EP_GET_IDX(cfg->addr),
						  &priv->pdl_context);
	if (status != CY_USBFS_DEV_DRV_SUCCESS) {
		return -EIO;
	}

	cfg->stat.halted = false;
	if (udc_buf_peek(cfg) != NULL) {
		usbfs_post_xfer_event(priv, cfg->addr, false);
	}
	return 0;
}

static int udc_infineon_usbfs_ep_enable(const struct device *dev,
					struct udc_ep_config *cfg)
{
	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return 0;
	}

	return usbfs_setup_data_endpoint(dev, cfg);
}

static int udc_infineon_usbfs_ep_disable(const struct device *dev,
					 struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	cy_en_usbfs_dev_drv_status_t status;
	unsigned int key;

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return 0;
	}

	key = irq_lock();
	status = Cy_USBFS_Dev_Drv_RemoveEndpoint(config->base, cfg->addr,
						 &priv->pdl_context);
	if (status != CY_USBFS_DEV_DRV_SUCCESS) {
		irq_unlock(key);
		LOG_ERR("Failed to remove endpoint 0x%02x (%d)", cfg->addr, status);
		return -EIO;
	}

	usbfs_clear_xfer_events(priv, cfg->addr);
	udc_ep_cancel_queued(dev, cfg);
	udc_ep_set_busy(cfg, false);
	irq_unlock(key);
	return 0;
}

static int udc_infineon_usbfs_set_address(const struct device *dev, uint8_t addr)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);

	Cy_USBFS_Dev_Drv_SetAddress(config->base, addr, &priv->pdl_context);
	return 0;
}

static int udc_infineon_usbfs_enable(const struct device *dev)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	int ret;

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT,
				   USB_EP_TYPE_CONTROL, USBFS_EP0_MPS, 0U) != 0) {
		return -EIO;
	}
	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN,
				   USB_EP_TYPE_CONTROL, USBFS_EP0_MPS, 0U) != 0) {
		(void)udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT);
		return -EIO;
	}

	atomic_clear(&priv->sof_seen);
	atomic_set(&priv->last_sof_ms, (atomic_val_t)k_uptime_get_32());
	Cy_USBFS_Dev_Drv_Enable(config->base, &priv->pdl_context);
	config->irq_config_func();
	return 0;
}

static int udc_infineon_usbfs_disable(const struct device *dev)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);

	irq_disable(config->irq_num);
	atomic_clear(&priv->xfer_new);
	atomic_clear(&priv->xfer_done);
	memset(priv->ep_error, 0, sizeof(priv->ep_error));
	atomic_clear(&priv->sof_seen);
	Cy_USBFS_Dev_Drv_Disable(config->base, &priv->pdl_context);
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN) != 0) {
		return -EIO;
	}
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT) != 0) {
		return -EIO;
	}
	return 0;
}

static enum udc_bus_speed udc_infineon_usbfs_device_speed(const struct device *dev)
{
	return UDC_BUS_SPEED_FS;
}

static int udc_infineon_usbfs_init(const struct device *dev)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	cy_stc_usbfs_dev_drv_config_t pdl_config = {
		.mode = CY_USBFS_DEV_DRV_EP_MANAGEMENT_CPU,
		.dmaConfig = {0},
		.epBuffer = NULL,
		.epBufferSize = 0U,
		.intrLevelSel = CY_USBFS_DEV_DRV_SET_SOF_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_BUS_RESET_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP0_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_LPM_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_RESUME_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_ARB_EP_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP1_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP2_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP3_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP4_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP5_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP6_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP7_LVL(CY_USBFS_DEV_DRV_LVL_LOW) |
				CY_USBFS_DEV_DRV_SET_EP8_LVL(CY_USBFS_DEV_DRV_LVL_LOW),
		.enableLpm = false,
		.epAccess = CY_USBFS_DEV_DRV_USE_8_BITS_DR,
	};
	cy_en_usbfs_dev_drv_status_t status;
	struct udc_data *data = dev->data;
	uint32_t pclk_freq;

	if (!device_is_ready(config->reset_clock_dev)) {
		LOG_ERR("USB reset clock is not ready");
		return -ENODEV;
	}

	if (ifx_cat1_utils_peri_pclk_assign_divider(PCLK_USB_CLOCK_DEV_BRS,
						   &config->reset_clock) != CY_SYSCLK_SUCCESS) {
		LOG_ERR("Failed to assign USB bus-reset clock");
		return -EIO;
	}

	pclk_freq = ifx_cat1_utils_peri_pclk_get_frequency(PCLK_USB_CLOCK_DEV_BRS,
							   &config->reset_clock);
	if ((pclk_freq == 0U) || (pclk_freq > 100000U)) {
		LOG_ERR("USB bus-reset clock must not exceed 100 kHz (got %u Hz)", pclk_freq);
		return -EINVAL;
	}

	status = Cy_USBFS_Dev_Drv_Init(config->base, &pdl_config, &priv->pdl_context);
	if (status != CY_USBFS_DEV_DRV_SUCCESS) {
		LOG_ERR("USBFS PDL initialization failed (%d)", status);
		return -EIO;
	}

	Cy_USBFS_Dev_Drv_SetDevContext(config->base, priv, &priv->pdl_context);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_BUS_RESET,
						 usbfs_bus_reset_callback, &priv->pdl_context);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_SETUP,
						 usbfs_setup_callback, &priv->pdl_context);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_IN,
						 usbfs_ep0_in_callback, &priv->pdl_context);
	Cy_USBFS_Dev_Drv_RegisterServiceCallback(config->base, CY_USB_DEV_EP0_OUT,
						 usbfs_ep0_out_callback, &priv->pdl_context);
	Cy_USBFS_Dev_Drv_RegisterSofCallback(config->base, usbfs_sof_callback,
					     &priv->pdl_context);
	for (uint32_t ep = 1U; ep <= USBFS_DATA_EP_COUNT; ep++) {
		Cy_USBFS_Dev_Drv_RegisterEndpointCallback(config->base, ep,
							  usbfs_ep_callback,
							  &priv->pdl_context);
	}

	priv->initialized = true;
	data->caps.rwup = false;
	data->caps.out_ack = true;
	data->caps.mps0 = UDC_MPS0_8;
	return 0;
}

static int udc_infineon_usbfs_shutdown(const struct device *dev)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);

	if (priv->initialized) {
		Cy_USBFS_Dev_Drv_DeInit(config->base, &priv->pdl_context);
		priv->initialized = false;
	}
	return 0;
}

static void udc_infineon_usbfs_start_xfer(const struct device *dev,
					  struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	struct net_buf *buf = udc_buf_peek(cfg);
	struct udc_buf_info *bi;
	uint8_t ep = cfg->addr;
	uint32_t len;
	cy_en_usbfs_dev_drv_status_t status;

	if ((buf == NULL) || cfg->stat.halted || udc_ep_is_busy(cfg)) {
		return;
	}

	bi = udc_get_buf_info(buf);
	if ((ep == USB_CONTROL_EP_OUT) && bi->setup) {
		return;
	}

	if (ep == USB_CONTROL_EP_IN) {
		if (bi->data) {
			len = MIN(USBFS_EP0_MPS, buf->len);
			udc_ep_set_busy(cfg, true);
			usbfs_ep0_write_packet(dev, buf, len);
		} else if (bi->status) {
			udc_ep_set_busy(cfg, true);
			(void)Cy_USBFS_Dev_Drv_Ep0Write(config->base, NULL, 0U,
							&priv->pdl_context);
		}
		return;
	}

	if (ep == USB_CONTROL_EP_OUT) {
		if (bi->data) {
			udc_ep_set_busy(cfg, true);
			Cy_USBFS_Dev_Drv_Ep0Read(config->base, priv->ep0_packet,
						 MIN(USBFS_EP0_MPS, net_buf_tailroom(buf)),
						 &priv->pdl_context);
		}
		return;
	}

	udc_ep_set_busy(cfg, true);
	if (USB_EP_DIR_IS_IN(ep)) {
		len = MIN(cfg->mps, buf->len);
		status = Cy_USBFS_Dev_Drv_LoadInEndpoint(config->base,
							 USB_EP_GET_IDX(ep), buf->data,
							 len, &priv->pdl_context);
		if (status != CY_USBFS_DEV_DRV_SUCCESS) {
			udc_ep_set_busy(cfg, false);
			priv->ep_error[USB_EP_GET_IDX(ep)] = -EIO;
			usbfs_post_xfer_event(priv, ep, true);
		}
	} else {
		Cy_USBFS_Dev_Drv_EnableOutEndpoint(config->base,
						   USB_EP_GET_IDX(ep),
						   &priv->pdl_context);
	}
}

static void udc_infineon_usbfs_complete_xfer(const struct device *dev,
					     struct udc_ep_config *cfg)
{
	const struct udc_infineon_usbfs_config *config = dev->config;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	struct net_buf *buf = udc_buf_peek(cfg);
	struct udc_buf_info *bi;
	uint8_t ep = cfg->addr;
	uint32_t len;
	int err = 0;
	int32_t error = priv->ep_error[USB_EP_GET_IDX(ep)];

	priv->ep_error[USB_EP_GET_IDX(ep)] = 0;
	if (buf == NULL) {
		LOG_ERR("No request for endpoint 0x%02x completion", ep);
		(void)udc_submit_event(dev, UDC_EVT_ERROR, -ENOBUFS);
		return;
	}

	bi = udc_get_buf_info(buf);
	if ((ep != USB_CONTROL_EP_IN) && (ep != USB_CONTROL_EP_OUT)) {
		if (error != 0) {
			err = error;
		} else if (USB_EP_DIR_IS_IN(ep)) {
			len = MIN(cfg->mps, buf->len);
			net_buf_pull(buf, len);
			if ((buf->len > 0U) || udc_ep_buf_has_zlp(buf)) {
				if ((buf->len == 0U) && udc_ep_buf_has_zlp(buf)) {
					udc_ep_buf_clear_zlp(buf);
					len = 0U;
				} else {
					len = MIN(cfg->mps, buf->len);
				}
				if (Cy_USBFS_Dev_Drv_LoadInEndpoint(config->base,
						USB_EP_GET_IDX(ep), buf->data, len,
						&priv->pdl_context) == CY_USBFS_DEV_DRV_SUCCESS) {
					return;
				}
				err = -EIO;
			}
		} else {
			uint32_t act_size = 0U;

			if (Cy_USBFS_Dev_Drv_ReadOutEndpoint(config->base,
					USB_EP_GET_IDX(ep), net_buf_tail(buf),
					net_buf_tailroom(buf), &act_size,
					&priv->pdl_context) != CY_USBFS_DEV_DRV_SUCCESS) {
				err = -ENOBUFS;
			} else {
				net_buf_add(buf, act_size);
				if ((act_size == cfg->mps) && (net_buf_tailroom(buf) > 0U)) {
					Cy_USBFS_Dev_Drv_EnableOutEndpoint(config->base,
						USB_EP_GET_IDX(ep), &priv->pdl_context);
					return;
				}
			}
		}
	} else {
		if (error != 0) {
			err = error;
		} else if ((ep == USB_CONTROL_EP_IN) && !bi->data && !bi->status) {
			LOG_ERR("Unexpected control IN request state");
			err = -EINVAL;
		}
	}

	buf = udc_buf_get(cfg);
	udc_ep_set_busy(cfg, false);
	if (buf != NULL) {
		(void)udc_submit_ep_event(dev, buf, err);
	}

	udc_infineon_usbfs_start_xfer(dev, cfg);
}

static void udc_infineon_usbfs_thread_handler(const struct device *dev)
{
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	struct udc_ep_config *cfg;
	uint8_t setup[USBFS_SETUP_SIZE];
	uint32_t events;
	uint32_t eps;
	uint8_t ep;

	events = k_event_wait_safe(&priv->events, USBFS_EVT_ALL, false, K_MSEC(3));
	udc_lock_internal(dev, K_FOREVER);

	while (k_msgq_get(&priv->setup_queue, setup, K_NO_WAIT) == 0) {
		udc_setup_received(dev, setup);
	}

	if ((events & USBFS_EVT_XFER_DONE) != 0U) {
		eps = (uint32_t)atomic_clear(&priv->xfer_done);
		while (eps != 0U) {
			unsigned int bit = find_lsb_set(eps) - 1U;

			eps &= ~BIT(bit);
			ep = usbfs_bit_to_ep((uint8_t)bit);
			cfg = udc_get_ep_cfg(dev, ep);
			udc_infineon_usbfs_complete_xfer(dev, cfg);
		}
	}

	if ((events & USBFS_EVT_XFER_NEW) != 0U) {
		eps = (uint32_t)atomic_clear(&priv->xfer_new);
		while (eps != 0U) {
			unsigned int bit = find_lsb_set(eps) - 1U;

			eps &= ~BIT(bit);
			ep = usbfs_bit_to_ep((uint8_t)bit);
			cfg = udc_get_ep_cfg(dev, ep);
			udc_infineon_usbfs_start_xfer(dev, cfg);
		}
	}

	if ((atomic_get(&priv->sof_seen) != 0) && !udc_is_suspended(dev) &&
	    ((uint32_t)(k_uptime_get_32() - (uint32_t)atomic_get(&priv->last_sof_ms)) >= 3U)) {
		udc_set_suspended(dev, true);
		(void)udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
	}
	udc_unlock_internal(dev);
}

static void udc_infineon_usbfs_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = arg1;

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		udc_infineon_usbfs_thread_handler(dev);
	}
}

static int udc_infineon_usbfs_driver_preinit(const struct device *dev)
{
	struct udc_data *data = dev->data;
	struct udc_infineon_usbfs_data *priv = udc_get_private(dev);
	int err;

	priv->dev = dev;
	k_event_init(&priv->events);
	k_msgq_init(&priv->setup_queue, (char *)priv->setup_queue_data,
		    USBFS_SETUP_SIZE, USBFS_SETUP_QUEUE_SIZE);
	atomic_clear(&priv->xfer_new);
	atomic_clear(&priv->xfer_done);

	data->caps.mps0 = UDC_MPS0_8;
	data->caps.out_ack = true;
	data->caps.addr_before_status = true;

	for (uint8_t ep = 0U; ep < USBFS_EP_COUNT; ep++) {
		udc_infineon_usbfs_ep_cfg_out[ep].addr = ep;
		udc_infineon_usbfs_ep_cfg_in[ep].addr = USB_EP_DIR_IN | ep;

		if (ep == 0U) {
			udc_infineon_usbfs_ep_cfg_out[ep].caps.control = 1U;
			udc_infineon_usbfs_ep_cfg_out[ep].caps.mps = USBFS_EP0_MPS;
			udc_infineon_usbfs_ep_cfg_out[ep].caps.out = 1U;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.control = 1U;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.mps = USBFS_EP0_MPS;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.in = 1U;
		} else if (ep >= USBFS_OUT_EP_FIRST && ep <= USBFS_OUT_EP_LAST) {
			udc_infineon_usbfs_ep_cfg_out[ep].caps.mps = 64U;
			udc_infineon_usbfs_ep_cfg_out[ep].caps.bulk = 1U;
			udc_infineon_usbfs_ep_cfg_out[ep].caps.interrupt = 1U;
			udc_infineon_usbfs_ep_cfg_out[ep].caps.out = 1U;
		} else if (ep >= USBFS_IN_EP_FIRST && ep <= USBFS_IN_EP_LAST) {
			udc_infineon_usbfs_ep_cfg_in[ep].caps.mps = 64U;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.bulk = 1U;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.interrupt = 1U;
			udc_infineon_usbfs_ep_cfg_in[ep].caps.in = 1U;
		}

		if ((ep == 0U) || (ep >= USBFS_OUT_EP_FIRST && ep <= USBFS_OUT_EP_LAST)) {
			err = udc_register_ep(dev, &udc_infineon_usbfs_ep_cfg_out[ep]);
			if (err != 0) {
				return err;
			}
		}
		if ((ep == 0U) || (ep >= USBFS_IN_EP_FIRST && ep <= USBFS_IN_EP_LAST)) {
			err = udc_register_ep(dev, &udc_infineon_usbfs_ep_cfg_in[ep]);
			if (err != 0) {
				return err;
			}
		}
	}

	k_thread_create(&priv->thread, udc_infineon_usbfs_stack,
			K_THREAD_STACK_SIZEOF(udc_infineon_usbfs_stack),
			udc_infineon_usbfs_thread, (void *)dev, NULL, NULL,
			K_PRIO_COOP(CONFIG_UDC_INFINEON_USBFS_THREAD_PRIORITY),
			K_ESSENTIAL, K_NO_WAIT);
	k_thread_name_set(&priv->thread, dev->name);

	return 0;
}

static void udc_infineon_usbfs_lock(const struct device *dev)
{
	k_sched_lock();
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_infineon_usbfs_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
	k_sched_unlock();
}

static const struct udc_api udc_infineon_usbfs_api = {
	.lock = udc_infineon_usbfs_lock,
	.unlock = udc_infineon_usbfs_unlock,
	.device_speed = udc_infineon_usbfs_device_speed,
	.init = udc_infineon_usbfs_init,
	.shutdown = udc_infineon_usbfs_shutdown,
	.enable = udc_infineon_usbfs_enable,
	.disable = udc_infineon_usbfs_disable,
	.set_address = udc_infineon_usbfs_set_address,
	.ep_enable = udc_infineon_usbfs_ep_enable,
	.ep_disable = udc_infineon_usbfs_ep_disable,
	.ep_set_halt = udc_infineon_usbfs_ep_set_halt,
	.ep_clear_halt = udc_infineon_usbfs_ep_clear_halt,
	.ep_enqueue = udc_infineon_usbfs_ep_enqueue,
	.ep_dequeue = udc_infineon_usbfs_ep_dequeue,
};

#define UDC_INFINEON_USBFS_DEVICE_DEFINE(n)                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                            \
	static void udc_infineon_usbfs_irq_config_##n(void)                                    \
	{                                                                                     \
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(n, low, irq),                                 \
			    DT_INST_IRQ_BY_NAME(n, low, priority),                            \
			    usbfs_irq_handler, DEVICE_DT_INST_GET(n), 0);                     \
		irq_enable(DT_INST_IRQ_BY_NAME(n, low, irq));                                \
	}                                                                                     \
	static const struct udc_infineon_usbfs_config udc_infineon_usbfs_config_##n = {        \
		.base = (USBFS_Type *)DT_INST_REG_ADDR(n),                                     \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                    \
		.reset_clock_dev = DEVICE_DT_GET(                                             \
			DT_INST_CLOCKS_CTLR_BY_NAME(n, bus_reset)),                            \
		.reset_clock = {                                                              \
			.block = IFX_CAT1_PERIPHERAL_GROUP_ADJUST(                             \
				DT_PROP_BY_IDX(DT_INST_CLOCKS_CTLR_BY_NAME(n, bus_reset),       \
					       peri_group, 1),                                 \
				DT_PROP(DT_INST_CLOCKS_CTLR_BY_NAME(n, bus_reset), div_type)),  \
			.channel = DT_PROP(DT_INST_CLOCKS_CTLR_BY_NAME(n, bus_reset), channel),  \
		},                                                                            \
		.irq_config_func = udc_infineon_usbfs_irq_config_##n,                         \
		.irq_num = DT_INST_IRQ_BY_NAME(n, low, irq),                                 \
	};                                                                                    \
	static struct udc_infineon_usbfs_data udc_infineon_usbfs_data_##n;                    \
	static struct udc_data udc_infineon_usbfs_udc_data_##n = {                           \
		.mutex = Z_MUTEX_INITIALIZER(udc_infineon_usbfs_udc_data_##n.mutex),          \
		.priv = &udc_infineon_usbfs_data_##n,                                         \
	};                                                                                    \
	DEVICE_DT_INST_DEFINE(n, udc_infineon_usbfs_driver_preinit, NULL,                    \
			      &udc_infineon_usbfs_udc_data_##n,                           \
			      &udc_infineon_usbfs_config_##n, POST_KERNEL,                  \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,                          \
			      &udc_infineon_usbfs_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_INFINEON_USBFS_DEVICE_DEFINE)
