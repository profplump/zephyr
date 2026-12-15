/*
 * Copyright (c) 2026 Carlo Caione <ccaione@baylibre.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_LORA_SX126X_SX126X_INTERNAL_H_
#define ZEPHYR_DRIVERS_LORA_SX126X_SX126X_INTERNAL_H_

#include <zephyr/kernel.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/drivers/lora/sx126x.h>
#include <zephyr/sys/atomic.h>

#include "sx126x_hal.h"
#include "sx126x_regs.h"

enum sx126x_state {
	SX126X_STATE_SLEEP = 0,
	SX126X_STATE_IDLE,
	SX126X_STATE_TX,
	SX126X_STATE_RX,
	SX126X_STATE_RX_DUTY_CYCLE,
	SX126X_STATE_CAD,
	SX126X_STATE_CAD_TX,
	SX126X_STATE_CAD_TX_EXT,
};

/*
 * What a CAD_DONE IRQ arriving in SX126X_STATE_CAD is for - set by
 * whichever op issued the CAD, read back by sx126x_handle_irq_cad_done()
 * to know where the result goes.
 */
enum sx126x_cad_purpose {
	/* A bare lora_cad()/lora_cad_async() query: result goes to
	 * cad_msgq (sync) or cad_cb (async). Exit mode CAD_ONLY.
	 */
	SX126X_CAD_PURPOSE_QUERY,
	/* cad.mode == LORA_CAD_MODE_RX, from sx126x_lora_recv(). Exit mode
	 * CAD_RX: on a detection the radio has already dropped into RX
	 * with no driver action needed, so handle_irq_rx_done() takes it
	 * from there; "no activity" is the whole result, delivered to
	 * rx_msgq like any other recv() outcome.
	 */
	SX126X_CAD_PURPOSE_RECV,
};

struct sx126x_tx_result {
	int status;
};

struct sx126x_rx_result {
	int16_t rssi;
	int8_t snr;
	uint8_t len;
	int status;
};

struct sx126x_cad_result {
	/* 0 = clear, 1 = activity detected, <0 = error */
	int status;
};

struct sx126x_lbt_result {
	/* 1 = channel busy, nothing transmitted; 0 = sent; <0 = error */
	int status;
};

struct sx126x_data {
	struct sx126x_hal_data hal;

	/* Current state (atomic for lock-free state transitions) */
	atomic_t state;
	struct k_mutex lock;

	/* Current configuration */
	struct lora_modem_config config;
	bool config_valid;
	/* Set when the GFSK configuration, rather than the LoRa one,
	 * describes the radio
	 */
	struct lora_modem_config_gfsk gfsk_config;
	bool gfsk;

	/* TX completion via message queue */
	struct k_msgq tx_msgq;
	struct sx126x_tx_result tx_result;

	/* RX completion via message queue */
	struct k_msgq rx_msgq;
	struct sx126x_rx_result rx_result;

	/* RX data buffer (shared between IRQ handler and recv) */
	uint8_t rx_buf[SX126X_MAX_PAYLOAD_LEN];

	/* Async RX callback */
	lora_recv_cb rx_cb;
	void *rx_cb_user_data;

	/* lora_cad() completion via message queue */
	struct k_msgq cad_msgq;
	struct sx126x_cad_result cad_result;

	/* Async CAD callback (lora_cad_async()) */
	lora_cad_cb cad_cb;
	void *cad_cb_user_data;

	/* What an in-flight SX126X_STATE_CAD op is for - see
	 * enum sx126x_cad_purpose.
	 */
	enum sx126x_cad_purpose cad_purpose;

	/* sx126x_lora_send_lbt() completion via message queue. Own-use,
	 * not shaped for upstream - see the function's own doc comment for
	 * why this needs a dedicated fast-fail path the generic cad.mode ==
	 * LORA_CAD_MODE_LBT handling in send_async() can't provide.
	 */
	struct k_msgq lbt_msgq;
	struct sx126x_lbt_result lbt_result;
	/*
	 * Set once a send_lbt() op's CAD comes back clear and SetTx has
	 * been issued, so a caller whose CAD-phase wait times out knows
	 * the radio is already transmitting rather than aborting it - see
	 * sx126x_lora_send_lbt().
	 */
	atomic_t lbt_committed;

	/* RX duty cycle parameters (in SX126x timeout ticks) */
	struct {
		uint32_t rx_period;
		uint32_t sleep_period;
	} duty_cycle;

	/* Async TX signal */
	struct k_poll_signal *tx_async_signal;

	/* Deferred work for interrupt handling */
	struct k_work irq_work;
	const struct device *dev;

#if IS_ENABLED(CONFIG_LORA_SX126X_NATIVE_IRQ_TIMESTAMP)
	/* Own-use state cache, not shaped for upstream: one timestamp per IRQ
	 * source instead of a single shared slot, so a bit that coalesces
	 * into the same work-queue dispatch as another no longer clobbers
	 * it (see sx126x_irq_timestamp_get()'s own doc for the ambiguity
	 * this replaces). ever_status is a sticky OR, never cleared, so a
	 * bit's timestamp stays readable until that same bit fires again -
	 * unlike the old shared-slot irq_status, it's never invalidated by
	 * an unrelated bit's later dispatch.
	 */
	struct {
		uint64_t tx_done_ns;
		uint64_t rx_done_ns;
		uint64_t header_valid_ns;
		uint64_t crc_err_ns;
		uint64_t rx_tx_timeout_ns;
		uint64_t preamble_detected_ns;
		uint16_t ever_status;
	} irq_ts;

	/* Bumped once on every PREAMBLE_DETECTED - a caller compares this
	 * against a value it cached from an earlier read to tell "did a new
	 * preamble happen since I last looked" without the driver having to
	 * know why that matters. See sx126x_preamble_generation_get().
	 */
	uint32_t preamble_generation;

	/* Pushed notification on PREAMBLE_DETECTED - see sx126x_set_preamble_cb() */
	sx126x_preamble_cb preamble_cb;
	void *preamble_cb_user_data;

	/* Pushed notification on CRC_ERR - see sx126x_set_crc_err_cb() */
	sx126x_crc_err_cb crc_err_cb;
	void *crc_err_cb_user_data;
#endif
};

int sx126x_set_packet_type(const struct device *dev, uint8_t type);
int sx126x_set_rx_gain(const struct device *dev, bool boosted);
int sx126x_set_sleep(const struct device *dev);
int sx126x_config_begin(const struct device *dev);
int sx126x_config_carrier(const struct device *dev, uint32_t frequency, int8_t tx_power);

#endif /* ZEPHYR_DRIVERS_LORA_SX126X_SX126X_INTERNAL_H_ */
