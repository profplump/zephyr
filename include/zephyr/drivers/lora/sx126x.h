/**
 * @file
 * @brief SX126x-specific extensions to the LoRa driver API.
 *
 * Not part of the generic @ref lora_interface API: these expose a hardware
 * capability (radio-internal IRQ timing) specific to the SX126x family.
 */
#ifndef ZEPHYR_INCLUDE_DRIVERS_LORA_SX126X_H_
#define ZEPHYR_INCLUDE_DRIVERS_LORA_SX126X_H_

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name SX126x IRQ source bits
 *
 * Mirror the chip's GetIrqStatus bit positions (DS.SX1261-2.W.APP,
 * 13.3.1), for use with @ref sx126x_irq_timestamp_get. Limited to the
 * sources enabled on DIO1 (SX126X_IRQ_MASK_REQUIRED in the driver).
 *
 * SX126X_IRQ_TS_HEADER_VALID is only enabled when
 * @kconfig{CONFIG_LORA_SX126X_NATIVE_IRQ_TIMESTAMP} is on - with it off
 * it'd fire mid-packet with no consumer. It exists for early-detection
 * use (did a real frame's header actually decode, well before RX_DONE/
 * timeout, checked by polling this at the instant a caller expects it to
 * already have fired rather than waiting on it), not for timing
 * precision over RX_DONE/TX_DONE: bench testing found no useful
 * precision gain there, since what's being measured past that point is
 * MCU/radio clock skew rather than demod timing. It also shares the
 * driver's single last-IRQ timestamp slot with every other bit, so if it
 * coalesces into the same work-queue dispatch as RX_DONE - realistic
 * mid-packet, since DIO1 is edge-triggered and auto-rearms faster than
 * the workqueue can always keep up - @ref sx126x_irq_timestamp_get
 * returns true for both but with the same timestamp, that of whichever
 * edge actually scheduled that dispatch. Fine for "did this stage happen
 * at all", not for ordering or sub-event timing between them.
 *
 * PREAMBLE_DETECTED and CRC_ERR are each both: pollable here, now each
 * backed by its own timestamp field rather than sharing one slot with
 * every other bit, for a caller that only needs "did this already
 * happen" at a point of its own choosing - but also still pushed in
 * real time, see @ref sx126x_set_preamble_cb and
 * @ref sx126x_set_crc_err_cb respectively.
 * @{
 */
#define SX126X_IRQ_TS_TX_DONE          BIT(0)
#define SX126X_IRQ_TS_RX_DONE          BIT(1)
#define SX126X_IRQ_TS_PREAMBLE_DETECTED BIT(2)
#define SX126X_IRQ_TS_HEADER_VALID     BIT(4)
#define SX126X_IRQ_TS_CRC_ERR          BIT(6)
#define SX126X_IRQ_TS_RX_TX_TIMEOUT    BIT(9)
/** @} */

/**
 * @brief Callback for PREAMBLE_DETECTED firing on an in-progress RX.
 *
 * Called from the driver's own IRQ workqueue context (not GPIO ISR
 * context - ordinary kernel calls, including scheduling further work,
 * are safe from it, same as any other Zephyr work handler), the moment a
 * preamble is detected - well before the frame finishes and RX_DONE/
 * timeout eventually resolves the reception. No timestamp is passed:
 * this is notification only, for a caller that wants to react while the
 * frame is still arriving (e.g. arm a "did HEADER_VALID follow in time"
 * check) rather than only finding out in hindsight.
 *
 * SYNC_WORD_VALID would have been the more selective choice (fewer false
 * positives than a plain preamble correlation), but it's a GFSK-only IRQ
 * source on this chip - it never fires for a LoRa packet, since LoRa's
 * own sync detection is folded into the preamble/chirp correlation
 * rather than being a distinct demod stage. PREAMBLE_DETECTED is valid
 * for both packet types and is in practice the earliest LoRa-mode signal
 * available before HEADER_VALID.
 *
 * @param dev        SX126x LoRa device
 * @param user_data  As passed to @ref sx126x_set_preamble_cb
 */
typedef void (*sx126x_preamble_cb)(const struct device *dev, void *user_data);

/**
 * @brief Get notified, in real time, when PREAMBLE_DETECTED fires.
 *
 * PREAMBLE_DETECTED is already enabled on DIO1 whenever
 * @kconfig{CONFIG_LORA_SX126X_NATIVE_IRQ_TIMESTAMP} is on (see
 * SX126X_IRQ_MASK_EARLY_DETECT in the driver) - this only registers a
 * callback for it, with no DIO1/register changes of its own, so it's
 * safe to call regardless of radio state. With no callback registered
 * (the default), the bit still fires on DIO1 but is simply not acted on.
 * One callback for the whole device - a second call replaces the first.
 *
 * @param dev        SX126x LoRa device
 * @param cb         Callback to invoke, or NULL to unregister
 * @param user_data  Opaque pointer passed through to @p cb
 */
void sx126x_set_preamble_cb(const struct device *dev, sx126x_preamble_cb cb, void *user_data);

/**
 * @brief Callback for CRC_ERR firing on a completed RX.
 *
 * Called from the driver's own IRQ workqueue context (same as
 * @ref sx126x_preamble_cb), the moment a frame finishes with a bad CRC.
 * In async mode (@ref lora_recv_async), the driver's own rx_cb never
 * fires for this case - it delivers good packets and drops bad ones
 * silently - so this is currently the only way a caller finds out a
 * reception actually concluded (rather than never having been a real
 * frame at all; see @ref sx126x_set_preamble_cb's own HEADER_VALID-check
 * use case, which this complements: once HEADER_VALID has fired, a
 * caller is guaranteed one of the driver's own rx_cb (good CRC) or this
 * callback (bad CRC) eventually, not just a timeout).
 *
 * rssi/snr are the packet-status pair the driver already reads via
 * GetPacketStatus for every completed RX, good or bad CRC - computed
 * right before the CRC_ERR check, previously just discarded on this path
 * since nothing consumed it. Passing them through costs no extra chip
 * read; they describe this bad-CRC frame itself, not a live/instantaneous
 * channel read taken later.
 *
 * @param dev        SX126x LoRa device
 * @param rssi       Packet RSSI in dBm, as read for this frame
 * @param snr        Packet SNR in dB, as read for this frame
 * @param user_data  As passed to @ref sx126x_set_crc_err_cb
 */
typedef void (*sx126x_crc_err_cb)(const struct device *dev, int16_t rssi, int8_t snr,
				   void *user_data);

/**
 * @brief Get notified, in real time, when a reception concludes with a
 * bad CRC.
 *
 * CRC_ERR is already enabled on DIO1 unconditionally (SX126X_IRQ_MASK_
 * REQUIRED, needed for the driver's own RX handling) - this only
 * registers a callback for it, with no DIO1/register changes of its
 * own, so it's safe to call regardless of radio state. One callback for
 * the whole device - a second call replaces the first.
 *
 * @param dev        SX126x LoRa device
 * @param cb         Callback to invoke, or NULL to unregister
 * @param user_data  Opaque pointer passed through to @p cb
 */
void sx126x_set_crc_err_cb(const struct device *dev, sx126x_crc_err_cb cb, void *user_data);

/**
 * @brief Get a precise timestamp for the most recent occurrence of one
 * SX126x radio IRQ.
 *
 * @param dev      SX126x LoRa device
 * @param irq_bit  Single @c SX126X_IRQ_TS_* bit to query
 * @param ns_out   Set to the absolute event timestamp, in nanoseconds,
 *                 on the same timebase as @ref k_uptime_ticks
 * @return true if @p irq_bit was set in the most recent IRQ status read,
 *         and @p ns_out was written; false otherwise (including when
 *         @kconfig{CONFIG_LORA_SX126X_NATIVE_IRQ_TIMESTAMP} is disabled)
 */
bool sx126x_irq_timestamp_get(const struct device *dev, uint16_t irq_bit, uint64_t *ns_out);

/**
 * @brief Get the number of PREAMBLE_DETECTED events seen so far.
 *
 * Own-use state-cache plumbing, not shaped for upstream: a cheap,
 * wraparound-safe "did anything new happen" check for a caller that polls
 * at its own decision points instead of registering a callback just to
 * record that a preamble occurred. Compare against a value saved from an
 * earlier call - any difference means at least one new PREAMBLE_DETECTED
 * fired in between; @ref sx126x_irq_timestamp_get with
 * @ref SX126X_IRQ_TS_PREAMBLE_DETECTED then gives its timestamp. This
 * reports only that a preamble happened, never what it means for a
 * reception still in flight - that interpretation belongs with the caller.
 *
 * @param dev  SX126x LoRa device
 * @return The current generation count (0 before
 *         @kconfig{CONFIG_LORA_SX126X_NATIVE_IRQ_TIMESTAMP} is enabled, or
 *         before the first PREAMBLE_DETECTED)
 */
uint32_t sx126x_preamble_generation_get(const struct device *dev);

/**
 * @brief Listen-before-talk send: CAD, then transmit only if clear, with
 * no sleep/wake round-trip between the two, and a caller-bounded CAD
 * phase.
 *
 * Own-use, not shaped for upstream: @ref lora_send_async's generic
 * cad.mode == LORA_CAD_MODE_LBT path covers the same fused hand-off, but
 * through @ref lora_send's own fixed wait, with no way for a caller to
 * bound the CAD phase on its own. This exists for a caller (e.g. a TDMA
 * slot scheduler) that needs to fail fast on a busy channel instead of
 * blocking.
 *
 * @param dev         SX126x LoRa device, already configured via
 *                    @ref lora_config
 * @param data        Payload to send if the channel is clear
 * @param len         Payload length
 * @param cad_timeout Bound on the CAD phase only. Once CAD comes back
 *                    clear and the radio commits to transmitting, the
 *                    wait for TX completion is bounded separately (by the
 *                    radio's own hardware TX timeout) so a short
 *                    @p cad_timeout here can never abort an in-flight
 *                    transmission.
 * @return 1 if the channel was busy and nothing was sent, 0 if the frame
 *         was sent, or a negative error code (including -ETIMEDOUT if
 *         CAD itself never completed within @p cad_timeout)
 */
int sx126x_lora_send_lbt(const struct device *dev, const uint8_t *data, uint32_t len,
			 k_timeout_t cad_timeout);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_LORA_SX126X_H_ */
