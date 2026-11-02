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
 * sources always enabled on DIO1 (SX126X_IRQ_MASK_REQUIRED in the
 * driver) - the finer-grained demod sub-stages (preamble detected, sync
 * word valid, header valid) aren't exposed here: bench testing found no
 * useful added precision over RX_DONE/TX_DONE, which is where the
 * driver's own TX/RX dwell time is stable enough that what's actually
 * being measured past that point is MCU/radio clock skew, not timing
 * resolution.
 * @{
 */
#define SX126X_IRQ_TS_TX_DONE       BIT(0)
#define SX126X_IRQ_TS_RX_DONE       BIT(1)
#define SX126X_IRQ_TS_CRC_ERR       BIT(6)
#define SX126X_IRQ_TS_RX_TX_TIMEOUT BIT(9)
/** @} */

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

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_LORA_SX126X_H_ */
