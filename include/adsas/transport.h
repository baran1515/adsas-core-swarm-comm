/**
 * @file transport.h
 * @brief Link-layer abstraction interface for A.D.S.A.S. Core.
 *
 * The simulation node uses POSIX TCP full-mesh sockets (`src/node.c`).
 * Implementing this minimal vtable lets the same binary framing, CRC16,
 * stream parser, and deterministic task-allocation logic run over:
 *   - UDP broadcast / multicast (lossy mesh emulation)
 *   - SiK / LoRa half-duplex UART radios on STM32 / ESP32
 *   - Loopback buffers for deterministic host testing
 */
#ifndef ADSAS_TRANSPORT_H
#define ADSAS_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct adsas_transport {
    void *ctx;
    /** Transmit a complete binary frame to one peer or ADSAS_BROADCAST. */
    int (*send_frame)(void *ctx, uint8_t dst, const uint8_t *buf, size_t len);
    /** Non-blocking receive of up to @p cap bytes into @p buf; returns bytes read or <=0. */
    int (*recv_bytes)(void *ctx, uint8_t *buf, size_t cap);
    /** Current monotonic clock in milliseconds. */
    uint32_t (*now_ms)(void *ctx);
    /** Release underlying socket/UART handles. */
    void (*close)(void *ctx);
} adsas_transport_t;

#ifdef __cplusplus
}
#endif

#endif /* ADSAS_TRANSPORT_H */
