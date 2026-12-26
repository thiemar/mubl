/*
 * Hardware abstraction for the STM32, GD32E230 and SG2002 ports and the host simulation.
 * Links are polled. Each family supplies a millisecond timebase.
 */
#ifndef MUBL_HAL_H
#define MUBL_HAL_H

#include "mubl.h"

/* ---- System ------------------------------------------------------------------------------- */

void hal_init(void);                       /* clocks, tick, watchdog, board pins */
uint32_t hal_millis(void);
void hal_delay_us(uint32_t us);
void hal_watchdog_refresh(void);
void hal_unique_id(uint8_t out[16]);       /* MCU unique ID, zero padded to 16 bytes */
uint32_t hal_idcode(void);                 /* DBGMCU IDCODE */
bool hal_hold_pin(void);                   /* the board's "stay in bootloader" input is asserted */
void hal_led(bool on);
__attribute__((noreturn)) void hal_reset(void);

/* Leave the bootloader: hal_deinit returns the peripherals and clocks to their reset state (the
 * handoff is written before it), then hal_start_app jumps. */
void hal_deinit(void);
__attribute__((noreturn)) void hal_start_app(void);

/* Run fn(arg) and return true, or return false if it raised a bus fault (an uncorrectable flash
 * ECC error).  Without MUBL_FLASH_ECC this just calls fn. */
bool hal_guarded(void (*fn)(void*), void* arg);

/* ---- Flash (absolute addresses inside the application region) ------------------------------ */

/* The erase unit containing addr: [*start, *end). */
void hal_flash_sector(uint32_t addr, uint32_t* start, uint32_t* end);
bool hal_flash_erase(uint32_t start);
/* Program one MUBL_FLASH_GRANULE-byte unit at a granule-aligned, erased address. */
bool hal_flash_program(uint32_t addr, const uint8_t* data);

/* ---- CAN (one interface) ------------------------------------------------------------------ */

#if MUBL_DRONECAN
#include "dronecan.h"

MUBL_STATIC_ASSERT(offsetof(dc_frame_t, data) % 4U == 0U, "the drivers move frame data in words");

/* (Re)start the controller.  Listen-only sends nothing, not even ACKs (autobaud).  Until
 * hal_can_filter is called every extended data frame is received. */
bool hal_can_start(uint32_t bitrate, bool listen_only);
/* Receive only service frames addressed to node_id (node_id 0: everything again). */
void hal_can_filter(uint8_t node_id);
bool hal_can_receive(dc_frame_t* frame);
bool hal_can_send(const dc_frame_t* frame);   /* waits up to MUBL_CAN_TX_TIMEOUT_MS for room */
bool hal_can_sent(void);                      /* every frame has left: none waits for the bus or an ACK */
/* True once since the last call if the controller saw a protocol error (wrong bitrate). */
bool hal_can_error(void);
void hal_can_stop(void);
#endif

/* ---- UART ports (0, 1) -------------------------------------------------------------------- */

#if MUBL_SERIAL || MUBL_SRXL2
void hal_uart_start(uint8_t port, uint32_t baud);
int hal_uart_getc(uint8_t port);           /* a received byte, or -1 */
void hal_uart_write(uint8_t port, const uint8_t* data, uint16_t n);  /* returns when sent */
void hal_uart_stop(uint8_t port);
#endif

/* ---- USB CDC-ACM device (src/hal/usb) ------------------------------------------------------ */

#if MUBL_USB
#define HAL_USB_RESET 1U          /* hal_usb_poll events: the host reset the bus */
#define HAL_USB_SOF 2U            /* a start-of-frame since the last poll: a host is driving the bus */
#define HAL_USB_CONFIGURED 4U     /* the host has selected the configuration */
void hal_usb_start(void);                  /* peripheral on, attach to the bus (D+ pull-up) */
uint8_t hal_usb_poll(void);                /* enumeration, requests, data; returns HAL_USB_* */
int hal_usb_getc(void);                    /* a received byte, or -1 (the host is held off meanwhile) */
bool hal_usb_write(const uint8_t* data, uint16_t n);   /* queue all or nothing; false if not possible */
void hal_usb_stop(void);                   /* send what is queued (briefly), detach, peripheral off */
#endif

#endif /* MUBL_HAL_H */
