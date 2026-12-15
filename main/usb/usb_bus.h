// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stdint.h>

/**
 * Drop off the bus for off_ms, then reattach, so the host enumerates the
 * device again.
 *
 * Until the app starts TinyUSB, the S3's native port belongs to the ROM's
 * USB-Serial-JTAG device. TinyUSB takes the PHY over without the D+ pull-up
 * ever dropping, so a host that was already attached (an EP speaker powering
 * the board) sees no disconnect and keeps the debug port's descriptors. The
 * D+ pull-up is held off for off_ms so that it does.
 *
 * Call once, after uac_device_init(); blocks for off_ms.
 */
void usb_bus_reconnect(uint32_t off_ms);
