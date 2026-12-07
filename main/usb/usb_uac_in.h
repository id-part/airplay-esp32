// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Bytes queued in, and free in, TinyUSB's audio IN FIFO.  False before the
 * stack has set the FIFO up. */
bool usb_uac_in_fifo(uint32_t *count, uint32_t *remaining);
