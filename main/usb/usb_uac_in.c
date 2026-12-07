// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/* Compiled into the TinyUSB target (see main/CMakeLists.txt), the only one
 * that can include tusb.h. */

#include "usb_uac_in.h"

#include "tusb.h"

bool usb_uac_in_fifo(uint32_t *count, uint32_t *remaining) {
  tu_fifo_t *ff = tud_audio_get_ep_in_ff();
  if (ff == NULL) {
    return false;
  }
  *count = tu_fifo_count(ff);
  *remaining = tu_fifo_remaining(ff);
  return true;
}
