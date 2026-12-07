// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/* Compiled into the TinyUSB target (see main/CMakeLists.txt), the only one
 * that can include tusb.h. */

#include "usb_uac_in.h"

#include "sdkconfig.h"
#include "tusb.h"

/* Send exactly one nominal packet per USB frame on the audio IN endpoint.
 *
 * TinyUSB only paces IN packets once the host sets the sample rate.  A host
 * that never does (a USB speaker with one rate on offer) otherwise gets each
 * 10 ms mic packet as a burst of full packets followed by empty ones, which
 * it plays as dropouts.  At a fixed size per frame the rate is the host's,
 * and the mic callback matches its supply to it.
 *
 * On DWC2 each packet is staged with tu_fifo_read_n() then sent with
 * usbd_edpt_xfer(); both are wrapped (-Wl,--wrap) to cap the read and send
 * the capped length. */

#define UAC_FRAME_BYTES \
  (CONFIG_UAC_MIC_CHANNEL_NUM * CONFIG_UAC_BYTES_PER_SAMPLE)

static const void *s_capped_buf;
static uint16_t s_capped_len;

uint16_t __real_tu_fifo_read_n(tu_fifo_t *f, void *buffer, uint16_t n);
bool __real_usbd_edpt_xfer(uint8_t rhport, uint8_t ep_addr, uint8_t *buffer,
                           uint16_t total_bytes);

uint16_t __wrap_tu_fifo_read_n(tu_fifo_t *f, void *buffer, uint16_t n) {
  if (f == NULL || f != tud_audio_get_ep_in_ff()) {
    return __real_tu_fifo_read_n(f, buffer, n);
  }
  static uint32_t remainder; /* fractional rates, e.g. 44.1 kHz */
  uint32_t frames = CONFIG_UAC_SAMPLE_RATE / 1000U;
  remainder += CONFIG_UAC_SAMPLE_RATE % 1000U;
  if (remainder >= 1000U) {
    remainder -= 1000U;
    frames++;
  }
  uint32_t want = frames * UAC_FRAME_BYTES;
  uint32_t have = tu_fifo_count(f);
  have -= have % UAC_FRAME_BYTES;
  n = __real_tu_fifo_read_n(f, buffer, (uint16_t)(have < want ? have : want));
  s_capped_buf = buffer;
  s_capped_len = n;
  return n;
}

bool __wrap_usbd_edpt_xfer(uint8_t rhport, uint8_t ep_addr, uint8_t *buffer,
                           uint16_t total_bytes) {
  if (buffer != NULL && buffer == s_capped_buf) {
    total_bytes = s_capped_len;
    s_capped_buf = NULL;
  }
  return __real_usbd_edpt_xfer(rhport, ep_addr, buffer, total_bytes);
}

bool usb_uac_in_fifo(uint32_t *count, uint32_t *remaining) {
  tu_fifo_t *ff = tud_audio_get_ep_in_ff();
  if (ff == NULL) {
    return false;
  }
  *count = tu_fifo_count(ff);
  *remaining = tu_fifo_remaining(ff);
  return true;
}
