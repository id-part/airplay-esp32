// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/**
 * USB Audio Class (UAC) output — ESP32 as a USB audio source
 *
 * The ESP32 enumerates as a USB microphone (audio input device) on the
 * connected host.  Decoded AirPlay audio is fed to the host via the UAC
 * input callback.  This allows direct connection to USB-input amplifiers
 * or recording on a PC with software like Audacity.
 *
 * Uses the espressif/usb_device_uac managed component which handles all
 * USB descriptor, endpoint, and class-level protocol details.
 *
 * The playback task never waits for the host: it paces itself on a drain
 * clock and writes into a ring that overwrites its oldest audio, so the
 * stream keeps going while nobody reads it.  The first read of a new
 * stream trims the ring back to the working depth.
 */

#include "audio_output.h"

#include "audio_receiver.h"
#include "dac.h"
#include "audio_resample.h"
#include "led.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rtsp_server.h"
#include "usb_device_uac.h"
#include "usb_bus.h"
#include "usb_uac_in.h"
#include <stdlib.h>
#include <string.h>

#define TAG           "audio_usb"
#define OUTPUT_RATE   CONFIG_OUTPUT_SAMPLE_RATE_HZ
#define FRAME_SAMPLES 352
#define FRAME_BYTES   4 /* stereo 16-bit */

#if CONFIG_OUTPUT_SAMPLE_RATE_HZ != CONFIG_UAC_SAMPLE_RATE
#error \
    "USB audio output requires CONFIG_OUTPUT_SAMPLE_RATE_HZ to match CONFIG_UAC_SAMPLE_RATE"
#endif

/* Max output frames after resampling one input frame */
#define MAX_RESAMPLE_FRAMES \
  ((size_t)((FRAME_SAMPLES + 2) * ((double)OUTPUT_RATE / 44100) + 16))

#if CONFIG_FREERTOS_UNICORE
#define PLAYBACK_CORE 0
#else
#define PLAYBACK_CORE 1
#endif

/* How far ahead of the host the producer stays, counting the ring, the
 * component's mic buffer and TinyUSB's IN FIFO.  The ring dips ~20 ms below
 * this before the producer's next 10 ms tick tops it up. */
#define USB_TARGET_LEAD_US 60000

#define USB_RING_FRAMES ((uint32_t)OUTPUT_RATE / 10U) /* 100 ms */

/* Reads come every 10 ms; a longer pause means the host closed the stream. */
#define USB_HOST_IDLE_US 50000U

/* Hold the IN FIFO at half its depth by giving the host a few frames more
 * or fewer than the nominal packet: the supply then follows the host's
 * clock.  Gain 1/64 per packet, at most 8 frames either way. */
#define USB_FIFO_SERVO_SHIFT 6
#define USB_FIFO_SERVO_MAX   8

static volatile bool flush_requested = false;
static volatile int source_rate = 44100;
static volatile bool resample_reinit_needed = false;

/* ── Ring and drain clock ─────────────────────────────────────────────
 * The ring counts frames with free-running read/write indices.  The
 * producer may overwrite, which moves the read index, so both sides work
 * under one spinlock.
 *
 * The drain clock is the instant the last queued frame reaches the host:
 * the host drains everything queued at OUTPUT_RATE, so each append moves it
 * out by the chunk's duration.  The scheduler reads it as the pipeline
 * depth.  Measuring the ring and FIFO instead swings by a 10 ms packet,
 * which the drift servo mistakes for clock error. */

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static int16_t *s_ring;
static uint32_t s_ring_r;
static uint32_t s_ring_w;
static int64_t s_drain_base_us;
static uint64_t s_drain_frames;
static volatile uint32_t s_last_read_us;
static volatile bool s_host_reading;
static bool s_refilling;   /* consumer only */
static int32_t s_fifo_acc; /* consumer only, Q16 frames */

/* The *_locked helpers expect s_lock to be held. */

static int64_t drain_end_us_locked(void) {
  return s_drain_base_us +
         (int64_t)((s_drain_frames * 1000000ULL) / (uint64_t)OUTPUT_RATE);
}

static void drain_append_locked(int64_t now, size_t frames) {
  if (drain_end_us_locked() <= now) {
    s_drain_base_us = now;
    s_drain_frames = 0;
  }
  s_drain_frames += frames;
}

static void drain_set_locked(int64_t now, uint32_t queued_frames) {
  s_drain_base_us = now;
  s_drain_frames = queued_frames;
}

static uint32_t ring_fill_locked(void) {
  return s_ring_w - s_ring_r;
}

static void ring_copy_in_locked(const int16_t *src, uint32_t frames) {
  uint32_t at = s_ring_w % USB_RING_FRAMES;
  uint32_t first = USB_RING_FRAMES - at;
  if (first > frames) {
    first = frames;
  }
  memcpy(&s_ring[at * 2U], src, (size_t)first * FRAME_BYTES);
  memcpy(s_ring, &src[first * 2U], (size_t)(frames - first) * FRAME_BYTES);
  s_ring_w += frames;
}

static void ring_copy_out_locked(uint8_t *dst, uint32_t frames) {
  uint32_t at = s_ring_r % USB_RING_FRAMES;
  uint32_t first = USB_RING_FRAMES - at;
  if (first > frames) {
    first = frames;
  }
  memcpy(dst, &s_ring[at * 2U], (size_t)first * FRAME_BYTES);
  memcpy(dst + ((size_t)first * FRAME_BYTES), s_ring,
         (size_t)(frames - first) * FRAME_BYTES);
  s_ring_r += frames;
}

static uint32_t usb_fifo_frames(void) {
  uint32_t count = 0;
  uint32_t remaining = 0;
  if (!usb_uac_in_fifo(&count, &remaining)) {
    return 0;
  }
  return count / FRAME_BYTES;
}

static bool host_reading(void) {
  return s_host_reading &&
         ((uint32_t)esp_timer_get_time() - s_last_read_us) < USB_HOST_IDLE_US;
}

static int32_t fifo_servo(uint32_t count, uint32_t depth, uint32_t len) {
  /* Our packet goes in just after this reading: aim half a packet low. */
  const int32_t target = (int32_t)(depth / 2U) - (int32_t)(len / 2U);
  const int32_t err_frames = (target - (int32_t)count) / FRAME_BYTES;
  s_fifo_acc +=
      (int32_t)(((int64_t)err_frames * 65536) >> USB_FIFO_SERVO_SHIFT);
  int32_t delta = s_fifo_acc / 65536;
  if (delta > USB_FIFO_SERVO_MAX) {
    delta = USB_FIFO_SERVO_MAX;
  } else if (delta < -USB_FIFO_SERVO_MAX) {
    delta = -USB_FIFO_SERVO_MAX;
  }
  s_fifo_acc -= delta * 65536;
  if (s_fifo_acc > USB_FIFO_SERVO_MAX * 65536) {
    s_fifo_acc = USB_FIFO_SERVO_MAX * 65536;
  } else if (s_fifo_acc < -USB_FIFO_SERVO_MAX * 65536) {
    s_fifo_acc = -USB_FIFO_SERVO_MAX * 65536;
  }
  return delta;
}

/* ── USB UAC input callback ───────────────────────────────────────────
 * Called by the UAC mic task every 10 ms while the host has the stream
 * open.  buf is the component's mic buffer, a whole FIFO deep, so a packet
 * slightly longer than len fits. */

static esp_err_t usb_input_cb(uint8_t *buf, size_t len, size_t *bytes_read,
                              void *cb_ctx) {
  const int64_t now = esp_timer_get_time();
  uint32_t fifo_count = 0;
  uint32_t fifo_free = 0;
  const bool have_fifo = usb_uac_in_fifo(&fifo_count, &fifo_free);
  const uint32_t fifo_frames = fifo_count / FRAME_BYTES;
  const bool starting =
      !s_host_reading || ((uint32_t)now - s_last_read_us) >= USB_HOST_IDLE_US;
  if (starting) {
    s_fifo_acc = 0;
  }
  const int32_t delta =
      have_fifo ? fifo_servo(fifo_count, fifo_count + fifo_free, len) : 0;
  const uint32_t want = (uint32_t)((int32_t)(len / FRAME_BYTES) + delta);

  /* What a ring that ran dry must refill to: the lead less the FIFO. */
  const uint32_t lead_target =
      (uint32_t)(((uint64_t)USB_TARGET_LEAD_US * OUTPUT_RATE) / 1000000ULL);
  const uint32_t ring_target =
      lead_target > fifo_frames + want ? lead_target - fifo_frames : want;

  uint32_t got = 0;
  portENTER_CRITICAL(&s_lock);
  if (starting) {
    /* Keep what the drain clock says is still due, so the audio the
     * scheduler timed plays when it expects. */
    int64_t lead_us = drain_end_us_locked() - now;
    uint32_t lead_frames =
        lead_us > 0 ? (uint32_t)(((uint64_t)lead_us * OUTPUT_RATE) / 1000000ULL)
                    : 0U;
    uint32_t keep = lead_frames > fifo_frames ? lead_frames - fifo_frames : 0;
    uint32_t fill = ring_fill_locked();
    if (keep > fill) {
      keep = fill;
    }
    s_ring_r += fill - keep;
    drain_set_locked(now, keep + fifo_frames);
    s_host_reading = true;
    s_refilling = false;
  } else if (delta > 0) {
    s_drain_frames =
        s_drain_frames > (uint64_t)delta ? s_drain_frames - (uint64_t)delta : 0;
  } else if (delta < 0) {
    s_drain_frames += (uint64_t)(-delta);
  }

  if (s_refilling && ring_fill_locked() >= ring_target) {
    s_refilling = false;
    drain_set_locked(now, ring_fill_locked() + fifo_frames);
  }
  if (!s_refilling) {
    got = ring_fill_locked();
    if (got > want) {
      got = want;
    }
    ring_copy_out_locked(buf, got);
    /* Ran dry: send silence until the ring is back at working depth. */
    s_refilling = got < want;
  }
  s_last_read_us = (uint32_t)now;
  portEXIT_CRITICAL(&s_lock);

  if (got < want) {
    memset(buf + ((size_t)got * FRAME_BYTES), 0,
           (size_t)(want - got) * FRAME_BYTES);
  }
  *bytes_read = (size_t)want * FRAME_BYTES;
  return ESP_OK;
}

/* ── Volume ────────────────────────────────────────────────────────── */

static void apply_volume(int16_t *buf, size_t n) {
  if (dac_controls_volume()) {
    return; // the board's DAC does the volume
  }
  // Ramp toward the target gain instead of applying volume changes
  // instantly.  An abrupt gain step mid-waveform is a discontinuity scaled
  // by the signal's current amplitude — the classic volume "zipper" click,
  // audible on every step of the sender's volume slider.  Approach the
  // target exponentially, stepping once per stereo frame (even indices) so
  // both channels always carry the same gain; the /256 divisor gives a
  // ~3 ms time constant and a worst-case per-frame gain step of ~0.4%,
  // with a minimum step of 1 so the ramp always completes.
  static int32_t cur_q15 = -1;
  int32_t target = airplay_get_volume_q15();
  if (cur_q15 < 0) {
    cur_q15 = target; // first call: no audio has played yet, jump silently
  }
  for (size_t i = 0; i < n; i++) {
    if ((i & 1) == 0 && cur_q15 != target) {
      int32_t diff = target - cur_q15;
      int32_t step = diff / 256;
      if (step == 0) {
        step = diff > 0 ? 1 : -1;
      }
      cur_q15 += step;
    }
    buf[i] = (int16_t)(((int32_t)buf[i] * cur_q15) >> 15);
  }
}

/* ── Playback task ─────────────────────────────────────────────────── */

/* Append, overwriting the oldest audio if the ring is full.  An overwrite
 * while the host reads means the drain clock is off: re-sync it. */
static void ring_append(const int16_t *src, uint32_t frames) {
  const int64_t now = esp_timer_get_time();
  const bool reading = host_reading();
  const uint32_t fifo_frames = reading ? usb_fifo_frames() : 0U;
  if (frames > USB_RING_FRAMES) {
    src += (size_t)(frames - USB_RING_FRAMES) * 2U;
    frames = USB_RING_FRAMES;
  }
  portENTER_CRITICAL(&s_lock);
  uint32_t fill = ring_fill_locked();
  uint32_t over =
      fill + frames > USB_RING_FRAMES ? fill + frames - USB_RING_FRAMES : 0U;
  s_ring_r += over;
  ring_copy_in_locked(src, frames);
  if (over > 0 && reading) {
    drain_set_locked(now, ring_fill_locked() + fifo_frames);
  } else {
    drain_append_locked(now, frames);
  }
  portEXIT_CRITICAL(&s_lock);
}

static void ring_flush(void) {
  const int64_t now = esp_timer_get_time();
  const uint32_t fifo_frames = host_reading() ? usb_fifo_frames() : 0U;
  portENTER_CRITICAL(&s_lock);
  s_ring_r = s_ring_w;
  drain_set_locked(now, fifo_frames);
  portEXIT_CRITICAL(&s_lock);
}

static void wait_for_room(void) {
  while (true) {
    portENTER_CRITICAL(&s_lock);
    int64_t lead_us = drain_end_us_locked() - esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);
    if (lead_us < USB_TARGET_LEAD_US) {
      return;
    }
    vTaskDelay(1);
  }
}

static void playback_task(void *arg) {
  int16_t *pcm = malloc((size_t)(FRAME_SAMPLES + 1) * 2 * sizeof(int16_t));
  int16_t *silence = calloc((size_t)FRAME_SAMPLES * 2, sizeof(int16_t));
  int16_t *resample_buf = malloc(MAX_RESAMPLE_FRAMES * 2 * sizeof(int16_t));
  if (!pcm || !silence || !resample_buf) {
    ESP_LOGE(TAG, "Failed to allocate buffers");
    free(pcm);
    free(silence);
    free(resample_buf);
    vTaskDelete(NULL);
    return;
  }

  while (true) {
    if (resample_reinit_needed) {
      resample_reinit_needed = false;
      audio_resample_init((uint32_t)source_rate, OUTPUT_RATE, 2);
    }
    if (flush_requested) {
      flush_requested = false;
      audio_resample_reset();
      ring_flush();
    }

    /* Wait before rendering: the scheduler asks for the playout time while
     * rendering, and the chunk is appended right after. */
    wait_for_room();

    size_t samples = audio_output_read_source(pcm, FRAME_SAMPLES + 1);
    if (samples > 0) {
      int16_t *play_buf = pcm;
      size_t play_samples = samples;
      if (audio_resample_is_active()) {
        play_samples = audio_resample_process(pcm, samples, resample_buf,
                                              MAX_RESAMPLE_FRAMES);
        play_buf = resample_buf;
      }
      apply_volume(play_buf, play_samples * 2);
      led_audio_feed(play_buf, play_samples);
      ring_append(play_buf, (uint32_t)play_samples);
    } else {
      led_audio_feed(silence, FRAME_SAMPLES);
      ring_append(silence, FRAME_SAMPLES);
    }
  }
}

/* ── Public API ────────────────────────────────────────────────────── */

esp_err_t audio_output_init(void) {
  ESP_LOGI(TAG, "Initialising USB UAC audio output (rate=%d)", OUTPUT_RATE);

  /* Internal RAM: both sides copy in and out under a spinlock. */
  s_ring = heap_caps_malloc((size_t)USB_RING_FRAMES * FRAME_BYTES,
                            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!s_ring) {
    ESP_LOGE(TAG, "Failed to allocate ring buffer");
    return ESP_ERR_NO_MEM;
  }
  s_drain_base_us = esp_timer_get_time();

  uac_device_config_t uac_cfg = {
      .skip_tinyusb_init = false,
      .output_cb = NULL,        /* not a speaker — no host-to-device audio */
      .input_cb = usb_input_cb, /* device-to-host: AirPlay audio out */
      .set_mute_cb = NULL,
      .set_volume_cb = NULL,
      .cb_ctx = NULL,
  };

  esp_err_t err = uac_device_init(&uac_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "UAC device init failed: %s", esp_err_to_name(err));
    heap_caps_free(s_ring);
    s_ring = NULL;
    return err;
  }

  /* A host that powers the board has been talking to the ROM's debug port
   * since boot; make it enumerate us. 500 ms is well past any host's
   * disconnect detection and its 100 ms attach debounce. */
  usb_bus_reconnect(500);

  audio_resample_init(44100, OUTPUT_RATE, 2);
  ESP_LOGI(TAG, "USB UAC output ready");
  return ESP_OK;
}

void audio_output_start(void) {
  xTaskCreatePinnedToCore(playback_task, "usb_play", 4096, NULL,
                          AUDIO_PLAYBACK_TASK_PRIORITY, NULL, PLAYBACK_CORE);
}

void audio_output_flush(void) {
  flush_requested = true;
}

void audio_output_set_source_rate(int rate) {
  if (rate > 0 && rate != source_rate) {
    source_rate = rate;
    resample_reinit_needed = true;
  }
}

uint32_t audio_output_get_hardware_latency_us(void) {
  // USB isochronous audio: ~2ms double-buffered endpoint latency.
  return 2000;
}

bool audio_output_get_pipeline_us(int64_t *now_us, uint32_t *pipeline_us) {
  portENTER_CRITICAL(&s_lock);
  const int64_t now = esp_timer_get_time();
  const int64_t queued_us = drain_end_us_locked() - now;
  portEXIT_CRITICAL(&s_lock);
  *now_us = now;
  *pipeline_us = (uint32_t)(queued_us > 0 ? queued_us : 0) +
                 audio_output_get_hardware_latency_us();
  return true;
}

/* The UAC driver exposes no underrun count, and there is no channel routing
 * to control, so the weak defaults in audio_output_common.c cover the rest of
 * the API. */
