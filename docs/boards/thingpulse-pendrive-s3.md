# ThingPulse Pendrive S3

The ThingPulse Pendrive S3 is an ESP32-S3 on a USB stick, with 4 MB of flash, quad PSRAM
and an RGB LED. It has no DAC. It plays AirPlay over **USB**: plugged into a computer, a
USB amplifier or an active speaker, it enumerates as a stereo USB Audio Class *source*
(a microphone, to the host), and everything sent to it over AirPlay comes out of that
stream at 48 kHz.

!!! note "Not a USB speaker"

    This is the opposite direction from the [USB speaker](../features/usb-audio.md)
    builds, where the host plays *into* the board. On the Pendrive, the board plays into
    the host.

## Hardware

| Function | GPIO |
| --- | --- |
| RGB LED (WS2812) | 5 |

The board config's `output` is `usb`, so it needs no I2S or S/PDIF pins. That value is
only accepted by firmware built with USB output (the `esp32s3-4m-usb` image); any other
image refuses the preset. Change the LED pin, or add buttons wired to spare GPIOs, on the
device's **Hardware** page — see [custom board configuration](custom.md).

There is no I2S output, so the [software EQ](../features/software-eq.md) is not
available, and the volume is applied in software.

## Building

Prebuilt stable and beta firmware are available from the
[browser installer](../getting-started/flashing.md#generic-boards).

=== "PlatformIO"

    ```bash
    pio run -e thingpulse-pendrive-s3 -t upload
    pio run -e thingpulse-pendrive-s3 -t uploadfs
    ```

=== "ESP-IDF"

    ```bash
    idf.py --preset thingpulse-pendrive-s3 build
    idf.py --preset thingpulse-pendrive-s3 -p /dev/ttyACM0 flash monitor
    ```

The build is the `esp32s3-4m-usb` image (4 MB flash, quad PSRAM, USB output) with this
board's preset as its default. To fit 4 MB it leaves out the DAC, display and Ethernet
drivers, which a board that plays over USB has no use for.

## Related

- [Build environments](../reference/build-environments.md)
- [Custom board configuration](custom.md)
