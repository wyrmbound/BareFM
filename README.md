# BareFM

An FM transmitter on a bare ESP32, with no FM chip. Stream music from your phone over Bluetooth and hear it on a nearby FM radio.

**Status:** hobby experiment. v3.0 has been heard on a real FM radio and on an SDR at 106.1 MHz. Sound is mono, and the signal is wide because there is no output filter yet.

## How it works

The ESP32's audio clock (APLL) is sent out of GPIO0 as a square wave at one third of the FM frequency. The square wave's 3rd harmonic lands in the FM band:

    106.1 MHz / 3 = 35.37 MHz on the pin

To carry sound, the code nudges the APLL's fine-tuning value 44,100 times per second. Each step moves the FM signal by about 152.6 Hz.

## What you need

- A classic ESP32 board (ESP-WROOM-32) with a 40 MHz crystal. Other ESP32 types are untested.
- A short, good USB cable. Weak power causes resets.
- Arduino IDE with the "esp32 by Espressif Systems" boards package
- The [ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP) library. Do not install its companion `audio-tools` library; it broke the build here.

GPIO0 is the BOOT button's pad and is not on the header of many 30-pin boards. No antenna wire is needed for a close-range test.

## Use it

1. Clone this repo and open `BareFM.ino`. The folder must be named `BareFM`.
2. Change `AP_PASS` near the top of the sketch. It needs at least 8 characters.
3. Choose **ESP32 Dev Module**, and set **Partition Scheme** to **Huge APP (3MB No OTA/1MB SPIFFS)**.
4. Upload. If it hangs on "Connecting...", hold BOOT.
5. Join the `BareFM` Wi-Fi network and open http://192.168.4.1.
6. Set the frequency, volume and name, then press **GO LIVE**. Wi-Fi turns off and Bluetooth turns on.
7. Pair your phone with `BareFM` and play music.

Press EN to go back to setup. Settings are saved. The control page and code comments are in Spanish.

## Known limits

- **No filter.** The pin also puts out a strong signal at one third of the FM frequency, plus other harmonics. Use a band-pass filter before adding any antenna.
- **Mono only, no RDS.** The modulation loop is too slow for either. The station name is only shown on the control page.
- **Wi-Fi and Bluetooth do not run together.** Using both at once made pairing hang.

## Before you transmit

Rules for FM transmitters differ by country, and you are responsible for following yours. Keep it at very short range on an unused frequency, and do not add an amplifier. This is not a certified device.
