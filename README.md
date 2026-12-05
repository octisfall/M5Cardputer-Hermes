# Hermes for M5Cardputer

Hermes records voice notes and saves text notes on microSD. It also provides a local wireless file manager, a system monitor, and optional conversations through a compatible Hermes bridge.

## English interface

| Home | Settings | System monitor · CPU |
| --- | --- | --- |
| ![Home showing the recorder and wireless disk shortcut](docs/screenshots/home-en.png) | ![Settings with English selected](docs/screenshots/settings-en.png) | ![CPU tab with a load graph and task usage](docs/screenshots/cpu-en.png) |

Rendered from the firmware at 240 × 135. The CPU graph and task readings use sample data.

## Controls

| Key | Action |
| --- | --- |
| Hold `SPACE` | Record a WAV note. Release to save it to microSD. |
| Tap `SPACE` twice, or press `T` | Compose a text note. |
| Tap `SPACE` three times | Open live voice mode. Requires a configured bridge. |
| `2` or `U` on Home | Start the wireless disk. |
| `,` and `/` | Switch between Home, History, Notifications, and Settings. |
| `;` and `.` | Move up and down in lists. |
| `Enter` | Open or select the highlighted item. |
| `Esc` | Go back, or open quick settings from Home. |

In **Settings → Language**, select the row and press `Enter` to toggle Russian or English. The setting is saved on the device and applies immediately to menus, help, status messages, and the wireless disk page. Recorded notes and replies keep their original language.

**По-русски:** с главного экрана нажмите `,`, чтобы открыть «Настройки». Выберите «Язык / Language» клавишами `;` и `.`, затем нажмите `Enter`. Кнопка `2` на главном экране открывает беспроводной диск.

## Wireless disk

Insert a FAT32 microSD card and press `2` from Home. The left QR code connects your phone or computer to the Cardputer Wi-Fi network. The right QR code opens the file manager at `http://192.168.4.1`. Connect with the Wi-Fi name and password shown on the device. The page itself has no sign-in. Use `U` or `Esc` on the Cardputer to stop sharing.

## Build and install

Build with PlatformIO from the repository root.

```sh
pio run -e cardputer
```

The application image is `.pio/build/cardputer/firmware.bin`. It targets the ESP32-S3 Cardputer family with 8 MiB of flash. For M5Launcher, use the application image with a slot large enough for the file. The default PlatformIO layout provides a `0x330000`-byte application slot. Use `pio run -e cardputer -t upload` for a dedicated Hermes device when you intend to write the PlatformIO bootloader and partition layout as well.

## Optional Hermes bridge

The standard build can save and transfer files without a bridge. For assistant replies, notifications, and live voice, build against your own compatible HTTPS endpoint and enter its 64-character device token over USB serial.

```sh
HERMES_BRIDGE_URL=https://hermes.example.com pio run -e cardputer
```

At 115200 baud send `TOKEN <device-token>` followed by Enter. Use a bridge with a certificate chain trusted by `src/tls_roots.cpp`. See the [bridge protocol](docs/BRIDGE.md) for the routes the firmware calls.
