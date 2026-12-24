# MiixKey Chameleon firmware

> [!IMPORTANT]
> **MiixKey hardware 1.0.1 only.** Check **Settings → About → HW** on your
> MiixKey. The device may display **1.01** for this hardware revision.
> **Do not install on HW 1.0 or any other revision.**

## Chameleon (nRF) 1.0.3

Version **1.0.3** updates the Chameleon application on the nRF52840.
The main MiixKey firmware and the bootloader are separate and remain unchanged.

The signed 1.0.3 update package is pending publication. The source snapshot
below predates 1.0.3. Building it will produce the earlier firmware.

## Source snapshot

This source snapshot contains the MiixKey adaptation of
[ChameleonUltra](https://github.com/RfidResearchGroup/ChameleonUltra) for the
nRF52840 Ultra target. It includes the UART connection to the host controller
and MiixKey changes to Bluetooth and power management.

The build identifier (reported by `DATA_CMD_GET_GIT_VERSION`) is
`miixkey-<YYYY-MM-DD>-<hash>`: the base name `miixkey`, the
UTC compilation date and the short Git commit hash, with `-dirty` appended when
tracked files have uncommitted changes. Without Git metadata the hash is
omitted; set `GIT_VERSION=...` to override it entirely. The stored application
version fields are based on the original project's `v1.0` tag.

The snapshot includes firmware, bootloader, desktop utility sources, build
definitions, tests, and upstream hardware reference files. Nordic SDK
libraries and SoftDevice images are retained as build inputs. Consult the
component notices under `firmware/nrf52_sdk` for their licenses.

## Build firmware

Use GNU Make and an Arm GNU `arm-none-eabi` toolchain on Linux. The included
Dockerfile describes a Linux build environment with Arm GNU 12.2.rel1.
If the toolchain is installed outside the SDK default location, set
`GNU_INSTALL_ROOT` to its bin directory with a trailing slash.

From the repository root:

```sh
bash firmware/build.sh
```

This compiles the application and bootloader into `firmware/objects/`. The
source build needs no signing key. The optional DFU packaging stage
uses the separately supplied `DFU_SIGNING_KEY` and requires Nordic's
`nrfutil` with `nrf5sdk-tools`, `mergehex`, and `zip`. Use the signing
configuration approved for the intended hardware. Test any recovery package
on the matching hardware before distribution.

## Attribution and changes

This MiixKey source snapshot is dated 2026-12-07. It contains MiixKey changes
to the upstream ChameleonUltra firmware and updated build and version
handling for a source-only checkout.

See [LICENSE](LICENSE), [AUTHORS.md](AUTHORS.md), and the
[upstream project history](https://github.com/RfidResearchGroup/ChameleonUltra/commits/main/).

## Upstream project information

![logo](docs/images/ultra-logo.png)

![ultra picture](docs/images/ultra-overview.png)

# ChameleonUltra Authorized Distributors

Lyon, France: [Lab401](https://lab401.com/)

Santa Ana, United States: [Hackerwarehouse](https://hackerwarehouse.com/)

Hastings, UK: [KSEC](https://labs.ksec.co.uk/product/proxgrind-chameleon-ultra/)

Montreal, Canada: [TechSecurityTools](https://techsecuritytools.com/product/chameleon-ultra/)

Shenzhen, China: [Sneaktechnology](https://sneaktechnology.com)

Guangdong, China: [MTools Tec](https://shop.mtoolstec.com/)

Lazada One, Singapore: [Aliexpress by RRG](https://proxgrind.aliexpress.com/store/1101312023)

# What is it and how to use ?

Read the [available documentation](https://github.com/RfidResearchGroup/ChameleonUltra/wiki).

# Compatible applications

* [ChameleonUltraGUI](https://github.com/GameTec-live/ChameleonUltraGUI)
* [MTools BLE](https://github.com/RfidResearchGroup/ChameleonUltra/wiki/mtoolsble)
* [Mifare Chameleon Tool (iOS only, Beta)](https://apps.apple.com/it/app/mifare-chameleon-tool/id6761231484)
* [Chameleon Ultra (Sailfish OS only)](https://sailfishos-chum.github.io/apps/harbour-chameleon-ultra)

# Videos

*Beware some of the instructions might have changed since recording, check the current documentation when in doubt!*

* [Downloading and compiling the official CLI](https://www.youtube.com/watch?v=VGpAeitNXH0)
* [Downloading ChameleonUltraGUI](https://www.youtube.com/watch?v=rHH7iqbX3nY)
* [ChameleonUltraGUI features overview](https://www.youtube.com/watch?v=YqE8wyVSse4)
* [Using ChameleonUltraGUI and the Chameleon Ultra](https://www.youtube.com/watch?v=9jtKNJ5-kVY)
* [MTools BLE - How to clone a card with ChameleonUltra](https://youtu.be/IvH-xtdW1Wk?si=4exqgAAeJ-kxU3aN)

# Official channels

Where do you find the community?
* [RFID Hacking community discord server](https://t.ly/d4_C)
  * Software/chameleon-dev for firmware and clients development discussions
  * Devices/chameleon-ultra for usage discussions
* [GameTec_live discord server](https://discord.gg/DJ2A4wxncK)

###### Searching for the docs repo? Find it [here](https://github.com/RfidResearchGroup/ChameleonUltraDocs)
