# Changelog

Notable changes to `vumeter_usb`, newest first. The layout follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

Versions up to 1.1.0 were reconstructed from the git log and the changes
themselves. The repository has no release tags, so each version is dated by the
commit that set it in `Cargo.toml`. Commits made after a version bump are listed
under the next version, except for the first days of development, which are all
under 0.1.0. The original commit messages are quoted under each version, except
for the routine `cargo update` commits (over 400 of them), which only touch
`Cargo.lock`.

## [Unreleased]

## [1.1.2] - 2027-01-01

### Changed

- Updated dependencies. The firmware behaves the same as before.

## [1.1.1] - 2026-12-31

### Added

- This changelog.
- README: a feature list, a table of contents, a way to test the meters from a
  shell, notes on connecting them, the tools needed for flashing, and a link to
  the host application.
- The Apache License 2.0 as an alternative to the MIT license, in
  `LICENSE-APACHE`. `Cargo.toml` declares the project as `MIT OR Apache-2.0`.

### Changed

- Updated dependencies, including `rtic-monotonics` 3.1. The firmware behaves the
  same as before.
- Renamed `LICENSE` to `LICENSE-MIT`.

## [1.1.0] - 2026-11-07

Upgrading needs attention: the serial number changes, and the host has to keep
sending commands.

### Added

- All outputs return to minimum when no valid command has arrived for 10
  seconds. Host applications must send at least one command in that time to hold
  the needles.
- All outputs return to minimum when USB is reset, deconfigured, suspended or
  disconnected.
- An incomplete command is discarded after 100 ms without a new byte.
- Panics and unhandled faults set the outputs to minimum and reset the device at
  once. Earlier the firmware just halted.
- Host regression tests, `./build t`.

### Changed

- **The USB serial number includes the wafer number**, so it differs from earlier
  versions. Update `/dev/serial/by-id/` paths and other rules that use it.
- The first valid command cancels the startup sweep, which used to overwrite the
  values set by the host. Channels that the host has not set return to minimum.
- The startup sweep is skipped after a software or watchdog reset.
- The device disconnects from USB briefly at boot, so that the host notices a
  reset or a new firmware without unplugging the cable.
- The watchdog starts before clock and USB setup, and also covers USB servicing
  and PWM updates.
- The build fails with an explanation if the version does not fit in the USB
  device release: at most 99 for major, and 9 for minor and patch.

### Fixed

- Several commands in one USB packet are all applied at once. Earlier only four
  bytes were read for each USB event, so the rest could wait for the next one.
- A command is recognized also when a stray `0xFD` comes right before it.
- Prerelease and build suffixes in the version no longer break the build.

Commits: "Updates & improvements" (e1587f8)

## [1.0.4] - 2026-06-12

- Documentation only: more details in the README and `AGENTS.md`.

Commits: "tunk" (e335c6e)

## [1.0.3] - 2026-03-28

### Changed

- The USB device release (`bcdDevice`) follows the firmware version. It used to
  be always 0.10.

Commits: "Tweak readme" (1188339), "Refactoring" (71aeb68)

## [1.0.2] - 2026-02-15

- README with the hardware, the serial protocol, building and flashing.
- Updated to `stm32f4xx-hal` 0.23 and the Rust 2024 edition. No functional
  changes.

Commits: "Tweaks" (bedaf34), "Refactoring, many updates, add readme" (6b4dab0)

## [1.0.1] - 2024-11-05

### Changed

- The PWM frequency is 50 kHz instead of 1 kHz.
- The USB serial number is made from the unique ID of the microcontroller, so
  that several devices can be told apart. It used to be `4242` for all.

### Fixed

- The startup sweep is back. It was disabled in 1.0.0.

Commits: "Higher pwm freq, real serial#" (37a6f1e)

## [1.0.0] - 2024-11-02

Rewritten on RTIC 2.

### Changed

- **Channels are numbered from zero**: the third byte of a command is
  `0x30`-`0x33` instead of `0x31`-`0x34`. Host applications have to be updated
  together with the firmware.
- The system clock is 84 MHz again, instead of 72 MHz.
- The watchdog timeout is 5 seconds instead of 0.5.
- The USB product name is "PWM Controller", and the serial number `4242`.
- `./build` takes only the operation, as there is just one board to choose.

### Removed

- Support for boards other than the STM32F411 Black Pill, along with the Cargo
  features for selecting one. Blue Pill had been broken since 0.1.5 at the
  latest, and the Nucleo F411 and nRF52840 targets were never finished.
- The startup sweep (until 1.0.1).

Commits: "cargo update" (dc287f9), "Migrate to RTIC 2.1, only support Blackpill"
(1cd98f1)

## [0.1.7] - 2023-03-19

- Updated to `stm32f4xx-hal` 0.15. No functional changes.

Commits: "Update deps" (696d9bf)

## [0.1.6] - 2022-12-28

- Updated to `stm32f4xx-hal` 0.14 and `stm32f1xx-hal` 0.10. No functional
  changes.

Commits: "cargo update" (5ac92bd), "oops" (7073c9e), "Deps updates" (724ee32)

## [0.1.5] - 2022-12-03

### Changed

- Black Pill is the default board again, as Blue Pill support was found to be
  broken for an unknown reason.

Commits: "Bluepill is broken" (5c41b70)

## [0.1.4] - 2022-12-03

### Changed

- The needles rest at minimum before and after the startup sweep, instead of
  slightly above it and near the middle.
- Builds with stable Rust. Nightly is no longer needed.
- The system clock of Black Pill is 72 MHz instead of 84 MHz.
- The USB serial number is `sjm42`.

Commits: "Tweaks" (b5c60e9)

## [0.1.3] - 2022-10-18

### Changed

- Blue Pill is the default board.
- The startup sweep is twice as fast.
- The crate and the binary are named `vumeter_usb` instead of `vumeter-usb`.

Commits: "cargo update" (e8e1f44), "Default to bluepill" (aa9973b), "Tweaks"
(64e011e)

## [0.1.2] - 2022-09-07

### Added

- Support for the STM32F411 Black Pill, which is also the default board. Using a
  Blue Pill needs changes in the source.

### Changed

- The USB product name is "PWM controller", and the serial number `pwm42`.

### Removed

- The busy signal on PB15.

### Fixed

- The PWM outputs work again. In 0.1.1 they were never enabled.

Commits: "Support Black pill" (76fb729), "cargo update" (5020d9e, ef196c1),
"Small tweaks" (236eda5)

## [0.1.1] - 2022-06-20

### Added

- `./build` can flash with DFU, and knows the Black Pill and nRF52840 boards. The
  firmware itself supports only Blue Pill.

### Changed

- The startup sweep is slower, and leaves the needles near the middle.
- Panics halt the firmware, instead of reporting to a debugger.
- The USB product name is "VU meter", and the serial number `vu42`.

Commits: "tweaks" (309cbaf, 4a9d382, 08c3879), "cargo update" (89488a0, 11eff51,
7936f3c, e732db4, 363398d), "Update hal" (c13d817), "Support black pill"
(f5d711a), "Try using pwm in array" (aa26e4d), "cleanup" (969d34c), "Deps
updates" (6bcce51)

## [0.1.0] - 2021-11-08

- First version, for the STM32F103 Blue Pill: four PWM outputs at 1 kHz on
  PA0-PA3, controlled over a USB serial port with four-byte commands.
- A needle sweep at startup.
- A hardware watchdog of 0.5 seconds, and a busy signal on PB15.

Commits: "Initial commit" (b5a67c4), "trying..." (625d45f), "readme" (04ce03b),
"Seppo!" (db4e6e8), "State machine" (0935cd3), "PWM support" (017f035), "reorder
cmd args" (4d25c00), "oops" (b4de370), "tweaks" (ade82e9), "Use busy pin &
watchdog" (cb6cebe), "cargo update" (2a4c7be)

[Unreleased]: https://github.com/sjm42/vumeter-usb/compare/f6f14f8...master
[1.1.2]: https://github.com/sjm42/vumeter-usb/compare/fb60299...f6f14f8
[1.1.1]: https://github.com/sjm42/vumeter-usb/compare/e1587f8...fb60299
[1.1.0]: https://github.com/sjm42/vumeter-usb/compare/e335c6e...e1587f8
[1.0.4]: https://github.com/sjm42/vumeter-usb/compare/71aeb68...e335c6e
[1.0.3]: https://github.com/sjm42/vumeter-usb/compare/6b4dab0...71aeb68
[1.0.2]: https://github.com/sjm42/vumeter-usb/compare/37a6f1e...6b4dab0
[1.0.1]: https://github.com/sjm42/vumeter-usb/compare/1cd98f1...37a6f1e
[1.0.0]: https://github.com/sjm42/vumeter-usb/compare/696d9bf...1cd98f1
[0.1.7]: https://github.com/sjm42/vumeter-usb/compare/724ee32...696d9bf
[0.1.6]: https://github.com/sjm42/vumeter-usb/compare/5c41b70...724ee32
[0.1.5]: https://github.com/sjm42/vumeter-usb/compare/b5c60e9...5c41b70
[0.1.4]: https://github.com/sjm42/vumeter-usb/compare/64e011e...b5c60e9
[0.1.3]: https://github.com/sjm42/vumeter-usb/compare/236eda5...64e011e
[0.1.2]: https://github.com/sjm42/vumeter-usb/compare/6bcce51...236eda5
[0.1.1]: https://github.com/sjm42/vumeter-usb/compare/2a4c7be...6bcce51
[0.1.0]: https://github.com/sjm42/vumeter-usb/commits/2a4c7be
