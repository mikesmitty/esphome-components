# Changelog

## [0.7.0](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.6.0...pioneer-v0.7.0) (2026-12-25)


### Features

* **pioneer:** hold the room compensation offset after a target change ([01f92aa](https://github.com/mikesmitty/esphome-components/commit/01f92aa4f1cb088961baae78d8b1a9b96c2c88ee))
* **pioneer:** let the room compensation offset reach the unit's setpoint limits ([9edf4f6](https://github.com/mikesmitty/esphome-components/commit/9edf4f6626e109fd89a4c8579486f3cb5605c507))


### Bug Fixes

* **pioneer:** hold the room compensation offset while the room coasts ([8527775](https://github.com/mikesmitty/esphome-components/commit/85277752a94611729676a3bc50d20ab1d62a1988))

## [0.6.0](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.5.0...pioneer-v0.6.0) (2026-12-02)


### ⚠ BREAKING CHANGES

* **pioneer:** transmitter_id, follow_me_sensor, pioneer_wyt.remote_temp and pioneer_wyt.follow_me_off are gone. Use room_compensation to regulate on a room sensor, or pin pioneer-v0.5.0 to keep Follow Me.

### Features

* **pioneer:** add room_compensation to regulate on a room sensor ([6381539](https://github.com/mikesmitty/esphome-components/commit/63815399ef150d0eefc4bfd13fa17f97b398475b))
* **pioneer:** remove IR Follow Me ([7e7e771](https://github.com/mikesmitty/esphome-components/commit/7e7e77190435c33c7a85faede08f9627bab00721))


### Bug Fixes

* **pioneer:** read odd indoor temperatures from byte 18 bit 3 ([ce18369](https://github.com/mikesmitty/esphome-components/commit/ce183697a5e8d94d9e4e09f0f93b4356a141823f))

## [0.5.0](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.4.2...pioneer-v0.5.0) (2026-12-01)


### ⚠ BREAKING CHANGES

* **pioneer:** remove `remote_base` from `external_components` and use ESPHome 2026.11.0 or later for IR. On older ESPHome, pin `@pioneer-v0.4.2`.

### Features

* **pioneer:** show the follow me room sensor as the current temperature ([7ab643f](https://github.com/mikesmitty/esphome-components/commit/7ab643f2f2da4f0e1bdddea869caa64a6b0a2f18))
* **pioneer:** working IR Follow Me and swing sync on ESPHome 2026.11 ([#20](https://github.com/mikesmitty/esphome-components/issues/20)) ([f089c6d](https://github.com/mikesmitty/esphome-components/commit/f089c6d3d6e4c5943d973fda263bd3b8221dbb5d))


### Bug Fixes

* **pioneer:** add synchronous parameter to actions ([b4827f7](https://github.com/mikesmitty/esphome-components/commit/b4827f78f22d67236e4eb70c232c943bb14f5c67))
* **pioneer:** enable follow_me flag on IR remote temp transmission ([fe765f5](https://github.com/mikesmitty/esphome-components/commit/fe765f564503bc0e6e7068356948f109fdf1d843))
* **pioneer:** fix startup fan mode initialization ([ba2fe8d](https://github.com/mikesmitty/esphome-components/commit/ba2fe8dbf9c174b52274b7cf07e53a5d7cb4789a))
* **pioneer:** reliable UART commands and IR Follow Me ordering ([#21](https://github.com/mikesmitty/esphome-components/issues/21)) ([01c1dba](https://github.com/mikesmitty/esphome-components/commit/01c1dba9976a7e0b1ea8b4d8fbdc35f0c533a4f1))

## [0.4.2](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.4.1...pioneer-v0.4.2) (2026-06-17)


### Bug Fixes

* **pioneer:** support standard fan modes alongside custom fan modes ([fb3248e](https://github.com/mikesmitty/esphome-components/commit/fb3248e8defeb34bcedceb4e5d0abb64ad986d6c))

## [0.4.1](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.4.0...pioneer-v0.4.1) (2026-04-25)


### Bug Fixes

* **pioneer:** migrate custom fan modes to Climate base class setter ([7d35783](https://github.com/mikesmitty/esphome-components/commit/7d35783118b081ccc3924278748a9f701821d9ec)), closes [#8](https://github.com/mikesmitty/esphome-components/issues/8)

## [0.4.0](https://github.com/mikesmitty/esphome-components/compare/pioneer-v0.3.0...pioneer-v0.4.0) (2026-04-25)


### Features

* add action support and fix various bugs ([1d3457b](https://github.com/mikesmitty/esphome-components/commit/1d3457b0cb6f4bbc32fb159a2f026018154bf511))
* finish follow me/remote temp implementation ([e4f21a2](https://github.com/mikesmitty/esphome-components/commit/e4f21a28b625d1fa8f0a21c910dfeffaeed707e0))
* initial pioneer wyt esphome module ([d8e6d38](https://github.com/mikesmitty/esphome-components/commit/d8e6d38781e6d46e282377ab9975b05ae4593f2a))


### Bug Fixes

* auto-load binary_sensor component ([33a4ba6](https://github.com/mikesmitty/esphome-components/commit/33a4ba6086e8d99eab2032e8ee26aa4bd8d8f415))
* delay publishing updates after commands ([423f2c7](https://github.com/mikesmitty/esphome-components/commit/423f2c75d561d6acc3b109ea69c0aaea9b70567f))
* handle state reversion during updates ([7986dae](https://github.com/mikesmitty/esphome-components/commit/7986dae1ddfb589ea43df7cc93180ad63d1ecf81))
* make remote ifdef functional ([d806e6d](https://github.com/mikesmitty/esphome-components/commit/d806e6d8fc34495e5656a9201b545b19890f3ad7))
* make sure fan modes actually show as changed ([#5](https://github.com/mikesmitty/esphome-components/issues/5)) ([7aedbf4](https://github.com/mikesmitty/esphome-components/commit/7aedbf489e01c7073966e767e6548d4e653047b6))
* **pioneer:** correct climate state reporting to Home Assistant ([#9](https://github.com/mikesmitty/esphome-components/issues/9)) ([93f2a6a](https://github.com/mikesmitty/esphome-components/commit/93f2a6abbdd0215c128ce2c07b1697ad346cae29))
* pull display bool from config not state ([b334528](https://github.com/mikesmitty/esphome-components/commit/b334528acf6d63332cdc110707243d4e65464c19))
* switch to new fan mode setters for 2025.11 ([#3](https://github.com/mikesmitty/esphome-components/issues/3)) ([7080527](https://github.com/mikesmitty/esphome-components/commit/708052756efcb34f2cbd770b8f9b090336336025))
* update to use climate_schema(...) ([5dc9735](https://github.com/mikesmitty/esphome-components/commit/5dc9735483d82db4eadbfad32537f8d9621a5740))
