# esphome-components

## Components

- [pioneer](components/pioneer/README.md): Pioneer WYT (Diamante) minisplit heat pumps over UART, with optional IR
  Follow Me (I Feel) room temperature support

## Removed: `remote_base`

This repo used to ship a copy of ESPHome's `remote_base` with the Pioneer WYT (`pioneer_wyt`) IR protocol added.
That protocol is built into ESPHome since **2026.11.0** ([esphome/esphome#17175](https://github.com/esphome/esphome/pull/17175)),
so the copy has been removed. Drop `remote_base` from your `external_components` list:

```yaml
external_components:
  - source: github://mikesmitty/esphome-components@main
    components: [ pioneer ]
```

On ESPHome older than 2026.11.0, pin the last release that still had the copy, `@pioneer-v0.4.2`.
