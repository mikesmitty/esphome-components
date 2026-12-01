# ESPHome Component for Pioneer WYT (Diamante) Minisplit Heatpumps

This component controls the unit over its USB service port (UART). It can also send the unit Follow Me (I Feel) room
temperature readings over IR, so the unit regulates on a sensor in the room instead of the one inside the indoor unit.

It's been tested on a Diamante Ultra and may work with the original Diamante as well.

## Hardware

USB dongle pinout:
|Standard USB Pin|Minisplit Usage|Wire Color|
| --- | --- | --- |
|GND|+5V|Black|
|D+|GND|Green|
|D-|TX|White|
|+5V|RX|Red|

The dongle design is here: https://github.com/mikesmitty/electronics-projects/tree/main/wyt-dongle

For Follow Me you also need an IR LED whose light reaches the unit's receiver. An LED driven straight off a GPIO pin is
too weak, so drive it from 5 V through a transistor.

## Requirements

IR support (Follow Me) needs ESPHome 2026.11.0 or later, which has the `pioneer_wyt` IR protocol built in
([esphome/esphome#17175](https://github.com/esphome/esphome/pull/17175)). This repo's own copy of `remote_base` has been
removed, so don't list it under `components`. On older ESPHome, pin `@pioneer-v0.4.2`.

## Basic setup

```yaml
external_components:
  - source: github://mikesmitty/esphome-components@main
    components: [ pioneer ]

uart:
  tx_pin: # Hardware-dependent
  rx_pin: # Hardware-dependent
  baud_rate: 9600
  parity: EVEN

climate:
  - platform: pioneer
    name: My Heatpump
    beeper: false # Feedback beep when commands are sent
    display: true # Show temperature on the LED display
    # Optional sensors
    defrost_status:
      name: Defrosting
    indoor_fan_speed:
      name: Indoor Fan Speed
    outdoor_fan_speed:
      name: Outdoor Fan Speed
    outdoor_temperature:
      name: Outdoor Temperature
    power_usage:
      name: Power Usage
    indoor_temperature: # The unit's own reading
      name: Indoor Temperature
```

### Configuration variables

All the usual [climate](https://esphome.io/components/climate/) options (`name`, `id`, `visual`, ...) apply, plus:

- **beeper** (*Optional*, boolean): Have the unit beep when it receives a command. Defaults to `false`.
- **display** (*Optional*, boolean): Show the temperature on the unit's LED display. Defaults to `true`.
- **update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types#time)): How often to poll the
  unit for its state. Defaults to `2s`.
- **transmitter_id** (*Optional*, [ID](https://esphome.io/guides/configuration-types#config-id)): The
  `remote_transmitter` to send Follow Me over. The component picks it up automatically when the config has only one,
  so you only need this with more than one.
- **follow_me_sensor** (*Optional*, [ID](https://esphome.io/guides/configuration-types#config-id)): The room sensor
  you send as Follow Me. While Follow Me is active, the climate entity shows this sensor as its current temperature
  instead of the unit's own reading. The entity shows the sensor's value, but the unit gets it rounded to whole °C.
  Must be in °C and needs a `remote_transmitter`. See [Follow Me](#follow-me-i-feel).
- **defrost_status** (*Optional*): A binary sensor that's on while the outdoor unit is defrosting. All options from
  [Binary Sensor](https://esphome.io/components/binary_sensor/).
- **indoor_fan_speed** (*Optional*): The indoor fan speed the unit reports. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **outdoor_fan_speed** (*Optional*): The outdoor fan speed the unit reports. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **outdoor_temperature** (*Optional*): Outdoor temperature in °C. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **indoor_temperature** (*Optional*): The temperature at the unit's own sensor in °C, reported whether or not Follow
  Me is active. All options from [Sensor](https://esphome.io/components/sensor/).
- **power_usage** (*Optional*): Power draw in W. All options from [Sensor](https://esphome.io/components/sensor/).

### What the climate entity supports

- **Modes:** off, heat, cool, auto, dry, fan only
- **Fan modes:** auto, quiet, low, medium, high, plus the custom modes Medium-Low, Medium-High and Turbo
- **Swing modes:** off, vertical, horizontal, both
- **Target temperature:** the unit takes half °C steps, so a setpoint is rounded to the nearest half degree (73°F
  becomes 23.0°C, 74°F becomes 23.5°C). A setpoint outside the climate's `visual` minimum and maximum is clamped to
  fit.
- **Current action:** what the unit reports it's doing (heating, cooling, idle, ...)

## Follow Me (I Feel)

The unit's temperature sensor is inside the indoor unit, which is often mounted up near the ceiling. With Follow Me, the
unit regulates on a reading you send it over IR instead. This works the same way as the factory remote, which sends
readings from the sensor in its handset. In testing, the unit stopped heating within a minute of getting a reading above
the setpoint, and started within a minute of getting one below it.

Things to know:

- **Readings are in whole °C.** The unit only takes whole degrees, so it sees the room in 1°C steps (about 1.8°F).
  `pioneer_wyt.remote_temp` takes °C and rounds to the nearest degree, so a room anywhere from 72.5°F to 74.3°F is
  sent as 23°C. The factory remote sends whole °C too, and no field for a finer reading has turned up in the
  protocol. Convert a Fahrenheit sensor with a filter (see the example below).
- **Keep re-sending.** When updates stop arriving, the unit eventually drops back to its own sensor. The factory remote
  keeps re-sending on its own, so send the reading on an interval even when it hasn't changed. Nobody knows yet how
  long the unit waits before it falls back; every 5 minutes has worked.
- **Settings changes can end Follow Me.** In testing, a setpoint change sent over UART has also taken the unit out of
  Follow Me. After any settings change, the component sends the last reading again once the unit reports the change,
  as long as that reading is less than 10 minutes old.
- **Lower the setpoint.** With Follow Me on, the unit compares the setpoint against the room reading. The room is
  usually cooler than up by the ceiling, so you'll usually want a lower setpoint than you used with the unit's own
  sensor.
- **Current temperature.** By default the climate entity always shows the unit's own reading. Set `follow_me_sensor`
  to show the room reading while Follow Me is active (meaning a reading was sent in the last 10 minutes), and the
  unit's own reading the rest of the time. `follow_me_sensor` only changes what the entity shows; it doesn't send
  anything to the unit. The actions below send the readings.
- **IR frames won't undo your changes.** Every IR frame carries all of the unit's settings. The component builds each
  frame from the unit's last reported state, and waits to send it until the unit has answered any pending command. That
  way, Follow Me can't undo a change you just made.

This setup adds a switch to turn Follow Me on and off from Home Assistant:

```yaml
remote_transmitter:
  pin: # Hardware-dependent
  carrier_duty_percent: 50%
  # Either mode works, the component times the gap between its IR frames itself
  non_blocking: true

climate:
  - platform: pioneer
    id: my_heatpump
    name: My Heatpump
    # ...
    indoor_temperature:
      name: Indoor Temperature
    follow_me_sensor: room_temp

sensor:
  # Any sensor works, e.g. one from Home Assistant
  - platform: homeassistant
    id: room_temp
    entity_id: sensor.living_room_temperature
    # Follow Me works in °C, so convert a Fahrenheit sensor here
    filters:
      - lambda: return fahrenheit_to_celsius(x);

switch:
  - platform: template
    name: Follow Me
    id: follow_me_enabled
    optimistic: true
    restore_mode: RESTORE_DEFAULT_OFF
    on_turn_on:
      - script.execute: follow_me_send
    # Hand control back to the unit's own sensor right away
    on_turn_off:
      - pioneer_wyt.follow_me_off

script:
  - id: follow_me_send
    mode: single
    then:
      - if:
          condition:
            # Nothing to regulate while the unit's off. If the sensor goes unavailable, updates stop and the unit
            # eventually falls back to its own sensor.
            lambda: |-
              return id(follow_me_enabled).state && id(room_temp).has_state() && !std::isnan(id(room_temp).state) &&
                     id(my_heatpump).mode != climate::CLIMATE_MODE_OFF;
          then:
            - pioneer_wyt.remote_temp:
                temperature: !lambda "return id(room_temp).state;"

interval:
  - interval: 5min
    startup_delay: 60s
    then:
      - script.execute: follow_me_send
```

## Actions

Each action takes an optional `id` for the climate. You only need it when the config has more than one.

### `pioneer_wyt.remote_temp`

Sends a Follow Me reading over IR. Needs a `remote_transmitter`.

```yaml
- pioneer_wyt.remote_temp:
    temperature: !lambda "return id(room_temp).state;"
    beeper: false
```

- **temperature** (**Required**, float, [templatable](https://esphome.io/automations/templates/)): The room
  temperature. A lambda must return °C. The value is rounded to whole degrees.
- **beeper** (*Optional*, boolean, templatable): Beep when the unit receives it. Defaults to `false`.

### `pioneer_wyt.follow_me_off`

Takes the unit out of Follow Me so it goes back to its own sensor right away. Needs a `remote_transmitter`.

- **beeper** (*Optional*, boolean, templatable): Beep when the unit receives it. Defaults to `false`.

### `pioneer_wyt.display_toggle`

Turns the unit's LED display on if it's off, or off if it's on.

### `pioneer_wyt.beeper_on` / `pioneer_wyt.beeper_off`

Turns the command feedback beep on or off.

The display and beeper actions each send the new setting to the unit right away, along with its current settings.
Changes made with them are lost on reboot; the `display` and `beeper` options set the values at startup.

## Troubleshooting

The component logs these warnings:

- **`No reply to the last status query/command after ... ms`**: The unit didn't answer within a second. Seeing this
  once in a while is fine. If it shows up constantly, check the wiring, whether the TX and RX pins are swapped, and the
  UART settings.
- **`Checksum mismatch`** / **`Invalid response header`**: A reply arrived garbled, usually from noise on the line. The
  next poll tries again.
- **`Unit state disagrees with commanded state after N polls, resyncing`**: The unit kept reporting settings other than
  the ones last sent, so the climate entity now shows the unit's actual settings. The command most likely didn't take.
  Once in testing, the unit ignored a command that arrived while it was still answering a query. Commands now wait
  until the unit has answered the previous request, so if you still see this, please open an issue with the log.
- **`Ignoring settings change, no state read from the unit yet`**: A change came in before the unit's first reply. The
  component doesn't send any settings until it knows the unit's current state.

## Thanks

Thanks to squidpickles' work to reverse engineer the communication protocol:  
https://github.com/squidpickles/tuya-serial  
https://github.com/squidpickles/pioneer-uart
