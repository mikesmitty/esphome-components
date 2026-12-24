# ESPHome Component for Pioneer WYT (Diamante) Minisplit Heatpumps

This component controls the unit over its USB service port (UART). To regulate on a sensor in the room instead of the
one inside the indoor unit, use `room_compensation`, which steers the unit's setpoint (see
[Regulating on a room sensor](#regulating-on-a-room-sensor)).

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

## Requirements

Tested with ESPHome 2026.11. This repo no longer ships its own copy of `remote_base`, so if you're upgrading from
`@pioneer-v0.4.2` or earlier, take it out of `components`.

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
- **room_compensation** (*Optional*): Regulate on a room sensor by steering the unit's setpoint. See
  [Regulating on a room sensor](#regulating-on-a-room-sensor).
- **defrost_status** (*Optional*): A binary sensor that's on while the outdoor unit is defrosting. All options from
  [Binary Sensor](https://esphome.io/components/binary_sensor/).
- **indoor_fan_speed** (*Optional*): The indoor fan speed the unit reports. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **outdoor_fan_speed** (*Optional*): The outdoor fan speed the unit reports. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **outdoor_temperature** (*Optional*): Outdoor temperature in °C. All options from
  [Sensor](https://esphome.io/components/sensor/).
- **indoor_temperature** (*Optional*): The unit's own temperature reading, in whole °C. All options from
  [Sensor](https://esphome.io/components/sensor/).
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

Follow Me sends the unit a room temperature reading over IR, the way the factory remote sends readings from the sensor
in its handset. Earlier versions of this component could send it, but in testing the unit didn't regulate on the
reading. It regulated on its own reading plus 2–4°C, and the reading sent moved that by only about 1°C across the range
from 16°C to 30°C. Follow Me support has been removed. To regulate on a room sensor, use
[`room_compensation`](#regulating-on-a-room-sensor) instead. [FOLLOW_ME.md](FOLLOW_ME.md) has the test results. To keep
using Follow Me, pin `@pioneer-v0.5.0`.

## Regulating on a room sensor

The unit always regulates on its own sensor, so the component can steer it with the setpoint instead. With
`room_compensation`, the climate entity becomes a thermostat for the room: its target temperature is the room
temperature you want, and its current temperature is the room sensor's reading. It works as a PI controller. The unit
is set to the room target plus two parts:

- **A learned offset (the I term).** The unit's sensor reads warmer than the room, and the offset learns by how much.
  Every update it moves a little in proportion to how far the room is off target. It stays put once the room is on
  target.
- **A push toward the target (the P term).** `kp` times how far the room is off target right now. It pushes harder the
  further off the room is, and goes to zero once the room gets there.

The offset is usually positive. It's larger in heat mode, because warm air collects up by the sensor. A separate offset
is learned for heat and for cool. Both are kept across reboots, along with the room target. This is new (December
2026), so `kp` and `ki` may need tuning for your room.

```yaml
climate:
  - platform: pioneer
    name: My Heatpump
    # ...
    room_compensation:
      sensor: room_temp
      switch:
        name: Room Compensation
      offset_sensor:
        name: Room Compensation Offset

sensor:
  # Any sensor works, e.g. one from Home Assistant
  - platform: homeassistant
    id: room_temp
    entity_id: sensor.living_room_temperature
    # room_compensation works in °C, so convert a Fahrenheit sensor here
    filters:
      - lambda: return fahrenheit_to_celsius(x);
```

### Options

- **sensor** (**Required**, [ID](https://esphome.io/guides/configuration-types#config-id)): The room temperature
  sensor, in °C.
- **update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types#time)): How often to adjust
  the offset and the unit's setpoint. Defaults to `5min`.
- **kp** (*Optional*, float): The P term: how many °C to move the unit's setpoint for each °C the room is off target.
  Defaults to `1.0`. Set it to `0` to leave the setpoint to the learned offset alone. A higher value gets the room to
  target faster, but too high and the room overshoots and swings around the target.
- **ki** (*Optional*, float): The I term: how many °C the offset moves per hour, for each °C the room is off target.
  Defaults to `0.24`. It's slow on purpose, so the offset learns the steady difference between the unit's sensor and
  the room instead of chasing warm-ups and the unit cycling on and off. Too high and it builds up while the room warms
  and then overshoots. It's per hour, so changing `update_interval` doesn't change it.
- **deadband** (*Optional*, temperature difference): The offset doesn't learn while the room is this close to the
  target, so sensor noise doesn't keep it creeping. Defaults to `0.15°C`.
- **target_change_hold** (*Optional*, [Time](https://esphome.io/guides/configuration-types#time)): After the target
  changes, the offset doesn't learn until the room reaches the new target, or for at most this long. The P term moves
  the room there on its own, so the offset doesn't build up during the warm-up and overshoot. Defaults to `2h`. Set it
  to `0s` to learn right away.
- **heat_offset** (*Optional*, temperature difference): The heat offset to start from, until a learned one is saved.
  Defaults to `4°C`. Changing this or `cool_offset` starts the learning over.
- **cool_offset** (*Optional*, temperature difference): The cool offset to start from. Defaults to `2°C`.
- **switch** (*Optional*): A switch to turn room compensation on and off. All options from
  [Switch](https://esphome.io/components/switch/). It's on by default after a restart, unless its `restore_mode` says
  otherwise. Without a switch, room compensation is always on.
- **offset_sensor** (*Optional*): The offset in use for the current mode, in °C. All options from
  [Sensor](https://esphome.io/components/sensor/). It's a temperature difference, so to show it in °F, set
  `unit_of_measurement: "°F"` and add a `multiply: 1.8` filter. Converting it like a temperature would add 32.

### Things to know

- **Only heat and cool are compensated.** In other modes the unit keeps its setpoint, and the climate entity still
  shows the room target.
- **The setpoint on the unit is managed for you.** While room compensation is on, a setpoint change made with the
  unit's remote is undone at the next update, unless it's within a few tenths of a degree of what compensation would
  set. Turning compensation off leaves the unit at the setpoint it was last given, and the climate entity shows that
  setpoint again.
- **Small changes don't move the setpoint.** The unit takes half degrees, so the computed setpoint is rounded. To keep
  sensor noise from flipping the unit between two half degrees every update, an update only moves it once the computed
  value is 0.1°C past the halfway point. A change to the room target or the mode takes effect right away.
- **The offset doesn't learn while the room coasts.** When the unit is idle and the room is past the target on the
  side that asks for less (warmer than the target in heat, cooler in cool), the offset holds. Turning the target down
  leaves the room above it until it cools off, and learning from that would wind the offset down far enough that the
  unit stays off for hours once the target goes back up.
- **If the room sensor drops out, compensation holds.** When the sensor is unavailable or hasn't reported for 20
  minutes, the offset stops learning and the P term is left out. A new room target still takes effect with the offset
  learned so far. The climate entity shows the unit's own reading until the sensor is back.
- **The first run starts from the unit's setpoint.** With no saved room target, the target starts at the unit's
  setpoint minus the offset. If the room isn't at that temperature, the P term moves the setpoint from there.
- **There are limits.** The unit's setpoint is kept within 16–31°C, the range the unit takes, and the offset within
  what keeps it there. In the cold the offset can reach the 31°C setpoint on its own, so the unit gets its highest
  setpoint while the room is on target, not only once it has dropped far enough below for the P term to add the rest.

## Actions

Each action takes an optional `id` for the climate. You only need it when the config has more than one.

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
