# ESPHome Component for Pioneer WYT (Diamante) Minisplit Heatpumps

Tested on a Diamante Ultra, may work with the original Diamante as well

USB dongle pinout:
|Standard USB Pin|Minisplit Usage|Wire Color|
| --- | --- | --- |
|GND|+5V|Black|
|D+|GND|Green|
|D-|TX|White|
|+5V|RX|Red|

The dongle design can be found here: https://github.com/mikesmitty/electronics-projects/tree/main/wyt-dongle

IR support (Follow Me) needs ESPHome 2026.11.0 or later, which has the `pioneer_wyt` IR protocol built in
([esphome/esphome#17175](https://github.com/esphome/esphome/pull/17175)). This repo's own copy of `remote_base` has been
removed, so don't list it under `components`. On older ESPHome, pin `@pioneer-v0.4.2`.

Example config entry:
```yaml
external_components:
  - source: github://mikesmitty/esphome-components@main
    components: [ pioneer ]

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

uart:
  tx_pin: # Hardware-dependent
  rx_pin: # Hardware-dependent
  baud_rate: 9600
  parity: EVEN

# Optional I Feel/Follow Me support via IR transmitter (remote temperature sensor support)
# The unit regulates on the transmitted temperature: it stops heating within a minute of a reading
# above the setpoint and starts within a minute of one below it. The IR LED has to reach the unit's
# receiver; a bare LED off a GPIO pin is weak, so drive it from 5 V through a transistor.
remote_transmitter:
  pin: # Hardware-dependent
  carrier_duty_percent: 50%
  # Either mode works, the component times the gap between its IR frames itself
  non_blocking: true

sensor:
  - platform: ...
    id: my_remote_temp_sensor

# The unit eventually drops back to its own sensor when Follow Me updates stop arriving (the factory
# remote re-sends them on its own), so keep re-sending the reading even when it hasn't changed.
# A setpoint change sent over UART has also taken the unit out of Follow Me in testing, so after any
# settings change the component sends the last reading again once the unit reports the change, if
# that reading is under 10 minutes old.
interval:
  - interval: 5min
    then:
      - if:
          condition:
            lambda: "return id(my_remote_temp_sensor).has_state();"
          then:
            - pioneer_wyt.remote_temp:
                # Requires conversion from fahrenheit to celsius (if needed) at the moment
                temperature: !lambda "return fahrenheit_to_celsius(id(my_remote_temp_sensor).state);"
                # beeper: false

# To hand control back to the unit's own sensor right away (e.g. when the remote sensor becomes
# unavailable) call:
#   - pioneer_wyt.follow_me_off:
#       # beeper: false
```

Thanks to squidpickles' work to reverse engineer the communication protocol:  
https://github.com/squidpickles/tuya-serial  
https://github.com/squidpickles/pioneer-uart