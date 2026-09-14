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

Example config entry:
```yaml
external_components:
  - source: github://mikesmitty/esphome-components@main
    components: [ pioneer, remote_base ]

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
# The IR protocol used by the remote has been fully decoded and follow me has been reported
# working end-to-end (the unit changes its output to chase the transmitted temperature), but
# treat it as beta. Note the unit beeps to acknowledge every IR message, including ones it
# ignores, so a beep on its own does not mean the temperature was accepted.
remote_transmitter:
  pin: # Hardware-dependent
  carrier_duty_percent: 50%

sensor:
  - platform: ...
    id: my_remote_temp_sensor
    on_value:
      then:
        - pioneer_wyt.remote_temp:
            # Requires conversion from fahrenheit to celsius (if needed) at the moment
            temperature: !lambda "return fahrenheit_to_celsius(x);"
            # beeper: false

# Follow me stays active until the unit is told otherwise. To hand control back to the unit's
# own sensor (e.g. when the remote sensor becomes unavailable) call:
#   - pioneer_wyt.follow_me_off:
#       # beeper: false
```

Thanks to squidpickles' work to reverse engineer the communication protocol:  
https://github.com/squidpickles/tuya-serial  
https://github.com/squidpickles/pioneer-uart