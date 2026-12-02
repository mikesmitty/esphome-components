# Follow Me (I Feel) test notes

These are notes from testing Follow Me on a Diamante Ultra in heat mode, from 2026-11-30 to 2026-12-01. The setup was
ESPHome 2026.11.1 with pioneer-v0.5.0. Readings went out over IR with `pioneer_wyt.remote_temp`, and the unit's status
was read over UART every 2 s. [How the tests were run](#how-the-tests-were-run) covers the method.

Because of these results, Follow Me support was removed from the component. pioneer-v0.5.0 is the last version that can
send it.

## Summary

- **Byte 17 of the status reply is the indoor temperature in whole °C.** Each degree is 2.5 counts, so odd degrees land
  on a half count, which goes in byte 18 bit 3. Before this was known, the component read 25°C as 24.8.
- **Follow Me frames land reliably.** The temperature the unit reports changes within 2 s of each frame.
- **Follow Me doesn't make the unit regulate on the reading you send.** While it's on, the unit reports its own reading
  plus 2–4°C and regulates on that. The reading sent moves that value by only about 1°C across the range from 16°C to
  30°C. In heat mode this makes the unit heat less, and it doesn't hold the room at the setpoint.
- **To regulate on a room sensor, steer the setpoint instead.** The component's `room_compensation` option does this.
  See [Regulating on a room sensor](README.md#regulating-on-a-room-sensor) in the README.

## Indoor temperature encoding (bytes 17 and 18)

Byte 17 holds (°C + 20) / 0.4, which is 2.5 counts per degree. The unit only ever reports whole degrees. On even degrees
the value is a whole count. On odd degrees it's a half count: byte 17 holds the whole part, and byte 18 bit 3 is set.

| °C | (°C + 20) / 0.4 | Byte 17 | Byte 18 bit 3 | Byte 17 alone decodes to |
| --- | --- | --- | --- | --- |
| 22 | 105 | 0x69 | 0 | 22.0 |
| 23 | 107.5 | 0x6B | 1 | 22.8 |
| 24 | 110 | 0x6E | 0 | 24.0 |
| 25 | 112.5 | 0x70 | 1 | 24.8 |
| 26 | 115 | 0x73 | 0 | 26.0 |
| 27 | 117.5 | 0x75 | 1 | 26.8 |
| 28 | 120 | 0x78 | 0 | 28.0 |
| 29 | 122.5 | 0x7A | 1 | 28.8 |
| 30 | 125 | 0x7D | 0 | 30.0 |

Evidence:

- **Only whole degrees appear.** The indoor temperature sensor changed 517 times in 10 hours, with and without Follow
  Me, and only ever showed the values in the last column. A reading with 0.4°C resolution would also show 25.2, 25.6 and
  so on.
- **Byte 18 bit 3 marks every odd degree.** It was set on exactly the odd degrees in all 104 distinct status replies
  logged.
- **The app agrees.** The calibration points recorded against the app when the component was first written were 0x69 =
  72°F, 0x6B = 73°F, 0x6E = 75°F, 0x70 = 77°F and 0x73 = 79°F. Those are 22, 23, 24, 25 and 26°C, all whole degrees.

The other bits of byte 18 aren't decoded. Bits 0 and 1 were always set, and bit 5 changes from time to time with no
known cause.

## What Follow Me does to the reported temperature

While Follow Me is active, byte 17 goes up by 2–4°C within 2 s of the frame landing. It drops back within one poll when
Follow Me ends. This sweep held the setpoint at 25°C with the unit heating, and switched the reading back and forth
every 25 s:

| Step | Unit's own reading | Reading sent | Byte 17 while Follow Me is on |
| --- | --- | --- | --- |
| Turned on from off, 4 times | 25 | 30 / 16 / 30 / 16 | 29 / 28 / 29 / 28 |
| Changed while on | 26 | 30 | 30 |
| | | 16 | 29 |
| | | 30 | 30 |
| | | 16 | 29, then 28 |
| | | 10 | 28 |
| | | 30 | 29 |
| Turned off | | | 25 |

- **30°C gave one degree more than 16°C, every time.** The change came within 2 s of each frame.
- **10°C gave the same as 16°C.**
- **Other readings fit the same pattern.** Readings of 22°C, sent four times on 2026-11-30, each raised byte 17 by 2°C.
  A 15°C reading sent while the unit was idle raised it by 3°C. Readings of 27°C and 30°C sent while heating raised it
  by 4°C.

So the value the unit uses is mostly its own reading plus a fixed amount. The reading sent only nudges it. One guess is
that the unit normally subtracts a few degrees from its sensor in heat mode, because warm air collects up by the ceiling
where the sensor sits. Follow Me might drop that correction and then give the reading little weight. That isn't
confirmed.

## The unit regulates on that value

- **It stopped once byte 17 reached 30°C.** With the setpoint at 25°C, the unit stopped heating 20 s after byte 17 hit
  30°C (2026-12-01 10:22). The same thing happened on 2026-11-30 at 21:54: byte 17 hit 30°C and the unit went idle 19 s
  later. This first looked like the unit following a 30°C reading.
- **At 29°C it kept heating.** In four tests on 2026-12-01, byte 17 peaked at 29°C with the setpoint at 25°C, and the
  unit kept heating for the full 3.5 minutes. Three sent 30°C, two of them with the beeper on, and one sent 27°C.
- **Overnight, with Follow Me on, it heated far too little.** The setpoint was 23.5°C, and the room readings sent fell
  from 22°C to 20°C. The unit sat idle for 5.5 hours while the room fell from 71.7°F to 68.2°F. Then it cycled, starting
  when byte 17 fell to 25°C and stopping when it reached 27°C.
- **The reading alone never started or stopped it.** A 15°C reading with a 23°C setpoint never started the unit. A 30°C
  reading with a 25°C setpoint only stopped it once byte 17 got to 30.

The exact start and stop points aren't pinned down. Byte 17 is rounded to whole degrees, and the unit may hold a minimum
run time.

An earlier version of the README said the factory remote's Follow Me also seemed to have "no real effect".

## Other findings

- **Serial setpoint changes end Follow Me.** Byte 17 drops back at the first poll after the command (2026-11-30 23:07
  and 23:13). pioneer-v0.5.0 sends the last reading again after each command.
- **The unit beeps only for a frame that changes something.** A Follow Me frame with the beeper on beeped when it turned
  Follow Me on from off. The same reading sent while Follow Me was already on, with the same value, didn't beep.
- **A Follow Me frame sometimes switches the fan to auto.** This was seen twice, both times right after a Follow Me off
  frame: 2026-11-30 at 19:31 and 2026-12-01 at 10:19. Status byte 8 went from 0xA9 to 0x89, medium to auto. Earlier and
  later frames with the same bytes didn't change the fan, so the cause is unknown. One possibility is the unit catching
  the general frame but not the fan frame before it.
- **The fallback timeout is unknown.** A reading was still in effect 17 minutes after it was sent.
- **Command type 0x07 echoes its payload.** `BB 00 01 07 03 01 00 <xx>` gets the reply `BB 01 00 07 03 04 00 <xx>`
  with no visible effect.

## Open questions

- Cool mode hasn't been tested.
- Whether the factory remote's Follow Me does the same thing hasn't been measured. Capturing the status replies while
  using the remote would answer it.
- The always-zero bits of the IR general frame haven't been tried as a way to change how the unit weights the reading.

## How the tests were run

The component logs every status byte that changes at INFO (`State changed at 17: 0x70 -> 0x75`) and the full reply after
it. The byte 17 and 18 values above come from those lines.

Readings were sent with pioneer-v0.5.0's `pioneer_wyt.remote_temp` and `pioneer_wyt.follow_me_off` actions, through a
temporary API action, so the tests didn't depend on Home Assistant's room sensor:

```yaml
api:
  actions:
    - action: wyt_ir_follow_me
      variables:
        temperature_c: float
        beeper: bool
      then:
        - pioneer_wyt.remote_temp:
            temperature: !lambda "return temperature_c;"
            beeper: !lambda "return beeper;"
    - action: wyt_ir_follow_me_off
      variables:
        beeper: bool
      then:
        - pioneer_wyt.follow_me_off:
            beeper: !lambda "return beeper;"
```

A script called those actions with [aioesphomeapi](https://github.com/esphome/aioesphomeapi), watched the climate
entity's action and the logs, and kept the config's own Follow Me interval switched off so it couldn't send the real
room reading mid-test. Some tests instead fed a fake room temperature to the ESP only, using aioesphomeapi's
`send_home_assistant_state`.
