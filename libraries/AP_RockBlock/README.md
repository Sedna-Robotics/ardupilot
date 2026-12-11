# AP_RockBlock: RockBLOCK 9603 Iridium SBD link

A C++ replacement for the `RockBlock.lua` applet: when the boat loses its
normal link, it reports over Iridium Short Burst Data (SBD) and accepts
commands back.

## How it works

The driver registers a virtual serial port with protocol MAVLink High
Latency (43). ArduPilot's own GCS code serves that port, so:

- the HIGH_LATENCY2 contents are ArduPilot's (with the float-to-unsigned
  clamping fixes in this branch: a negative speed or bearing no longer
  turns into garbage or undefined behaviour);
- **every** command that arrives over the satellite is handled exactly as
  on any other link: COMMAND_LONG/INT (DO_SET_RELAY, DO_REPOSITION,
  COMPONENT_ARM_DISARM, DO_SET_MISSION_CURRENT, ...), SET_MODE,
  MISSION_SET_CURRENT, SET_POSITION_TARGET_GLOBAL_INT, and so on.

The driver sits between that port and the modem:

| Direction | What |
|---|---|
| Boat → Iridium (MO) | latest HIGH_LATENCY2 as MAVLink 1 (50 bytes = 1 credit), plus the autopilot's COMMAND_ACKs since the last report (11 bytes each) |
| Iridium → boat (MT) | raw MAVLink 1 or 2 frames (up to 270 bytes per message), fed to the GCS code |

Sessions:

- **Periodic:** every `RCK_PERIOD` while high latency mode is on. The first
  one runs as soon as the first HIGH_LATENCY2 is ready.
- **Drain:** while the gateway reports queued MT messages, mailbox-only
  sessions every 5 s collect them without sending telemetry.
- **Report:** 15 s after acting on uplinked commands (once the queue is
  empty), a session sends their results and the new state. Turn off with
  `RCK_OPTIONS` bit 0.
- **Retry:** after a failed session, retry after 30 s, doubling up to `RCK_PERIOD`.

**Stale commands.** Everything collected from the gateway when high latency
mode starts is discarded until the queue has been empty once (it may have
been queued long ago). `RCK_OPTIONS` bit 1 turns this off.

**Link-loss switching** (`RCK_FORCEHL=2`, the default):

- Satellite mode switches on when the companion computer's link heartbeat
  (HEARTBEAT from this system ID, component `RCK_LNK_COMP`, 188) has been
  missing for `RCK_TIMEOUT` seconds. This includes the first `RCK_TIMEOUT`
  after boot, so a dead Pi is covered.
- It switches off only after the heartbeat has been present without a gap
  over 5 s for `RCK_HOLD` seconds.
- On the Pi, balena-warden `comms-manager` (`router_link.py`) sends that
  heartbeat only while the cloud MAVLink router is reachable.
- In mode 2 the link state overrides MAV_CMD_CONTROL_HIGH_LATENCY. Use mode
  1 to force satellite mode for a test, or mode 0 to switch it by command
  only.

**Modem engine** (`AP_RockBlock_SBD`):

- Non-blocking, one AT transaction at a time, with a timeout on every step
  and bounded buffers.
- Checksums are verified on MO writes and MT reads.
- After an abandoned reply, it waits for the line to go quiet before the
  next command, so a late `OK` can't answer the wrong command.
- An MT that fails to read back is retried, since it stays in the modem's MT buffer.
- It re-configures the modem when a command echo shows the modem reset
  (brown-out), and after three failed sessions in a row.

## Setup (Warden: Matek L431 on CAN1, RockBLOCK on its UART3)

L431: stock `MatekL431-Serial` AP_Periph, which tunnels UART3 (RX3/TX3) over
DroneCAN.

Cube:

| Parameter | Value | Note |
|---|---|---|
| `CAN_D1_UC_SER_EN` | 1 | reboot, then: |
| `CAN_D1_UC_S1_NOD` | L431 node ID (124 on warden-8) | |
| `CAN_D1_UC_S1_IDX` | 3 | UART3 on the L431 |
| `CAN_D1_UC_S1_BD` | 19 | 19200, the 9603 default |
| `CAN_D1_UC_S1_PRO` | 52 | RockBLOCK |
| `RCK_ENABLE` | 1 | reboot |
| `RCK_FORCEHL` | 2 | 0 = GCS command only, 1 = always on |
| `RCK_PERIOD` | 300 | seconds between reports |
| `RCK_TIMEOUT` | 60 | link heartbeat missing this long → satellite on |
| `RCK_HOLD` | 120 | link heartbeat back this long → satellite off |
| `RCK_LNK_COMP` | 188 | |

The driver uses one MAVLink channel (8 on this board).

## Monitoring

- `ISBD_LINK_STATUS` (every 5 s on the normal links) gives signal 0–5,
  successful and failed sessions, the time of the last good session, and
  whether satellite mode is on or messages are queued.
- STATUSTEXT reports satellite on/off, failed sessions, discarded stale
  uplinks and modem faults. A health line every 5 minutes:
  `RockBlock: <IMEI> sig <0-5|-1> sat <on|off> <ok>/<failed>`.
- Dataflash `RCK`: one record per session (MO/MT status, MOMSN/MTMSN, queue,
  bytes, signal, duration, failure reason).

## Credits

Rock7 charges 1 credit per 50 bytes sent or received, and 1 credit for an
empty mailbox check.

- A periodic report costs 1 credit.
- A report with acks costs 2.
- An uplinked command costs 1 or 2, plus the report that follows it.

At `RCK_PERIOD` 300 that is about 290 credits a day while on satellite, and
nothing while the normal link is up.

## Tests

```
./waf configure --board sitl && ./waf rover
python3 libraries/AP_RockBlock/tests/sitl_rockblock_test.py
```

The test runs Rover SITL against `tests/fake_rockblock.py`, a simulated 9603.
It paces bytes at 19200 baud, and SBD writes stall until `AT&K0` after a reset.
The test covers:

- failover and hysteresis, including flapping;
- MAVLink 1 framing;
- stale-command discard;
- command execution and ack reporting;
- mailbox drain;
- corrupted MT checksum;
- modem reset with line noise;
- network failure backoff.
