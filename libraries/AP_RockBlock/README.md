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
| Boat → Iridium (MO) | latest HIGH_LATENCY2 as MAVLink 1 (50 bytes = 1 credit). A single command result is folded into it (`custom1` = MAV_RESULT + 1, `custom2` = the MAV_CMD's low byte), and the iridium bridge turns it back into a COMMAND_ACK. Several results go as COMMAND_ACK frames (11 bytes each), as they all do with `RCK_OPTIONS` bit 3 (SeparateAcks) |
| Iridium → boat (MT) | raw MAVLink 1 or 2 frames (up to 270 bytes per message), fed to the GCS code |

Sessions:

- **Activation:** one report as soon as satellite mode starts, armed or not.
  It tells the cloud the boat is on satellite, and registers the modem so
  ring alerts can reach it.
- **Periodic:** every `RCK_PERIOD` (600 s) while armed; every `RCK_PER_DIS`
  while disarmed (0 = never, the default). Arming starts reports at once if
  one is overdue.
- **Ring alert** (`RCK_RING`, default on):
  - When the gateway has a command waiting, it sends `SBDRING`, and once more
    20 s later. Ring alerts are free.
  - The boat collects the command at once with a mailbox-only `AT+SBDIXA`
    session.
  - Ring alerts go to the location of the last session (spot beams are
    ~250 miles across). Automatic registration (`AT+SBDAREG`) stays off,
    because each registration costs a credit.
- **Report:** 15 s after acting on uplinked commands (once the gateway queue
  is empty), a report is sent with their results and the new state, **armed
  or not**. Turn off with `RCK_OPTIONS` bit 0.
- **Drain:** while the gateway reports more queued messages, mailbox-only
  sessions every 5 s collect them.
- **Mailbox backstop** (`RCK_MBOX`, default 0 = off): a mailbox check after
  this long without any session, in case a ring alert was missed. An empty
  check costs 1 credit.
- **Retry:** a failed report or collection is retried after 30 s, doubling
  up to `RCK_PERIOD`, whatever the arming state. While a ring alert is
  pending, retries happen at least every 60 s: a command is waiting, and
  failed sessions cost nothing.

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
| `RCK_PERIOD` | 600 | seconds between reports while armed |
| `RCK_PER_DIS` | 0 | seconds between reports while disarmed (0 = never) |
| `RCK_RING` | 1 | ring alerts |
| `RCK_MBOX` | 0 | mailbox backstop period (0 = off) |
| `RCK_TIMEOUT` | 60 | link heartbeat missing this long → satellite on |
| `RCK_HOLD` | 120 | link heartbeat back this long → satellite off |
| `RCK_LNK_COMP` | 188 | |

The driver uses one MAVLink channel (8 on this board).

## Monitoring

**ISBD_LINK_STATUS** (standard MAVLink) is sent every 5 s on the normal links.
Vigil shows it on the boat's diagnostics page.

| Field | Meaning |
|---|---|
| `signal_quality` | bars 0-5, measured live with `AT+CSQ` every 30 s (not the cached `AT+CSQF`); 255 = unknown or modem not answering |
| `tx_session_pending` | 1 = satellite (high latency) mode on |
| `rx_session_pending` | 1 = commands waiting at the gateway |
| `ring_pending` | 1 = ring alert not yet answered |
| `successful_sessions`, `failed_sessions` | since boot |
| `last_heartbeat` | boot time (us) of the last session that got through |

STATUSTEXT is used only for events:

- satellite on (warning) and off;
- failed sessions;
- lost or overflowing uplinks;
- modem or configuration faults (repeated every 5 min while they last).

`RCK_OPTIONS` bit 2 (Debug) adds per-session, IMEI and discard texts. Bit 3 (SeparateAcks) always sends command results as COMMAND_ACK frames instead of folding one into HIGH_LATENCY2; use it with a bridge that does not unfold them.

Dataflash `RCK` logs one record per session: MO/MT status, MOMSN/MTMSN,
queue, bytes, signal, duration and failure reason.

## Credits

Rock7 charges:

- 1 credit per 50 bytes sent or received;
- 1 credit for an empty mailbox check;
- 1 credit for an SBD registration.

Ring alerts are free.

While on satellite:

- Activation: 1 credit, once.
- Disarmed and idle: nothing.
- Each command: 1 credit for the command (2 if several are batched into one
  message over 50 bytes), plus 1 for the reply: its result rides inside the
  50-byte HIGH_LATENCY2. Several results in one reply go as COMMAND_ACK
  frames, which push it into a second credit. SET_MODE has no ack.
- Armed: 1 credit every 10 minutes, about 144 a day.

Nothing is spent while the normal link is up.

## Tests

```
./waf configure --board sitl && ./waf rover
python3 libraries/AP_RockBlock/tests/sitl_rockblock_test.py
```

The test runs Rover SITL against `tests/fake_rockblock.py`, a simulated 9603.
It paces bytes at 19200 baud, and SBD writes stall until `AT&K0` after a reset.
The test covers:

- failover and hysteresis, including flapping;
- no sessions or credits while disarmed and idle;
- a ring alert collected with `AT+SBDIXA` and answered with a report while disarmed;
- several commands drained, then a single report;
- a missed ring caught by `RCK_MBOX`;
- armed periodic reports at `RCK_PERIOD`, stopping again on disarm;
- ring alerts re-enabled after a modem reset;
- MAVLink 1 framing;
- stale-command discard;
- command execution and ack reporting: a single result folded into a 50-byte HIGH_LATENCY2, several as COMMAND_ACK frames, and SeparateAcks;
- mailbox drain;
- corrupted MT checksum;
- modem reset with line noise;
- network failure backoff.
