# Lab 5 handoff

Where Lab 5 (Raft + time sync over dual CAN) stands, as of 11/18. Read this first, then
[LAB5_TESTING.md](LAB5_TESTING.md) for the full test plan. Branch: `lab5`.

**Status:** everything is coded and was run on the real hardware on 11/17. Checkoffs 1, 2,
4–10 and all three demo scenarios passed. What's left: checkoff 3 on the scope, measurements
for the report, the report itself, and committing today's fixes. See "What's left" below.

## Nodes

| Node | Board | Code |
|---|---|---|
| N1 cockpit | Raspberry Pi | `lab5_pi/src/` (plain Linux C, `make`) |
| N2 steering | Nucleo F401RE (servo) | `lab5_stm32/steering/` + `lab5_stm32/shared/` (Zephyr) |
| N3 drive | Nucleo F401RE (motor) | `lab5_stm32/drive/` + `lab5_stm32/shared/` (Zephyr) |

## Code map

| Path | What it does |
|---|---|
| `common/raft/raft.c/.h` | Raft: election (default leader, pre-vote, check-quorum), log replication, commit, REDIRECT. Platform-free; each node passes in a `struct raft_port` |
| `common/raft/raft_sm.c/.h` | The state machine from the handout: `addLink`, `dropLink`, `addNode`, `dropNode`, `getNetwork()` |
| `common/raft/raft_client.c/.h` | Raft client: compares heartbeats with `getNetwork()` and reports changes. Also the relay decision (`route_relay_bus`) |
| `common/raft/raft_msg.h` | CAN IDs (REF 0x031–033, VOTE 0x04x, APPEND 0x05x, EVENT/REDIRECT 0x06x), frame layouts, 1-byte log entry encoding |
| `common/raft/raft_config.h` | The handout's config keys (default leader, heartbeat 20 ms, log size 30000, ...) |
| `common/raft/sim/` | Runs all 3 nodes on a laptop. `make && ./raft_sim` (10 scenarios, one per demo/checkoff), `./raft_sim seeds` |
| `common/timesync/` | Time sync: two-step REF (each REF carries the send time of the previous one), drift by least squares over 128 samples. `sim/ts_sim` tests it |
| `lab5_stm32/shared/src/` | Everything both STM32s run: CAN (`canbus.c`), receive path (`dispatch.c`), heartbeat monitor and zone state (`zone.c`), relay, raft thread (`raft_task.c`), global time (`gtime.c`), PPS/blinker edges (`edges.c`) |
| `lab5_pi/src/` | Lab 3 cockpit + `raftnode.c` (raft port, `raft_log.txt`, `raft_state.txt`), `gtime.c`, `edges.c` |
| `common/raft/README.md`, `lab5_stm32/README.md`, `lab5_pi/README.md` | More detail per part |

How it fits together:

- **Raft and routing.** Raft frames go on both buses. The log stores link and node changes. A node copies a frame to the other bus only if it's on both buses, the sender isn't on the other one, and some node is only on the other one. That's at most one relayer with 3 nodes.
- **Leader and time master.** The leader is also the time master. It sends REF every 20 ms, and followers fit their clock to it. PPS and the blinkers run from that shared global time.
- **Failure mode.** With `LEADER=cockpit` (the default) the Pi leads. If it dies, an STM32 takes over in under 1 s and the car goes to failure mode (4 Hz hazards). A link failure never causes an election (pre-vote).

## Wiring added for Lab 5

All Lab 3 wiring stays. LEDs go GPIO → 330 Ω → LED → GND. Test points are just a wire for the scope.

| Signal | Pi (BCM / header pin) | N2 steering | N3 drive | Meaning |
|---|---|---|---|---|
| LEADER LED | GPIO16 / 36 | PC10 (CN7-1) | PC10 (CN7-1) | on = this node is raft leader + time master |
| SYNC LED | GPIO20 / 38 | PC12 (CN7-3) | PC12 (CN7-3) | on = synced to global time (always on for the leader) |
| REF_RX test point | GPIO21 / 40 | PC2 (CN7-35) | PC2 (CN7-35) | toggles on every REF received (every 20 ms) |
| PPS test point | GPIO26 / 37 | PC3 (CN7-37) | PC3 (CN7-37) | 100 ms pulse every whole second of global time; edges line up across nodes |
| HZ test point | GPIO19 / 35 | (FL lamp) | (RL lamp) | the Pi's copy of the hazard lamp |
| RELAY_TX test point | – | PB3 (Lab 3) | PC4 (CN10) | toggles on each relayed frame |

Normal running: the Pi shows LEADER and SYNC, each STM32 shows only SYNC.

## Hardware setup

- **Pi:** `ssh pi@172.26.165.241` (password is with the team). Repo at `~/distributed-embedded`, cockpit at `~/distributed-embedded/lab5_pi/src`.
- **Proxy** (laptop): `cd ~/zephyrproject/logitech-wheel-dev-updated-f26 && ~/zephyrproject/.venv/bin/python3 mac_proxy.py --remote 169.254.100.16 --steer 0 --throttle 1 --brake 2 --interval-ms 20`
- **Flashing** (from `~/zephyrproject`, venv on). Plain `west flash` fails because STM32CubeProgrammer isn't installed, so pick the board by ST-LINK serial:
  - steering N2: `west flash -d <build> -r openocd --serial 066AFF514988525067182933`
  - drive N3: `west flash -d <build> -r openocd --serial 066AFF3833554B3043245839`
  - Building and checking which board is which: [LAB5_TESTING.md](LAB5_TESTING.md) section 2.
- **Drive board on the Pi's USB** (so the wheel fits on the laptop): it shows up as `/dev/ttyACM0` and as a USB drive. To flash it, copy `zephyr.bin` to `/media/pi/NOD_F401RE/`. **Don't power the Pi off** in tests; Ctrl-C `cockpit` instead, or N3 loses power too.
- **Consoles:**

  | Board on | Open with | Exit |
  |---|---|---|
  | Laptop | `screen /dev/cu.usbmodemXXXX 115200` | `Ctrl-A K Y` |
  | Pi | `python3 -m serial.tools.miniterm /dev/ttyACM0 115200` | `Ctrl-]` |

  Keys `s` status, `l` log, `e` test event. Pi `cockpit`: same keys + Enter.
- **Cold start** (Pi becomes leader, log empty):
  1. Ctrl-C `cockpit`.
  2. `sudo rm -f raft_log.txt raft_state.txt`.
  3. Press reset on both Nucleos.
  4. `sudo ./cockpit`.

  Always run it with `sudo` (realtime threads, log file).

## Results from 11/17 (hardware)

| Checkoff | Result |
|---|---|
| 1 cold start, 2 bus traffic | pass: Pi leader term 1, REF `031` every 20 ms, APPEND `051` every 100 ms, no votes |
| 3 blinkers on scope | **not done** |
| 4 link faults | pass: one `CANLINK` entry per change, same index everywhere, term 1 |
| 5 the hop (N1 off B, N3 off A) | pass: N2 relayed, term 1, `EVENT_N2_0x0F` reached N3 |
| 6 Pi down | pass: N3 took over in term 2, failure mode |
| 7 Pi back | pass: `[replayed]` entries once each, leader stayed on N3 |
| 8 random leader | pass: seed 1 → N3, seed 2 → Pi. Leader STM32 unplugged → new leader, no failure mode |
| 9 relayed sync | pass: Pi relayed and re-stamped N3's REF, N2 stayed synced (±10 µs corrections) |
| 10 isolation + test button | pass: term unchanged, button logs `EVENT_N3_0x01`, `NODE_3_DOWN`, `NODE_3_UP` |
| Demo 1 (`LEADER=none`, N2 off A) | N3 elected term 1. Every node: `N1 A+ B+ \| N2 A- B+ \| N3 A+ B+ \| cockpit OK` |
| Demo 2 (link fail + recover) | same as checkoff 4 |
| Demo 3 (leader failure) | N2 and N3: `N1 down \| N2 A+ B+ \| N3 A+ B+ \| cockpit ERROR` |

## Fixed on 11/17 (not committed yet)

| File | Fix |
|---|---|
| `common/raft/raft_client.c` | A node no longer reports itself up/down. Before, the test button made the log flip `NODE_3_DOWN`/`UP` every 50 ms (160 entries) |
| `lab5_stm32/shared/src/raft_task.c` | Raft debug prints limited to 4 lines per 100 ms. Before, a board catching up on a long log printed so much the watchdog reset it, over and over |
| `common/raft/sim/raft_sim.c` | New `c10T` (STM32 test button) and `c10P` (cockpit test button) scenarios |
| `common/raft/raft_client.c` (12/3) | The cockpit doesn't report its own COCKPIT_OK/ERROR either (it flip-flopped on the cockpit test button) |
| `lab5_pi/src/main.c` (12/3) | The Pi's test button fails the cockpit zone (no heartbeat, CTRL, BLINK) but its raft agent keeps running, so it stays leader. Before, it went fully silent and an STM32 took over, which broke the order of the video checkoff |
| `lab5_stm32/shared/src/zone.c` (12/3) | Heartbeat race fixed: the clock is read under the lock and a negative age counts as 0. This caused the false "heartbeat lost" faults |
| `lab5_stm32/shared/src/raft_task.c` (12/3) | Console: a `======== RAFT: term N, leader is Nx ========` line on every term/leader change, and key `q` for a quiet console (status every 5 s, no PPS lines) |

The Pi's copy of `raft_client.c` was updated by hand. On the Pi, run `git checkout -- common/raft/raft_client.c` before the next `git pull`.

## Known issues (not fixed)

- **False "heartbeat lost" faults and Pi-down blips** (`EVENT_N2_0x02`, or `NODE_1_DOWN` → `COCKPIT_ERROR` → `NODE_1_UP` within 50 ms) were seen on 11/17 with nothing touched. The `zone.c` race fix of 12/3 should remove them; check on hardware. The leader still accepts reports that it is down. That's needed now: the cockpit test button relies on it.
- **Sync offset:** with both buses, `last correction` sits around −60 µs. Bus A and bus B timestamps seem to differ by about 100 µs. With only one bus (the relay test) corrections were ±10 µs. Still far under the 1 ms requirement. A fix: sync from one bus, fall back to the other.
- **Warm rejoin** trusts `raft_log.txt`. A stale file from an old run makes the Pi skip showing entries. Delete it on every cold start.
- STM32s keep term/vote in RAM only. The log isn't saved anywhere (the leader resends it). There are no snapshots when the log is full. RAM use is about 90% (the 60 KB log).

## What's left

- [ ] **Commit and push** the 3 fixed files to `lab5` (not `main`)
- [ ] **Checkoff 3:** scope FL (N2), RL (N3) and HZ (Pi pin 35) for left / right / cancel. Save a capture
- [ ] **Measurements for the report:**
  - scope capture of the 3 PPS pins (spread)
  - about 1 min of `PPS ...` console lines from each node (drift and jitter)
  - the failover timing from checkoff 6
- [ ] **Report** (Gradescope): GitHub link + three 1-page sections (drift adjustment, Raft state machine, Raft client and routing). Draft: https://claude.ai/artifact/JLMTCwL6mpHEojrQyTDm8E. It's private to Audrey until shared. Appendix A/B still need the numbers above and the demo results in the table above
- [ ] **Video checkoff** (due 12/10), replacing the in-person one: see the Lab 5 Checkoff Video Submission PDF
- [ ] **Team doc:** the design doc's CAN catalog doesn't show the REF/EVENT/REDIRECT layouts yet (`raft_msg.h` has them). Doc: https://claude.ai/artifact/PnhdVcGR51XA7ZX8pRpgDh
- [ ] Optional: the Redis + GUI extra credit (15 pts), not started
- [ ] Before the checkoff: default build on all 3 nodes (it is as of 11/17), cold start, proxy running

## For a Claude session picking this up

- Don't commit or push unless asked. Audrey does the git work.
- Run the sims after any change in `common/` (`common/raft/sim`, `common/timesync/sim`). They must all pass.
- STM32 builds: `west build -p always -b nucleo_f401re -d <dir> distributed-embedded/lab5_stm32/{steering,drive}` from `~/zephyrproject` with `.venv` active. Add `-- -DRAFT_LEADER=0xFF -DRAFT_SEED=1` (random) or `-DRAFT_LEADER=0` (none). The Pi takes the same through `make RAFT_LEADER=… RAFT_SEED=…`. All three nodes must match.
- The Pi password is not stored in the repo. Ask the user.
