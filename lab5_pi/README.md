# Lab 5 cockpit zone (N1, Raspberry Pi)

Lab 3's cockpit program plus raft, relaying and time sync. Build, wiring and
the full test plan are in [../LAB5_TESTING.md](../LAB5_TESTING.md).

```bash
cd bringup && ./can_up.sh              # after every reboot
cd ../src && make && sudo ./cockpit    # sudo: realtime priority + GPIO
```

Keys (then Enter): `s` raft status, `l` print the log, `e` report a test EVENT,
`b` bad CTRL (lab 3), `q` quit.

## What changed from lab 3

| File | Change |
|---|---|
| `main.c` | Raft frames go to `raftnode.c`, REF also to time sync. Any node's frame gets relayed to the other bus when the routing table says the Pi is the only bridge. LEADER / SYNC LEDs, REF_RX test point, PPS lines. At startup it listens 300 ms for a running cluster (see below) |
| `raftnode.c` (new) | The raft node and its port: sends on both buses (REF gets its time per bus), saves term/vote to `raft_state.txt`, prints and logs every committed entry to `raft_log.txt` |
| `gtime.c` (new) | Global time: `common/timesync` with a mutex. `global_gettime()` |
| `edges.c` (new) | Realtime thread for PPS (whole seconds of global time) and HZ (hazard lamp) pins |
| `canbus.c` | Gets the kernel timestamp of every frame, and our own frames back when they finish sending (that's when a REF really went out). `canbus_send_on()` for one bus |
| `health.c` | Keeps each node's heartbeat health byte, builds the `raft_obs` the client and routing use |
| `zone.c` | No wheel data is now ERROR, not LOCAL_FAIL: the Pi keeps its heartbeat, hazards and raft going with the proxy stopped (checkoff 1). LOCAL_FAIL (silent) is only the test button |
| `blinker.c` | Blink edges are on the global time grid; BLINK carries the pattern's start time (~20 ms ahead) so every node switches together |
| `config.h` | Lab 5 pins and timing at the bottom |

## Cold start vs rejoining

When `cockpit` starts it listens for REF frames for 300 ms:
- **Nothing heard:** everyone is starting up. Old `raft_state.txt` / `raft_log.txt` are cleared and the Pi starts fresh, which makes it leader in term 1 with `LEADER=cockpit`.
- **REF heard:** a cluster is running and the Pi is coming back (checkoff 7). It loads its term and vote, comes back as a follower, and doesn't re-display entries it already showed before it went down. The entries it missed print with `[replayed]`.

## Pins

| Row | Signal | GPIO (header pin) |
|---|---|---|
| lab 3 | UDP_RX, CMD_TX, CAN_TX_A, CAN_TX_B, DEG_A, DEG_B, ERR | 23, 17, 27, 22, 5, 6, 13 |
| lab 5 | LEADER LED | 16 (36) |
| lab 5 | SYNC LED | 20 (38) |
| lab 5 | REF_RX | 21 (40) |
| lab 5 | PPS | 26 (37) |
| lab 5 | HZ (hazard lamps) | 19 (35) |

## Lab 4 PCB (`make BOARD=pcb`)

The same program with the pin map of the PCB's Pi header **J501**. Plain `make` keeps the breadboard pins.

| Signal | BCM GPIO (pin) | Breadboard had |
|---|---|---|
| CAN_A on SPI0 CE0 / CAN_B on SPI0 CE1 | MOSI 10 (19), MISO 9 (21), SCLK 11 (23), CE0 8 (24), CE1 7 (26) | same |
| INT_A | GPIO25 (22) | same |
| **INT_B** | **GPIO6 (31)** | GPIO24 (18) |
| DEG_A LED | GPIO5 (29) | same |
| **DEG_B LED** | **GPIO13 (33)** | GPIO6 |
| **STATUS LED** (shows ERR: on while not NORMAL) | **GPIO16 (36)** | ERR was GPIO13, LEADER was GPIO16 |
| **SELF_TEST button** (active low, 10k pull-up on the board, **input only**) | **GPIO26 (37)** | PPS test point was GPIO26 |
| PI_CAN_TX_A / PI_CAN_TX_B test points | GPIO17 (11) / GPIO27 (13) | 27 / 22 |
| UDP_RX / CMD_TX test points | GPIO23 (16) / GPIO24 (18) | 23 / 17 |
| LEADER, SYNC, REF_RX, PPS, HZ | not on the PCB (pins 35/38/40 unconnected) | 16, 20, 21, 26, 19 |

With `BOARD=pcb` the program never drives GPIO6 (CAN_B's interrupt) or GPIO26 (the button); a compile-time
check enforces it. The SELF_TEST button works like the wheel's B button: press once to fail the cockpit zone,
press twice to recover.

### One-time /boot change (do this before running a BOARD=pcb build)

CAN_B's interrupt moved from GPIO24 to GPIO6. In `/boot/firmware/config.txt` (or `/boot/config.txt` on older
Pi OS), change the second overlay line:

```
dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25
dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=6     # was interrupt=24
```

Use `oscillator=16000000` (the PCB's MCP2515 crystals). Then `sudo reboot`. Until you do this, CAN_B
can't interrupt the Pi, and the program would also drive GPIO24 (CMD_TX) while the kernel still treats it as
CAN_B's interrupt line. To go back to the breadboard, put `interrupt=24` back and reboot.

### Steps on the Pi

```sh
cd ~/distributed-embedded && git checkout -- . && git fetch && git checkout pcb && git pull
sudo cp /boot/firmware/config.txt /boot/firmware/config.txt.bak-breadboard
sudo nano /boot/firmware/config.txt          # mcp2515-can1 ... interrupt=6, oscillator=16000000
sudo reboot
# after the reboot
dmesg | grep -i mcp251x                       # both mcp251x successfully initialized
cd ~/distributed-embedded/lab5_pi/bringup && ./can_up.sh
cd ../src && make clean && make BOARD=pcb
sudo rm -f raft_log.txt raft_state.txt        # cold start
sudo ./cockpit
```
