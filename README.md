# Exahuman AlohaMini

Welcome to the Exahuman team's robot code. This one repository holds everything we run: the program on the robot, the program on the operator's laptop, and a simulated copy of the robot so you can try both without touching hardware. Follow the steps below to go from a fresh laptop to driving the simulated robot. Every step up to the last section works with no robot.

## Table of Contents
- [How Our Setup Works](#how-our-setup-works)
- [Before You Start: Know Which Terminal to Use](#before-you-start-know-which-terminal-to-use)
- [Step 1: One-Time Computer Setup](#step-1-one-time-computer-setup)
- [Step 2: Download the Project & Install the Tools](#step-2-download-the-project--install-the-tools)
- [Step 3: Check the Twin](#step-3-check-the-twin)
- [Step 4: Watch the Twin Move](#step-4-watch-the-twin-move)
- [Step 5: Drive the Twin From Your Browser](#step-5-drive-the-twin-from-your-browser)
- [Step 6: Run the Robot's Host on the Twin](#step-6-run-the-robots-host-on-the-twin)
- [Step 7: Teleoperate the Simulated Robot](#step-7-teleoperate-the-simulated-robot)
- [Step 8: Run the Tests](#step-8-run-the-tests)
- [Step 9: Shut Down & Come Back Later](#step-9-shut-down--come-back-later)
- [First-Run Checklist](#first-run-checklist)
- [Troubleshooting](#troubleshooting)
- [On the Real Robot](#on-the-real-robot)
- [Project Reference & Team Workflow](#project-reference--team-workflow)

---

## How Our Setup Works

The robot is an AlohaMini: a three-wheel base, a lift, two SO-101 arms, and a Raspberry Pi that talks to all the servos. The operator stands at a laptop holding two small **leader arms**. The robot's arms copy the leader arms, and the keyboard drives the base and lift. That is **teleoperation**.

```mermaid
flowchart LR
    subgraph Laptop
        OP["operator/<br>leader arms + keyboard"]
        WEB["twin/web/<br>browser UI"]
    end
    subgraph Robot["Raspberry Pi on the robot"]
        HOST["minihost/<br>50 Hz control loop"]
        SERVOS["servos:<br>2 arms, wheels, lift"]
    end
    TWIN["twin/<br>simulated robot"]
    OP -- "commands, UDP" --> HOST
    HOST --> SERVOS
    HOST -. "--sim" .-> TWIN
    WEB --> TWIN
```

* **The host** (`minihost/`) runs on the Pi. Fifty times a second it reads the servos, takes the newest command from the laptop, and writes new goals to the servos.
* **The operator** (`operator/`) runs on the laptop. It reads the leader arms and the keyboard and sends one small command to the host every tick.
* **The twin** (`twin/`) is a physics simulation of the whole robot in [MuJoCo](https://mujoco.readthedocs.io/). Started with `--sim`, the host talks to the twin instead of real servos, so the same code can be tested at your desk.
* **The browser UI** (`twin/web/`) shows the twin in 3D and drives its base and lift from a web page.

---

## Before You Start: Know Which Terminal to Use

Every command in this guide runs in a terminal opened in the project folder with the project's Python environment switched on (Step 2 shows how). You will use up to three:

| Terminal | Purpose | Status |
| :--- | :--- | :--- |
| **Terminal A** | Runs the robot's host. | **Leave running** during Steps 6 and 7. |
| **Terminal B** | Runs the operator, the tests and one-off commands. | Used to type commands. |
| **Terminal C** | Runs the browser UI server. | **Leave running** during Step 5. |

On Windows use **PowerShell**. On macOS and Linux use the normal terminal.

---

## Step 1: One-Time Computer Setup

Install **Git** and **Python 3.10 or newer** (3.12 is what we test with). Then check both:
```bash
git --version
python --version
```
On macOS and Linux the command may be `python3` until Step 2 is done.

---

## Step 2: Download the Project & Install the Tools

**Where:** Terminal B

1. Download the project and enter the folder *(skip `git clone` if you already have it)*:
   ```bash
   git clone https://github.com/exahumanhq/minihost.git
   cd minihost
   ```
2. Create the project's own Python environment. This keeps our libraries separate from everything else on your computer:
   ```bash
   python -m venv .venv
   ```
3. Switch it on. **You repeat this line in every new terminal.**
   * Windows: `.venv\Scripts\activate`
   * macOS and Linux: `source .venv/bin/activate`
4. Install the tools:
   ```bash
   pip install -r requirements.txt
   ```

Your prompt now starts with `(.venv)`. If it does not, the environment is off and later steps will fail with `ModuleNotFoundError`.

---

## Step 3: Check the Twin

**Where:** Terminal B

The twin is generated from one list of measurements, then tested. Run both:
```bash
python twin/tools/build_twin.py --robot-model alohamini1
python twin/tools/check_twin.py
```

### What You Should See
```
MJCF ok: 19 joints, 16 actuators, 26 meshes
MJCF drive checks passed: pose=(0.4, 0.5, 1.571), lift=299 mm
URDF ok: 25 links, 19 movable joints, all 68 mesh refs resolve
```
The middle line is the result of a short test drive: forward 0.4 m, a quarter turn (1.571 radians), forward again, then the lift up to 300 mm.

### Read the File
Open `twin/tools/check_twin.py`. The function `check_mjcf` is six numbered checks, each a command followed by an `assert` on where the robot ended up. Check 3 is the one worth understanding: after the quarter turn, "forward" has to move the robot sideways on the floor, because commands are in the robot's own frame, not the room's.

### If It Does Not Work
> **`ModuleNotFoundError: No module named 'mujoco'`:** the environment is off. Run the activate line from Step 2.

---

## Step 4: Watch the Twin Move

**Where:** Terminal B

```bash
python twin/tools/check_twin.py --viewer
```

### What You Should See
* A window titled `MuJoCo : alohamini_twin` opens with the robot on a checkered floor.
* It loops forever: drive forward, slide left, spin, raise the lift, lower the lift, with both arms waving.
* Drag with the left mouse button to orbit and scroll to zoom. Close the window to stop.

The base is a plain cylinder and the column is a plain box. Only the arms are real CAD. The base dimensions are placeholders until someone measures the lab robot (see `GEOM` in `twin/tools/build_twin.py`).

---

## Step 5: Drive the Twin From Your Browser

**Where:** Terminal C

```bash
python twin/web/server.py --leader-left mock --leader-right mock
```
Wait for the line ending in `open http://127.0.0.1:8080`, then open that address in a browser. `mock` means "pretend two leader arms are plugged in", so the arms move by themselves.

### What You Should See
* The robot in 3D, its arms slowly waving.
* A status bar reading `online · sim`.

| Input | Action |
| :--- | :--- |
| W / S | forward / back |
| A / D | slide left / right |
| Q / E | rotate left / right |
| Click or drag the lift track | send the lift to a height |
| R / F held | jog the lift up / down |
| Space or **STOP** | stop everything; press again to resume |

### Read the File
Open `twin/web/server.py` and find `Bridge.run`. It is one loop that runs 50 times a second: work out the next command from the keys you hold (`_next_action`), hand it to the simulation (`backend.tick`), and send the robot's new pose to every open browser tab (`_broadcast`). Let go of the keys and `_next_action` sends zeros. That is the **deadman** rule, and all the safety limits live in this file, not in the web page.

### If It Does Not Work
> **The 3D view is a mess of giant yellow shards:** your browser cached a damaged mesh from an older version. Hard-reload with `Ctrl+Shift+R`.
> **`ModuleNotFoundError: No module named 'serial'`:** the tools were not installed. Repeat Step 2.4.

Press `Ctrl+C` in Terminal C when you are done.

---

## Step 6: Run the Robot's Host on the Twin

**Where:** Terminal A

This is the real program that will run on the Raspberry Pi. `--sim` swaps the servos for the twin and changes nothing else:
```bash
python -m minihost.host --sim
```

### What You Should See
```
follower bus voltage 12.0 V
listening on udp 5600, loop 50 Hz, watchdog 300 ms
[host] lift=0mm v=12.0 hz=50.0 late_ms=0.0|0.0|0.0 bus_l_ms=0.0|0.0|0.0 ...
```
One `[host]` line prints every second. `hz=50` means the loop is keeping its rate. `late_ms` is how late ticks ran, as average, 99th percentile and worst.

### Read the File
Open `minihost/host.py` and read `Host.tick`. Its six numbered comments are the whole control loop: newest command, latest servo state, decide, hand goals to the bus, tell the operator, print numbers. Step 3 holds the **watchdog**: if no command has arrived for 300 ms, the base and lift stop and the arms hold still.

Leave it running for Step 7.

---

## Step 7: Teleoperate the Simulated Robot

**Where:** Terminal B, with the host from Step 6 still running in Terminal A

```bash
python operator/teleop.py --host 127.0.0.1 --fake-leader
```
`--fake-leader` stands in for the two leader arms with a slow wave. `127.0.0.1` means "this computer". On the real robot it becomes the Pi's address.

### What You Should See
* A window titled `minihost operator` with a yellow line starting `rtt`. That is the **round-trip time**: how long a command takes to reach the host and come back. On one computer it sits near 20 ms, which is one tick of the loop.
* A table of leader and follower positions per joint. The follower numbers chase the leader numbers.
* Click the window, then hold `W`: `base vx` shows `+0.20`. Let go and it returns to zero. `SPACE` freezes the arms, `ESC` quits.

Now quit the operator and look at Terminal A. Within a second the `wd=` number in the `[host]` line goes from `0.0` to `1.0`. The watchdog noticed that commands stopped.

### Read the File
Open `operator/teleop.py` and read the `while True` loop in `main`. Each pass reads the leader arms, reads which keys are down, packs one command and sends it. The host echoes back the timestamp the operator put on the command, and the operator subtracts it from its own clock to get `rtt`. Both ends of that subtraction are the same clock, so no clock syncing is needed.

### If It Does Not Work
> **The window says `no state from host yet`:** the host is not running. Start it in Terminal A (Step 6).

---

## Step 8: Run the Tests

**Where:** Terminal B, with nothing else running

```bash
python -m pytest -q tests
```

### What You Should See
The run takes about a minute and ends with `18 passed, 1 skipped` on Windows, or `19 passed` on macOS and Linux. The skipped test needs a feature Windows does not have.

Run this before you open a Pull Request. `tests/test_minihost.py` tests the host piece by piece, and `tests/test_twin.py` runs Steps 3 and 5 for you, including driving the twin through the browser's own connection.

---

## Step 9: Shut Down & Come Back Later

### How to Close Everything Cleanly
1. Press `Ctrl+C` in Terminal A. The host prints `torque off, ports closed`. On the real robot that line means the motors are released, so always wait for it.
2. Press `Ctrl+C` in Terminal C if the browser UI server is running.
3. Close the terminals.

### How to Restart Next Time
1. Open a terminal in the project folder.
2. Run the activate line from Step 2.3.
3. Go straight to the step you want.

---

## First-Run Checklist

- [ ] `check_twin.py` prints its three lines with no error
- [ ] The MuJoCo viewer opens and the robot drives, lifts and waves
- [ ] The browser shows the robot, and W, Q and the lift track all move it
- [ ] STOP in the browser stops the robot
- [ ] `minihost.host --sim` prints `hz=50` every second
- [ ] The operator window shows `rtt` near 20 ms
- [ ] Quitting the operator turns `wd=` to `1.0` in the host
- [ ] `python -m pytest -q tests` passes

**Need help?** Message the team with the **step number** that failed and the exact terminal error.

---

## Troubleshooting

<details>
<summary><strong>“python” is not recognized, or the wrong version runs</strong></summary>

On Windows try `py -3.12` in place of `python` for Step 2.2 only. Once the environment is on, plain `python` is the right one.
</details>

<details>
<summary><strong>ModuleNotFoundError for mujoco, aiohttp, pygame or scservo_sdk</strong></summary>

The environment is off in this terminal. Run the activate line from [Step 2](#step-2-download-the-project--install-the-tools). If it still fails, run `pip install -r requirements.txt` again.
</details>

<details>
<summary><strong>“Address already in use” or “only one usage of each socket address”</strong></summary>

Another copy of the same program is still running and holds the port. Find its terminal and press `Ctrl+C`. For the browser UI you can also pick another port with `--port 8081` and open `http://127.0.0.1:8081`.
</details>

---

## On the Real Robot

Nothing in `minihost/` or `operator/` has run on the real robot yet. The path there is [docs/CHECKLIST.md](docs/CHECKLIST.md), three checkpoints that each have to pass before the next. The first command on real hardware is always the read-only one, which never switches a motor on:
```bash
python tools/measure_bus.py <serial-port> --ids 1,2,3,4,5,6
```
Do not run `lerobot-calibrate` on the lab arms. Their calibration is stored inside the servos and that command overwrites it.

---

## Project Reference & Team Workflow

* **Where things came from:** the twin and browser UI were written by Ben in [Ben369369/Exahuman](https://github.com/Ben369369/Exahuman) and moved here with their history. The arm models are from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100). The robot's original software is [lerobot_alohamini](https://github.com/liyiteng/lerobot_alohamini), which this repo does not copy.
* **Two ways to drive, not yet joined:** the operator window talks to `minihost`. The browser UI talks to the twin, or to the original lerobot_alohamini host on the robot (`--robot-ip`). Teaching the browser UI to talk to `minihost` is open work.
* **More to read:** [docs/DESIGN.md](docs/DESIGN.md) explains why the host is built the way it is. [docs/WALKTHROUGH.md](docs/WALKTHROUGH.md) goes through it function by function. [twin/README.md](twin/README.md) and [twin/web/README.md](twin/web/README.md) cover the twin and the browser UI.
* **Contributing code:**
  * Always create a **feature branch**, run [Step 8](#step-8-run-the-tests), and open a **Pull Request (PR)** for review. Never push directly to `main`.
  * Our automated check runs the tests on every PR. It cannot see the robot, so anything that touches hardware still needs a person to go down the checklist.
