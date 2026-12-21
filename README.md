[README.md](https://github.com/user-attachments/files/36652730/README.md)
# Basic-Cruise-Control-With-RoadGrade-Control# Basic Cruise Control with Road Grade Control

A closed-loop **cruise control system simulated on a CAN bus in Vector CANoe**. Five ECUs written in CAPL talk to each other over a CAN network defined by a DBC file. They read the driver's inputs, decide whether cruise is allowed, calculate a throttle command, turn it into engine force, and simulate how the vehicle responds on flat roads, uphill and downhill.

The project was built as part of the **In-Vehicle Networking (IVN)** course at MIT World Peace University, Pune.

![CANoe project overview](ProjectPhoto.jpeg)

---

## Features

- **5-node CAN network** – Driver Input, Stateflow Supervisor, Cruise Controller, Actuator and Vehicle Plant
- **Proportional speed controller** with throttle saturation at ±100 %, so negative throttle acts as engine braking
- **Road grade input** (−30 % to +30 %) that adds a gravity load to the vehicle model
- **Safety supervisor** – pressing the brake or clutch drops cruise straight away and also switches the cruise switch OFF
- **Physics-based vehicle plant** – mass, aerodynamic drag, gravity on a slope, brake force, and clutch disengagement
- **Interactive panel** – cruise switch, target-speed slider, road-grade slider, brake and clutch buttons, plus a live speed display
- **Automated test module** in CAPL with a passing test report

---

## System Architecture

```mermaid
flowchart LR
    P[Panel / System Variables] --> DI[Driver_Input]
    DI -- "Msg_DriverInput 0x100" --> SUP[Stateflow_Supervisor]
    DI -- "Msg_DriverInput 0x100" --> CC[Cruise_Controller]
    DI -- "Msg_DriverInput 0x100" --> VP[Vehicle_Plant]
    SUP -- "Msg_Supervisor 0x110" --> CC
    CC -- "Msg_Controller 0x120" --> ACT[Actuator]
    ACT -- "Msg_Actuator 0x130" --> VP
    VP -- "Msg_Plant 0x140 (speed feedback)" --> CC
    VP -- "Msg_Plant 0x140" --> SUP
```

### ECU nodes

| Node | File | Cycle | What it does |
|---|---|---|---|
| **Driver_Input** | `Driver_Input.can` | 100 ms | Reads the panel's system variables (`CruiseDemo::*`) and sends target speed, cruise switch, brake, clutch and road grade on the bus. Logs every change in the Write window. |
| **Stateflow_Supervisor** | `Stateflow_supervisor.can` | 50 ms | State machine (`0 = Off`, `2 = Active`). Cruise is active only when the switch is ON **and** neither pedal is pressed. A brake or clutch press also forces the cruise switch OFF. |
| **Cruise_Controller** | `Cruise_Controller.can` | 50 ms | P-controller: `throttle = (targetSpeed − currentSpeed) × 25`, limited to ±100 %. Sends 0 when cruise is disabled. |
| **Actuator** | `Actuator.can` | on receive | Turns throttle into engine force: `EngineForce = Throttle × 50` (±5000 N). |
| **Vehicle_Plant** | `Vehicle_plant.can` | 50 ms | Integrates the vehicle's longitudinal dynamics and sends the current speed back. |

---

## Vehicle Model

Every 50 ms (`dt = 0.05 s`) the plant computes:

```
F_gravity = m · g · (grade / 100)
F_drag    = c_d · v²
F_drive   = EngineForce        (0 if clutch is pressed)
F_brake   = 8000 N if brake pressed, else 0

F_net = F_drive − F_gravity − F_drag − F_brake
a     = F_net / m
v     = v + a · dt              (limited to 0 … 60 m/s)
```

| Parameter | Value |
|---|---|
| Vehicle mass `m` | 1500 kg |
| Drag coefficient `c_d` | 0.5 |
| Max brake force | 8000 N |
| Gravity `g` | 9.81 m/s² |

A positive grade (uphill) slows the vehicle and a negative grade (downhill) speeds it up. The controller reacts with more throttle or with negative throttle (engine braking).

---

## CAN Communication Matrix

Database: `Cruise_Control.dbc` (Classical CAN, 8-byte frames)

| Message | ID | Sender | Signals | Receivers |
|---|---|---|---|---|
| `Msg_DriverInput` | 0x100 | Driver_Input | `DesiredSpeed` (m/s, 0.01), `CruiseSwitch`, `BrakePedal`, `ClutchPedal`, `RoadGrade` (%, 0.01, signed) | Supervisor, Controller, Plant |
| `Msg_Supervisor` | 0x110 | Stateflow_Supervisor | `CruiseEnable`, `SystemState` | Controller |
| `Msg_Controller` | 0x120 | Cruise_Controller | `ThrottleCommand` (%, 0.01, signed, ±100) | Actuator |
| `Msg_Actuator` | 0x130 | Actuator | `EngineForce` (N, signed, ±5000) | Plant |
| `Msg_Plant` | 0x140 | Vehicle_Plant | `VehicleSpeed` (m/s, 0.01, 0–60) | Supervisor, Controller |

**Value tables**
- `VT_OnOff`: `0 = Off`, `1 = On` (switch, pedals, CruiseEnable)
- `VT_State`: `0 = Off`, `1 = Standby`, `2 = Active` (SystemState)

The full signal-to-node mapping is in [`Communication Matrix.xlsx`](Communication%20Matrix.xlsx). The value tables and the DBC consistency check are shown in the screenshots below.

| Value table: On/Off | Value table: State |
|---|---|
| ![VT On-Off](ValueTable%20On-Off.png) | ![VT State](ValueTable%20State.png) |

![Consistency check](Consistency%20Check.png)

---

## Testing

`test.can` is a CAPL test module (`Test Environment.tse`) with one test case, `MainTest`, that runs three checks:

| Check | Stimulus | Pass condition |
|---|---|---|
| Cruise holds target speed | Target = 25 m/s, switch ON, wait 8 s | 23 m/s < speed < 27 m/s |
| Brake disengages cruise | Brake pressed, wait 0.5 s | `CruiseEnable == 0` |
| Clutch disengages cruise | Clutch pressed, wait 0.5 s | `CruiseEnable == 0` |

**Result: all checks passed.** The vehicle settled at **24.76 m/s** for a 25 m/s target. See `test_report0001.vtestreport`. The bus log from the run is in `Trace.blf`.

---

## Repository Contents

| File | Description |
|---|---|
| `BCruiseControl.cfg` | CANoe configuration (open this) |
| `Cruise_Control.dbc` | CAN database |
| `*.can` | CAPL source for the five ECUs and the test module |
| `Panel1.xvp` | Driver control panel |
| `Test Environment.tse` | Test environment |
| `test_report0001.vtestreport` | Test report |
| `Trace.blf` | Recorded CAN trace |
| `Communication Matrix.xlsx` | Signal/node communication matrix |
| `My Notes for project.pdf` | Handwritten notes explaining the CAPL code line by line |
| `Video Explanation.mp4` | Video walkthrough of the project |
| `MITWPU_..._IVN.zip` | Full project bundle as submitted |

---

## How to Run

1. Install **Vector CANoe** (made with CANoe 19, SP4).
2. Clone the repository:
   ```bash
   git clone https://github.com/AryanNG6/Basic-Cruise-Control-With-RoadGrid-Control.git
   ```
3. Open `BCruiseControl.cfg` in CANoe.
4. Click **Start** to begin the measurement.
5. Use **Panel1**:
   - Set the **Target Speed** with the slider
   - Turn the **Cruise Switch** ON
   - Move the **Road Grade** slider to simulate uphill or downhill
   - Press **Brake** or **Clutch** to see cruise disengage
6. Watch the speed in the panel's display and the frames in the **Trace** and **Write** windows.
7. To run the automated tests, open the **Test Setup** and execute `MainTest`.

---

## Known Limitations and Next Steps

- **Steady-state error:** a P-only controller never quite reaches the target. At 25 m/s on a flat road, drag needs about 6 % throttle, which leaves about 0.25 m/s of error (hence 24.76 m/s). On a +5 % grade the error grows to roughly 0.8 m/s. Adding an **integral term (PI control)** would remove it.
- `SystemState = 1 (Standby)` is defined in the DBC but the supervisor doesn't use it yet. Adding it would allow a "resume" feature.
- The controller receives `RoadGrade` but doesn't use it. Grade feed-forward would improve how fast it responds on slopes.
- Possible additions: set/resume/+/- buttons, adaptive cruise (distance keeping), and gear modelling.

---

## Author

**Aryan Nitin Gaikwad**
MIT World Peace University, Pune – In-Vehicle Networking (IVN)
