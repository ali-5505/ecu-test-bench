# Virtual Transmission ECU Test Bench (SIL)

![SIL tests](https://github.com/ali-5505/ecu-test-bench/actions/workflows/ci.yml/badge.svg)

This project tests a simulated transmission control module (TCM) in software, with no hardware involved (software-in-the-loop, or SIL). A Python test harness and the simulated TCM exchange CAN frames over a virtual bus, using messages defined in a DBC file. 28 automated tests check shift logic, diagnostics, and fault handling. They run on every push through GitHub Actions in under a second, and each run publishes a CSV results log.

## How it works

```
 [ pytest harness ]  -- VehicleInputs (0x100): speed, throttle, sensor valid ------->  [ Simulated TCM ]
   fault injection   <-- TcmStatus (0x200): gear, DTC, DTC code, comm lost, limp ----
          |
          v
 results/test_results.csv  (uploaded as a CI artifact on every run)
```

| Message | ID | Sender | Signals |
|---|---|---|---|
| VehicleInputs | 0x100 | TESTER | VehicleSpeed (km/h), ThrottlePct (%), OutputSpeedValid |
| TcmStatus | 0x200 | TCM | CurrentGear, DtcActive, DtcCode (720 = P0720), CommLost, LimpMode |

## TCM behavior modeled

- **Shift schedule:** upshifts at 20 / 40 / 65 / 90 km/h into gears 2 to 5
- **High-throttle delay:** above 80% throttle, every shift point moves up 10 km/h
- **One gear at a time:** a jump from 0 to 100 km/h steps through the gears instead of skipping them
- **Downshift hysteresis:** speed must fall 5 km/h below a shift point before downshifting, which prevents gear hunting
- **P0720 (output speed sensor):** set when the signal is lost, cleared when it returns
- **Limp mode:** holds 3rd gear whenever P0720 is active or communication is lost
- **Plausibility checks:** rejects impossible speed or throttle values and keeps the last good state
- **Comm timeout:** no input frames within the timeout window sets CommLost

## Test coverage (28 tests)

| Area | What is verified |
|---|---|
| Shift schedule | Every shift point at the edges (19.9 vs 20 km/h, etc.), plus high-throttle delay |
| Shift behavior | Full upshift sequence, one-gear stepping, hysteresis, no hunting around 40 km/h |
| Diagnostics | P0720 set, limp gear on fault, P0720 clear on recovery |
| Fault injection | Out-of-range speed, out-of-range throttle, unknown frame IDs, lost communication, recovery |
| Timing | ECU replies within 50 ms |

## Run it

```
pip install -r requirements.txt
python tcm_sim.py
pytest -v
```

## Roadmap

- [ ] Port the TCM logic to C++ and keep the Python test harness
- [ ] Add a CAN dropout rate test (random frame loss over a long drive cycle)
- [ ] Replay a recorded drive cycle from a CSV file
