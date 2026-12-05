import sys
import time
from pathlib import Path

import can
import pytest

# Make tcm_sim importable when pytest runs from the repo root
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from tcm_sim import DTC_P0720, INPUTS, LIMP_GEAR, STATUS, TransmissionECU, target_gear


@pytest.fixture
def bench():
    # Tester and ECU share one virtual CAN channel, like two nodes on a real bus
    ecu_bus = can.Bus(interface="virtual", channel="bench")
    tester_bus = can.Bus(interface="virtual", channel="bench")
    ecu = TransmissionECU(ecu_bus)
    yield ecu, tester_bus
    ecu_bus.shutdown()
    tester_bus.shutdown()


def send_raw(ecu, tester_bus, arbitration_id, data):
    # Fault injection helper: put any bytes on the bus and let the ECU process them
    tester_bus.send(can.Message(arbitration_id=arbitration_id, data=data, is_extended_id=False))
    ecu.run_once()
    reply = tester_bus.recv(0.2)
    return STATUS.decode(reply.data) if reply else None


def drive(ecu, tester_bus, speed, throttle=30, valid=1):
    # Send one normal VehicleInputs frame and return the decoded TcmStatus reply
    frame = INPUTS.encode({"VehicleSpeed": speed, "ThrottlePct": throttle, "OutputSpeedValid": valid})
    status = send_raw(ecu, tester_bus, INPUTS.frame_id, frame)
    assert status is not None, "ECU did not respond"
    return status


# ---------- Shift schedule (unit tests, no bus) ----------

@pytest.mark.parametrize("speed, expected", [
    (0, 1), (19.9, 1), (20, 2), (39.9, 2), (40, 3),
    (64.9, 3), (65, 4), (89.9, 4), (90, 5), (150, 5),
])
def test_shift_schedule_normal_throttle(speed, expected):
    assert target_gear(speed, 30) == expected


@pytest.mark.parametrize("speed, expected", [(25, 1), (35, 2), (55, 3), (110, 5)])
def test_high_throttle_delays_upshifts(speed, expected):
    assert target_gear(speed, 90) == expected


# ---------- Shift behavior over CAN ----------

def test_ecu_responds_in_first_gear_at_standstill(bench):
    ecu, tester_bus = bench
    assert drive(ecu, tester_bus, 0)["CurrentGear"] == 1


def test_upshifts_through_all_gears_on_acceleration(bench):
    ecu, tester_bus = bench
    gears = [drive(ecu, tester_bus, s)["CurrentGear"] for s in [0, 25, 45, 70, 95]]
    assert gears == [1, 2, 3, 4, 5]


def test_shifts_only_one_gear_per_update(bench):
    ecu, tester_bus = bench
    # Jumping straight to 100 km/h must not skip from 1st to 5th
    assert drive(ecu, tester_bus, 100)["CurrentGear"] == 2
    assert drive(ecu, tester_bus, 100)["CurrentGear"] == 3


def test_downshift_waits_for_hysteresis(bench):
    ecu, tester_bus = bench
    for s in [25, 45]:
        drive(ecu, tester_bus, s)
    # 38 km/h is below the 40 km/h shift point but inside the 5 km/h band: hold 3rd
    assert drive(ecu, tester_bus, 38)["CurrentGear"] == 3
    # 34 km/h is past the band: downshift to 2nd
    assert drive(ecu, tester_bus, 34)["CurrentGear"] == 2


def test_no_gear_hunting_around_shift_point(bench):
    ecu, tester_bus = bench
    for s in [25, 41]:
        drive(ecu, tester_bus, s)
    # Speed wobbling around 40 km/h must not toggle between 2nd and 3rd
    gears = [drive(ecu, tester_bus, s)["CurrentGear"] for s in [39, 41, 39, 41, 39]]
    assert gears == [3, 3, 3, 3, 3]


# ---------- Diagnostics: P0720 ----------

def test_sets_p0720_when_output_speed_signal_lost(bench):
    ecu, tester_bus = bench
    status = drive(ecu, tester_bus, 50, valid=0)
    assert status["DtcActive"] == 1
    assert status["DtcCode"] == DTC_P0720


def test_enters_limp_gear_on_p0720(bench):
    ecu, tester_bus = bench
    for s in [25, 45, 70, 95]:
        drive(ecu, tester_bus, s)
    status = drive(ecu, tester_bus, 95, valid=0)
    assert status["LimpMode"] == 1
    assert status["CurrentGear"] == LIMP_GEAR


def test_clears_p0720_when_signal_returns(bench):
    ecu, tester_bus = bench
    drive(ecu, tester_bus, 50, valid=0)
    status = drive(ecu, tester_bus, 50, valid=1)
    assert status["DtcActive"] == 0
    assert status["DtcCode"] == 0
    assert status["LimpMode"] == 0


# ---------- Fault injection: corrupt and unexpected frames ----------

def test_rejects_out_of_range_speed(bench):
    ecu, tester_bus = bench
    for s in [25, 45]:
        drive(ecu, tester_bus, s)
    # 500 km/h is impossible: encode without range checks to inject it
    bad = INPUTS.encode({"VehicleSpeed": 500, "ThrottlePct": 30, "OutputSpeedValid": 1}, strict=False)
    status = send_raw(ecu, tester_bus, INPUTS.frame_id, bad)
    assert status["CurrentGear"] == 3
    assert ecu.rejected_frames == 1


def test_rejects_out_of_range_throttle(bench):
    ecu, tester_bus = bench
    drive(ecu, tester_bus, 25)
    bad = INPUTS.encode({"VehicleSpeed": 25, "ThrottlePct": 250, "OutputSpeedValid": 1}, strict=False)
    status = send_raw(ecu, tester_bus, INPUTS.frame_id, bad)
    assert status["CurrentGear"] == 2
    assert ecu.rejected_frames == 1


def test_ignores_unknown_frame_ids(bench):
    ecu, tester_bus = bench
    # A frame meant for some other module gets no reply
    assert send_raw(ecu, tester_bus, 0x7FF, bytes(8)) is None


# ---------- Fault injection: lost communication ----------

def test_comm_timeout_sets_comm_lost_and_limp_gear(bench):
    ecu, tester_bus = bench
    drive(ecu, tester_bus, 25)
    # Send nothing: simulates dropped frames or a disconnected sender
    ecu.run_once(timeout=0.1)
    status = STATUS.decode(tester_bus.recv(0.2).data)
    assert status["CommLost"] == 1
    assert status["LimpMode"] == 1
    assert status["CurrentGear"] == LIMP_GEAR


def test_comm_restored_clears_comm_lost(bench):
    ecu, tester_bus = bench
    ecu.run_once(timeout=0.1)
    tester_bus.recv(0.2)
    status = drive(ecu, tester_bus, 50)
    assert status["CommLost"] == 0
    assert status["LimpMode"] == 0


# ---------- Timing ----------

def test_responds_within_50_ms(bench):
    ecu, tester_bus = bench
    start = time.perf_counter()
    drive(ecu, tester_bus, 30)
    assert time.perf_counter() - start < 0.05
