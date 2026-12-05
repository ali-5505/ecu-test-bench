"""Simulated Transmission Control Module (TCM) on a virtual CAN bus.

Receives VehicleInputs (speed, throttle, output speed sensor status),
picks a gear, tracks faults, and replies with TcmStatus.
"""
from pathlib import Path

import can
import cantools

# Load the CAN message definitions from the DBC file next to this script
DB = cantools.database.load_file(str(Path(__file__).resolve().parent / "tcm.dbc"))
INPUTS = DB.get_message_by_name("VehicleInputs")
STATUS = DB.get_message_by_name("TcmStatus")

# Speeds (km/h) where the TCM upshifts into gears 2, 3, 4 and 5
SHIFT_POINTS = [20, 40, 65, 90]
# Above this throttle, every shift point moves up so the engine pulls longer in each gear
HIGH_THROTTLE_PCT = 80
HIGH_THROTTLE_DELAY_KPH = 10
# Speed must drop this far below a shift point before downshifting, which stops gear hunting
DOWNSHIFT_HYSTERESIS_KPH = 5
# Fail-safe gear the TCM holds when it cannot trust its inputs
LIMP_GEAR = 3
# Plausibility limits: frames outside these are rejected as corrupt
MAX_SPEED_KPH = 300
MAX_THROTTLE_PCT = 100
# OBD-II P0720: Output Speed Sensor Circuit Malfunction
DTC_P0720 = 720


def target_gear(speed_kph, throttle_pct):
    # Gear the shift schedule wants at this speed and throttle
    offset = HIGH_THROTTLE_DELAY_KPH if throttle_pct > HIGH_THROTTLE_PCT else 0
    gear = 1
    for point in SHIFT_POINTS:
        if speed_kph >= point + offset:
            gear += 1
    return gear


class TransmissionECU:
    def __init__(self, bus):
        self.bus = bus
        self.gear = 1
        self.dtc_active = False
        self.dtc_code = 0
        self.comm_lost = False
        self.rejected_frames = 0

    @property
    def limp_mode(self):
        # Any fault that makes the inputs untrustworthy puts the TCM in limp mode
        return self.dtc_active or self.comm_lost

    def choose_gear(self, speed_kph, throttle_pct):
        # Limp mode overrides the shift schedule
        if self.limp_mode:
            return LIMP_GEAR
        target = target_gear(speed_kph, throttle_pct)
        # Real transmissions shift one gear at a time
        if target > self.gear:
            return self.gear + 1
        if target < self.gear:
            # Shift point that brought us into the current gear
            upshift_point = SHIFT_POINTS[self.gear - 2]
            if speed_kph < upshift_point - DOWNSHIFT_HYSTERESIS_KPH:
                return self.gear - 1
        return self.gear

    def update_dtc(self, output_speed_valid):
        # Set P0720 when the output speed signal is lost, clear it when the signal returns
        if not output_speed_valid:
            self.dtc_active = True
            self.dtc_code = DTC_P0720
        else:
            self.dtc_active = False
            self.dtc_code = 0

    def is_plausible(self, data):
        # Reject values a real sensor could never report
        return data["VehicleSpeed"] <= MAX_SPEED_KPH and data["ThrottlePct"] <= MAX_THROTTLE_PCT

    def handle(self, msg):
        # Ignore anything that is not a VehicleInputs frame (no reply)
        if msg.arbitration_id != INPUTS.frame_id:
            return
        # Any valid frame means communication is back
        self.comm_lost = False
        data = INPUTS.decode(msg.data)
        # Corrupt frame: keep the last good state, count it, still report status
        if not self.is_plausible(data):
            self.rejected_frames += 1
            self.send_status()
            return
        self.update_dtc(data["OutputSpeedValid"])
        self.gear = self.choose_gear(data["VehicleSpeed"], data["ThrottlePct"])
        self.send_status()

    def on_timeout(self):
        # No inputs within the timeout window: flag it and fall back to the fail-safe gear
        self.comm_lost = True
        self.gear = LIMP_GEAR
        self.send_status()

    def send_status(self):
        payload = STATUS.encode({
            "CurrentGear": self.gear,
            "DtcActive": int(self.dtc_active),
            "CommLost": int(self.comm_lost),
            "LimpMode": int(self.limp_mode),
            "DtcCode": self.dtc_code,
        })
        self.bus.send(can.Message(arbitration_id=STATUS.frame_id, data=payload, is_extended_id=False))

    def run_once(self, timeout=0.5):
        # Wait for one frame; if nothing arrives in time, treat it as lost communication
        msg = self.bus.recv(timeout)
        if msg is None:
            self.on_timeout()
        else:
            self.handle(msg)


if __name__ == "__main__":
    # Manual demo: tester and ECU share one virtual CAN channel
    ecu_bus = can.Bus(interface="virtual", channel="demo")
    tester_bus = can.Bus(interface="virtual", channel="demo")
    ecu = TransmissionECU(ecu_bus)

    # Accelerate from a stop, then lose the output speed sensor at the end
    drive_cycle = [(0, 30, 1), (25, 30, 1), (45, 30, 1), (70, 30, 1), (95, 30, 1), (95, 30, 0)]
    for speed, throttle, valid in drive_cycle:
        frame = INPUTS.encode({"VehicleSpeed": speed, "ThrottlePct": throttle, "OutputSpeedValid": valid})
        tester_bus.send(can.Message(arbitration_id=INPUTS.frame_id, data=frame, is_extended_id=False))
        ecu.run_once()
        reply = STATUS.decode(tester_bus.recv(1.0).data)
        print(f"speed={speed:>3} km/h  sensor_ok={valid} -> {reply}")

    ecu_bus.shutdown()
    tester_bus.shutdown()
