"""Single-slave CSP transport. Importing this module opens no devices."""
import contextlib
import fcntl
import math
import struct
import time

from scripts.detect_ethercat import register_reader
from .plan import alignment_travel_rad, current_bench

RX_MAP = (0x60400010, 0x607A0020, 0x60FF0020, 0x60710010, 0x60600008, 8)
TX_MAP = (0x60410010, 0x60640020, 0x606C0020, 0x60770010, 0x60610008, 8)
TX_CURRENT = TX_MAP + (0x60780010,)
RX = struct.Struct("<HiihbB")
TX = struct.Struct("<HiihbBh")


def read(slave, index, sub, fmt):
    raw = slave.sdo_read(index, sub)
    return raw.rstrip(b"\0").decode("ascii") if fmt == "s" else struct.unpack("<"+fmt, raw)[0]


def write(slave, index, sub, fmt, value):
    slave.sdo_write(index, sub, struct.pack("<"+fmt, value))


def mapped(slave, index, fmt):
    return tuple(read(slave, index, sub, fmt) for sub in range(1, 1+read(slave, index, 0, "B")))


def set_tx(slave, entries):
    # Disable the assignment as well as the map, including during partial-write recovery.
    write(slave, 0x1C13, 0, "B", 0)
    write(slave, 0x1A00, 0, "B", 0)
    for sub, entry in enumerate(entries, 1):
        write(slave, 0x1A00, sub, "I", entry)
    write(slave, 0x1A00, 0, "B", len(entries))
    write(slave, 0x1C13, 1, "H", 0x1A00)
    write(slave, 0x1C13, 0, "B", 1)
    if mapped(slave, 0x1C13, "H") != (0x1A00,) or mapped(slave, 0x1A00, "I") != entries:
        raise RuntimeError("TxPDO mapping readback mismatch")


def preflight(slave, stage, zero):
    bench = current_bench()
    p = bench.profile["device"]
    for field, index, sub, fmt in (
        ("device_name", 0x1008, 0, "s"), ("hardware_version", 0x1009, 0, "s"),
        ("firmware_version", 0x100A, 0, "s"), ("vendor_id", 0x1018, 1, "I"),
        ("product_code", 0x1018, 2, "I"), ("revision_number", 0x1018, 3, "I"),
        ("gear_ratio", 0x200E, 2, "I"), ("position_feedback_mode", 0x2016, 0, "H")):
        if read(slave, index, sub, fmt) != p[field]:
            raise RuntimeError(f"Connected device differs from profile at {field}")
    if (slave.man, slave.id, slave.rev) != (p["vendor_id"], p["product_code"], p["revision_number"]):
        raise RuntimeError("SII identity mismatch")
    if not read(slave, 0x6502, 0, "I") & (1 << 7):
        raise RuntimeError("CSP not supported")
    if (read(slave, 0x603F, 0, "H") or read(slave, 0x1001, 0, "B")
            or read(slave, 0x6041, 0, "H") & 0x8c):
        raise RuntimeError("Drive enabled or reporting a fault/warning at startup")
    if mapped(slave, 0x1C12, "H") != (0x1600,) or mapped(slave, 0x1600, "I") != RX_MAP:
        raise RuntimeError("Unexpected RxPDO mapping")
    if mapped(slave, 0x1C13, "H") != (0x1A00,) or mapped(slave, 0x1A00, "I") != TX_MAP:
        raise RuntimeError("Unexpected TxPDO mapping")
    if zero is not None:
        margin = math.ceil(alignment_travel_rad(stage) / bench.rad_per_count)
        if not read(slave, 0x607D, 1, "i") <= zero-margin < zero+margin <= read(slave, 0x607D, 2, "i"):
            raise RuntimeError("Reference and travel envelope outside existing software stops")
    if any(read(slave, idx, 0, fmt) for idx, fmt in
           ((0x607E, "B"), (0x60B0, "i"), (0x60B1, "i"), (0x60B2, "h"))):
        raise RuntimeError("Review configured polarity or drive offsets before motion")
    scale = read(slave, 0x6075, 0, "I")
    pos = read(slave, 0x6064, 0, "i")
    if scale <= 0 or scale != bench.profile.get("current_scale_mA", scale):
        raise RuntimeError("Invalid current scale")
    # PRE-OP 0x6064 can be stale until the first cyclic exchange on this C1.
    # The stationary, disabled PDO samples check the physical reference before enable.
    return dict(current_scale_mA=scale, initial_counts=pos,
                serial_number=read(slave, 0x1018, 4, "I"), bus_voltage_V=read(slave, 0x200A, 1, "H"),
                motor_Kt_Nm_A=read(slave, 0x200F, 6, "f"))


def state(master, value):
    master.state = value
    master.write_state()
    if master.state_check(value, 500_000) != value:
        raise RuntimeError(f"EtherCAT state {value} not reached")


class Cyclic:
    def __init__(self, master, slave, initial, scale):
        self.bench = current_bench()
        self.master = master
        self.slave = slave
        self.count = initial
        self.scale = scale
        self.deadline = None
        self.last_tx = None

    def send(self, word, target, mode):
        self.slave.output = RX.pack(word, target, 0, 0, mode, 0)
        self.master.send_processdata()
        return self.master.receive_processdata(1500)

    def cycle(self, word, target, mode=8):
        if self.deadline is not None:
            delay = (self.deadline-time.monotonic_ns())/1e9
            if delay > 0:
                time.sleep(delay)
        tx = time.monotonic_ns()
        gap_limit = int(self.bench.profile["max_cycle_gap_ms"]*1e6)
        if self.last_tx is not None and tx-self.last_tx > gap_limit:
            raise RuntimeError(f"CSP deadline missed ({(tx-self.last_tx)/1e6:.2f} ms)")
        wkc = self.send(word, target, mode)
        rx = time.monotonic_ns()
        if wkc != self.master.expected_wkc or wkc <= 0 or rx-tx > gap_limit:
            raise RuntimeError(f"Invalid PDO exchange (WKC={wkc}, duration={(rx-tx)/1e6:.2f} ms)")
        status, self.count, velocity, torque, display, _, current = TX.unpack(self.slave.input)
        dc = self.master.dc_time
        # Keep process data near mid-period between SYNC0 pulses. Bound the correction.
        phase = (dc % self.bench.cycle_ns) - self.bench.cycle_ns//2
        correction = max(-50_000, min(50_000, phase//16))
        self.deadline = (self.deadline if self.deadline is not None else tx) + self.bench.cycle_ns - correction
        self.last_tx = tx
        return dict(tx_ns=tx, rx_ns=rx, dc_ns=dc, wkc=wkc, statusword=status, mode=display,
                    position_raw=self.count, motor_velocity_raw=velocity, torque_permille=torque,
                    current_permille=current, current_A=current*self.scale/1e6)

    def disable(self):
        for _ in range(12):
            wkc = self.send(0, self.count, 0)
            if wkc == self.master.expected_wkc and wkc > 0 and not TX.unpack(self.slave.input)[0] & 4:
                return
            time.sleep(self.bench.cycle_ns/1e9)
        raise RuntimeError("Drive disable feedback unavailable")


@contextlib.contextmanager
def hardware(stage, reference, metadata):
    import pysoem as ec
    bench = current_bench()
    interface = bench.profile["interface"]
    with open("/run/ti5-ec-info.lock", "rb") as lock, register_reader(interface) as al:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        count, initial = al(0x0130)
        if count != 1 or initial not in (ec.INIT_STATE, ec.PREOP_STATE):
            raise RuntimeError(f"Expected a single idle slave (count={count}, AL={initial})")
        master = ec.Master()
        master.open(interface)
        undo = []
        bus = None
        dc_on = False
        op_requested = False
        errors = []
        try:
            if master.config_init() != 1 or master.state_check(ec.PREOP_STATE, 500_000) != ec.PREOP_STATE:
                raise RuntimeError("Cannot enter PRE-OP")
            slave = master.slaves[0]
            info = preflight(slave, stage, reference["down_counts"] if reference is not None else None)
            metadata["drive"] = info
            if reference is not None and reference["serial_number"] != info["serial_number"]:
                raise RuntimeError("Drive serial differs from reference")
            if reference is not None:
                limits = bench.profile[stage]
                # A tighter existing limit always takes precedence.
                cap = limits["drive_speed_rad_s"]
                trial = metadata.get("trial", {})
                budget = trial.get("speed_rad_s", trial.get("speed_budget_rad_s"))
                if budget is not None:
                    cap = min(cap, budget + max(.04, .05*budget))
                rpm = math.floor(cap * 60 * bench.profile["device"]["gear_ratio"] / math.tau)
                permille = math.floor(limits["current_a"] * 1e6 / info["current_scale_mA"])
                applied = {}
                info["limits"] = applied
                for idx, fmt, limit in ((0x6080, "I", rpm), (0x60E0, "H", permille), (0x60E1, "H", permille)):
                    old = read(slave, idx, 0, fmt)
                    value = min(old, limit)
                    if value < 1:
                        raise RuntimeError(f"Invalid current/speed cap for {idx:#x}")
                    applied[hex(idx)] = dict(original=old, applied=value)
                    if old != value:
                        def restore(idx=idx, fmt=fmt, old=old):
                            write(slave, idx, 0, fmt, old)
                            if read(slave, idx, 0, fmt) != old:
                                raise RuntimeError(f"Limit restoration failed at {idx:#x}")
                        undo.append(restore)
                        write(slave, idx, 0, fmt, value)
                    if read(slave, idx, 0, fmt) != value:
                        raise RuntimeError(f"Limit not confirmed at {idx:#x}")
            undo.append(lambda: set_tx(slave, TX_MAP))
            set_tx(slave, TX_CURRENT)
            master.manual_state_change = True
            master.config_map()
            if not master.config_dc():
                raise RuntimeError("Distributed clock unavailable")
            dc_on = True
            slave.dc_sync(True, bench.cycle_ns)
            state(master, ec.SAFEOP_STATE)
            if len(slave.output) != RX.size or len(slave.input) != TX.size or master.expected_wkc <= 0:
                raise RuntimeError("Unexpected mapped process image")
            info["expected_wkc"] = master.expected_wkc
            info["watchdog_ms"] = slave.get_watchdog("processdata")
            _, sm_control = al(0x0814)  # SM2, master outputs
            if not (2*bench.profile["cycle_ms"] <= info["watchdog_ms"] <= bench.profile["max_watchdog_ms"]
                    and sm_control is not None and sm_control & 0x40):
                raise RuntimeError("SM2 process-data watchdog not active or timeout outside configured range")
            bus = Cyclic(master, slave, info["initial_counts"], info["current_scale_mA"])
            bus.send(0, bus.count, 0)
            op_requested = True
            master.state = ec.OP_STATE
            master.write_state()
            for _ in range(125):
                bus.send(0, bus.count, 0)
                if master.state_check(ec.OP_STATE, 1000) == ec.OP_STATE:
                    break
                time.sleep(bench.cycle_ns/1e9)
            else:
                raise RuntimeError("Slave refused OP")
            yield bus
        finally:
            try:
                disabled = not op_requested
                if op_requested:
                    try:
                        bus.disable()
                        disabled = True
                    except Exception as err:
                        errors.append(str(err))
                if dc_on:
                    try:
                        slave.dc_sync(False, 0)
                    except Exception as err:
                        errors.append(str(err))
                if undo:
                    try:
                        state(master, ec.PREOP_STATE)
                    except Exception as err:
                        errors.append(str(err))
                    else:
                        if disabled:
                            for restore in reversed(undo):
                                try:
                                    restore()
                                except Exception as err:
                                    errors.append(str(err))
                        else:
                            errors.append("Disable unconfirmed; retained tightened limits/mapping for inspection")
                try:
                    state(master, initial)
                except Exception as err:
                    errors.append(str(err))
            finally:
                master.close()
            metadata["cleanup"] = errors or "restored"
            if errors:
                raise RuntimeError("Check drive before reuse: " + " / ".join(errors))
