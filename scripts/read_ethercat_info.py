#!/usr/bin/env python3
"""Read Ti5 drive information over CoE in PRE-OP on a dedicated single-drive link."""
import argparse
import datetime
import json
import os
import pwd
import struct
from pathlib import Path

import pysoem
from detect_ethercat import register_reader


# Public Ti5 C1 object dictionary. An unsupported object is recorded with its abort.
OBJECTS = (
    (0x1008, 0, "device_name", "text"),
    (0x1009, 0, "hardware_version", "text"),
    (0x100A, 0, "firmware_version", "text"),
    (0x1018, 1, "vendor_id", "I"),
    (0x1018, 2, "product_code", "I"),
    (0x1018, 3, "revision_number", "I"),
    (0x1018, 4, "serial_number", "I"),
    (0x200E, 2, "gear_ratio", "I"),
    (0x200B, 0, "can_parameter_count", "B"),
    (0x200B, 1, "can_id", "h"),
    (0x200B, 2, "can_baud_kbps", "h"),
    (0x200A, 1, "bus_voltage_V", "h"),
    (0x200F, 6, "Kt_Nm_per_A", "f"),
    (0x2016, 0, "position_feedback_mode", "H"),
    (0x2018, 0, "brake_control_readback", "H"),
    (0x6502, 0, "supported_drive_modes_mask", "I"),
    (0x1C32, 1, "output_sync_type", "H"),
    (0x1C32, 2, "output_cycle_time_ns", "I"),
    (0x1C33, 1, "input_sync_type", "H"),
    (0x1C33, 2, "input_cycle_time_ns", "I"),
    (0x6041, 0, "cia402_statusword", "H"),
    (0x603F, 0, "fault_code", "H"),
    (0x1001, 0, "error_register", "B"),
    (0x1003, 0, "error_history_count", "B"),
    (0x6061, 0, "operation_mode_display", "b"),
    (0x6064, 0, "position_counts", "i"),
    (0x606C, 0, "motor_velocity_counts_per_s", "i"),
    (0x6078, 0, "current_per_thousand", "h"),
    (0x2012, 0, "current_A", "f"),
    (0x6075, 0, "motor_current_register_mA", "I"),
    (0x6080, 0, "max_motor_speed_rpm", "I"),
)


def read_object(slave, index, subindex, fmt):
    result = {"address": f"0x{index:04X}:{subindex:02X}"}
    try:
        raw = slave.sdo_read(index, subindex)
        result["raw_hex"] = raw.hex()
        if fmt == "text":
            value = raw.rstrip(b"\0").decode("ascii", errors="replace")
            if value and value.isascii() and value.isprintable():
                result["value"] = value
        elif fmt and len(raw) == struct.calcsize("<" + fmt):
            result["value"] = struct.unpack("<" + fmt, raw)[0]
    except (pysoem.SdoError, pysoem.MailboxError, pysoem.WkcError, pysoem.PacketError) as error:
        result["error"] = str(error)
        if hasattr(error, "abort_code"):
            result["abort_code"] = f"0x{error.abort_code:08X}"
    return result


def inspect(interface, report, read_al, drop_privileges=False):
    # AL status low byte includes error/ack flag as well as the current state.
    count, initial = read_al(0x0130)
    report.update(slave_count=count, initial_al_status=initial)
    if count != 1 or initial not in (pysoem.INIT_STATE, pysoem.PREOP_STATE):
        raise RuntimeError(f"Expected one idle INIT/PRE-OP slave, found {count}, AL status {initial}")
    master = pysoem.Master()
    master.open(interface)
    try:
        if drop_privileges:
            account = pwd.getpwnam("nobody")
            os.setgroups([])
            os.setresgid(account.pw_gid, account.pw_gid, account.pw_gid)
            os.setresuid(account.pw_uid, account.pw_uid, account.pw_uid)
            status = dict(line.split(":", 1) for line in Path("/proc/self/status").read_text().splitlines()
                          if ":" in line)
            report["reader_uid"] = os.geteuid()
            report["reader_effective_caps"] = int(status["CapEff"], 16)
            if os.geteuid() == 0 or report["reader_effective_caps"]:
                raise RuntimeError("Could not discard startup privileges before reading the mailbox")
        if master.config_init() != 1:
            raise RuntimeError("Could not initialize the single slave mailbox")
        if master.state_check(pysoem.PREOP_STATE, 500_000) != pysoem.PREOP_STATE:
            raise RuntimeError("Mailbox did not reach PRE-OP")
        slave = master.slaves[0]
        report["sii"] = {"name": slave.name, "vendor_id": slave.man,
                         "product_code": slave.id, "revision": slave.rev}
        objects = report["objects"] = {}
        for index, subindex, label, fmt in OBJECTS:
            objects[label] = read_object(slave, index, subindex, fmt)
        for subindex in range(1, min(objects["error_history_count"].get("value", 0), 16) + 1):
            objects[f"error_history_{subindex}"] = read_object(slave, 0x1003, subindex, "I")
        for subindex in range(3, min(objects["can_parameter_count"].get("value", 0), 16) + 1):
            objects[f"can_parameter_{subindex}_uninterpreted"] = read_object(slave, 0x200B, subindex, None)
        report["pdo_assignments"] = {}
        for label, assignment in (("rx", 0x1C12), ("tx", 0x1C13)):
            count = read_object(slave, assignment, 0, "B")
            group = {"count": count, "maps": []}
            report["pdo_assignments"][label] = group
            for subindex in range(1, min(count.get("value", 0), 32) + 1):
                mapping = read_object(slave, assignment, subindex, "H")
                group["maps"].append(mapping)
                if "value" in mapping:
                    entries = read_object(slave, mapping["value"], 0, "B")
                    mapping["count"] = entries
                    mapping["entries"] = [
                        read_object(slave, mapping["value"], n, "I")
                        for n in range(1, min(entries.get("value", 0), 32) + 1)
                    ]
    finally:
        try:
            if initial == pysoem.INIT_STATE:
                master.state = initial
                master.write_state()
                master.state_check(initial, 500_000)
        finally:
            master.close()
        _, report["final_al_status"] = read_al(0x0130)
        if report["final_al_status"] != initial:
            raise RuntimeError("Could not verify restoration of the original EtherCAT AL state")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface")
    parser.add_argument("--drop-privileges", action="store_true",
                        help="drop startup privileges after opening the network sockets")
    args = parser.parse_args()
    interface = args.interface
    result = {"time": datetime.datetime.now().astimezone().isoformat(), "interface": interface}
    try:
        with register_reader(interface) as read_al:
            inspect(interface, result, read_al, args.drop_privileges)
    except Exception as error:
        result["session_error"] = f"{type(error).__name__}: {error}"
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    raise SystemExit(int("session_error" in result))
