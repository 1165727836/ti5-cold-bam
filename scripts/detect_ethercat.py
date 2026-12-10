#!/usr/bin/env python3
"""Detect EtherCAT slave controllers using only a broadcast read of register 0."""
import argparse
import contextlib
import functools
import secrets
import socket
import struct
import sys
import time
from pathlib import Path

ETHERCAT = 0x88A4
BROADCAST_READ = 0x07
# Command, index, station address, register, data length/flags, interrupt.
DATAGRAM = struct.Struct("<BBHHHH")


def make_probe(mac, index, register=0):
    datagram = DATAGRAM.pack(BROADCAST_READ, index, 0, register, 1, 0)
    datagram += bytes(3)  # One data byte followed by a zero working counter.
    header = struct.pack("<H", 0x1000 | len(datagram))
    ethernet = b"\xff" * 6 + mac + struct.pack("!H", ETHERCAT)
    return (ethernet + header + datagram).ljust(60, b"\x00")


def working_counter(frame, index, register=0):
    if len(frame) < 29 or frame[12:14] != struct.pack("!H", ETHERCAT):
        return None
    if struct.unpack_from("<H", frame, 14)[0] != 0x100D:
        return None
    command, reply_index, _, reply_register, length, _ = DATAGRAM.unpack_from(frame, 16)
    if (command, reply_index, reply_register, length) != (BROADCAST_READ, index, register, 1):
        return None
    return struct.unpack_from("<H", frame, 27)[0]


@contextlib.contextmanager
def register_reader(interface):
    socket.if_nametoindex(interface)
    mac = bytes.fromhex((Path("/sys/class/net") / interface / "address").read_text().replace(":", ""))
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETHERCAT)) as bus:
        bus.bind((interface, ETHERCAT))
        yield functools.partial(read_on_socket, bus, mac)


def read_on_socket(bus, mac, register):
    first_index = secrets.randbelow(256)
    for attempt in range(3):
        index = (first_index + attempt) % 256
        bus.send(make_probe(mac, index, register))
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            bus.settimeout(max(0.001, deadline - time.monotonic()))
            try:
                frame, address = bus.recvfrom(2048)
            except socket.timeout:
                break
            if address[2] == socket.PACKET_OUTGOING:
                continue
            count = working_counter(frame, index, register)
            if count:
                return count, frame[26]
    return 0, None


def read_register(interface, register):
    with register_reader(interface) as read:
        return read(register)


def detect(interface):
    count, _ = read_register(interface, 0)
    if count:
        print(f"{interface}: {count} EtherCAT slave(s) responded (WKC={count})")
        return 0
    print(f"{interface}: no EtherCAT response with a positive working counter")
    return 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", help="dedicated wired interface connected to EtherCAT IN")
    try:
        sys.exit(detect(parser.parse_args().interface))
    except OSError as error:
        sys.exit(f"EtherCAT probe: {error}")
