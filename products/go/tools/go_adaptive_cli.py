#!/usr/bin/env python3
"""Read and change the fork's adaptive power settings on an AirGradient Go.

The device must be in Portable mode and already bonded with this computer.

Examples:
    python go_adaptive_cli.py get
    python go_adaptive_cli.py status
    python go_adaptive_cli.py set x_pm_int=300 x_mot=1 x_auto=1
    python go_adaptive_cli.py --address AA:BB:CC:DD:EE:FF get

Requires: pip install bleak cbor2
"""

from __future__ import annotations

import argparse
import asyncio
import sys
from typing import Any

import cbor2
from bleak import BleakClient, BleakScanner

CONFIG_UUID = "d1c0c0a3-6b48-4b2a-9b1d-59f9f2b0a1e1"
NAME_PREFIX = "AirGradient Go"
REPLY_TIMEOUT_S = 10.0


async def find_device(address: str | None, scan_timeout: float) -> str:
    if address:
        return address
    print(f"Scanning {scan_timeout:.0f} s for '{NAME_PREFIX}'...", file=sys.stderr)
    devices = await BleakScanner.discover(timeout=scan_timeout)
    for device in devices:
        if device.name and device.name.startswith(NAME_PREFIX):
            print(f"Found {device.name} ({device.address})", file=sys.stderr)
            return device.address
    raise SystemExit("No AirGradient Go found. Is it in Portable mode and advertising?")


class ConfigChannel:
    """Collects Config notifications and sends one request at a time."""

    def __init__(self, client: BleakClient) -> None:
        self._client = client
        self._queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue()

    async def __aenter__(self) -> "ConfigChannel":
        await self._client.start_notify(CONFIG_UUID, self._on_notify)
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self._client.stop_notify(CONFIG_UUID)

    def _on_notify(self, _sender: Any, data: bytearray) -> None:
        try:
            message = cbor2.loads(bytes(data))
        except cbor2.CBORDecodeError:
            return
        if isinstance(message, dict):
            self._queue.put_nowait(message)

    async def send(self, payload: dict[str, Any]) -> None:
        await self._client.write_gatt_char(CONFIG_UUID, cbor2.dumps(payload), response=True)

    async def wait_for(self, predicate) -> dict[str, Any]:
        loop = asyncio.get_running_loop()
        deadline = loop.time() + REPLY_TIMEOUT_S
        while True:
            remaining = deadline - loop.time()
            if remaining <= 0:
                raise TimeoutError("no reply from the device")
            message = await asyncio.wait_for(self._queue.get(), remaining)
            if predicate(message):
                return message


async def cmd_get(channel: ConfigChannel) -> dict[str, Any]:
    await channel.send({"op": "cmd", "cmd": "x_get"})
    settings: dict[str, Any] = {}
    total = None
    seen = 0
    while total is None or seen < total:
        page = await channel.wait_for(lambda m: m.get("type") == "x_config")
        total = page.get("tpg", 1)
        seen += 1
        settings.update({k: v for k, v in page.items() if k.startswith("x_")})
    return settings


async def cmd_status(channel: ConfigChannel) -> dict[str, Any]:
    await channel.send({"op": "cmd", "cmd": "x_status"})
    return await channel.wait_for(lambda m: m.get("type") == "x_status")


async def cmd_set(channel: ConfigChannel, assignments: list[str]) -> None:
    for assignment in assignments:
        key, sep, raw = assignment.partition("=")
        if not sep or not key.startswith("x_"):
            raise SystemExit(f"Expected x_key=value, got '{assignment}'")
        value = int(raw, 0)
        # One key per write: the firmware rejects multi-key sets.
        await channel.send({"op": "set", key: value})
        try:
            reply = await channel.wait_for(
                lambda m: (m.get("type") == "config" and key in m)
                or (m.get("type") == "cmd_result" and m.get("cmd") == "set")
            )
        except TimeoutError:
            print(f"{key}: no change reported (already {value}?)")
            continue
        if reply.get("type") == "cmd_result":
            print(f"{key}: rejected ({reply.get('err')})")
        else:
            print(f"{key} = {reply[key]}")


async def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--address", help="BLE address; scans by name when omitted")
    parser.add_argument("--scan-timeout", type=float, default=10.0)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("get", help="print all adaptive settings")
    sub.add_parser("status", help="print motion state and effective intervals")
    set_parser = sub.add_parser("set", help="change settings, e.g. x_pm_int=300")
    set_parser.add_argument("assignments", nargs="+")
    args = parser.parse_args()

    address = await find_device(args.address, args.scan_timeout)
    async with BleakClient(address) as client:
        async with ConfigChannel(client) as channel:
            if args.command == "get":
                for key, value in sorted((await cmd_get(channel)).items()):
                    print(f"{key} = {value}")
            elif args.command == "status":
                status = await cmd_status(channel)
                status.pop("type", None)
                for key, value in status.items():
                    print(f"{key} = {value}")
            else:
                await cmd_set(channel, args.assignments)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except TimeoutError as err:
        raise SystemExit(f"Error: {err}") from err
