#!/usr/bin/env python3
"""Wire-size & mesh bandwidth scaling benchmark for A.D.S.A.S. Core.

Mirrors the exact `_Static_assert` wire structs in include/adsas/protocol.h:
  - Header:    12 B
  - Trailer:    2 B (CRC16-CCITT)
  - HEARTBEAT: 17 B payload -> 31 B frame
  - NODE_DOWN: 10 B payload -> 24 B frame
  - TASK_SYNC:  8 B payload -> 22 B frame
  - NODE_JOIN:  8 B payload -> 22 B frame

All figures are computed analytically from the wire layout (not field logs).
"""
from __future__ import annotations

import argparse
import json
import struct

HEADER = struct.Struct("<BBBBHHI")
HEARTBEAT = struct.Struct("<BBiihHHB")
NODE_DOWN = struct.Struct("<BBHHI")
TASK_SYNC = struct.Struct("<HHI")
NODE_JOIN = struct.Struct("<BBHHH")

assert HEADER.size == 12
assert HEARTBEAT.size == 17
assert NODE_DOWN.size == 10
assert TASK_SYNC.size == 8
assert NODE_JOIN.size == 8


def measure_messages() -> list[tuple[str, int, int, int]]:
    rows = []
    hb = dict(state=1, battery=87, x_dm=-1234, y_dm=5678, alt_dm=200,
              epoch=1, cells_done=7, flags=0)
    rows.append((
        "HEARTBEAT",
        HEADER.size + HEARTBEAT.size + 2,
        len("HB,2,255,1043,123456,1,87,-1234,5678,200,1,7,0\n".encode()),
        len(json.dumps({"type": "heartbeat", "src": 2, "dst": 255, "seq": 1043,
                        "t_ms": 123456, **hb}).encode()),
    ))

    nd = dict(node_id=4, reason=1, new_epoch=2, cells_done=5, last_seen_ms=11200)
    rows.append((
        "NODE_DOWN",
        HEADER.size + NODE_DOWN.size + 2,
        len("ND,1,255,1044,123456,4,1,2,5,11200\n".encode()),
        len(json.dumps({"type": "node_down", "src": 1, "dst": 255, "seq": 1044,
                        "t_ms": 123456, **nd}).encode()),
    ))

    ts = dict(epoch=2, alive_mask=14, plan_hash=3735928559)
    rows.append((
        "TASK_SYNC",
        HEADER.size + TASK_SYNC.size + 2,
        len("TS,1,255,1045,123456,2,14,3735928559\n".encode()),
        len(json.dumps({"type": "task_sync", "src": 1, "dst": 255, "seq": 1045,
                        "t_ms": 123456, **ts}).encode()),
    ))

    nj = dict(node_id=4, donor_id=2, new_epoch=3, take_count=5, reserved=0)
    rows.append((
        "NODE_JOIN",
        HEADER.size + NODE_JOIN.size + 2,
        len("NJ,1,255,1046,123456,4,2,3,5,0\n".encode()),
        len(json.dumps({"type": "node_join", "src": 1, "dst": 255, "seq": 1046,
                        "t_ms": 123456, **nj}).encode()),
    ))
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rate-hz", type=float, default=5.0)
    ap.add_argument("--markdown", action="store_true")
    args = ap.parse_args()

    msgs = measure_messages()
    if args.markdown:
        print("### Mesaj Boyutu Karşılaştırması (CRC16 dahil)\n")
        print("| Mesaj | Binary [B] | CSV [B] | JSON [B] | JSON / Binary |")
        print("|---|---:|---:|---:|---:|")
        for name, b, c, j in msgs:
            print(f"| `{name}` | {b} | {c} | {j} | {j / b:.1f}x |")
        print(f"\n### Tam-Mesh Heartbeat Bant Genişliği Ölçeklenmesi ({args.rate_hz:.0f} Hz)\n")
        print("| Düğüm (N) | Bağlantı N*(N-1) | Binary [B/s] | JSON [B/s] | Tasarruf [%] |")
        print("|---:|---:|---:|---:|---:|")
    else:
        print(f"{'message':<12}{'binary':>8}{'csv':>8}{'json':>8}{'json/bin':>10}")
        for name, b, c, j in msgs:
            print(f"{name:<12}{b:>8}{c:>8}{j:>8}{j / b:>9.1f}x")
        print(f"\nFull-mesh heartbeat load at {args.rate_hz:.0f} Hz (application payload):")
        print(f"{'N':>4}{'links':>8}{'binary B/s':>13}{'json B/s':>13}{'saved %':>10}")

    hb_bin, hb_json = msgs[0][1], msgs[0][3]
    for n in (2, 4, 6, 8, 12, 15):
        links = n * (n - 1)
        b_rate = links * hb_bin * args.rate_hz
        j_rate = links * hb_json * args.rate_hz
        saved = (1.0 - hb_bin / hb_json) * 100.0
        if args.markdown:
            print(f"| {n} | {links} | {b_rate:.0f} | {j_rate:.0f} | {saved:.1f}% |")
        else:
            print(f"{n:>4}{links:>8}{b_rate:>13.0f}{j_rate:>13.0f}{saved:>9.1f}%")


if __name__ == "__main__":
    main()
