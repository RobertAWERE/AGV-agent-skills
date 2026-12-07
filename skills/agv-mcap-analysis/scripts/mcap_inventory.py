#!/usr/bin/env python3
"""Print an MCAP file's header, detected format, topics, rates, metadata and attachments.

Usage: python3 mcap_inventory.py RECORDING.mcap [--json]
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_common import Clock, inventory  # noqa: E402


def render(inv: dict, tz: str | None = None) -> str:
    lines = []
    clk = Clock(inv["start_ns"] or 0, tz)
    lines.append(f"File: {os.path.basename(inv['path'])}")
    lines.append(f"Detected format: {inv['format']}")
    for e in inv["format_evidence"]:
        lines.append(f"  - {e}")
    if inv["start_ns"]:
        lines.append(f"Window: {clk.iso(inv['start_ns'])} -> {clk.iso(inv['end_ns'])} ({inv['duration_s']} s), {inv['message_count']} messages")
    lines.append("")
    lines.append(f"{'topic':32} {'count':>8} {'Hz':>8}  {'msg enc':10} schema")
    for c in inv["channels"]:
        empty = "  (empty)" if c["count"] == 0 else ""
        lines.append(f"{c['topic']:32} {c['count']:>8} {str(c['rate_hz']):>8}  {c['message_encoding']:10} {c['schema_name']} [{c['schema_encoding']}]{empty}")
    if inv["metadata"]:
        lines.append("\nMetadata records:")
        for m in inv["metadata"]:
            lines.append(f"  {m['name']}: {m['metadata']}")
    if inv["attachments"]:
        lines.append("\nAttachments:")
        for a in inv["attachments"]:
            lines.append(f"  {a['name']} ({a['media_type']}, {a['bytes']} bytes)")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mcap")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--tz", default="UTC")
    a = ap.parse_args()
    inv = inventory(a.mcap)
    print(json.dumps(inv, indent=2, default=str) if a.json else render(inv, a.tz))


if __name__ == "__main__":
    main()
