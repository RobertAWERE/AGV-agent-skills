"""Shared helpers: opening MCAP files, detecting the recording format, decoding messages to dicts.

Formats (see references/formats.md):
  ion-csvtomcap  KION/Dematic Ion Core export (profile "CSVtoMCAP", JSON + jsonschema, ROS-style type names)
  ros2           ROS 2 bag (profile "ros2", CDR + ros2msg/ros2idl)
  ros1           ROS 1 bag (profile "ros1", ros1 + ros1msg)
  protobuf       Protobuf channels (e.g. Foxglove schemas)
  json           Generic JSON channels that are not the Ion export
  unsupported    flatbuffer / cbor / msgpack / unknown: inventory only
"""
from __future__ import annotations

import datetime as _dt
import json
from collections import Counter
from typing import Any, Iterator

from mcap.reader import make_reader

try:
    from zoneinfo import ZoneInfo
except ImportError:  # pragma: no cover
    ZoneInfo = None  # type: ignore

ION_TOPIC_FINGERPRINT = {"/log", "/diagnostics", "/DI", "/DO", "/NI", "/NO", "/x90", "/system_info"}


# ---------------------------------------------------------------- time

class Clock:
    """Converts MCAP nanosecond timestamps to relative seconds and wall-clock strings."""

    def __init__(self, t0_ns: int, tz: str | None = None):
        self.t0 = t0_ns
        self.tz = _dt.timezone.utc
        self.tz_name = "UTC"
        if tz and tz.upper() != "UTC" and ZoneInfo is not None:
            self.tz = ZoneInfo(tz)
            self.tz_name = tz

    def rel(self, t_ns: int) -> float:
        return (t_ns - self.t0) / 1e9

    def wall(self, t_ns: int, ms: bool = True) -> str:
        d = _dt.datetime.fromtimestamp(t_ns / 1e9, self.tz)
        return d.strftime("%H:%M:%S.%f")[:-3] if ms else d.strftime("%H:%M:%S")

    def wall_rel(self, rel_s: float, ms: bool = False) -> str:
        return self.wall(self.t0 + int(rel_s * 1e9), ms)

    def iso(self, t_ns: int) -> str:
        return _dt.datetime.fromtimestamp(t_ns / 1e9, self.tz).isoformat(timespec="milliseconds")


# ---------------------------------------------------------------- inventory + detection

def inventory(path: str) -> dict:
    """Read header + summary only (fast). Falls back to a full scan if the file has no summary."""
    with open(path, "rb") as f:
        r = make_reader(f)
        header = r.get_header()
        try:
            summary = r.get_summary()
        except Exception:
            summary = None  # truncated / unindexed file: fall back to a scan
        schemas, channels, counts = {}, {}, Counter()
        t_start = t_end = None
        n_msgs = 0
        truncated = None
        if summary is not None:
            schemas = summary.schemas
            channels = summary.channels
            st = summary.statistics
            if st:
                counts = Counter(st.channel_message_counts)
                t_start, t_end, n_msgs = st.message_start_time, st.message_end_time, st.message_count
        if summary is None or summary.statistics is None:
            f.seek(0)
            r = make_reader(f)
            try:
                for sc, ch, msg in r.iter_messages():
                    if sc is not None:
                        schemas[sc.id] = sc
                    channels[ch.id] = ch
                    counts[ch.id] += 1
                    n_msgs += 1
                    t_start = msg.log_time if t_start is None else min(t_start, msg.log_time)
                    t_end = msg.log_time if t_end is None else max(t_end, msg.log_time)
            except Exception as e:  # keep what was read before the damage
                truncated = f"{type(e).__name__}: {e}"
        f.seek(0)
        r = make_reader(f)
        metadata = []
        attachments = []
        try:
            metadata = [{"name": m.name, "metadata": dict(m.metadata)} for m in r.iter_metadata()]
            attachments = [{"name": a.name, "media_type": a.media_type, "bytes": len(a.data)} for a in r.iter_attachments()]
        except Exception:
            pass

    chans = []
    for cid, ch in channels.items():
        sc = schemas.get(ch.schema_id)
        chans.append({
            "id": cid,
            "topic": ch.topic,
            "message_encoding": ch.message_encoding,
            "schema_name": sc.name if sc else None,
            "schema_encoding": sc.encoding if sc else None,
            "count": counts.get(cid, 0),
            "metadata": dict(ch.metadata or {}),
        })
    chans.sort(key=lambda c: c["topic"])
    dur = (t_end - t_start) / 1e9 if t_start is not None and t_end is not None else 0.0
    for c in chans:
        c["rate_hz"] = round(c["count"] / dur, 2) if dur > 0 else None
    inv = {
        "path": path,
        "profile": header.profile,
        "library": header.library,
        "message_count": n_msgs,
        "start_ns": t_start,
        "end_ns": t_end,
        "duration_s": round(dur, 3),
        "channels": chans,
        "metadata": metadata,
        "attachments": attachments,
        "truncated": truncated,
    }
    inv["format"], inv["format_evidence"] = detect_format(inv)
    return inv


def detect_format(inv: dict) -> tuple[str, list[str]]:
    ev: list[str] = []
    profile = (inv.get("profile") or "").lower()
    msg_enc = Counter(c["message_encoding"] for c in inv["channels"] if c["count"])
    sch_enc = Counter(c["schema_encoding"] for c in inv["channels"] if c["count"])
    topics = {c["topic"] for c in inv["channels"]}
    ev.append(f"header profile = {inv.get('profile')!r}, library = {inv.get('library')!r}")
    if inv.get("truncated"):
        ev.append(f"file is truncated or has no summary; read up to the damage ({inv['truncated']})")
    ev.append(f"message encodings = {dict(msg_enc)}; schema encodings = {dict(sch_enc)}")

    ion_hits = topics & ION_TOPIC_FINGERPRINT
    if profile == "csvtomcap" or (len(ion_hits) >= 5 and msg_enc.get("json")):
        ev.append(f"Ion fingerprint topics present: {sorted(ion_hits)}")
        return "ion-csvtomcap", ev
    if profile == "ros2" or msg_enc.get("cdr"):
        return "ros2", ev
    if profile == "ros1" or msg_enc.get("ros1"):
        return "ros1", ev
    if msg_enc.get("protobuf"):
        return "protobuf", ev
    if msg_enc.get("json"):
        return "json", ev
    ev.append("no decoder for these encodings; inventory only")
    return "unsupported", ev


# ---------------------------------------------------------------- decoding

def _decoder_factories() -> list:
    facs = []
    for mod in ("mcap_ros2.decoder", "mcap_ros1.decoder", "mcap_protobuf.decoder"):
        try:
            m = __import__(mod, fromlist=["DecoderFactory"])
            facs.append(m.DecoderFactory())
        except Exception:
            pass
    return facs


def to_dict(obj: Any, depth: int = 0) -> Any:
    """Convert decoded ROS1/ROS2/protobuf objects into plain Python structures."""
    if depth > 12:
        return None
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, (bytes, bytearray, memoryview)):
        b = bytes(obj)
        if len(b) == 1:  # ROS 'byte'/'uint8' fields such as DiagnosticStatus.level
            return b[0]
        return list(b) if len(b) <= 16 else f"<{len(b)} bytes>"
    if isinstance(obj, dict):
        return {k: to_dict(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_dict(v, depth + 1) for v in obj]
    if hasattr(obj, "DESCRIPTOR") and hasattr(obj, "ListFields"):  # protobuf
        try:
            from google.protobuf.json_format import MessageToDict
            return MessageToDict(obj, preserving_proto_field_name=True)
        except Exception:
            pass
    slots = getattr(obj, "__slots__", None)
    if slots:
        return {s: to_dict(getattr(obj, s, None), depth + 1) for s in slots if not s.startswith("_")}
    if hasattr(obj, "__dict__"):
        return {k: to_dict(v, depth + 1) for k, v in vars(obj).items() if not k.startswith("_")}
    try:  # numpy arrays and similar
        return [to_dict(v, depth + 1) for v in list(obj)]
    except Exception:
        return str(obj)


def iter_dicts(path: str, topics: list[str] | None = None) -> Iterator[tuple[str, str | None, int, dict]]:
    """Yield (topic, schema_name, log_time_ns, message_as_dict) for every decodable message."""
    facs = _decoder_factories()
    with open(path, "rb") as f:
        r = make_reader(f, decoder_factories=facs)
        try:
            records = list(_safe_iter(r, topics))
        except Exception:
            records = []
        for sc, ch, msg in records:
            sname = sc.name if sc else None
            enc = ch.message_encoding
            try:
                if enc == "json":
                    d = json.loads(msg.data)
                else:
                    dec = None
                    for fac in facs:
                        dec = fac.decoder_for(enc, sc)
                        if dec:
                            break
                    if dec is None:
                        continue
                    d = to_dict(dec(msg.data))
            except Exception:
                continue
            yield ch.topic, sname, msg.log_time, d if isinstance(d, dict) else {"value": d}


def _safe_iter(reader, topics):
    """Yield (schema, channel, message), stopping quietly at the first unreadable record (truncated files)."""
    try:
        yield from reader.iter_messages(topics=topics, log_time_order=True)
    except Exception:
        return


def fmt_num(x: Any, nd: int = 0) -> str:
    try:
        return f"{float(x):.{nd}f}"
    except Exception:
        return "-"
