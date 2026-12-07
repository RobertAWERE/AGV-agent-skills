"""Shared helpers: opening MCAP files, detecting the recording format, decoding messages to dicts,
time handling, profiles and failure isolation.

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
import os
import re
import traceback
from collections import Counter
from typing import Any, Callable, Iterator

from mcap.reader import make_reader

try:
    from zoneinfo import ZoneInfo, ZoneInfoNotFoundError
except ImportError:  # pragma: no cover
    ZoneInfo = None  # type: ignore
    ZoneInfoNotFoundError = Exception  # type: ignore

SKILL_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ION_TOPIC_FINGERPRINT = {"/log", "/diagnostics", "/DI", "/DO", "/NI", "/NO", "/x90", "/system_info"}


# ---------------------------------------------------------------- failure isolation

def guarded(facts: dict, name: str, fn: Callable, default=None):
    """Run one analysis section; on failure record it under facts['section_errors'] and carry on."""
    try:
        return fn()
    except Exception as e:  # noqa: BLE001 - isolation is the point
        tb = traceback.extract_tb(e.__traceback__)[-1]
        facts.setdefault("section_errors", []).append(
            f"{name}: {type(e).__name__}: {e} (at {os.path.basename(tb.filename)}:{tb.lineno})")
        return default


def num(s, default=None):
    """Parse a number out of messy text: '-49 dBm' -> -49.0, 'N/A' -> default."""
    if isinstance(s, (int, float)) and not isinstance(s, bool):
        return float(s)
    if s is None:
        return default
    m = re.search(r"-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?", str(s))
    return float(m.group(0)) if m else default


# ---------------------------------------------------------------- profiles

def load_profile(fmt: str, override_path: str | None = None) -> dict:
    """Default profile for the format, deep-merged with an optional user profile JSON."""
    name = "ion-default.json" if fmt == "ion-csvtomcap" else "generic.json"
    with open(os.path.join(SKILL_DIR, "profiles", name)) as fh:
        prof = json.load(fh)
    if override_path:
        with open(override_path) as fh:
            user = json.load(fh)

        def merge(a, b):
            for k, v in b.items():
                if isinstance(v, dict) and isinstance(a.get(k), dict):
                    merge(a[k], v)
                else:
                    a[k] = v
        merge(prof, user)
        prof["name"] = user.get("name", prof.get("name", "custom")) + f" (from {os.path.basename(override_path)})"
    return prof


# ---------------------------------------------------------------- time

class Clock:
    """Converts MCAP nanosecond timestamps to relative seconds and wall-clock strings."""

    def __init__(self, t0_ns: int, tz: str | None = None):
        self.t0 = t0_ns
        self.tz = _dt.timezone.utc
        self.tz_name = "UTC"
        self.warning = None
        if tz and tz.upper() != "UTC" and ZoneInfo is not None:
            try:
                self.tz = ZoneInfo(tz)
                self.tz_name = tz
            except (ZoneInfoNotFoundError, ValueError):
                self.warning = f"unknown time zone {tz!r}; using UTC (use an IANA name such as Europe/Brussels)"

    def rel(self, t_ns: int) -> float:
        return (t_ns - self.t0) / 1e9

    def wall(self, t_ns: int, ms: bool = True) -> str:
        d = _dt.datetime.fromtimestamp(t_ns / 1e9, self.tz)
        return d.strftime("%H:%M:%S.%f")[:-3] if ms else d.strftime("%H:%M:%S")

    def iso(self, t_ns: int) -> str:
        return _dt.datetime.fromtimestamp(t_ns / 1e9, self.tz).isoformat(timespec="milliseconds")

    def parse(self, s: str) -> int:
        """User time -> ns. Accepts '+12.5' (seconds from start), 'HH:MM:SS[.mmm]' in this zone, or ISO 8601."""
        s = s.strip()
        if s.startswith("+"):
            return self.t0 + int(float(s[1:]) * 1e9)
        if re.fullmatch(r"\d{1,2}:\d{2}(:\d{2}(\.\d+)?)?", s):
            parts = s.split(":")
            h, m = int(parts[0]), int(parts[1])
            sec = float(parts[2]) if len(parts) > 2 else 0.0
            start = _dt.datetime.fromtimestamp(self.t0 / 1e9, self.tz)
            cand = start.replace(hour=h, minute=m, second=int(sec), microsecond=int(round((sec % 1) * 1e6)))
            if (cand - start).total_seconds() < -12 * 3600:  # crossed midnight
                cand += _dt.timedelta(days=1)
            return int(cand.timestamp() * 1e9)
        d = _dt.datetime.fromisoformat(s)
        if d.tzinfo is None:
            d = d.replace(tzinfo=self.tz)
        return int(d.timestamp() * 1e9)


# ---------------------------------------------------------------- inventory + detection

def _safe_iter(reader, topics=None):
    """Yield (schema, channel, message); stop quietly at the first unreadable record (truncated files)."""
    try:
        yield from reader.iter_messages(topics=topics, log_time_order=True)
    except Exception:
        return


def inventory(path: str) -> dict:
    """Read header + summary (fast). Falls back to a full scan if the file has no usable summary."""
    with open(path, "rb") as f:
        r = make_reader(f)
        header = r.get_header()
        try:
            summary = r.get_summary()
        except Exception:
            summary = None
        schemas, channels, counts = {}, {}, Counter()
        t_start = t_end = None
        n_msgs = 0
        truncated = None
        distinct_times = set()
        if summary is not None:
            schemas, channels = summary.schemas, summary.channels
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
                    if len(distinct_times) < 3:
                        distinct_times.add(msg.log_time)
                    t_start = msg.log_time if t_start is None else min(t_start, msg.log_time)
                    t_end = msg.log_time if t_end is None else max(t_end, msg.log_time)
            except Exception as e:
                truncated = f"{type(e).__name__}: {str(e)[:160]}"
            if summary is None and truncated is None:
                truncated = "no summary section (recording may not have been closed cleanly)"
        metadata, attachments = [], []
        try:
            f.seek(0)
            r = make_reader(f)
            metadata = [{"name": m.name, "metadata": dict(m.metadata)} for m in r.iter_metadata()]
            f.seek(0)
            r = make_reader(f)
            attachments = [{"name": a.name, "media_type": a.media_type, "bytes": len(a.data)} for a in r.iter_attachments()]
        except Exception:
            pass

    chans = []
    for cid, ch in channels.items():
        sc = schemas.get(ch.schema_id)
        chans.append({"id": cid, "topic": ch.topic, "message_encoding": ch.message_encoding,
                      "schema_name": sc.name if sc else None, "schema_encoding": sc.encoding if sc else None,
                      "count": counts.get(cid, 0), "metadata": dict(ch.metadata or {})})
    chans.sort(key=lambda c: c["topic"])
    dur = (t_end - t_start) / 1e9 if t_start is not None and t_end is not None else 0.0
    for c in chans:
        c["rate_hz"] = round(c["count"] / dur, 2) if dur > 0 else None
    warnings = []
    if truncated:
        warnings.append(f"file truncated or not closed cleanly ({truncated}); analysed what could be read")
    if n_msgs > 1 and dur == 0:
        warnings.append("all messages share one timestamp: the recorder did not stamp messages, so no timeline can be built")
    if t_start is not None and t_start < 978307200 * 10**9:  # before 2001-01-01
        warnings.append("timestamps are before 2001: the recorder clock was probably not set; wall-clock times are meaningless, use relative seconds")
    inv = {"path": path, "profile": header.profile, "library": header.library, "message_count": n_msgs,
           "start_ns": t_start, "end_ns": t_end, "duration_s": round(dur, 3), "channels": chans,
           "metadata": metadata, "attachments": attachments, "truncated": truncated, "warnings": warnings}
    inv["format"], inv["format_evidence"] = detect_format(inv)
    return inv


def detect_format(inv: dict) -> tuple[str, list[str]]:
    ev: list[str] = []
    profile = (inv.get("profile") or "").lower()
    msg_enc = Counter(c["message_encoding"] for c in inv["channels"] if c["count"])
    sch_enc = Counter(c["schema_encoding"] for c in inv["channels"] if c["count"])
    topics = {c["topic"] for c in inv["channels"]}
    ev.append(f"header profile = {inv.get('profile')!r}, library = {inv.get('library')!r}")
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
    try:
        return [to_dict(v, depth + 1) for v in list(obj)]
    except Exception:
        return str(obj)


def iter_dicts(path: str, topics: list[str] | None = None, stats: dict | None = None,
               skip_topics: set | None = None) -> Iterator[tuple[str, str | None, int, dict]]:
    """Stream (topic, schema_name, log_time_ns, message_as_dict). Never loads the whole file.

    stats (optional) is filled with per-topic counters: decoded, failed, no_decoder, skipped.
    """
    facs = _decoder_factories()
    stats = stats if stats is not None else {}
    for k in ("decoded", "failed", "no_decoder", "skipped"):
        stats.setdefault(k, Counter())
    cache: dict = {}
    with open(path, "rb") as f:
        r = make_reader(f)
        for sc, ch, msg in _safe_iter(r, topics):
            if skip_topics and ch.topic in skip_topics:
                stats["skipped"][ch.topic] += 1
                continue
            enc = ch.message_encoding
            try:
                if enc == "json":
                    d = json.loads(msg.data)
                else:
                    key = (enc, sc.id if sc else None)
                    if key not in cache:
                        dec = None
                        for fac in facs:
                            try:
                                dec = fac.decoder_for(enc, sc)
                            except Exception:
                                dec = None
                            if dec:
                                break
                        cache[key] = dec
                    dec = cache[key]
                    if dec is None:
                        stats["no_decoder"][ch.topic] += 1
                        continue
                    d = to_dict(dec(msg.data))
            except Exception:
                stats["failed"][ch.topic] += 1
                continue
            stats["decoded"][ch.topic] += 1
            yield ch.topic, (sc.name if sc else None), msg.log_time, d if isinstance(d, dict) else {"value": d}


def decode_quality(stats: dict) -> list[str]:
    out = []
    for kind, label in (("failed", "messages failed to decode"), ("no_decoder", "messages had no decoder")):
        for tp, n in sorted(stats.get(kind, {}).items(), key=lambda kv: -kv[1]):
            ok = stats.get("decoded", {}).get(tp, 0)
            out.append(f"{tp}: {n} {label} ({ok} decoded)")
    return out
