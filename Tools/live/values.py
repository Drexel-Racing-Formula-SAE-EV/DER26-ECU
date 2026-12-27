# Author: Mahad Faisal* (2026)
"""Names and numbers of one CAN message. The log decoder knows most of them, can/messages.toml the rest."""
import re
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/logs"))
from decode_can_log import decode_fields  # noqa: E402
from plot_signals import signals  # noqa: E402

MESSAGES = tomllib.loads((ROOT / "can/messages.toml").read_text(encoding="utf-8"))
LISTED = {m["id"]: (name, m) for name, m in MESSAGES.items()}
BITS = {"bit": 1, "crc": 8}         # the others end with their number of bits


def _listed(can_id, data):
    """A message of can/messages.toml: <board>/<message>/<field>_<unit>, the names of the Pi page too."""
    if can_id not in LISTED:
        return {}
    name, m = LISTED[can_id]
    out = {}
    page = None
    # The field with the page first: it says which of the others this message has.
    fields = (MESSAGES[m["same_fields_as"]] if "same_fields_as" in m else m)["fields"]
    for field, f in sorted(fields.items(), key=lambda item: item[0] != m.get("page")):
        on = f.get("on")
        if on is not None and page not in (on if isinstance(on, list) else [on]):
            continue
        kind = f.get("type", "bit")
        bits = BITS.get(kind) or int(kind[1:])
        byte, _, bit = f["at"].partition(".")
        first = int(byte)
        if bits >= 8:
            raw = int.from_bytes(data[first:first + bits // 8], "big", signed=kind[0] == "i")
        else:
            raw = data[first] >> int(bit or 0) & (1 << bits) - 1
        if field == m.get("page"):
            page = raw
        if kind == "i16" and raw == -0x8000:
            continue        # not known
        scale, offset = f.get("scale", 1), f.get("offset", 0)
        unit = re.sub(r"\W+", "", f.get("unit", "").replace("%", "pct"))
        real = raw if (scale, offset) == (1, 0) else float(f"{raw * scale + offset:.9g}")
        out[f"{m['from'].lower()}/{name}/{field}" + (f"_{unit}" if unit else "")] = real
    return out


def values_of(can_id, data):
    """Name to number for a message with 11-bit id. Empty when nobody knows it."""
    if len(data) != 8:
        return {}
    if can_id == 0x0C0:
        return {"ecu/torque_request_Nm": int.from_bytes(data[:2], "little", signed=True) / 10,
                "ecu/inverter_enable": data[5] & 1}
    return signals(can_id, data, decode_fields) or _listed(can_id, data)
