#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Regenerates a golden set from the angle EPS spec (zoompilot-research eps_angle), which it only reads. One set per
accepted firmware build, each made from one spec revision (GOLDEN_SETS):

- golden_m1/: BUILD 0x0A, spec25 at revision 2.5.3.
- golden_m1_b12/: BUILD 0x0C, spec26 at revision 2.6.4 (2.6.3's set went with it: on the default test calibration rl_d
  is 5 instead of 8, which moves its CAL_ID, RL_ACTIVE and the slot in 15 streams; 7 new streams, reason 14 in two).

A spec folder's revision is the last "# Revision X.Y.Z" heading of its ERRATA.md (spec_revision). A set is only
ever made from, or checked against, a spec folder at its own revision: spec25 has moved on to 2.5.4 since golden_m1/
was made, and a 2.5.3 copy is needed to check it (EPS_SPEC253_DIR, e.g. `git archive e1a54c5 eps_angle/spec25`).

- frames_m1.json, logged_243.json: byte-for-byte copies of spec/tests/golden/ (0x243 frames).
- telemetry_m1.json: every 0x6B2 / 0x6B3 the spec's tick vectors (spec/tests/golden/ticks_*.json) emit,
  - "streams": per scenario, [tick, 0x6B2 hex, 0x6B3 hex] in tick order (one EPS tick is 4 ms; ticks
    without telemetry, including call gaps, are left out), for the replay tests. Only frames that reach the
    bus: a frame can_transmit refused (ticks_tx_refused, protocol 3.0) is null, a tick with both refused is
    left out;
  - "tx_refused": per scenario with refusals, [tick, [addr, ...]] of the frames the EPS built but never sent;
  - "frames": each distinct frame once, [addr, hex, ...] with the spec's own decode_fast / decode_slow of it,
    one value per key in "spec_keys" for that address (null where the page has no such field);
  - "tx_hand_back" (only where there is one, revision 2.5.4 on, spec25 ERRATA J1): per scenario, the ticks whose
    0x6B2 was refused while the previous one was still pending and handed its counter and page back; that tick's
    0x6B3 is never handed to can_transmit, so the row has neither frame and the counter does not move;
  - "sources_sha256": the SHA256 of every source file, so a stale copy is visible; "spec": the spec folder's
    name and the SHA256 of its consts.py.

  [EPS_SPEC253_DIR=<2.5.3 spec25>] [EPS_SPEC26_DIR=<spec26>] python opendbc/car/mazda/tests/gen_golden_m1.py [--check] [set ...]

Each set's spec folder is the first of: its own variable (GOLDEN_SETS "env"), EPS_SPEC_DIR, the folder beside this
repo, that is at the set's revision; a set with none is left alone (and named). EPS_SPEC_DIR stays the one switch
for the other spec imports in these tests (SPEC_DIR below); it defaults to ../zoompilot-research/eps_angle/spec25
beside this repo. spec/ (2.1) and spec22/ to spec24/ (2.2-2.4) must not be used. --check writes nothing and exits 1
if any output would change.
"""
import hashlib
import importlib.util
import json
import os
import re
import sys
from typing import Any

HERE = os.path.dirname(os.path.abspath(__file__))
GOLDEN = os.path.join(HERE, "golden_m1")
SPECS = os.path.join(HERE, "../../../../../zoompilot-research/eps_angle")
DEFAULT_SPEC = os.path.join(SPECS, "spec25")
SPEC_DIR = os.path.abspath(os.environ.get("EPS_SPEC_DIR", DEFAULT_SPEC))
# {golden folder: the build its streams carry, the spec folder and revision it is made from, the variable naming that
# folder}. A new build's set is a new entry, made by this script from its own spec revision.
GOLDEN_SETS: dict[str, dict[str, Any]] = {
  "golden_m1": {"build": 0x0A, "spec": "spec25", "revision": "2.5.3", "env": "EPS_SPEC253_DIR"},
  "golden_m1_b12": {"build": 0x0C, "spec": "spec26", "revision": "2.6.4", "env": "EPS_SPEC26_DIR"},
}
COPIES = ("frames_m1.json", "logged_243.json")
FB_FAST_ADDR, FB_SLOW_ADDR = 0x6B2, 0x6B3


def _spec_module(spec_dir):
  """angle_ref_mazda from the spec, imported without writing bytecode into the spec folder. The spec's own modules
  (consts, ...) are imported by bare name, so any of them another spec folder left in sys.modules is dropped first and
  this one's after: two revisions in one process never share a module."""
  sys.dont_write_bytecode = True
  own = {f[:-3] for f in os.listdir(spec_dir) if f.endswith(".py")}
  for name in own:
    sys.modules.pop(name, None)
  sys.path.insert(0, spec_dir)
  try:
    s = importlib.util.spec_from_file_location("angle_ref_mazda", os.path.join(spec_dir, "angle_ref_mazda.py"))
    assert s is not None and s.loader is not None
    mod = importlib.util.module_from_spec(s)
    s.loader.exec_module(mod)
  finally:
    sys.path.remove(spec_dir)
    for name in own:
      sys.modules.pop(name, None)
  return mod


def spec_revision(spec_dir) -> str | None:
  """The spec folder's revision: the last "# Revision X.Y.Z" heading of its ERRATA.md, None without one."""
  path = os.path.join(spec_dir, "ERRATA.md")
  if not os.path.isfile(path):
    return None
  with open(path) as f:
    found = re.findall(r"^# Revision (\d+\.\d+(?:\.\d+)?)\b", f.read(), re.M)
  return found[-1] if found else None


def find_spec(golden_set) -> tuple[str | None, str]:
  """(spec folder at the set's revision, or None; what was looked at, for a skip reason or a refusal)."""
  g = GOLDEN_SETS[golden_set]
  candidates = [os.environ.get(g["env"]), os.environ.get("EPS_SPEC_DIR"), os.path.join(SPECS, g["spec"])]
  seen = []
  for d in candidates:
    if not d:
      continue
    d = os.path.abspath(d)
    rev = spec_revision(d) if os.path.isfile(os.path.join(d, "angle_ref_mazda.py")) else None
    if rev == g["revision"]:
      return d, ""
    seen.append(f"{d}: {'revision ' + rev if rev else 'no spec'}")
  found = "; ".join(seen) if seen else "nothing"
  return None, f"{golden_set} is made from spec revision {g['revision']} and no spec folder at that revision is on this machine " + \
    f"(set {g['env']}); found {found}"


def consts_sha256(spec_dir) -> str:
  with open(os.path.join(spec_dir, "consts.py"), "rb") as f:
    return hashlib.sha256(f.read()).hexdigest()


def build(spec_dir, golden_set="golden_m1") -> dict[str, bytes]:
  """{output file name: bytes} of one golden set, from a spec folder at its revision"""
  g = GOLDEN_SETS[golden_set]
  assert spec_revision(spec_dir) == g["revision"], (golden_set, spec_dir, spec_revision(spec_dir))
  golden = os.path.join(spec_dir, "tests", "golden")
  out = {}
  for name in COPIES:
    with open(os.path.join(golden, name), "rb") as f:
      out[name] = f.read()

  A = _spec_module(spec_dir)
  assert A.C.BUILD_ID == g["build"], (golden_set, A.C.BUILD_ID)
  sources, streams, refusals, hand_backs, frames, seen = {}, {}, {}, {}, [], set()
  for name in sorted(os.listdir(golden)):
    if not (name.startswith("ticks_") and name.endswith(".json")):
      continue
    with open(os.path.join(golden, name), "rb") as f:
      raw = f.read()
    sources[name] = hashlib.sha256(raw).hexdigest()
    data = json.loads(raw)
    stream = []
    for tick, e in enumerate(data["expect"]):
      fast, slow = e.get("tx_6b2"), e.get("tx_6b3")
      if not fast and not slow:
        continue
      # layouts 3 and 4 build both on the same tick; can_transmit may refuse either (revision 2.1, protocol 3.0),
      # and a refused frame is never on the bus, so it is left out (null)
      refused = e.get("tx_refused", ())
      if not slow:
        # revision 2.5.4 (ERRATA J1): a 0x6B2 refused while the previous one is still pending (its pending halfword
        # reads handle 2) and whose counter is not 0 hands its counter and page back, and this tick's 0x6B3 is never
        # handed to can_transmit. That is the only tick with a 0x6B2 and no 0x6B3
        assert fast and A.C.TX_HANDLE_FAST in refused, (name, tick)
        assert data["inputs"][tick].get("tx_pend_fast") == A.C.TX_HANDLE_FAST, (name, tick)
        assert bytes.fromhex(fast)[6] & 0xF != 0, (name, tick)
        hand_backs.setdefault(data["scenario"], []).append(tick)
      assert fast, (name, tick)
      if refused:
        refusals.setdefault(data["scenario"], []).append(
          [tick, [addr for addr, h in ((FB_FAST_ADDR, A.C.TX_HANDLE_FAST), (FB_SLOW_ADDR, A.C.TX_HANDLE_SLOW)) if h in refused]])
      fast = None if A.C.TX_HANDLE_FAST in refused else fast
      slow = None if A.C.TX_HANDLE_SLOW in refused else slow
      if fast is None and slow is None:
        continue
      stream.append([tick, fast, slow])
      for addr, hx, dec in ((FB_FAST_ADDR, fast, A.decode_fast), (FB_SLOW_ADDR, slow, A.decode_slow)):
        if hx is not None and (addr, hx) not in seen:
          seen.add((addr, hx))
          frames.append((addr, hx, dec(bytes.fromhex(hx))))
    streams[data["scenario"]] = stream

  # the spec's decode, one row per frame: [addr, hex, value per key of that address's key list, null if absent]
  keys = {addr: sorted({k for a, _, d in frames if a == addr for k in d}) for addr in (FB_FAST_ADDR, FB_SLOW_ADDR)}
  rows = [[addr, hx, *[d.get(k) for k in keys[addr]]] for addr, hx, d in frames]
  doc = {"note": "generated by gen_golden_m1.py from the eps_angle spec's tick vectors; do not edit",
         "layout": A.C.LAYOUT_VERSION, "build": A.C.BUILD_ID, "clamp_speed_margin_raw": A.C.CLAMP_SPEED_MARGIN_RAW,
         "spec": {"dir": g["spec"], "consts_sha256": consts_sha256(spec_dir)},
         "sources_sha256": sources,
         "spec_keys": {str(a): k for a, k in keys.items()}, "tx_refused": refusals, "streams": streams, "frames": rows}
  if hand_backs:
    doc = {**{k: v for k, v in doc.items() if k != "streams" and k != "frames"}, "tx_hand_back": hand_backs,
           "streams": streams, "frames": rows}
  lines = ["{"]
  keys = list(doc)
  for i, k in enumerate(keys):
    end = "," if i < len(keys) - 1 else ""
    if k == "streams":
      lines.append(f' "{k}": {{')
      names = list(doc[k])
      for j, n in enumerate(names):
        rows = ",\n".join("  " + json.dumps(r) for r in doc[k][n])
        lines.append(f'  "{n}": [\n{rows}\n  ]' + ("," if j < len(names) - 1 else ""))
      lines.append(" }" + end)
    elif k == "frames":
      rows = ",\n".join("  " + json.dumps(r) for r in doc[k])
      lines.append(f' "{k}": [\n{rows}\n ]' + end)
    else:
      lines.append(f' "{k}": {json.dumps(doc[k], sort_keys=True)}' + end)
  lines.append("}")
  out["telemetry_m1.json"] = ("\n".join(lines) + "\n").encode()
  return out


def main(argv):
  check = "--check" in argv
  sets = [a for a in argv if not a.startswith("--")] or list(GOLDEN_SETS)
  changed, missing = [], []
  for golden_set in sets:
    spec_dir, why = find_spec(golden_set)
    if spec_dir is None:
      print(f"{golden_set}: left alone: {why}")
      missing.append(golden_set)
      continue
    print(f"{golden_set}: spec {spec_dir} revision {spec_revision(spec_dir)} consts.py sha256 {consts_sha256(spec_dir)}")
    folder = os.path.join(HERE, golden_set)
    os.makedirs(folder, exist_ok=True)
    for name, data in build(spec_dir, golden_set).items():
      path = os.path.join(folder, name)
      old = open(path, "rb").read() if os.path.exists(path) else None
      if old != data:
        changed.append(f"{golden_set}/{name}")
        if not check:
          with open(path, "wb") as f:
            f.write(data)
  print(("stale: " if check else "written: ") + (", ".join(changed) if changed else "none"))
  return 1 if (check and (changed or missing)) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
