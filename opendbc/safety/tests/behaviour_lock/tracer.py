"""pytest plugin: log every call the tests make into libsafety.

Each call becomes one line: test, function, arguments, return value, arguments after the call, and every
safety state field (both copies, by name) that changed since the last call, or since the test started. Structs
are written field by field, so a removed or added field shows only where it changes. A write the test makes
straight into the state shows in the next call's line, unless the call undoes it (a redundancy fault copies a
over b).

Enabled by BEHAVIOUR_LOCK_TRACE=<path>; lock.py runs it.
"""
import os

import pytest

_out = None
_test = "-"


class Layout:
  """A struct type flattened to leaf fields: (path, offset, size, cname, bitshift, bitsize). Pointers are left
  out: addresses change between runs. Byte arrays are one leaf, written as hex."""
  def __init__(self, ffi, cname):
    self.ffi = ffi
    self.size = ffi.sizeof(cname)
    self.leaves = []
    self._walk(ffi.typeof(cname), "", 0)
    self.by_byte = [[] for _ in range(self.size)]
    for i, (_, off, size, *_rest) in enumerate(self.leaves):
      for b in range(off, off + size):
        self.by_byte[b].append(i)

  def _walk(self, t, path, base):
    ffi = self.ffi
    if t.kind == "pointer" or t.kind == "function":
      return
    if t.kind == "array":
      if t.item.kind == "primitive" and ffi.sizeof(t.item) == 1:
        self.leaves.append((path, base, ffi.sizeof(t), "bytes", -1, -1))
      else:
        for i in range(t.length):
          self._walk(t.item, f"{path}[{i}]", base + i * ffi.sizeof(t.item))
      return
    if t.kind in ("struct", "union"):
      for name, f in t.fields:
        sub = f"{path}.{name}" if path else name
        if f.bitsize != -1:
          self.leaves.append((sub, base + f.offset, ffi.sizeof(f.type), f.type.cname, f.bitshift, f.bitsize))
        else:
          self._walk(f.type, sub, base + f.offset)
      return
    self.leaves.append((path, base, ffi.sizeof(t), t.cname, -1, -1))

  def value(self, buf, i):
    _, off, size, cname, shift, bits = self.leaves[i]
    raw = bytes(buf[off:off + size])
    if cname == "bytes":
      return raw.hex()
    if bits != -1:
      v = (int.from_bytes(raw, "little") >> shift) & ((1 << bits) - 1)
      return v
    v = self.ffi.cast(cname + " *", self.ffi.from_buffer(raw))[0]
    return repr(v)

  def fields(self, buf, idx=None):
    idx = range(len(self.leaves)) if idx is None else idx
    return ",".join(f"{self.leaves[i][0]}={self.value(buf, i)}" for i in idx)

  def changed(self, buf, prev):
    diff = int.from_bytes(buf, "little") ^ int.from_bytes(prev, "little")
    idx = set()
    while diff:
      byte = ((diff & -diff).bit_length() - 1) // 8
      idx.update(self.by_byte[byte])
      diff &= ~(0xFF << (byte * 8))
    return [i for i in sorted(idx) if self.value(buf, i) != self.value(prev, i)]


class Proxy:
  """Stands in for the libsafety module: logs each function call, passes everything else through."""
  def __init__(self, lib, ffi):
    object.__setattr__(self, "_lib", lib)
    object.__setattr__(self, "_ffi", ffi)
    object.__setattr__(self, "_layouts", {})
    object.__setattr__(self, "_prev", None)

  def _layout(self, cname):
    if cname not in self._layouts:
      self._layouts[cname] = Layout(self._ffi, cname)
    return self._layouts[cname]

  def _val(self, v):
    ffi = self._ffi
    if not isinstance(v, ffi.CData):
      return repr(v)
    t = ffi.typeof(v)
    if t.kind == "pointer":
      if v == ffi.NULL:
        return "NULL"
      if t.item.kind in ("struct", "union"):
        lay = self._layout(t.item.cname)
        return "{" + lay.fields(ffi.buffer(v, lay.size)) + "}"
      return t.item.cname + "*"
    if t.kind in ("struct", "union"):
      lay = self._layout(t.cname)
      return "{" + lay.fields(ffi.buffer(ffi.addressof(v))) + "}"
    return repr(v)

  def _snapshot(self):
    lib, ffi = self._lib, self._ffi
    return tuple(bytes(ffi.buffer(ffi.addressof(lib, n))) for n in ("safety_a", "safety_b")) + (lib.safety_redundancy_fault,)

  def _state(self):
    lay = self._layout("SafetyCopy")
    now, prev = self._snapshot(), self._prev
    object.__setattr__(self, "_prev", now)
    if prev is None:  # a call outside any test (collection)
      return ""
    out = []
    for name, cur, old in (("a", now[0], prev[0]), ("b", now[1], prev[1])):
      if cur != old:
        out.append(f"{name}:{lay.fields(cur, lay.changed(cur, old))}")
    if now[2] != prev[2]:
      out.append(f"fault={now[2]}")
    return " ".join(out)

  def __getattr__(self, name):
    attr = getattr(self._lib, name)
    ffi = self._ffi
    if not (isinstance(attr, ffi.CData) and ffi.typeof(attr).kind == "function"):
      return attr

    def call(*args):
      before = [self._val(a) for a in args]
      ret = attr(*args)
      after = [self._val(a) for a in args]
      changed = "" if after == before else f"|after={after}"
      _out.write(f"{_test}|{name}{before}|{self._val(ret)}{changed}|{self._state()}\n")
      return ret
    return call

  def __setattr__(self, name, value):
    setattr(self._lib, name, value)
    _out.write(f"{_test}|set {name}={value!r}|{self._state()}\n")


def pytest_configure(config):
  global _out
  path = os.environ.get("BEHAVIOUR_LOCK_TRACE")
  if not path:
    return
  _out = open(path, "w")
  from opendbc.safety.tests.libsafety import libsafety_py
  proxy = Proxy(libsafety_py.libsafety, libsafety_py.ffi)
  addressof = libsafety_py.ffi.addressof
  libsafety_py.ffi.addressof = lambda obj, *a: addressof(obj._lib if isinstance(obj, Proxy) else obj, *a)
  libsafety_py.libsafety = proxy
  config._behaviour_lock_proxy = proxy
  # one test walks the test files as the disk lists them, another order on every file system: the trace takes them by name
  listdir = os.listdir
  os.listdir = lambda *a: sorted(listdir(*a))


@pytest.hookimpl(tryfirst=True)
def pytest_runtest_setup(item):
  global _test
  _test = item.nodeid
  proxy = getattr(item.config, "_behaviour_lock_proxy", None)
  if proxy is not None:
    object.__setattr__(proxy, "_prev", proxy._snapshot())  # a test logs what it changes


def pytest_unconfigure(config):
  if _out is not None:
    _out.close()
