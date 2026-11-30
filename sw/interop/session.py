"""One OpenOCD session against the simulated chip: OpenOCD -> remote_bitbang -> bridge -> chip -> TAP chain."""

import os
import subprocess

from interop import tap
from interop.jtag_bridge import JtagBridge
from interop.remote_bitbang import RemoteBitbang

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "openocd_jtag.cfg")


async def run_session(rig, log_path, div=5, timeout=120):
  chain = tap.nuntius_chain()
  tap.ChainDevice(rig, chain)
  bridge = JtagBridge(rig, div=div)
  await bridge.setup()
  server = RemoteBitbang(timeout=timeout)
  env = dict(os.environ, NUNTIUS_OCD_PORT=str(server.port))
  with open(log_path, "w") as log:
    proc = subprocess.Popen(["openocd", "-f", CFG], stdout=log, stderr=subprocess.STDOUT, env=env)
    try:
      await server.serve(bridge.run)
      code = proc.wait(timeout=30)
    finally:
      if proc.poll() is None:
        proc.kill()
  return {"code": code, "bridge": bridge, "server": server, "chain": chain, "cycles": rig.t}


def check_log(text):
  assert "UNEXPECTED" not in text, "unexpected id"
  assert "JTAG scan chain interrogation failed" not in text
  for name, idcode in (("a.cpu", tap.IDCODE_A), ("b.cpu", tap.IDCODE_B)):
    rows = [l for l in text.splitlines() if name in l and "0x%08x" % idcode in l.lower()]
    assert any(" Y " in l for l in rows), "%s not enabled with id 0x%08x" % (name, idcode)
  for name, idcode in (("a.cpu", tap.IDCODE_A), ("b.cpu", tap.IDCODE_B)):
    assert "idcode %s: %08x" % (name, idcode) in text.lower(), "explicit IDCODE read of " + name
