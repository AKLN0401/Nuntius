"""Connects the chip's 10BASE-T ARP responder (protocols_eth, one load, both engines) running on the
cycle-exact ISS to a Linux TAP interface, so the Linux network stack talks to it as to a host on a cable.

Each frame Linux sends is padded, given its FCS, Manchester-encoded at 10 Mbit/s, and driven onto the chip's
RD input. Whatever the chip then drives on TD+ and TD- is decoded with the independent decoder
(decode_frame, one mid-bit transition per cell), its FCS checked, and the frame written back to the TAP.
The chip answers ARP requests for 10.0.0.42 with MAC 02:00:00:00:00:aa.

Run as root: cd sw && python3 -B -m interop.eth_tap [--ifname nuntius0]
then: ip addr add 10.0.0.7/24 dev nuntius0 && ip link set nuntius0 up && arping -I nuntius0 10.0.0.42
"""

import argparse
import asyncio
import fcntl
import os
import struct
import zlib

import protocols_eth as pe
from rig import IssRig

TUNSETIFF = 0x400454CA
IFF_TAP, IFF_NO_PI = 0x0002, 0x1000
LEAD = 300
REPLY_WINDOW = 9000      # clocks after the frame: interframe gap plus a 64-byte reply with preamble


def open_tap(name):
  fd = os.open("/dev/net/tun", os.O_RDWR)
  fcntl.ioctl(fd, TUNSETIFF, struct.pack("16sH", name.encode(), IFF_TAP | IFF_NO_PI))
  return fd


def with_fcs(frame):
  body = frame + bytes(max(0, 60 - len(frame)))
  return body + zlib.crc32(body).to_bytes(4, "little")


async def exchange(rig, frame, old_src):
  """Drive one frame into the chip; return the frame it sends back (without FCS) or None."""
  if old_src is not None:
    rig.devices.remove(old_src)
  halves = pe.frame_halves(with_fcs(frame))
  src = pe.WaveSource(rig, pe.wave_frame(halves, LEAD))
  src.begin(rig)
  t_begin = rig.t
  end = LEAD + len(halves) * pe.CLK_PER_HALF
  await rig.cycle(end + REPLY_WINDOW)
  diff = pe.differential(rig.trace, t_begin)
  t0 = next((i for i in range(end, len(diff)) if diff[i] < 0), None)
  if t0 is None:
    return None, src
  rx = pe.decode_frame(diff, t0, 8 + 64)
  pe.check_cells(diff, t0, 8 * (8 + 64))
  assert rx[:8] == pe.PREAMBLE_SFD, rx[:8].hex()
  body, fcs = rx[8:-4], rx[-4:]
  assert zlib.crc32(body).to_bytes(4, "little") == fcs, "reply FCS"
  return body, src


async def run(ifname):
  rig = IssRig()
  await rig.fresh()
  await pe.arp_setup(rig)
  await rig.start(0)
  await rig.start(1)
  fd = open_tap(ifname)
  print("eth_tap: chip on %s (10.0.0.42, 02:00:00:00:00:aa)" % ifname, flush=True)
  src = None
  while True:
    frame = os.read(fd, 2048)
    reply, src = await exchange(rig, frame, src)
    print("in  %s > %s type %s %3d bytes -> %s" % (frame[6:12].hex(":"), frame[0:6].hex(":"), frame[12:14].hex(), len(frame),
          "reply %s" % reply[:42].hex() if reply else "no reply"), flush=True)
    if reply:
      os.write(fd, reply)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--ifname", default="nuntius0")
  asyncio.run(run(ap.parse_args().ifname))


if __name__ == "__main__":
  main()
