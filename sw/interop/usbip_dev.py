"""USB/IP server for the chip's USB device firmware (low speed: protocols_usbdev, full speed: protocols_usbfs)
running on the cycle-exact ISS.

A Linux host attaches it with its own USB/IP client (vhci-hcd) and enumerates it like any USB device. Each URB
on endpoint 0 becomes the packets a host controller would send (USB 2.0 8.5.3): SETUP and DATA0, IN tokens
until the data stage is complete, and the status stage. Every device packet is checked against the
turnaround window by the host model, and a data packet longer than the room left in the URB is reported as
-EOVERFLOW, as a host controller reports babble. vhci-hcd answers SET_ADDRESS itself, so the device stays
at address 0.

Run: cd sw && python3 -B -m interop.usbip_dev --speed low|full [--port 3240]
then on Linux: modprobe vhci-hcd && usbip attach -r 127.0.0.1 -b 1-1
"""

import argparse
import asyncio
import socket
import struct

import protocols_usbdev
import protocols_usbfs
from rig import IssRig

VERSION = 0x0111
BUSID = b"1-1"
SPEEDS = {"low": (protocols_usbdev, 1), "full": (protocols_usbfs, 2)}
EPIPE, EPROTO, EOVERFLOW = 32, 71, 75
NAK_LIMIT = 20


class UrbError(Exception):
  def __init__(self, errno):
    self.errno = errno


def device_record(m, speed):
  d, c = m.DEVICE_DESCRIPTOR, m.CONFIG_DESCRIPTOR
  path = b"/sys/devices/platform/nuntius/usb1/1-1"
  return (path.ljust(256, b"\0") + BUSID.ljust(32, b"\0") + struct.pack(">III", 1, 1, speed)
          + d[8:10][::-1] + d[10:12][::-1] + d[12:14][::-1] + bytes([d[4], d[5], d[6], c[5], d[17], c[4]]))


def interface_record(m):
  c = m.CONFIG_DESCRIPTOR
  return bytes([c[14], c[15], c[16], 0])


def recv_exact(conn, n):
  b = b""
  while len(b) < n:
    chunk = conn.recv(n - len(b))
    if not chunk:
      raise ConnectionError("client closed")
    b += chunk
  return b


class Device:
  def __init__(self, m):
    self.m = m
    self.ack, self.nak, self.stall = (bytes([m.pid_byte(p)]) for p in (m.PID_ACK, m.PID_NAK, m.PID_STALL))
    self.rig = IssRig()
    self.e = None

  async def start(self):
    if self.m is protocols_usbfs:
      host = await self.m.configure(self.rig)
    else:
      await self.m.configure(self.rig)
      host = self.m.Host(self.rig)
    await host.idle(100)
    self.e = self.m.Enumeration(host)

  async def in_packet(self, toggle):
    for _ in range(NAK_LIMIT):
      await self.e.tx(self.m.token(self.m.PID_IN, 0, 0))
      pkt = await self.e.rx()
      if pkt == self.nak:
        continue
      if pkt == self.stall:
        raise UrbError(EPIPE)
      if pkt is None or pkt[0] != toggle or self.m.crc16(pkt[1:-2]) != pkt[-2] | (pkt[-1] << 8):
        raise UrbError(EPROTO)
      return pkt[1:-2]
    raise UrbError(EPROTO)

  async def control(self, setup, length, direction_in):
    """One control transfer on endpoint 0; returns the IN data."""
    m = self.m
    if await self.e.setup_stage(0, setup) != self.ack:
      raise UrbError(EPROTO)
    if not direction_in and length:
      raise UrbError(EPIPE)       # the device has no control OUT data stage
    got, toggle = b"", m.PID_DATA1
    while direction_in and len(got) < length:
      data = await self.in_packet(toggle)
      if len(data) > length - len(got):
        raise UrbError(EOVERFLOW)
      await self.e.tx(self.ack)
      got += data
      toggle = m.PID_DATA0 if toggle == m.PID_DATA1 else m.PID_DATA1
      if len(data) < 8:
        break
    if direction_in:
      for _ in range(NAK_LIMIT):
        await self.e.tx(m.token(m.PID_OUT, 0, 0))
        await self.e.tx(m.data_packet(m.PID_DATA1, b""))
        hs = await self.e.rx()
        if hs != self.nak:
          break
      if hs == self.stall:
        raise UrbError(EPIPE)
      if hs != self.ack:
        raise UrbError(EPROTO)
    else:
      if await self.in_packet(m.PID_DATA1) != b"":
        raise UrbError(EPROTO)
      await self.e.tx(self.ack)
    return got


async def serve(speed_name, port):
  m, speed = SPEEDS[speed_name]
  dev = Device(m)
  await dev.start()
  ls = socket.socket()
  ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  ls.bind(("127.0.0.1", port))
  ls.listen(1)
  print("usbip: %s-speed device listening on 127.0.0.1:%d" % (speed_name, port), flush=True)
  while True:
    conn, _ = ls.accept()
    version, code, _ = struct.unpack(">HHI", recv_exact(conn, 8))
    assert version == VERSION, hex(version)
    if code == 0x8005:
      conn.sendall(struct.pack(">HHII", VERSION, 0x0005, 0, 1) + device_record(m, speed) + interface_record(m))
      conn.close()
      continue
    assert code == 0x8003, hex(code)
    if recv_exact(conn, 32).rstrip(b"\0") != BUSID:
      conn.sendall(struct.pack(">HHI", VERSION, 0x0003, 1))
      conn.close()
      continue
    conn.sendall(struct.pack(">HHI", VERSION, 0x0003, 0) + device_record(m, speed))
    print("usbip: imported", flush=True)
    await urb_loop(conn, dev)


async def urb_loop(conn, dev):
  while True:
    try:
      hdr = recv_exact(conn, 48)
    except ConnectionError:
      print("usbip: detached", flush=True)
      return
    command, seqnum, _, direction, ep = struct.unpack(">IIIII", hdr[:20])
    if command == 2:
      # URBs are answered in order before the next is read, so an unlinked URB has already completed
      conn.sendall(struct.pack(">IIIIIi", 4, seqnum, 0, 0, 0, 0) + bytes(24))
      continue
    assert command == 1, command
    length = struct.unpack(">I", hdr[24:28])[0]
    setup = hdr[40:48]
    if direction == 0:
      recv_exact(conn, length)
    status, data = 0, b""
    if ep != 0:
      status = -EPIPE
    else:
      try:
        data = await dev.control(setup, length, direction == 1)
      except UrbError as err:
        status = -err.errno
    print("urb %4d  setup %s  -> status %3d  %2d bytes %s" % (seqnum, setup.hex(), status, len(data), data.hex()),
          flush=True)
    conn.sendall(struct.pack(">IIIIIiiiii", 3, seqnum, 0, 0, 0, status, len(data), 0, 0, 0) + bytes(8) + data)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--speed", choices=SPEEDS, default="full")
  ap.add_argument("--port", type=int, default=3240)
  a = ap.parse_args()
  asyncio.run(serve(a.speed, a.port))


if __name__ == "__main__":
  main()
