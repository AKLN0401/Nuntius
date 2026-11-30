"""A short tour on the cycle-exact ISS: a few protocol families, each loaded as firmware onto a fresh chip and
checked by its own independent decoder or host model (the scenarios assert). About 10 seconds.

Run: make demo   (or: cd sw && python3 demo.py)
The full suites: cd sw && python3 -m unittest; the same scenarios on the RTL: test/ (cocotb).
"""

import asyncio
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "trial"))

import protocols as p0                # noqa: E402
import protocols_bitbang as pb        # noqa: E402
import protocols_eth as pe            # noqa: E402
import protocols_lane as pl           # noqa: E402
import protocols_usbdev as usb_ls     # noqa: E402
import protocols_usbfs as usb_fs      # noqa: E402
import qi                             # noqa: E402
from rig import IssRig                # noqa: E402

TOUR = [
  ("UART", "8N1 transmit, 4 bytes, decoded from the pad", p0.scn_uart_tx, {}),
  ("I2C", "master write, then 2-byte read from a target model; SCL timing checked", p0.scn_i2c, {}),
  ("CAN", "1 Mbit/s data frames with stuffing and CRC-15; a second node ACKs", pl.scn_can_tx, {}),
  ("1-Wire", "reset, presence, Read ROM, CRC-8 check", pl.scn_onewire_read_rom, {}),
  ("JTAG", "IDCODE read and BYPASS scan through a TAP model", pb.scn_jtag, {}),
  ("USB low speed", "device enumeration: descriptors, SET_ADDRESS, SET_CONFIGURATION", usb_ls.scn_enumerate, {}),
  ("USB full speed", "device enumeration at 12 Mbit/s, 5 clocks per bit", usb_fs.scn_enumerate, {}),
  ("10BASE-T", "ARP request in, RFC 826 reply out, FCS on chip", pe.scn_eth_arp, {}),
  ("Qi", "flexibility-trial packet, decoded by a receiver model", qi.scn_qi_tx, {}),
]


def main():
  print("Nuntius on the ISS: each line loads firmware onto a fresh chip and checks it with an independent model.\n")
  failed = 0
  t_all = time.time()
  for family, what, scn, kw in TOUR:
    t = time.time()
    try:
      asyncio.run(scn(IssRig(), **kw))
      verdict = "pass"
    except AssertionError as err:
      verdict = "FAIL %s" % err
      failed += 1
    print("  %-15s %-72s %-5s %5.1f s" % (family, what, verdict, time.time() - t), flush=True)
  print("\n%d of %d pass in %.0f s." % (len(TOUR) - failed, len(TOUR), time.time() - t_all))
  sys.exit(1 if failed else 0)


if __name__ == "__main__":
  main()
