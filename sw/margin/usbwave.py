"""USB low-speed waveform tools on the ISS pad trace: packet words, edge measurement, decoders.

The pad trace is rig.trace: one (uo, uio_out, uio_oe) per clock cycle. A is uio[0] (D+), B is uio[1] (D-).
"""

import protocols as pr

J, K, SE0 = pr.USB_J, pr.USB_K, pr.USB_SE0

PAYLOAD = (0x00, 0xFF, 0xFF, 0x7E, 0x01, 0x80, 0xFC, 0x55)  # contains runs of ones that need stuffing
PAYLOAD_NOSTUFF = (0x12, 0x34, 0x56, 0x78, 0x9A, 0x35, 0x21, 0x4C)


def packet_bytes(payload):
  crc = pr.usb_crc16(payload)
  return [0x80, 0xC3] + list(payload) + [crc & 0xFF, crc >> 8]


def packet_words(payload):
  data = bytes(packet_bytes(payload))
  assert len(data) % 4 == 0
  return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]


def stuffed_extra_bits(payload):
  """Stuff bits the independent encoder adds to this packet (checked: the symbol count is bits + stuffs + 3)."""
  bits = 8 * len(packet_bytes(payload))
  return len(pr.usb_line_symbols(bytes(packet_bytes(payload)))) - 3 - bits


def runs_of(trace):
  """Runs of equal driven pad state: list of [state, start cycle, length]. Stops at the first release after driving."""
  runs = []
  for i, (_, out, oe) in enumerate(trace):
    if (oe & 3) != 3:
      if runs:
        break
      continue
    s = (out & 1, (out >> 1) & 1)
    if runs and runs[-1][0] == s:
      runs[-1][2] += 1
    else:
      runs.append([s, i, 1])
  return runs


def decode_runs(runs, period, nominal=None):
  """Receiver that measures every edge-to-edge run. With `nominal` set it behaves as a fixed-rate receiver that
  resynchronizes on each edge and samples mid-bit at that period; otherwise a run of length d is
  round(d / period) bits. Returns (bytes, leftover bits, SE0 cycles, J cycles after SE0)."""
  bits, se0, jafter, seen_se0 = [], 0, 0, False
  for state, _, d in runs[1:]:
    if state == SE0:
      se0 += d
      seen_se0 = True
      continue
    if seen_se0:
      jafter += d
      continue
    if nominal:
      n = int((d - nominal / 2) // nominal) + 1 if d >= nominal / 2 else 0
    else:
      n = round(d / period)
    assert n >= 1, "run of %d cycles holds no bit" % d
    bits += [0] + [1] * (n - 1)
  assert seen_se0, "no EOP"
  out, ones = [], 0
  for b in bits:
    if ones == 6:
      assert b == 0, "stuff bit missing"
      ones = 0
      continue
    ones = ones + 1 if b else 0
    out.append(b)
  data = [sum(out[8 * n + m] << m for m in range(8)) for n in range(len(out) // 8)]
  return data, len(out) % 8, se0, jafter


def edge_stats(runs, period):
  """Fit edge times t = a + b * n over the data edges, EOP excluded (n = symbol index, counted in rounded runs). Returns the achieved
  bit period b, the peak deviation of any edge from the fitted grid, and the peak interval error |d - n * b|."""
  edges, idx, n = [], [], 0
  for state, start, d in runs[1:]:
    if state == SE0:
      break
    edges.append(start)
    idx.append(n)
    n += round(d / period)
  m = len(edges)
  mi, mt = sum(idx) / m, sum(edges) / m
  b = sum((i - mi) * (t - mt) for i, t in zip(idx, edges)) / sum((i - mi) ** 2 for i in idx)
  a = mt - b * mi
  dev = max(abs(t - (a + b * i)) for i, t in zip(idx, edges))
  interval = max(abs((edges[j + 1] - edges[j]) - (idx[j + 1] - idx[j]) * b) for j in range(m - 1))
  return {"period": b, "edge_dev": dev, "interval_err": interval, "edges": m}
