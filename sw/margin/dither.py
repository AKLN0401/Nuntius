"""Bit-period dither: a 32-bit pattern in which bit i stretches slot i by one clock."""


def split_period(period):
  """Target average bit period in clocks -> (integer base B, ones in the pattern k of 32)."""
  base = int(period)
  k = round((period - base) * 32)
  if k == 32:
    base, k = base + 1, 0
  return base, k


def pattern_word(k):
  """Evenly spread k ones in 32 positions (Bresenham)."""
  word = 0
  for i in range(32):
    if (i + 1) * k // 32 - i * k // 32:
      word |= 1 << i
  return word


def pad_delays(total):
  """Split a pad of `total` ticks over two instruction delay fields (0-31 each)."""
  assert 0 <= total <= 62, total
  d1 = min(31, total)
  return d1, total - d1
