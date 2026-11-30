"""Trial protocol CEC on the ISS: the follower acknowledges, a follower at another address does not.

Run: cd sw/trial && PYTHONPATH=.. python3 -m unittest -v test_cec
"""

import asyncio
import unittest

import cec
from rig import IssRig


def run(**kw):
  return asyncio.run(cec.scn_cec(IssRig(), **kw))


class TestCec(unittest.TestCase):
  def test_vendor_command_acked(self):
    r = run()
    self.assertEqual([b for b, _, _ in r["blocks"]], cec.MESSAGE)
    self.assertEqual([b for b, _, _ in r["blocks"]][2:], list(cec.PAYLOAD))
    self.assertEqual([e for _, e, _ in r["blocks"]], [0] * 9 + [1])
    self.assertTrue(all(a for _, _, a in r["blocks"]))
    self.assertEqual(r["follower"], [(b, int(i == 9)) for i, b in enumerate(cec.MESSAGE)])
    self.assertEqual(r["acks"], 0)

  def test_other_follower_does_not_ack(self):
    r = run(addr=5)
    self.assertFalse(any(a for _, _, a in r["blocks"]))
    self.assertEqual(r["acks"], 0x3FF)


if __name__ == "__main__":
  unittest.main()
