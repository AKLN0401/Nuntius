"""remote_bitbang server (OpenOCD doc, "remote_bitbang"): one TCP client, commands as single characters.

'0'-'7' set (TCK << 2) | (TMS << 1) | TDI, 'R' reads TDO, 'B' 'b' blink, 'r' 's' 't' 'u' drive the reset
lines, 'Q' quits. Writes are buffered: each rising TCK edge becomes one (TMS, TDI) clock. OpenOCD sends
'R' while TCK is low, before the rising edge, so a read returns TDO as sampled for the next clock; the
buffered clocks run when the first pending read has its clock in the buffer, and at 'Q'.
"""

import socket


class RemoteBitbang:
  def __init__(self, timeout=120):
    self.listener = socket.socket()
    self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.listener.bind(("127.0.0.1", 0))
    self.listener.listen(1)
    self.port = self.listener.getsockname()[1]
    self.timeout = timeout
    self.chunks = 0
    self.clocks_run = 0
    self.reads_answered = 0

  async def serve(self, run_clocks):
    """run_clocks(list of (tms, tdi)) -> list of TDO bits, one sampled per clock."""
    self.listener.settimeout(self.timeout)
    conn, _ = self.listener.accept()
    conn.settimeout(self.timeout)
    tck = 0
    clocks, reads = [], []
    while True:
      data = conn.recv(65536)
      assert data, "client closed without Q"
      self.chunks += 1
      quit_seen = False
      for b in data:
        ch = chr(b)
        if "0" <= ch <= "7":
          v = b - 48
          new_tck = v >> 2
          if new_tck and not tck:
            clocks.append(((v >> 1) & 1, v & 1))
          tck = new_tck
        elif ch == "R":
          assert not tck, "read while TCK is high"
          reads.append(len(clocks))
        elif ch == "Q":
          quit_seen = True
          break
        else:
          assert ch in "BbrstuL", "unknown command %r" % ch
      if quit_seen or (reads and reads[0] < len(clocks)):
        tdo = await run_clocks(clocks) if clocks else []
        self.clocks_run += len(clocks)
        answer = [r for r in reads if r < len(clocks)]
        conn.sendall("".join(str(tdo[r]) for r in answer).encode())
        self.reads_answered += len(answer)
        reads = [r - len(clocks) for r in reads[len(answer):]]
        clocks = []
      if quit_seen:
        assert not reads, "read pending at quit"
        conn.close()
        self.listener.close()
        return
