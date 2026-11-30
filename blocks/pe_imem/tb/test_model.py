from model import Model

m = Model()
assert m.rdata is None

# Read latency 1: read in cycle n shows on rdata after that edge.
assert m.step(1, 1, 5, 0x1234) is None       # write leaves rdata unchanged (X)
assert m.step(1, 0, 5, 0) == 0x1234
assert m.step(0, 0, 9, 0) == 0x1234          # idle holds
assert m.step(0, 1, 5, 0xFFFF) == 0x1234     # en=0 with we=1 does nothing
assert m.step(1, 0, 5, 0) == 0x1234

# Write holds rdata, even to the address just read
assert m.step(1, 1, 5, 0xAAAA) == 0x1234
assert m.step(1, 1, 6, 0xBBBB) == 0x1234
assert m.step(1, 0, 5, 0) == 0xAAAA
assert m.step(1, 0, 6, 0) == 0xBBBB

# Write then read same address in consecutive cycles returns new data
m.step(1, 1, 255, 0xDEADBEEF)
assert m.step(1, 0, 255, 0) == 0xDEADBEEF

# Never-written read is X, and stays X until the next read
assert m.step(1, 0, 7, 0) is None
assert m.step(1, 1, 7, 1) is None
assert m.step(0, 0, 0, 0) is None
assert m.step(1, 0, 7, 0) == 1

# X from an unwritten read persists through writes (including to that address)
m.reset()
assert m.step(1, 0, 3, 0) is None and m.x_from_read
assert m.step(1, 1, 3, 0x77) is None and m.x_from_read
assert m.step(0, 0, 3, 0) is None and m.x_from_read
assert m.step(1, 0, 3, 0) == 0x77 and not m.x_from_read

# reset clears memory
m.reset()
assert m.step(1, 0, 5, 0) is None

print("test_model PASS")
