from model import Model

m = Model(1)
assert m.s1 == 0 and m.s2 == 0

# Two-cycle latency: d sampled at the edge ending cycle n shows on q in cycle n+2.
# Edge n samples d; q after edge n is cycle n+1's value, q after edge n+1 is cycle n+2's.
m.reset()
assert [m.step(1, d) for d in (1, 0, 0, 0)] == [0, 1, 0, 0]
m.reset()
assert [m.step(1, d) for d in (1, 1, 1, 0, 0)] == [0, 1, 1, 1, 0]

# Width masking
m = Model(13)
assert m.step(1, 0x1FFF) == 0
assert m.step(1, 0xFFFF) == 0x1FFF
assert m.step(1, 0) == 0x1FFF
assert m.step(1, 0) == 0

# Synchronous-held reset clears both stages
m.reset()
m.step(1, 0x155)
m.step(1, 0x0AA)
assert m.step(0, 0x1FFF) == 0
assert m.s1 == 0
assert m.step(1, 0x1) == 0
assert m.step(1, 0x0) == 1

# Async reset mid-run clears both stages before the next edge
m.reset()
m.step(1, 1)
m.step(1, 1)
assert m.s2 == 1 and m.s1 == 1
assert m.async_reset() == 0
assert m.s1 == 0
assert m.step(1, 0) == 0
assert m.step(1, 0) == 0

print("test_model PASS")
