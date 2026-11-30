from model import Model


def cyc(m, push=0, data=0, pop=0, rst_n=1):
  return m.step({"rst_n": rst_n, "push": push, "push_data": data, "pop": pop})


def check(o, head, level, depth):
  assert o["head"] == head, o
  assert o["level"] == level, o
  assert o["full"] == int(level == depth), o
  assert o["empty"] == int(level == 0), o


def test_reset_state():
  m = Model(4, 32)
  check(cyc(m, rst_n=0), 0, 0, 4)


def test_push_not_visible_same_cycle():
  m = Model(4, 32)
  check(cyc(m, push=1, data=0xA5), 0, 0, 4)
  check(cyc(m), 0xA5, 1, 4)


def test_order_and_fill():
  m = Model(4, 32)
  for i, d in enumerate([11, 22, 33, 44]):
    check(cyc(m, push=1, data=d), 11 if i else 0, i, 4)
  check(cyc(m), 11, 4, 4)
  for i, d in enumerate([11, 22, 33, 44]):
    check(cyc(m, pop=1), d, 4 - i, 4)
  check(cyc(m), 0, 0, 4)


def test_push_while_full_ignored():
  for pop in (0, 1):
    m = Model(2, 32)
    cyc(m, push=1, data=1)
    cyc(m, push=1, data=2)
    check(cyc(m, push=1, data=3, pop=pop), 1, 2, 2)
    if pop:
      check(cyc(m, pop=1), 2, 1, 2)
      check(cyc(m, pop=1), 0, 0, 2)
    else:
      check(cyc(m, pop=1), 1, 2, 2)
      check(cyc(m, pop=1), 2, 1, 2)
      check(cyc(m), 0, 0, 2)


def test_pop_while_empty_ignored():
  m = Model(4, 32)
  check(cyc(m, pop=1), 0, 0, 4)
  check(cyc(m), 0, 0, 4)
  check(cyc(m, push=1, data=7, pop=1), 0, 0, 4)
  check(cyc(m), 7, 1, 4)


def test_push_pop_level1():
  m = Model(4, 32)
  cyc(m, push=1, data=5)
  check(cyc(m, push=1, data=6, pop=1), 5, 1, 4)
  check(cyc(m), 6, 1, 4)


def test_push_pop_midlevel_keeps_level():
  m = Model(4, 32)
  cyc(m, push=1, data=1)
  cyc(m, push=1, data=2)
  check(cyc(m, push=1, data=3, pop=1), 1, 2, 4)
  check(cyc(m, push=1, data=4, pop=1), 2, 2, 4)
  check(cyc(m), 3, 2, 4)


def test_data_without_push_not_stored():
  m = Model(4, 32)
  cyc(m, data=0xFFFF)
  check(cyc(m), 0, 0, 4)


def test_reset_with_words():
  m = Model(4, 32)
  cyc(m, push=1, data=9)
  cyc(m, push=1, data=8)
  check(cyc(m, rst_n=0, push=1, data=3), 0, 0, 4)
  check(cyc(m), 0, 0, 4)


def test_wrap():
  m = Model(2, 8)
  for i in range(1, 20):
    cyc(m, push=1, data=i)
    check(cyc(m, pop=1), i, 1, 2)


def test_width_mask():
  m = Model(2, 8)
  cyc(m, push=1, data=0x1FF)
  check(cyc(m), 0xFF, 1, 2)


for name, fn in list(globals().items()):
  if name.startswith("test_"):
    fn()
print("test_model PASS")
