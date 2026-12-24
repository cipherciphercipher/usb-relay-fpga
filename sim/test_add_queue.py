"""hid_add_state on its own: whole moves from a command go out one to a report.

A program that shapes its movement move by move (one move per millisecond, say) often has
two of its moves arrive within one report time, sent a moment apart and carried in the same
USB frame.  They must not be added into one report with a report missing after it.

Checked:
  - whole moves that arrive together leave in order, one in each report, as sent
  - counts that are not whole moves (the renderer's) go out with the report that is next
  - a fifth whole move, with four waiting, is added to what is owed: nothing is lost
  - a report that never came (m_lost) leaves the move where it was; a take that was held
    (m_hold) is offered again unchanged and counted once
  - "discard" empties the queue
  - a move too big for the mouse's field goes out over several reports
  - whatever arrives in whatever order, the takes add up to the moves
"""

import random

from unit_sim import Unit

INPUTS = ("clear", "mv_kind", "mv_now", "mv_x", "mv_y", "btn_force_on", "btn_force_off", "btn_lock",
          "axis_lock", "key_class", "key_usage", "key_action", "m_x_w", "m_y_w", "m_wh_w", "m_pan_ok",
          "step_cut")
STROBES = ("rst", "mv_valid", "key_valid", "m_start", "m_ack", "m_lost", "m_hold")
OUTPUTS = ("take_x", "take_y", "add_moving", "m_want")


def s16(v):
    return v - 65536 if v & 0x8000 else v


class State:
    def __init__(self, width=16):
        self.u = u = Unit("hid_add_state", ["rtl/hid_add_input.v"], INPUTS, STROBES, OUTPUTS)
        for n in INPUTS:
            u.set(n, 0)
        for n in ("m_x_w", "m_y_w"):
            u.set(n, width)
        u.set("m_wh_w", 8)
        u.clock(rst=1)
        for _ in range(4):
            u.clock()

    def move(self, x, y, whole=True, kind=0):
        u = self.u
        u.set("mv_kind", kind)
        u.set("mv_now", int(whole))
        u.set("mv_x", x & 0xFFFF)
        u.set("mv_y", y & 0xFFFF)
        u.clock(mv_valid=1)

    def start(self):
        self.u.clock(m_start=1)
        self.u.clock()
        return s16(self.u.get("take_x")), s16(self.u.get("take_y"))

    def report(self, end="ack"):
        """One report: the take, then how it ended."""
        take = self.start()
        self.u.clock(**{"m_" + end: 1})
        self.u.clock()
        return take

    def waiting(self):
        return bool(self.u.get("add_moving"))


def test_whole_moves_leave_one_to_a_report():
    s = State()
    for m in ((0, 1), (1, 1), (0, 2)):                  # three moves, clock after clock
        s.move(*m)
    assert [s.report() for _ in range(4)] == [(0, 1), (1, 1), (0, 2), (0, 0)]
    assert not s.waiting()


def test_renderer_counts_go_with_the_next_report():
    s = State()
    s.move(0, 3)
    s.move(0, 5)
    s.move(1, 0, whole=False)                           # a count handed out by the renderer
    s.move(0, 1, whole=False)
    assert s.report() == (1, 4)                         # the first move and both counts
    assert s.report() == (0, 5)
    assert s.report() == (0, 0)


def test_a_fifth_move_is_owed_with_the_rest():
    s = State()
    for i in range(1, 6):
        s.move(0, i)
    got = [s.report() for _ in range(5)]
    assert got == [(0, 6), (0, 2), (0, 3), (0, 4), (0, 0)]      # 5 went out with the first
    assert not s.waiting()


def test_a_report_that_never_came_and_a_held_take():
    s = State()
    s.move(2, -3)
    s.move(0, 7)
    assert s.report("lost") == (2, -3)                  # the mouse NAKed: nothing went out
    assert s.waiting()
    assert s.start() == (2, -3)                         # offered again
    s.u.clock(m_hold=1)                                 # went out, no ACK seen
    assert s.start() == (2, -3)                         # the same take in the repeat
    s.u.clock(m_ack=1)
    s.u.clock()
    assert s.report() == (0, 7)                         # counted once: the second is next
    assert s.report() == (0, 0)
    assert not s.waiting()


def test_discard_empties_the_queue():
    s = State()
    s.move(0, 4)
    s.move(0, 5)
    s.move(0, 0, kind=3)
    assert s.report() == (0, 0)
    assert not s.waiting()
    s.move(3, 3)
    assert s.report() == (3, 3)


def test_a_move_too_big_for_the_field_takes_several_reports():
    s = State(width=8)
    s.move(0, 300)
    s.move(0, 1)
    got = [s.report() for _ in range(4)]
    assert got == [(0, 127), (0, 127), (0, 47), (0, 0)]         # 300 = 127 + 127 + 46, and the 1 with it
    assert not s.waiting()


def test_takes_add_up_to_the_moves_whatever_happens():
    rng = random.Random(11)
    s = State()
    sent = [0, 0]
    taken = [0, 0]
    for _ in range(4000):
        r = rng.random()
        if r < 0.45:
            x, y = rng.randrange(-3, 4), rng.randrange(-6, 7)
            s.move(x, y, whole=rng.random() < 0.7)
            sent[0] += x
            sent[1] += y
        elif r < 0.9:
            end = rng.choice(("ack", "ack", "ack", "lost"))
            take = s.report(end)
            if end == "ack":
                taken[0] += take[0]
                taken[1] += take[1]
        else:
            take = s.start()
            s.u.clock(m_hold=1)
            assert s.start() == take
            s.u.clock(m_ack=1)
            s.u.clock()
            taken[0] += take[0]
            taken[1] += take[1]
    for _ in range(12):
        take = s.report()
        taken[0] += take[0]
        taken[1] += take[1]
    assert taken == sent and not s.waiting()


def test_moves_that_cancel_still_go_out():
    """A step one way and a step back add up to nothing owed, but they are two reports:
    they must be seen as waiting and leave one after the other, at once."""
    s = State()
    s.move(1, 0)
    s.move(-1, 0)
    assert s.waiting()
    assert s.report() == (1, 0)
    assert s.waiting()
    assert s.report() == (-1, 0)
    assert not s.waiting()
    s.move(0, 2)
    s.move(0, -2)
    s.move(0, 3)
    assert [s.report() for _ in range(3)] == [(0, 2), (0, -2), (0, 3)]
    assert not s.waiting()
