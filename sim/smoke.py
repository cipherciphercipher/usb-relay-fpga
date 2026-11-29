"""Quick manual run: python smoke.py [direct] [ls]"""
import sys
import time

from bench import Bench, MS, US, summarize
from usbdev import mouse_report


def scenario(b, n_reports=20):
    host, func = b.host, b.func
    speed = yield from host.wait_connect()
    print(f"[{b.sim.now / MS:8.3f} ms] host sees a {speed} device")
    host.open_port(speed)
    b.taps(speed == "ls")
    yield from host.reset()
    info = yield from host.enumerate()
    print(f"[{b.sim.now / MS:8.3f} ms] enumerated")
    assert info["device"] == func.dev_desc, (info["device"].hex(), func.dev_desc.hex())
    assert info["config"] == func.cfg_desc
    assert info["strings"] == func.strings
    assert info["reports"] == func.hid_reports
    sent = [mouse_report(i & 7, i * 3 - 20, 100 - i * 7, (i % 5) - 2) for i in range(n_reports)]
    for r in sent:
        func.queue(1, r)
    got = yield from host.poll(1, 1, n_reports, 1 * MS if speed == "fs" else 10 * MS)
    assert got == sent, (got, sent)
    print(f"[{b.sim.now / MS:8.3f} ms] {len(got)} reports received, all identical")
    return info


if __name__ == "__main__":
    direct = "direct" in sys.argv
    ls = "ls" in sys.argv
    b = Bench(low_speed=ls, direct=direct, seed=3)
    b.sim.at(2 * MS, b.dev.plug)
    t = time.time()
    b.run(scenario(b), 2000 * MS)
    dt = time.time() - t
    print(f"bus time {b.sim.now / MS:.2f} ms, wall {dt:.1f} s, {b.sim.cycles / max(dt, 1e-9) / 1e6:.2f} M cycles/s")
    print("host: xacts", b.host.xacts, "timeouts", b.host.timeouts, "naks", b.host.naks,
          "stalls", b.host.stalls, "crc", b.host.crc_errors)
    ta = [x[0] for x in b.host.turnarounds]
    print(f"turn-around seen by host: min {min(ta):.2f} max {max(ta):.2f} bit times")
    print("device stats", b.func.stats, "missed acks", b.dev.missed_acks)
    if not direct:
        st = b.compare_buses()
        print(summarize(st, b.bit))
        for p in b.phys:
            print(p.name, "writes", [(hex(a), hex(v)) for _, a, v in p.writes], "rxcmds", p.rxcmd_count,
                  "aborted", p.aborted_writes, "float", p.float_cycles, "fight", p.pin_fight_cycles)
        print("phy errors", b.phy_errors()[:5])
        print("contention", b.contention()[:5])
        b.assert_clean()
    print("OK")
