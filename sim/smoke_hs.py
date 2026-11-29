"""Quick manual run at high speed: python smoke_hs.py [direct]"""
import sys
import time

from bench import Bench, MS, US, HSFAST, HOST_HS, compare_hs
from usbdev import mouse_report


def scenario(b, n_reports=20):
    host, func = b.host, b.func
    speed = yield from host.wait_connect()
    print(f"[{b.sim.now / MS:8.3f} ms] host sees a {speed} device")
    host.open_port(speed)
    sp = yield from host.reset()
    print(f"[{b.sim.now / MS:8.3f} ms] after reset the link is {sp}; device is {b.dev.speed}; relay {b.status()}")
    info = yield from host.enumerate()
    print(f"[{b.sim.now / MS:8.3f} ms] enumerated, link {host.speed}")
    assert info["device"] == func.dev_desc, (info["device"].hex(), func.dev_desc.hex())
    assert info["config"] == func.cfg_desc
    assert info["strings"] == func.strings
    assert info["reports"] == func.hid_reports
    sent = [mouse_report(i & 7, i * 3 - 20, 100 - i * 7, (i % 5) - 2) for i in range(n_reports)]
    for r in sent:
        func.queue(1, r)
    got = yield from host.poll(1, 1, n_reports, 125 * US)
    assert got == sent, (got, sent)
    print(f"[{b.sim.now / MS:8.3f} ms] {len(got)} reports received, all identical")
    return info


if __name__ == "__main__":
    direct = "direct" in sys.argv
    b = Bench(direct=direct, seed=3, params=HSFAST, host_kw=HOST_HS, dev_kw=dict(hs_capable=True))
    b.sim.at(2 * MS, b.dev.plug)
    t = time.time()
    try:
        b.run(scenario(b), 400 * MS)
    finally:
        dt = time.time() - t
        print(f"bus time {b.sim.now / MS:.2f} ms, wall {dt:.1f} s")
        print("host: speed", b.host.speed, "xacts", b.host.xacts, "timeouts", b.host.timeouts, "naks",
              b.host.naks, "stalls", b.host.stalls, "crc", b.host.crc_errors, "log", b.host.log[-4:])
        if b.host.turnarounds:
            ta = [x[0] for x in b.host.turnarounds]
            print(f"turn-around seen by host: min {min(ta):.1f} max {max(ta):.1f} bit times")
        print("device: speed", b.dev.speed, "chirps", b.dev.chirps, "hs entries", b.dev.hs_entries,
              "stats", b.func.stats, "missed acks", b.dev.missed_acks)
        if not direct:
            print("relay", b.status())
            for p in b.phys:
                print(p.name, "writes", [(hex(a), hex(v)) for _, a, v in p.writes], "rxcmds", p.rxcmd_count,
                      "hs rx", p.hs_rx_count, "hs tx", p.hs_tx_count, "ignored", p.hs_ignored,
                      "fight", p.pin_fight_cycles)
            print("phy errors", b.phy_errors()[:5])
            print("contention", b.contention()[:5])
            print("hs collisions", b.bus_h.hs_collisions[:3], b.bus_d.hs_collisions[:3])
    if not direct:
        st = compare_hs(b)
        for k in ("down_sop", "down_eop", "up_sop", "up_eop"):
            v = st[k]
            print(f"  {k}: {min(v):.1f} .. {max(v):.1f} bit times  ({len(v)} packets)")
        print("  pids", st["pids"])
        b.assert_clean()
    print("OK")
