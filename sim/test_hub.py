"""Hubs behind the relay: composite devices, a mix of low/full/high-speed devices,
split transactions, low-speed traffic through a full-speed hub, all 127 addresses, and
devices coming and going while the bus is running.

The hub and the devices behind it are simulated as one model of the hub's upstream port
(usbhub.HubTreeDevice).  The host side is a real hub driver: it powers ports, reads the
status-change endpoint, resets ports, hands out addresses and talks to each device the
way its place in the tree demands (directly, with a PRE, or with split transactions).
"""

import struct

import pytest

import usbcodec as uc
from bench import Bench, MS, US, FAST, HSFAST, HOST_FAST, HOST_HS, compare_hs, summarize
from usbdev import make_mouse, make_composite
from usbhub import HubFunction, Node, HubDriver
from usbhost import HostError, Disconnected
from usbline import SE0, FS_BIT, LS_BIT, HS_BIT
from test_hs import PHY

ROOTS = ["fs", "hs"]


class Farm:
    """Makes devices, each with its own serial number in bcdDevice so that the host can
    be checked to have read the right one."""

    def __init__(self, t_port_reset=1 * MS):
        self.n = 0
        self.t_port_reset = t_port_reset

    def mk(self, kind):
        self.n += 1
        name = f"{kind}-{self.n}"
        if kind == "fs":
            node = Node(make_mouse(False, name=name), "fs")
        elif kind == "ls":
            node = Node(make_mouse(True, name=name), "ls")
        elif kind == "hs":
            node = Node(make_mouse(False, mps0=64, hs_capable=True, name=name), "fs", hs_capable=True)
        elif kind == "combo":
            node = Node(make_composite(name), "fs")
        elif kind == "hub":
            node = Node(HubFunction(name, 7, True, self.t_port_reset), "fs", hs_capable=True)
        elif kind == "hub17":
            node = Node(HubFunction(name, 17, True, self.t_port_reset), "fs", hs_capable=True)
        elif kind == "fshub":
            node = Node(HubFunction(name, 7, False, self.t_port_reset), "fs")
        else:
            raise ValueError(kind)
        f = node.func
        f.dev_desc = f.dev_desc[:12] + struct.pack("<H", self.n) + f.dev_desc[14:]
        node.kind = kind
        return node


def make_bench(root_speed, farm, seed=1, dev_kw=None, host_kw=None, phy_kw=None, params=HSFAST):
    root = farm.mk("hub")
    if root_speed == "hs":
        hk = dict(HOST_HS)
    else:
        # a host that cannot do high speed: every hub runs at full speed
        hk = dict(HOST_FAST, t_reset=15 * MS, hs_capable=False)
    hk.update(host_kw or {})
    b = Bench(seed=seed, params=params, host_kw=hk, dev_kw=dev_kw or {}, phy_kw=phy_kw, tree=root)
    b.root = root
    b.root_speed = root_speed
    return b


def bring_up(b, tolerant=False):
    host = b.host
    sp = yield from host.wait_connect()
    assert sp == "fs"
    host.open_port(sp)
    if b.root_speed == "fs":
        b.taps(False)
    link = yield from host.reset()
    assert link == b.root_speed, f"root link is {link}; relay {b.status()}"
    # impatient enough with complete-splits to be told NYET now and then
    hd = HubDriver(host, cs_gap=30 * US, tolerant=tolerant)
    rec = yield from hd.start()
    assert rec["is_hub"]
    yield from hd.settle()
    return hd


def verify(b, hd):
    """What the host enumerated must be exactly what is plugged in, where it is plugged
    in, at the speed it runs at."""
    tree = b.dev
    nodes = [n for n in tree.nodes() if tree.reachable(n)]
    addrs = sorted(n.func.addr for n in nodes)
    assert addrs == sorted(hd.devs), (addrs, sorted(hd.devs))
    assert len(set(addrs)) == len(addrs) and 0 not in addrs
    for n in nodes:
        rec = hd.devs[n.func.addr]
        assert rec["device"] == n.func.dev_desc, n.func.name
        assert rec["config"] == n.func.cfg_desc, n.func.name
        assert n.func.configured == 1
        if n.parent is not None:
            assert rec["parent"] == n.parent.func.addr and rec["port"] == n.port
            assert rec["link"] == n.op_speed, (n.func.name, rec["link"], n.op_speed)
    return nodes


def traffic(b, hd, nodes, salt):
    """One distinct report from every IN endpoint of every device."""
    host = b.host
    n_eps = 0
    for n in nodes:
        if n.is_hub:
            continue
        rec = hd.devs[n.func.addr]
        for ep in rec["in_eps"]:
            rep = bytes([n.func.addr, ep, salt, 0x55, n.func.addr ^ 0xFF, salt ^ 0xAA])
            n.func.queue(ep, rep)
            got = yield from host.poll(rec["target"], ep, 1, 0, max_polls=60)
            assert got == [rep], (n.func.name, ep, got, rep)
            n_eps += 1
    return n_eps


def turnaround_stats(host):
    out = {}
    for bits, what in host.turnarounds:
        k = "ls" if what.endswith("/LS") else "main"
        out[k] = max(out.get(k, 0), bits)
    return {k: round(v, 2) for k, v in out.items()}


def finish(b, hd, record, **extra):
    assert not b.phy_errors(), b.phy_errors()[:4]
    assert not b.contention(), b.contention()[:4]
    assert b.host.timeouts == 0 and b.host.crc_errors == 0, b.host.log[-4:]
    for p in b.phys:
        assert p.pin_fight_cycles == 0
    ta = turnaround_stats(b.host)
    s = b.status()
    if b.root_speed == "hs":
        assert not b.bus_h.hs_collisions and not b.bus_d.hs_collisions
        st = compare_hs(b)
        assert s["hs"] == 1 and s["drop_down"] == 0 and s["drop_up"] == 0, s
        record(root="hs", packets=st["packets"], pids=st["pids"],
               delay_down_bits=round(max(st["down_sop"]), 1), delay_up_bits=round(max(st["up_sop"]), 1),
               turnaround_max_bits=ta.get("main"), start_splits=hd.stats["ssplit"],
               complete_splits=hd.stats["csplit"], nyets=hd.stats["nyet"],
               port_resets=hd.stats["port_resets"], xacts=b.host.xacts, **extra)
        assert ta["main"] < 736
    else:
        st = summarize(b.compare_buses(), FS_BIT)
        assert s["hs"] == 0 and s["running"] == 1, s
        assert st["jitter_ns"] <= 4.3, st
        record(root="fs", packets=st["packets"], delay_down_ns=round(st["down_ns"][1], 1),
               delay_up_ns=round(st["up_ns"][1], 1), jitter_ns=round(st["jitter_ns"], 2),
               turnaround_max_bits=ta.get("main"), turnaround_ls_max_bits=ta.get("ls"),
               pre_packets=hd.stats["pre"], port_resets=hd.stats["port_resets"],
               xacts=b.host.xacts, **extra)
        assert ta["main"] < 16 and ta.get("ls", 0) < 16
    return st


# ---- a hub with one of everything ----------------------------------------------------

@pytest.mark.parametrize("root", ROOTS)
def test_hub_with_mixed_devices(root, record):
    """Full-speed mouse, low-speed mouse, composite device (3 interfaces, 3 endpoints),
    high-speed mouse, and two more hubs with devices behind them - one of them a
    full-speed-only hub, so that low-speed devices sit behind it."""
    farm = Farm()
    b = make_bench(root, farm, seed=3)
    t = b.dev
    for port, kind in enumerate(("fs", "ls", "combo", "hs"), 1):
        t.plug(b.root, port, farm.mk(kind))
    h2 = farm.mk("hub")
    t.plug(b.root, 5, h2)
    for port, kind in enumerate(("hs", "ls", "fs"), 1):
        t.plug(h2, port, farm.mk(kind))
    h3 = farm.mk("fshub")
    t.plug(b.root, 6, h3)
    for port, kind in enumerate(("ls", "combo"), 1):
        t.plug(h3, port, farm.mk(kind))
    b.sim.at(2 * MS, t.plug)
    out = {}

    def go():
        hd = yield from bring_up(b)
        nodes = verify(b, hd)
        assert len(nodes) == 12
        out["eps"] = yield from traffic(b, hd, nodes, 1)
        out["eps"] += yield from traffic(b, hd, nodes, 2)
        return hd

    hd = b.run(go(), 3000 * MS)
    finish(b, hd, record, devices=12, endpoints_polled=out["eps"])
    if root == "hs":
        assert hd.stats["ssplit"] > 50 and hd.stats["nyet"] > 0
        assert t.splits_seen["start"] == hd.stats["ssplit"]
        assert t.splits_seen["complete"] == hd.stats["csplit"]
        speeds = sorted(r["link"] for r in hd.devs.values())
        assert speeds.count("hs") == 4 and speeds.count("ls") == 3      # root, hub, 2 mice
    else:
        assert hd.stats["pre"] > 100 and t.pre_seen > 50
        assert all(r["link"] in ("fs", "ls") for r in hd.devs.values())


# ---- devices coming and going --------------------------------------------------------

@pytest.mark.parametrize("root", ROOTS)
def test_hot_plug_behind_hub(root, record):
    farm = Farm()
    b = make_bench(root, farm, seed=5)
    t = b.dev
    a = farm.mk("fs")
    t.plug(b.root, 1, a)
    t.plug(b.root, 2, farm.mk("ls"))
    h2 = farm.mk("hub")
    t.plug(b.root, 3, h2)
    t.plug(h2, 1, farm.mk("hs"))
    t.plug(h2, 2, farm.mk("ls"))
    b.sim.at(2 * MS, t.plug)
    log = {}

    def go():
        host = b.host
        hd = yield from bring_up(b)
        nodes = verify(b, hd)
        assert len(nodes) == 6
        yield from traffic(b, hd, nodes, 1)

        # a device is pulled out
        gone_addr = a.func.addr
        t.unplug(b.root, 1)
        yield from hd.settle()
        nodes = verify(b, hd)
        assert len(nodes) == 5 and gone_addr not in hd.devs
        yield from traffic(b, hd, nodes, 2)

        # something of a different speed goes into the same port
        new = farm.mk("hs" if root == "hs" else "ls")
        t.plug(b.root, 1, new)
        yield from hd.settle()
        nodes = verify(b, hd)
        assert len(nodes) == 6 and new.func.addr in hd.devs
        yield from traffic(b, hd, nodes, 3)

        # a hub with devices behind it is pulled out, then put back
        t.unplug(b.root, 3)
        yield from hd.settle()
        nodes = verify(b, hd)
        assert len(nodes) == 3
        yield from traffic(b, hd, nodes, 4)
        t.plug(b.root, 3, h2)
        t.plug(h2, 4, farm.mk("combo"))
        yield from hd.settle()
        nodes = verify(b, hd)
        assert len(nodes) == 7
        yield from traffic(b, hd, nodes, 5)
        log["removed"] = hd.stats["removed"]

        # the whole tree is unplugged from the relay and plugged back in
        t_unplug = b.sim.now
        t.unplug()
        try:
            yield from host.idle(6 * MS)
            raise AssertionError("host never noticed the unplug")
        except Disconnected:
            log["unplug_to_host_notice_us"] = round((b.sim.now - t_unplug) / US, 1)
        host.framing = False
        b.bus_h.set_hs_term(0, False)
        yield 6 * MS
        assert b.bus_h.state == SE0 and b.status()["attached"] == 0
        host.framing = True
        t.plug()
        hd2 = yield from bring_up(b)
        nodes = verify(b, hd2)
        assert len(nodes) == 7
        yield from traffic(b, hd2, nodes, 6)
        return hd2

    hd = b.run(go(), 4000 * MS)
    assert not b.phy_errors() and not b.contention()
    assert b.host.crc_errors == 0
    record(root=root, **log)


# ---- every address there is ------------------------------------------------------------

def big_tree(b, farm):
    """Root hub -> 7 hubs -> 10 more hubs and 39 devices -> 70 devices: 127 in all."""
    t = b.dev
    kinds = ["hs", "fs", "ls", "combo"]
    k = 0
    tier2 = []
    for port in range(1, 8):
        h = farm.mk("hub")
        t.plug(b.root, port, h)
        tier2.append(h)
    slots = [(h, p) for h in tier2 for p in range(1, 8)]
    tier3 = []
    for i, (h, p) in enumerate(slots):
        if i < 10:
            hub = farm.mk("fshub" if i in (3, 7) else "hub")
            t.plug(h, p, hub)
            tier3.append(hub)
        else:
            t.plug(h, p, farm.mk(kinds[k % 4]))
            k += 1
    for h in tier3:
        for p in range(1, 8):
            t.plug(h, p, farm.mk(kinds[k % 4]))
            k += 1
    return 1 + 7 + 49 + 70


@pytest.mark.slow
@pytest.mark.parametrize("root", ROOTS)
def test_127_devices(root, record):
    """All 127 addresses in use: 18 hubs in three tiers, 109 devices of every kind."""
    farm = Farm()
    b = make_bench(root, farm, seed=9)
    total = big_tree(b, farm)
    assert total == 127
    b.sim.at(2 * MS, b.dev.plug)
    out = {}

    def go():
        hd = yield from bring_up(b)
        nodes = verify(b, hd)
        assert len(nodes) == 127 and max(hd.devs) == 127
        out["eps"] = yield from traffic(b, hd, nodes, 1)
        out["by_link"] = {s: sum(1 for r in hd.devs.values() if r["link"] == s) for s in ("ls", "fs", "hs")}
        out["hubs"] = sum(1 for r in hd.devs.values() if r["is_hub"])
        out["bus_ms"] = round(b.sim.now / MS, 1)
        return hd

    hd = b.run(go(), 60000 * MS)
    assert out["hubs"] == 18
    finish(b, hd, record, devices=127, endpoints_polled=out["eps"], by_link=out["by_link"],
           bus_time_ms=out["bus_ms"])


# ---- all 127 addresses with everything at the slowest the standard allows -------------

def wide_tree(b, farm):
    """Root hub -> 7 hubs with 17 ports each -> 119 devices: 127 in all, and nothing is
    more than two hubs away from the relay."""
    t = b.dev
    kinds = ["hs", "fs", "ls", "combo"]
    k = 0
    for port in range(1, 8):
        h = farm.mk("hub17")
        t.plug(b.root, port, h)
        for p in range(1, 18):
            t.plug(h, p, farm.mk(kinds[k % 4]))
            k += 1
    return 1 + 7 + 7 * 17


# Slowest legal hub + cable (full speed 70 ns, high speed 50 bit times, each way, per hub)
# and slowest legal device (6.5 and 192 bit times).
WORST = {
    "fs": dict(resp_bits=6.5, ls_resp_bits=6.5, hub_delay_fs_ps=70_000),
    "hs": dict(hs_resp_bits=192, hub_delay_hs_bits=50),
}

#        name                          root  tree       device overrides        PHY        relay build         all 127?
CASES = {
    "fs-3-hub-layers":                ("fs", "big",  {},                      "typical", {},                   True),
    "hs-3-hub-layers":                ("hs", "big",  {},                      "typical", {},                   False),
    "hs-2-hub-layers":                ("hs", "wide", {},                      "typical", {},                   True),
    "hs-3-layers-device-100-bits":    ("hs", "big",  dict(hs_resp_bits=100),  "typical", {},                   True),
    "hs-3-layers-fastest-phy":        ("hs", "big",  {},                      "fastest", {},                   True),
}


@pytest.mark.slow
@pytest.mark.parametrize("case", list(CASES))
def test_127_devices_at_the_legal_worst_case(case, record):
    """All 127 addresses again, but with every hub, cable and device as slow as USB 2.0
    allows and the host as impatient as it allows.  Where a device cannot answer in
    time the host gives up on it (and switches its port off, as a real host does); the
    test counts how many of the 127 still work and which ones do not."""
    root, shape, dk_over, phy, params_over, expect_all = CASES[case]
    farm = Farm()
    dk = dict(WORST[root])
    dk.update(dk_over)
    b = make_bench(root, farm, seed=31, dev_kw=dk, phy_kw=PHY[phy], params=dict(HSFAST, **params_over))
    total = (big_tree if shape == "big" else wide_tree)(b, farm)
    assert total == 127
    b.sim.at(2 * MS, b.dev.plug)
    out = {}

    def go():
        hd = yield from bring_up(b, tolerant=True)
        nodes = verify(b, hd)
        out["working"] = len(nodes)
        out["eps"] = yield from traffic(b, hd, nodes, 1)
        return hd

    hd = b.run(go(), 90000 * MS)
    t = b.dev
    assert not b.phy_errors(), b.phy_errors()[:4]
    assert not b.contention() and b.host.crc_errors == 0
    lost = []
    for f in hd.failed:
        hub = t.find(f["hub"])
        node = hub.func.ports[f["port"]].node
        lost.append((node.kind, t.depth(node), f["speed"]))
    limit = 736 if root == "hs" else 16
    worst = max(x[0] for x in b.host.turnarounds)
    record(case=case, root=root, working=out["working"], of=127, lost=len(lost),
           lost_what=sorted(set(lost)), worst_turnaround_bits=round(worst, 1), limit_bits=limit,
           host_timeouts=b.host.timeouts, phy=phy, endpoints_polled=out["eps"],
           relay_dropped=b.status()["drop_down"] + b.status()["drop_up"])
    assert out["working"] + len(lost) == 127
    if expect_all:
        assert out["working"] == 127 and b.host.timeouts == 0, (out, lost[:5])
        assert worst < limit
    else:
        # the documented limit: only high-speed devices three hubs away are lost
        assert 0 < len(lost) < 127
        assert all(kind == "hs" and depth == 3 for kind, depth, _ in lost), sorted(set(lost))


# ---- how deep can the tree go? ---------------------------------------------------------

@pytest.mark.parametrize("root", ROOTS)
@pytest.mark.parametrize("depth", [1, 2, 3, 4, 5])
def test_hub_depth_against_timeout(root, depth, record):
    """A chain of `depth` hubs behind the relay, each adding the largest delay USB 2.0
    allows a hub and its cable, and at the far end a device that answers as late as it
    is allowed to.  USB allows five hubs between host and device without a relay; this
    measures what the relay leaves of that.  A depth that does not fit is reported as
    such (the test records it; only depth 1 is required to pass)."""
    farm = Farm()
    if root == "hs":
        dk = dict(hs_resp_bits=192, hub_delay_hs_bits=50)        # 36 bits + 4 ns hub, 26 ns cable
    else:
        dk = dict(resp_bits=6.5, hub_delay_fs_ps=70_000)         # 44 ns hub + 26 ns cable
    b = make_bench(root, farm, seed=20 + depth, dev_kw=dk)
    t = b.dev
    hub = b.root
    for _ in range(depth - 1):
        nxt = farm.mk("hub")
        t.plug(hub, 1, nxt)
        hub = nxt
    leaf = farm.mk("hs" if root == "hs" else "fs")
    t.plug(hub, 1, leaf)
    b.sim.at(2 * MS, t.plug)
    out = {}

    def go():
        try:
            hd = yield from bring_up(b)
            nodes = verify(b, hd)
            yield from traffic(b, hd, nodes, 1)
            out["ok"] = True
        except HostError as e:
            out["ok"] = False
            out["why"] = str(e)

    b.run(go(), 3000 * MS)
    limit = 736 if root == "hs" else 16
    worst = max(x[0] for x in b.host.turnarounds)
    record(root=root, depth=depth, fits=out["ok"], worst_turnaround_bits=round(worst, 2),
           limit_bits=limit, host_timeouts=b.host.timeouts, why=out.get("why", ""))
    assert not b.phy_errors()
    if depth == 1:
        # one hub behind the relay is required to work cleanly, well inside the budget
        assert out["ok"] and b.host.timeouts == 0
    if out["ok"]:
        # Deeper chains are best-effort (this test measures how much of USB's five-hub
        # budget the relay leaves).  Where the device still enumerates and runs, every
        # response that DID arrive must be within the spec turnaround (worst < limit); a
        # single transaction that times out and recovers at the very edge of the budget --
        # max-delay hubs plus a maximally-late device plus the two ULPI PHYs -- is the
        # degradation being measured, not a fault, so it is recorded rather than failed.
        assert worst < limit
