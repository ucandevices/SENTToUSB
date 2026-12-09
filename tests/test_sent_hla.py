"""
Offline tests and benchmark for the Logic 2 SENT HLA (../SENT.py).

Logic 2's `saleae.analyzers` module needs the app's embedded Cython timing
module, so it is replaced here by a small stub with the same behaviour:
settings are set on the instance before __init__, times are objects whose
difference converts to seconds with float().

    python -m pytest tests/test_sent_hla.py -q  # tests
    python tests/test_sent_hla.py [old_SENT.py] # tests + speed benchmark
"""

import importlib.util
import os
import random
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


# ── stub of saleae.analyzers ────────────────────────────────────────────────
class _Setting:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class _Meta(type):
    def __call__(cls, settings):
        obj = cls.__new__(cls)
        for name, value in settings.items():
            setattr(obj, name, value)
        obj.__init__()
        return obj


class HighLevelAnalyzer(metaclass=_Meta):
    pass


class AnalyzerFrame:
    def __init__(self, type, start_time, end_time, data=None):
        self.type = type
        self.start_time = start_time
        self.end_time = end_time
        self.data = data


class Delta:
    __slots__ = ("ps",)

    def __init__(self, ps):
        self.ps = ps

    def __float__(self):
        return self.ps * 1e-12


class GraphTime:
    """Absolute time in integer picoseconds, like Logic's GraphTime."""
    __slots__ = ("ps",)

    def __init__(self, ps):
        self.ps = ps

    def __sub__(self, other):
        return Delta(self.ps - other.ps)

    def __lt__(self, other):
        return self.ps < other.ps

    def __le__(self, other):
        return self.ps <= other.ps

    def __repr__(self):
        return "%.3fus" % (self.ps * 1e-6)


def _install_stub():
    saleae = types.ModuleType("saleae")
    analyzers = types.ModuleType("saleae.analyzers")
    analyzers.HighLevelAnalyzer = HighLevelAnalyzer
    analyzers.AnalyzerFrame = AnalyzerFrame
    analyzers.NumberSetting = _Setting
    analyzers.ChoicesSetting = _Setting
    saleae.analyzers = analyzers
    sys.modules["saleae"] = saleae
    sys.modules["saleae.analyzers"] = analyzers


def load_hla(path=os.path.join(ROOT, "SENT.py"), name="sent_hla"):
    _install_stub()
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ── reference CRC: bitwise port of implementation/sent_crc.c ────────────────
def _crc4_step(crc):
    for _ in range(4):
        crc = ((crc << 1) ^ 0x0D) if crc & 0x08 else (crc << 1)
        crc &= 0x0F
    return crc


def ref_crc(status, data, with_status, kind):
    if kind == "legacy":
        crc = 5
        if with_status:
            crc = _crc4_step(crc) ^ status
        for n in data:
            crc = _crc4_step(crc) ^ n
        return crc
    crc = 3 if kind == "seed3" else 5
    if with_status:
        crc = _crc4_step(crc ^ status)
    for n in data:
        crc = _crc4_step(crc ^ n)
    return crc


SEED_CHOICE = {"seed3": "0x03 (J2716 APR2016)", "seed5": "0x05 (field variant)",
               "legacy": "J2716 legacy (FEB2008)"}
COVERS = {True: "Status and data nibbles", False: "Data nibbles only"}


# ── SENT signal generator ───────────────────────────────────────────────────
def make_messages(count, n_data, rng, with_status=False, kind="seed3", bad_crc_every=0):
    msgs = []
    for i in range(count):
        status = rng.randrange(16)
        data = [rng.randrange(16) for _ in range(n_data)]
        crc = ref_crc(status, data, with_status, kind)
        if bad_crc_every and i % bad_crc_every == bad_crc_every - 1:
            crc ^= 0x5
        msgs.append((status, data, crc))
    return msgs


def falling_edges(msgs, tick_us=3.0, pause_ticks=None, jitter_ticks=0.0,
                  sample_rate=24e6, rng=None, tick_drift=0.0):
    """Falling-edge times (ps, quantized to the sample clock) for messages.
    pause_ticks: None, an int, or a callable(i) -> ticks or None."""
    rng = rng or random.Random(1)
    sample_ps = 1e12 / sample_rate
    t_us = 37.0
    edges = []

    def emit():
        edges.append(int(round(t_us * 1e6 / sample_ps)) * sample_ps)

    emit()
    for i, (status, data, crc) in enumerate(msgs):
        tick = tick_us * (1.0 + tick_drift * ((i % 7) - 3) / 3.0)
        intervals = [56, 12 + status] + [12 + d for d in data] + [12 + crc]
        p = pause_ticks(i) if callable(pause_ticks) else pause_ticks
        if p:
            intervals.append(p)
        for ticks in intervals:
            j = rng.uniform(-jitter_ticks, jitter_ticks) if jitter_ticks else 0.0
            t_us += (ticks + j) * tick
            emit()
    return [int(e) for e in edges]


def lla_frames(edges_ps, tick_us=3.0, low_ticks=5, extra="none", rng=None):
    """LLA frame start times.  extra='rising' adds an Async-Serial style frame
    on each rising edge, 'dupes' sometimes repeats a frame on the same edge."""
    rng = rng or random.Random(2)
    out = []
    low_ps = int(low_ticks * tick_us * 1e6)
    for e in edges_ps:
        out.append(e)
        if extra == "rising":
            out.append(e + low_ps)
        elif extra == "dupes" and rng.random() < 0.3:
            out.append(e + int(rng.uniform(0.2, 2.0) * tick_us * 1e6))
    return out


def run(mod, starts_ps, **settings):
    cfg = {"tick_us": 3.0, "num_nibbles": 6, "crc_mode": COVERS[False],
           "crc_seed": SEED_CHOICE["seed3"], "display": "Messages"}
    cfg.update(settings)
    hla = mod.SentAnalyzer(cfg)
    frames = []
    for s in starts_ps:
        t = GraphTime(s)
        r = hla.decode(AnalyzerFrame("data", t, GraphTime(s + 1000)))
        if r is None:
            continue
        if isinstance(r, list):
            frames.extend(r)
        else:
            frames.append(r)
    return frames


def check_no_overlap(frames):
    last_end = None
    for f in frames:
        assert f.start_time.ps < f.end_time.ps, ("empty/reversed frame", f.type, f.data)
        if last_end is not None:
            assert f.start_time.ps >= last_end, ("overlap", f.type, f.data)
        last_end = f.end_time.ps


def messages_of(frames):
    out = []
    for f in frames:
        # "Messages": one sent/crc_error frame per message.
        # "Messages and nibbles": the sync frame carries the message.
        if f.type in ("sent", "crc_error", "sync") and "data" in f.data:
            out.append((int(f.data["status"], 16),
                        [int(c, 16) for c in f.data["data"]],
                        int(f.data["crc"], 16), "crc_calc" not in f.data))
    return out


# ── tests ───────────────────────────────────────────────────────────────────
mod = load_hla()


def test_crc_table_matches_bitwise():
    for x in range(16):
        assert mod._CRC_LUT[x] == _crc4_step(x)


def test_crc_variants_match_firmware():
    rng = random.Random(5)
    for _ in range(500):
        st = rng.randrange(16)
        data = [rng.randrange(16) for _ in range(rng.randint(1, 8))]
        for ws in (False, True):
            assert mod.crc4(st, data, ws, 3) == ref_crc(st, data, ws, "seed3")
            assert mod.crc4(st, data, ws, 5) == ref_crc(st, data, ws, "seed5")
            assert mod.crc4_legacy(st, data, ws) == ref_crc(st, data, ws, "legacy")


def _roundtrip(n_data=6, with_status=False, kind="seed3", pause=None, extra="none",
               jitter=0.0, drift=0.0, tick=3.0, sample_rate=24e6, display="Messages",
               bad_every=0, count=300):
    rng = random.Random(n_data * 100 + len(kind))
    msgs = make_messages(count, n_data, rng, with_status, kind, bad_every)
    edges = falling_edges(msgs, tick, pause, jitter, sample_rate, rng, drift)
    starts = lla_frames(edges, tick, extra=extra)
    frames = run(mod, starts, tick_us=tick, num_nibbles=n_data,
                 crc_mode=COVERS[with_status],
                 crc_seed=SEED_CHOICE[kind], display=display)
    check_no_overlap(frames)
    got = messages_of(frames)
    want = [(s, d, c, not bad_every or i % bad_every != bad_every - 1)
            for i, (s, d, c) in enumerate(msgs)]
    return got, want, frames


def test_default_crc_covers_status_and_data():
    """Logic uses the first choice as the default: CRC over status + data."""
    assert mod.SentAnalyzer.crc_mode.kwargs["choices"][0] == COVERS[True]
    for setting in ("crc_mode", "crc_seed", "display"):
        for choice in getattr(mod.SentAnalyzer, setting).kwargs["choices"]:
            assert choice in COVERS.values() or choice in SEED_CHOICE.values() \
                or choice in ("Messages", "Messages and nibbles"), choice


def test_clean_no_pause():
    got, want, frames = _roundtrip()
    assert got == want
    assert all(f.type == "sent" for f in frames)


def test_all_formats_and_crc_types():
    for n in range(1, 9):
        for ws in (False, True):
            for kind in ("seed3", "seed5", "legacy"):
                got, want, _ = _roundtrip(n, ws, kind, count=40)
                assert got == want, (n, ws, kind)


def test_pause_pulses_all_lengths():
    # Pause pulses from 12 to 768 ticks, including ones that look like a sync.
    for p in (12, 20, 27, 30, 40, 56, 70, 75, 100, 300, 768):
        got, want, frames = _roundtrip(pause=p, count=60)
        assert got == want, p
        assert not [f for f in frames if f.type == "error"], p


def test_variable_pause_constant_frame_length():
    got, want, _ = _roundtrip(pause=lambda i: 12 + (i * 37) % 300)
    assert got == want


def test_async_serial_extra_frames():
    for extra in ("rising", "dupes"):
        got, want, _ = _roundtrip(extra=extra, pause=40)
        assert got == want, extra


def test_jitter_and_tick_drift():
    got, want, _ = _roundtrip(jitter=0.3, drift=0.2, pause=25)
    assert got == want


def test_other_tick():
    got, want, _ = _roundtrip(tick=1.5, pause=30, extra="rising")
    assert got == want


def test_crc_errors_reported():
    got, want, frames = _roundtrip(bad_every=5)
    assert got == want
    bad = [f for f in frames if f.type == "crc_error"]
    assert len(bad) == 60 and all("crc_calc" in f.data for f in bad)


def test_nibble_view():
    got, want, frames = _roundtrip(display="Messages and nibbles", pause=40, bad_every=7, count=50)
    assert len([f for f in frames if f.type == "sync"]) == 50
    assert got == want      # read from the sync frames
    per_msg = [f for f in frames if f.type in ("nibble", "bad_crc")]
    assert len(per_msg) == 50 * 8
    # 40-tick pauses look like a sync; each is reported once the real sync
    # follows, so the pause after the last message is not shown
    pauses = [f for f in frames if f.type == "pause"]
    assert len(pauses) == 49 and all(f.data["ticks"] == 40 for f in pauses)
    got, _, frames = _roundtrip(display="Messages and nibbles", pause=200, count=20)
    assert [f.data["ticks"] for f in frames if f.type == "pause"] == [200] * 20


def test_noise_and_truncation_never_overlap():
    rng = random.Random(9)
    for display in ("Messages", "Messages and nibbles"):
        msgs = make_messages(400, 6, rng)
        edges = falling_edges(msgs, pause_ticks=lambda i: rng.choice([None, 20, 50, 200]), rng=rng)
        # cut random edges out and add random ones
        kept = [e for e in edges if rng.random() > 0.01]
        removed = len(edges) - len(kept)
        edges = sorted(kept + [rng.randrange(kept[0], kept[-1]) for _ in range(200)])
        frames = run(mod, edges, display=display)
        check_no_overlap(frames)
        # each bad edge costs at most the message it hits and the next one
        assert len(messages_of(frames)) >= 400 - 2 * (200 + removed)
        assert len([m for m in messages_of(frames) if m[3]]) > 200
        assert [f for f in frames if f.type == "error"]


def test_wrong_tick_setting_tolerated():
    # 25 % off the real tick still finds the sync.
    rng = random.Random(3)
    msgs = make_messages(100, 6, rng)
    edges = falling_edges(msgs, tick_us=3.75, pause_ticks=30)
    frames = run(mod, edges, tick_us=3.0)
    assert [m[:3] for m in messages_of(frames)] == msgs


def test_low_sample_rate_capture_csv():
    """digital.csv: real MLX90377 capture at 500 kS/s (rounding errors are
    expected there, see test_sent_csv.py).  Frames must still decode and
    never overlap."""
    path = os.path.join(HERE, "digital.csv")
    if not os.path.exists(path):
        return  # optional real capture, not part of this repo
    edges = []
    prev = None
    with open(path) as f:
        next(f)
        for line in f:
            ts, v = line.split(",")
            v = int(v)
            if prev == 1 and v == 0:
                edges.append(int(round(float(ts) * 1e12)))
            prev = v
    frames = run(mod, edges)
    check_no_overlap(frames)
    good = len([f for f in frames if f.type == "sent"])
    assert good > 0


# ── benchmark ───────────────────────────────────────────────────────────────
def _bench(m, starts, **settings):
    cfg = {"tick_us": 3.0, "num_nibbles": 6, "crc_mode": COVERS[False],
           "crc_seed": SEED_CHOICE["seed3"], "display": "Messages"}
    cfg.update(settings)
    hla = m.SentAnalyzer(cfg)
    inputs = [AnalyzerFrame("data", GraphTime(s), GraphTime(s + 1000)) for s in starts]
    n_out = 0
    t0 = time.perf_counter()
    for fr in inputs:
        r = hla.decode(fr)
        if r is not None:
            n_out += len(r) if isinstance(r, list) else 1
    return time.perf_counter() - t0, n_out


def main(argv):
    import inspect
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and inspect.isfunction(fn):
            try:
                fn()
                print("PASS", name)
            except AssertionError as e:
                failed += 1
                print("FAIL", name, e)
    rng = random.Random(11)
    msgs = make_messages(20000, 6, rng)
    edges = falling_edges(msgs, pause_ticks=40, rng=rng)
    starts = lla_frames(edges, extra="rising")
    print("\nbenchmark: %d SENT messages, %d LLA frames (Async Serial style)" % (len(msgs), len(starts)))
    dt, n = _bench(mod, starts)
    print("  new, Messages            : %6.1f ms  %6d frames out" % (dt * 1e3, n))
    dt, n = _bench(mod, starts, display="Messages and nibbles")
    print("  new, Messages and nibbles: %6.1f ms  %6d frames out" % (dt * 1e3, n))
    if len(argv) > 1:
        old = load_hla(argv[1], "old_sent")
        dt, n = _bench(old, starts, crc_seed=SEED_CHOICE["seed3"])
        print("  old                      : %6.1f ms  %6d frames out" % (dt * 1e3, n))
        frames = run(old, starts)
        try:
            check_no_overlap(frames)
            print("  old output: no overlap")
        except AssertionError as e:
            print("  old output: OVERLAP/ORDER problem ->", e.args[0][:2])
        got = len([f for f in frames if f.type == "frame"])
        print("  old decoded %d of %d messages with a 40-tick pause pulse" % (got, len(msgs)))
        got_new = len(messages_of(run(mod, starts)))
        print("  new decoded %d of %d" % (got_new, len(msgs)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
