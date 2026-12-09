"""
SENT (SAE J2716) High Level Analyzer for Saleae Logic 2.

Input
-----
Any low-level analyzer that emits a frame on every SENT falling edge on the
SENT channel.  Only frame.start_time is used.  Async Serial on the SENT
channel works at 1 Mbit/s (see README.md for other ticks); so does Simple
Parallel clocked on the falling edge;
frames that start on a rising edge, or several frames per edge, are dropped
by the glitch filter.

Settings
--------
CRC covers    : data nibbles only, or status + data nibbles
CRC type      : 0x03 seed (J2716 APR2016 recommended), 0x05 seed (field
                variant some sensors use), or the J2716 legacy CRC (FEB2008)
Data nibbles  : data nibbles per message (1-8)
Show          : "Messages" - one frame per SENT message (fast)
                "Messages and nibbles" - sync, status, data, CRC and pause
                frames per message (about 10x more frames, slower)
Tick period   : nominal tick in microseconds (3.0 for most sensors)

Algorithm
---------
Consecutive falling edges give intervals.  An interval of 56 ticks +-35 %
(nominal tick) is a sync pulse; the tick is re-measured from every sync and
used for the nibbles of that message (12..27 ticks -> value 0..15).  After
the CRC nibble the next interval is either a sync or a pause pulse.  A
pause pulse that happens to fall in the sync window is corrected by the
real sync that follows it.

Logic 2 can freeze when an HLA returns overlapping frames, so every frame
returned here starts at or after the end of the previous one.  A message is
only reported once its CRC nibble has arrived; partial messages at the end
of a capture are not shown.

NOTE: capture at >= 10 MS/s.  At 500 kS/s the 2 us quantization is 2/3 of
a 3 us tick and many nibbles round to the wrong value.
"""

from saleae.analyzers import HighLevelAnalyzer, AnalyzerFrame, NumberSetting, ChoicesSetting

# SAE J2716 CRC-4 table, polynomial x^4 + x^3 + x^2 + 1: T[x] = 4 shifts of x.
_CRC_LUT = (0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5)
_HEX = "0123456789ABCDEF"

# Choice strings are stored in saved sessions: keep them stable.
# The first choice of each setting is its default.
_COVERS_STATUS = "Status and data nibbles"
_COVERS_DATA = "Data nibbles only"

_CRC_SEED_03 = "0x03 (J2716 APR2016)"
_CRC_SEED_05 = "0x05 (field variant)"     # seed 5, used by some sensors
_CRC_LEGACY = "J2716 legacy (FEB2008)"

_SHOW_MESSAGES = "Messages"
_SHOW_NIBBLES = "Messages and nibbles"

_SYNC_TICKS = 56
_SYNC_TOL = 0.35            # sync window around the nominal tick
_NIBBLE_LO = 11.5           # round(ticks) must be 12..27
_NIBBLE_HI = 27.5
_PAUSE_MAX_TICKS = 768
_GLITCH_TICKS = 8.0         # shorter intervals are extra LLA frames, not SENT edges

_WAIT_SYNC = 0
_IN_MESSAGE = 1
_AFTER_MESSAGE = 2


def crc4(status, data, with_status, seed):
    """J2716 CRC-4 (crc = T[crc ^ nibble]); seed 3 gives the recommended CRC."""
    crc = seed
    if with_status:
        crc = _CRC_LUT[crc ^ status]
    for n in data:
        crc = _CRC_LUT[crc ^ n]
    return crc


def crc4_legacy(status, data, with_status):
    """J2716 legacy CRC-4 (5.4.2.1): seed 0101, crc = T[crc] ^ nibble."""
    crc = 5
    if with_status:
        crc = _CRC_LUT[crc] ^ status
    for n in data:
        crc = _CRC_LUT[crc] ^ n
    return crc


def _hex(values):
    return "".join([_HEX[v] for v in values])


class SentAnalyzer(HighLevelAnalyzer):

    crc_mode = ChoicesSetting(label="CRC covers", choices=(_COVERS_STATUS, _COVERS_DATA))
    crc_seed = ChoicesSetting(label="CRC type", choices=(_CRC_SEED_03, _CRC_SEED_05, _CRC_LEGACY))
    display = ChoicesSetting(label="Show", choices=(_SHOW_MESSAGES, _SHOW_NIBBLES))
    num_nibbles = NumberSetting(label="Data nibbles", min_value=1, max_value=8)
    tick_us = NumberSetting(label="Tick period [us]", min_value=0.5, max_value=100.0)

    result_types = {
        "sent":      {"format": "S={{data.status}} D={{data.data}} CRC={{data.crc}}"},
        "crc_error": {"format": "CRC ERR S={{data.status}} D={{data.data}} CRC={{data.crc}} calc={{data.crc_calc}}"},
        "error":     {"format": "ERR {{data.reason}}"},
        "sync":      {"format": "SYNC {{data.tick_us}}us"},
        "nibble":    {"format": "{{data.field}}={{data.value}}"},
        "bad_crc":   {"format": "CRC={{data.value}} ERR calc={{data.crc_calc}}"},
        "pause":     {"format": "PAUSE {{data.ticks}}"},
    }

    def __init__(self):
        # Settings are read once here: decode() runs for every SENT edge.
        tick_s = float(self.tick_us) * 1e-6
        self._sync_lo = _SYNC_TICKS * tick_s * (1.0 - _SYNC_TOL)
        self._sync_hi = _SYNC_TICKS * tick_s * (1.0 + _SYNC_TOL)
        self._n_data = int(round(float(self.num_nibbles)))
        self._n_total = self._n_data + 2              # status + data + CRC
        self._with_status = self.crc_mode != _COVERS_DATA
        self._legacy = self.crc_seed == _CRC_LEGACY
        self._seed = 5 if self.crc_seed == _CRC_SEED_05 else 3
        self._show_nibbles = self.display == _SHOW_NIBBLES

        self._state = _WAIT_SYNC
        self._prev = None            # last accepted falling edge
        self._gap_s = _GLITCH_TICKS * tick_s
        self._tick_s = tick_s        # measured tick of the current/last message
        self._inv_tick = 1.0 / tick_s
        self._edges = []             # [sync start, sync end, nibble ends...]
        self._values = []            # status, data..., CRC
        self._after_message = False
        self._msg_inv_tick = self._inv_tick  # tick of the last complete message

    # ── Logic 2 callback ─────────────────────────────────────────────────────
    def decode(self, frame: AnalyzerFrame):
        t = frame.start_time
        prev = self._prev
        if prev is None:
            self._prev = t
            return None

        dt = float(t - prev)
        if dt < self._gap_s:
            # Second LLA frame on the same pulse (or rising edge): keep the
            # previous falling edge as the reference.
            return None
        self._prev = t

        if self._state == _IN_MESSAGE:
            ticks = dt * self._inv_tick
            if _NIBBLE_LO <= ticks < _NIBBLE_HI:
                values = self._values
                values.append(int(ticks + 0.5) - 12)
                self._edges.append(t)
                if len(values) == self._n_total:
                    return self._finish_message(t)
                return None
            if self._sync_lo <= dt <= self._sync_hi:
                if self._values:
                    out = self._abort(prev, None, "message cut short by sync")
                elif self._show_nibbles and self._after_message:
                    # The previous "sync" was a pause pulse as long as a sync.
                    # Count it in the previous message's tick.
                    edges = self._edges
                    ticks = float(edges[1] - edges[0]) * self._msg_inv_tick
                    out = AnalyzerFrame("pause", edges[0], edges[1], {"ticks": int(ticks + 0.5)})
                else:
                    out = None
                self._start_message(prev, t, dt, False)
                return out
            if dt > self._sync_hi:
                return self._abort(prev, None, "no edge for %.0f ticks" % ticks)
            return self._abort(prev, t, "interval of %.1f ticks" % ticks)

        if self._sync_lo <= dt <= self._sync_hi:
            self._start_message(prev, t, dt, self._state == _AFTER_MESSAGE)
            return None

        if self._state == _AFTER_MESSAGE:
            self._state = _WAIT_SYNC
            if self._show_nibbles:
                ticks = dt * self._inv_tick
                if ticks < _PAUSE_MAX_TICKS + 0.5:
                    return AnalyzerFrame("pause", prev, t, {"ticks": int(ticks + 0.5)})
        return None

    # ── helpers ──────────────────────────────────────────────────────────────
    def _start_message(self, start, end, dt, after_message):
        self._after_message = after_message   # "sync" may be a pause pulse
        tick_s = dt / _SYNC_TICKS
        self._tick_s = tick_s
        self._inv_tick = 1.0 / tick_s
        self._gap_s = _GLITCH_TICKS * tick_s
        self._edges = [start, end]
        self._values = []
        self._state = _IN_MESSAGE

    def _finish_message(self, end):
        values = self._values
        status = values[0]
        data = values[1:-1]
        crc_rx = values[-1]
        if self._legacy:
            crc_calc = crc4_legacy(status, data, self._with_status)
        else:
            crc_calc = crc4(status, data, self._with_status, self._seed)
        crc_ok = crc_rx == crc_calc
        self._state = _AFTER_MESSAGE
        self._msg_inv_tick = self._inv_tick

        fields = {
            "status": _HEX[status],
            "data": _hex(data),
            "crc": _HEX[crc_rx],
            "tick_us": round(self._tick_s * 1e6, 3),
        }
        if not crc_ok:
            fields["crc_calc"] = _HEX[crc_calc]

        if not self._show_nibbles:
            return AnalyzerFrame("sent" if crc_ok else "crc_error", self._edges[0], end, fields)

        out = self._nibble_frames(len(values) - 1)
        last = self._edges[-2]
        if crc_ok:
            out.append(AnalyzerFrame("nibble", last, end, {"field": "CRC", "value": _HEX[crc_rx]}))
        else:
            out.append(AnalyzerFrame("bad_crc", last, end, {"field": "CRC", "value": _HEX[crc_rx],
                                                            "crc_calc": _HEX[crc_calc]}))
        # The sync frame carries the whole message for the data table.
        out[0].data.update(fields)
        return out

    def _nibble_frames(self, count):
        """Frames for the sync and the first `count` nibbles of the message."""
        edges = self._edges
        values = self._values
        out = [AnalyzerFrame("sync", edges[0], edges[1],
                             {"tick_us": round(self._tick_s * 1e6, 3)})]
        n_data = self._n_data
        for i in range(count):
            if i == 0:
                name = "S"
            elif i <= n_data:
                name = "D%d" % i
            else:
                name = "CRC"
            out.append(AnalyzerFrame("nibble", edges[i + 1], edges[i + 2],
                                     {"field": name, "value": _HEX[values[i]]}))
        return out

    def _abort(self, prev, bad_end, reason):
        """Drop the current message and report why, without overlapping
        anything already returned.  The error covers the message so far and
        the bad interval prev..bad_end; pass bad_end=None to leave the bad
        interval out (a new sync or a long idle line)."""
        self._state = _WAIT_SYNC
        if not self._show_nibbles:
            end = prev if bad_end is None else bad_end
            return AnalyzerFrame("error", self._edges[0], end, {"reason": reason})
        out = self._nibble_frames(len(self._values))
        if bad_end is None:
            out[-1].data["error"] = reason
        else:
            out.append(AnalyzerFrame("error", prev, bad_end, {"reason": reason}))
        return out
