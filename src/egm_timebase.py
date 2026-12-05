"""Controller-clock timebase for ABB EGM Pose, Virtual Controller only.

ABB header.tm is an unsigned millisecond counter, *not* the PC clock.
No PC-time fallback is allowed in the motion generator: if this clock is
unavailable or discontinuous, force operator release/re-arm.
"""
from dataclasses import dataclass
UINT32 = 1 << 32

@dataclass
class Tick:
    dt_s: float
    controller_ms: int | None
    seqno: int | None
    seq_step: int | None
    source: str
    fault: bool = False
    reason: str = ''

class EgmTimebase:
    def __init__(self, max_controller_step_ms=40, max_seq_step=10):
        self.max_step_ms = int(max_controller_step_ms)
        self.max_seq_step = int(max_seq_step)
        self.prev_tm = None
        self.prev_seq = None

    def reset(self):
        self.prev_tm = None
        self.prev_seq = None

    def step(self, header, host_dt_s=None):
        if header is None or not header.HasField('tm') or not header.HasField('seqno'):
            return Tick(0.0, None, None, None, 'ABB_HEADER_MISSING', True, 'missing controller timing')
        tm = int(header.tm)
        seq = int(header.seqno)
        if self.prev_tm is None:
            self.prev_tm, self.prev_seq = tm, seq
            return Tick(0.0, tm, seq, None, 'ABB_INIT')
        dms = (tm - self.prev_tm) % UINT32
        dseq = (seq - self.prev_seq) % UINT32
        self.prev_tm, self.prev_seq = tm, seq
        if dms <= 0 or dms > self.max_step_ms or not (1 <= dseq <= self.max_seq_step):
            return Tick(0.0, tm, seq, dseq, 'ABB_FAULT', True, 'EGM clock/sequence discontinuity')
        # Do not infer dt from host packet arrival or assume 4ms when EGM is
        # configured to another SampleRate. Packet loss raises dt appropriately.
        return Tick(dms / 1000.0, tm, seq, dseq, 'ABB')
