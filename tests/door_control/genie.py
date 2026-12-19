"""A single-button opener that stops on a press while moving (a Genie screw drive), driven by the
harness tx pin, for dry contact tests with toggle behavior "stop"/"stop".

A press stops a moving door; on a stopped door it moves the door opposite to its last direction;
at a limit it moves the door away. The limit switches report the ends. With shared_beam, a press
holds the line that also carries the beam signal, so obstruction_loop() reads a beam break while
the press is held, as on a ratgdo32 with the safety beams on its push button pass-through.
"""

from __future__ import annotations

from .door import Door

PRESS_MS = 500


class Genie:
    def __init__(
        self,
        d: Door,
        travel_ms: int = 10000,
        at: str = "CLOSED",
        shared_beam: bool = False,
    ) -> None:
        self.d = d
        self.travel_ms = travel_ms
        self.shared_beam = shared_beam
        self.pos = 0.0 if at == "CLOSED" else 1.0
        self.motion = 0  # +1 opening, -1 closing
        self.last = -1 if at == "CLOSED" else 1
        self.held_until = -1
        self.seen = len(d.since(0))
        self.presses: list[int] = []
        if at == "CLOSED":
            d.close_limit(True)
        else:
            d.open_limit(True)

    def _press(self) -> None:
        self.presses.append(self.d.now)
        self.held_until = self.d.now + PRESS_MS
        if self.motion:
            self.motion = 0
        elif self.pos <= 0.0:
            self.motion = 1
            self.d.close_limit(False)
        elif self.pos >= 1.0:
            self.motion = -1
            self.d.open_limit(False)
        else:
            self.motion = -self.last
        if self.motion:
            self.last = self.motion

    def run(self, ms: int, step: int = 20) -> Genie:
        for _ in range(ms // step):
            self.d.wait(step)
            events = self.d.since(0)
            for e in events[self.seen :]:
                if e.kind == "pin" and e.text == "tx 1":
                    self._press()
            self.seen = len(events)
            if (
                self.shared_beam
                and self.d.now <= self.held_until
                and self.d.state == "CLOSING"
            ):
                self.d.obstructed()
            if self.motion:
                self.pos += self.motion * step / self.travel_ms
                if self.pos >= 1.0:
                    self.pos, self.motion = 1.0, 0
                    self.d.open_limit(True)
                elif self.pos <= 0.0:
                    self.pos, self.motion = 0.0, 0
                    self.d.close_limit(True)
        return self

    @property
    def physical(self) -> str:
        if self.motion:
            return "OPENING" if self.motion > 0 else "CLOSING"
        if self.pos >= 1.0:
            return "OPEN"
        if self.pos <= 0.0:
            return "CLOSED"
        return "STOPPED"
