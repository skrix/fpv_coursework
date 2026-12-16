from typing import Hashable


class StateTimer:

    def __init__(self) -> None:
        self._state: Hashable | None = None
        self._entered_s = 0.0

    def update(self, state: Hashable, now_s: float) -> None:
        if state != self._state:
            self._state = state
            self._entered_s = now_s

    def elapsed_s(self, now_s: float) -> float:
        return now_s - self._entered_s
