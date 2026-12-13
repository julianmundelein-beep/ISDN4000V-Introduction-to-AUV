"""Glaettet eine Zielposition und ueberbrueckt kurze Aussetzer der Erkennung."""


class SmoothedTarget:
    def __init__(self, alpha: float = 0.5, hold_frames: int = 8) -> None:
        self.alpha = alpha
        self.hold = hold_frames
        self.state = None  # (x, y, r)
        self.missing = 0

    def update(self, meas):
        """meas = (x, y, r) oder None. Gibt (x, y, r, sicher) oder None zurueck."""
        if meas is not None:
            if self.state is None or self.missing > self.hold:
                self.state = tuple(float(v) for v in meas)
            else:
                self.state = tuple(self.alpha * m + (1 - self.alpha) * s for m, s in zip(meas, self.state))
            self.missing = 0
            return (*self.state, True)
        self.missing += 1
        if self.state is not None and self.missing <= self.hold:
            return (*self.state, False)  # kurz verloren: letzte Position halten
        self.state = None
        return None
