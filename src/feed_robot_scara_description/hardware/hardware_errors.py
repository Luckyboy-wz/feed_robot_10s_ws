"""Stable error codes used by the safe hardware backend."""


class HardwareError(RuntimeError):
    """A hardware backend error with a machine-readable code."""

    def __init__(self, code: str, detail: str = ""):
        self.code = code
        self.detail = detail
        super().__init__(f"{code}{': ' + detail if detail else ''}")


def require(condition: bool, code: str, detail: str = "") -> None:
    if not condition:
        raise HardwareError(code, detail)
