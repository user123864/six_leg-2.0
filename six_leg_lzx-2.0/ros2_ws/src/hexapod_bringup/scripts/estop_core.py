"""Immediate stop on bad input; debounced release on explicitly configured input."""
import re
from pathlib import Path

class ReleaseGate:
    def __init__(self,released_level=None):
        if released_level not in (None,0,1):raise ValueError("Explicit released level must be 0 or 1")
        self.released_level=released_level;self.count=0
    def update(self,value,valid):
        if self.released_level is None or not valid or value!=self.released_level:
            self.count=0;return True
        self.count+=1
        return self.count<5

def read_gpio(path):
    if not re.fullmatch(r"/sys/class/gpio/gpio[0-9]+/value",path):return None,"unconfigured_or_invalid_gpio_path"
    try:
        source=Path(path)
        if (source.parent/"direction").read_text().strip()!="in":return None,"gpio_not_input"
        value=source.read_text().strip()
        if value not in ("0","1"):return None,"invalid_gpio_value"
        return int(value),None
    except OSError:return None,"gpio_read_failed"
