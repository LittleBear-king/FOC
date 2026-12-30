"""Atomic, no-clobber publication of host-side text artifacts (same filesystem)."""
import os
from pathlib import Path
import tempfile

class SafeText:
    def __init__(self, dest):
        self.dest=Path(dest)
        self.partial=self.dest.with_name(self.dest.name+".partial")
        self.stream=None
        self.temp=None

    def __enter__(self):
        for path in (self.dest,self.partial):
            if os.path.lexists(path):
                raise FileExistsError(path)
        self.stream=tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",newline="",
                   dir=self.dest.parent,prefix=".foc-output-",delete=False)
        self.temp=Path(self.stream.name)
        return self

    def publish(self, incomplete=False):
        target=self.partial if incomplete else self.dest
        self.stream.flush()
        os.fsync(self.stream.fileno())
        self.stream.close()
        # Link is atomic and never replaces an existing name (including links).
        # Unsupported filesystems fail closed; do not fall back to overwrite.
        os.link(self.temp,target)
        return target

    def __exit__(self,*exc):
        if self.stream is not None:
            self.stream.close()
        if self.temp is not None:
            self.temp.unlink(missing_ok=True)
