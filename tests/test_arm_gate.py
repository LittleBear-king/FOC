"""Unit tests for the static cross-build release gate. No board I/O."""
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "quality"))
from arm_gate import audit_attributes, blocked_symbols

GOOD = """
File: libfoc_bus.a(spsc.c.obj)
  Tag_CPU_arch: v7E-M
  Tag_THUMB_ISA_use: Thumb-2
  Tag_FP_arch: VFPv4-D16
  Tag_ABI_VFP_args: VFP registers
"""

class Gate(unittest.TestCase):
    def test_arm_hard_float_per_member(self):
        self.assertEqual(audit_attributes(GOOD), 1)
        self.assertEqual(audit_attributes(GOOD + GOOD.replace("spsc.c.obj", "other.c.obj")), 2)
        with self.assertRaises(ValueError):
            audit_attributes(GOOD + GOOD.replace("VFP registers", "Base AAPCS"))
        with self.assertRaises(ValueError):
            audit_attributes("")
        with self.assertRaises(ValueError):
            audit_attributes(GOOD.replace("v7E-M", "v6-M"))

    def test_lock_and_heap_rejection(self):
        self.assertEqual(blocked_symbols("         U memcpy\n         U sinf\n         U __aeabi_dmul\n"), [])
        self.assertEqual(blocked_symbols(" U __atomic_load_4\n U malloc\n U printf\n U pthread_mutex_lock\n"),
                         ["__atomic_load_4", "malloc", "printf", "pthread_mutex_lock"])
        self.assertEqual(blocked_symbols(" U _malloc_r\n U __sync_fetch_and_add_4\n"), ["__sync_fetch_and_add_4", "_malloc_r"])

if __name__ == "__main__":
    unittest.main()
