#!/usr/bin/env python
"""Unit tests of the pure helpers of scripts/numato_ros.py (no ROS master needed)."""
import imp
import os
import random
import unittest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts',
                      'numato_ros.py')
numato = imp.load_source('numato_ros_node', SCRIPT)


class ReferenceDebouncer(object):
    """Per pin reference: a pin takes a level once the last `samples` readings agree."""

    def __init__(self, samples, initial):
        self.samples = samples
        self.history = []
        self.state = initial

    def update(self, raw):
        self.history = (self.history + [raw])[-self.samples:]
        if len(self.history) == self.samples:
            for pin in range(numato.NUM_PINS):
                bits = set((s >> pin) & 1 for s in self.history)
                if len(bits) == 1:
                    if bits.pop():
                        self.state |= 1 << pin
                    else:
                        self.state &= ~(1 << pin)
        return self.state


class TestHelpers(unittest.TestCase):

    def test_pin_to_index(self):
        self.assertEqual(numato.pin_to_index(0), '0')
        self.assertEqual(numato.pin_to_index(9), '9')
        self.assertEqual(numato.pin_to_index(10), 'A')
        self.assertEqual(numato.pin_to_index(31), 'V')

    def test_parse_pin(self):
        self.assertEqual(numato.parse_pin(0, 'p'), 0)
        self.assertEqual(numato.parse_pin(31, 'p'), 31)
        for bad in (-1, 32, '5', 5.0, True, None):
            self.assertRaises(ValueError, numato.parse_pin, bad, 'p')

    def test_parse_logic(self):
        self.assertFalse(numato.parse_logic('Normal', 'x'))
        self.assertTrue(numato.parse_logic('Inverted', 'x'))
        for bad in ('normal', 'inverted', '', None, True):
            self.assertRaises(ValueError, numato.parse_logic, bad, 'x')

    def test_debounce_samples_matches_v105(self):
        for rate in (5.0, 10.0, 20.0, 30.0, 50.0):
            for dt in (0.01, 0.05, 0.06, 0.1, 0.2):
                v105_cycles = int(numato.ceil(max(1, rate * dt)))
                self.assertEqual(numato.debounce_samples(rate, dt), v105_cycles + 1)
        self.assertEqual(numato.debounce_samples(30.0, 0.06), 3)   # robot configuration
        self.assertEqual(numato.debounce_samples(30.0, 0.0), 1)

    def test_parse_readall(self):
        p = numato.parse_readall
        self.assertEqual(p('gpio readall\n\r0000f00a\n\r>'), 0xf00a)
        self.assertEqual(p('gpio readall\n\rFFFFFFFF\n\r>'), 0xffffffff)
        self.assertEqual(p('old junk\n\r>gpio readall\n\r00000001\n\r>'), 1)   # late bytes
        self.assertIsNone(p('gpio readall\n\rzzzzzzzz\n\r>'))
        self.assertIsNone(p('gpio readall\n\r0001\n\r>'))
        self.assertIsNone(p('gpio readall\n\r000000001\n\r>'))
        self.assertIsNone(p('gpio readall\n\r00000001\n\r'))
        self.assertIsNone(p('gpio xyz\n\r00000001\n\r>'))
        self.assertIsNone(p(''))


class TestDebouncer(unittest.TestCase):

    def test_no_debounce(self):
        d = numato.Debouncer(1)
        for raw in (0, 5, 0xffffffff, 3):
            self.assertEqual(d.update(raw), raw)

    def test_glitch_filtered_and_change_accepted(self):
        d = numato.Debouncer(3)
        for _ in range(3):
            d.update(0)
        self.assertTrue(d.settled)
        self.assertEqual(d.update(1), 0)
        self.assertEqual(d.update(1), 0)
        self.assertEqual(d.update(0), 0)    # 2 sample glitch filtered
        d.update(1)
        d.update(1)
        self.assertEqual(d.update(1), 1)    # third equal sample accepted

    def test_reset(self):
        d = numato.Debouncer(3)
        for _ in range(4):
            d.update(7)
        d.reset()
        self.assertFalse(d.settled)
        self.assertEqual(d.update(1), 1)    # first sample seeds the state

    def test_matches_reference(self):
        rng = random.Random(1234)
        for samples in (1, 2, 3, 5):
            d = numato.Debouncer(samples)
            first = rng.getrandbits(32)
            d.update(first)
            ref = ReferenceDebouncer(samples, first)
            ref.update(first)
            raw = first
            for _ in range(2000):
                # few pins flip per sample so that both short and long levels occur
                for _ in range(rng.randint(0, 3)):
                    raw ^= 1 << rng.randint(0, 31)
                self.assertEqual(d.update(raw), ref.update(raw))


if __name__ == '__main__':
    import rosunit
    rosunit.unitrun('numato_ros', 'numato_unit', TestHelpers)
    rosunit.unitrun('numato_ros', 'numato_unit_debouncer', TestDebouncer)
