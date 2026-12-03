#!/usr/bin/env python
"""Integration tests of the numato_ros driver node against a fake Numato device on a pty.

The node under test is started by numato_integration.test with test/config/test_io.yaml.
Tests share the node and run in name order; every test leaves the device plugged and healthy.
"""
import threading
import time
import unittest

import rospy
import rostest
from std_msgs.msg import Bool
from ikh_ros_msgs.msg import Labjack_dout, Bumper_v2

from fake_numato import FakeNumato

PKG = 'numato_ros'

# Pins of test/config/test_io.yaml
CHARGING = 12   # Normal
RAIN = 7        # Inverted
BUZZER = 31     # output, Normal
INV_OUT = 29    # output, Inverted
PULL_UP = 6     # constant, set
FRONT = {'high_bumper_center': 16, 'low_bumper_right': 18, 'low_bumper_left': 20,
         'low_bumper_center': 17, 'high_bumper_right': 19, 'high_bumper_left': 21,
         'bumper_state': 22}
REAR = {'low_bumper_right': 13, 'low_bumper_left': 14}  # Inverted

INPUT_TOPICS = [('charging_limit_switch', Labjack_dout), ('rain_sensor', Labjack_dout),
                ('bumper', Bumper_v2), ('rear_bumper', Bumper_v2)]


class Recorder(object):
    """Records (receive time, msg) of a topic."""

    def __init__(self, topic, msg_type):
        self.lock = threading.Lock()
        self.msgs = []
        self.sub = rospy.Subscriber(topic, msg_type, self._cb, queue_size=100)

    def _cb(self, msg):
        with self.lock:
            self.msgs.append((time.time(), msg))

    def clear(self):
        with self.lock:
            del self.msgs[:]

    def since(self, t):
        with self.lock:
            return [m for (rt, m) in self.msgs if rt >= t]

    def last(self):
        with self.lock:
            return self.msgs[-1][1] if self.msgs else None


def wait_for(predicate, timeout, period=0.01):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return predicate()


class TestNumatoDriver(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rospy.init_node('numato_integration_test')
        cls.port = rospy.get_param('~port')
        cls.dev = FakeNumato(cls.port)
        cls.state = Recorder('numato_ros/serial_port_state', Bool)
        cls.inputs = dict((t, Recorder(t, m)) for (t, m) in INPUT_TOPICS)
        cls.buzzer_pub = rospy.Publisher('buzzer', Bool, queue_size=10)
        cls.inv_pub = rospy.Publisher('inverted_output', Bool, queue_size=10)
        cls.plugged = False

    @classmethod
    def tearDownClass(cls):
        if cls.plugged:
            cls.dev.unplug()

    # ------------------------------------------------------------- helpers
    def plug(self):
        self.dev.plug()
        type(self).plugged = True

    def unplug(self):
        self.dev.unplug()
        type(self).plugged = False

    def state_is(self, value):
        last = self.state.last()
        return last is not None and last.data == value

    def wait_state(self, value, timeout):
        return wait_for(lambda: self.state_is(value), timeout)

    def input_msgs_since(self, t):
        return sum(len(r.since(t)) for r in self.inputs.values())

    def wait_subscribers(self, pub, timeout=5.0):
        return wait_for(lambda: pub.get_num_connections() > 0, timeout)

    def setUp(self):
        if self._testMethodName != 'test_01_no_publish_without_device':
            if not self.plugged:
                self.plug()
            self.dev.set_fault(FakeNumato.OK)
            self.assertTrue(self.wait_state(True, 10.0), 'driver did not report valid data')

    # ------------------------------------------------------------- tests
    def test_01_no_publish_without_device(self):
        """No device: serial_port_state is False and no input is published."""
        self.assertTrue(self.wait_state(False, 5.0), 'serial_port_state is not False')
        t0 = time.time()
        time.sleep(1.5)
        self.assertEqual(self.input_msgs_since(t0), 0, 'inputs published without a device')
        self.assertTrue(self.state_is(False))

    def test_02_inputs_reflect_device(self):
        """Pin states and logic inversion end up in the published messages."""
        dev = self.dev
        with dev.lock:
            dev.pins = 0
        for pin in (CHARGING, RAIN, FRONT['high_bumper_center'], FRONT['low_bumper_left'],
                    REAR['low_bumper_left']):
            dev.set_pin(pin, True)
        t0 = time.time()

        def updated():
            c = self.inputs['charging_limit_switch'].since(t0)
            r = self.inputs['rain_sensor'].since(t0)
            f = self.inputs['bumper'].since(t0)
            b = self.inputs['rear_bumper'].since(t0)
            return (c and c[-1].state and r and not r[-1].state and f and
                    f[-1].high_bumper_center and b and not b[-1].low_bumper_left)
        self.assertTrue(wait_for(updated, 3.0), 'inputs did not follow the device')
        time.sleep(0.3)
        front = self.inputs['bumper'].last()
        self.assertTrue(front.high_bumper_center)
        self.assertTrue(front.low_bumper_left)
        for field in ('low_bumper_center', 'low_bumper_right', 'high_bumper_right',
                      'high_bumper_left', 'bumper_state'):
            self.assertFalse(getattr(front, field), field)
        self.assertEqual(front.header.frame_id, 'bumper')
        rear = self.inputs['rear_bumper'].last()
        self.assertTrue(rear.low_bumper_right)        # pin 13 low, inverted
        self.assertFalse(rear.low_bumper_left)        # pin 14 high, inverted
        self.assertFalse(rear.high_bumper_center)     # unmapped fields stay False
        self.assertEqual(self.inputs['charging_limit_switch'].last().header.frame_id,
                         'charging_limit_switch')

    def test_03_constant_written(self):
        """Constants are written once connected."""
        self.assertTrue(wait_for(lambda: ('set', PULL_UP) in self.dev.output_commands(), 2.0),
                        self.dev.output_commands())

    def test_04_outputs(self):
        """Output topics are written with the right command, pin letter and logic."""
        self.assertTrue(self.wait_subscribers(self.buzzer_pub))
        self.assertTrue(self.wait_subscribers(self.inv_pub))
        self.dev.clear_commands()
        self.buzzer_pub.publish(Bool(True))
        self.inv_pub.publish(Bool(True))
        self.assertTrue(wait_for(lambda: ('set', BUZZER) in self.dev.output_commands() and
                                 ('clear', INV_OUT) in self.dev.output_commands(), 2.0),
                        self.dev.get_commands())
        self.assertIn('gpio set V', self.dev.get_commands())
        self.dev.clear_commands()
        self.buzzer_pub.publish(Bool(False))
        self.assertTrue(wait_for(lambda: ('clear', BUZZER) in self.dev.output_commands(), 2.0))

    def test_05_debounce(self):
        """Glitches shorter than the debounce window are filtered, real changes are not."""
        self.dev.set_pin(CHARGING, True)
        rec = self.inputs['charging_limit_switch']
        self.assertTrue(wait_for(lambda: rec.last() is not None and rec.last().state, 2.0))
        with self.dev.lock:
            glitch = self.dev.pins & ~(1 << CHARGING)
        t0 = time.time()
        # poll_rate 30 Hz, debounce 0.06 s -> 3 equal samples needed; 2 samples are filtered
        self.dev.add_glitch(glitch)
        self.dev.add_glitch(glitch)
        time.sleep(1.0)
        self.assertTrue(all(m.state for m in rec.since(t0)), 'glitch was not filtered')
        self.dev.set_pin(CHARGING, False)
        t1 = time.time()
        self.assertTrue(wait_for(lambda: any(not m.state for m in rec.since(t1)), 1.0),
                        'stable change was not published')
        self.dev.set_pin(CHARGING, True)

    def _check_fault(self, fault):
        """A persistent fault drops serial_port_state, stops inputs and recovers."""
        self.dev.set_fault(fault)
        self.assertTrue(self.wait_state(False, 3.0),
                        'serial_port_state still True with fault %s' % fault)
        t0 = time.time() + 0.1
        time.sleep(1.0)
        self.assertEqual(self.input_msgs_since(t0), 0,
                         'inputs published during fault %s' % fault)
        self.dev.set_fault(FakeNumato.OK)
        self.assertTrue(self.wait_state(True, 5.0), 'no recovery after fault %s' % fault)
        t1 = time.time()
        self.assertTrue(wait_for(lambda: self.input_msgs_since(t1) > 0, 2.0),
                        'inputs not resumed after fault %s' % fault)

    def test_06_fault_garbage(self):
        self._check_fault(FakeNumato.GARBAGE)

    def test_07_fault_silent(self):
        self._check_fault(FakeNumato.SILENT)

    def test_08_fault_bad_echo(self):
        self._check_fault(FakeNumato.BAD_ECHO)

    def test_09_fault_short(self):
        self._check_fault(FakeNumato.SHORT)

    def test_10_fault_no_prompt(self):
        self._check_fault(FakeNumato.NO_PROMPT)

    def test_11_unplug_replug(self):
        """Unplug drops the state; outputs and constants are re-applied after replug."""
        self.assertTrue(self.wait_subscribers(self.buzzer_pub))
        self.buzzer_pub.publish(Bool(False))
        self.inv_pub.publish(Bool(True))
        time.sleep(0.3)
        self.unplug()
        self.assertTrue(self.wait_state(False, 3.0), 'unplug not detected')
        t0 = time.time() + 0.1
        self.buzzer_pub.publish(Bool(True))     # commanded while unplugged
        time.sleep(1.0)
        self.assertEqual(self.input_msgs_since(t0), 0, 'inputs published while unplugged')
        self.dev.clear_commands()
        self.plug()
        self.assertTrue(self.wait_state(True, 10.0), 'no recovery after replug')
        expected = [('set', PULL_UP),    # constant re-applied
                    ('set', BUZZER),     # latest command applied
                    ('clear', INV_OUT)]  # previous output state re-applied
        self.assertTrue(wait_for(lambda: all(e in self.dev.output_commands() for e in expected),
                                 2.0), self.dev.output_commands())

    def test_12_slow_response_tolerated(self):
        """A single slow answer (below timeout and stale_timeout) does not drop the state."""
        t0 = time.time()
        self.dev.set_fault(FakeNumato.SLOW, slow_delay=0.2)
        time.sleep(0.25)
        self.dev.set_fault(FakeNumato.OK)
        time.sleep(1.0)
        self.assertFalse(any(not m.data for m in self.state.since(t0)),
                         'state dropped on a slow answer')


if __name__ == '__main__':
    rostest.rosrun(PKG, 'numato_integration', TestNumatoDriver)
