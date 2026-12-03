#!/usr/bin/env python2
"""ROS driver for the Numato Lab 32 channel USB GPIO module.

A single I/O thread owns the serial port. Every poll cycle it writes the pending outputs,
reads all inputs with one "gpio readall", debounces them and publishes the input topics.

Input topics are published only while the input data is valid: the port is open, a full
debounce window has been sampled since the (re)connection and the last good read is not
older than ~stale_timeout. ~serial_port_state (latched) is True exactly while the data is
valid, so consumers such as the bumper handler can stop the robot when it is not.
"""
import errno
import os
import re
import select
import sys
import threading
import time
from math import ceil

import rospy
import serial
from std_msgs.msg import Bool
from ikh_ros_msgs.msg import Labjack_dout, Bumper_v2

LOGGER = '[NumatoDriver] '
NUM_PINS = 32
ALL_PINS = (1 << NUM_PINS) - 1
PROMPT = '>'
READALL = 'gpio readall'
MAX_ANSWER_LEN = 256
SLOW_ANSWER_WARN = 0.1  # s

# Echo, "\n\r", 8 hex digits (bit i = pin i), "\n\r", prompt. Anything before the echo is
# ignored (late bytes of an earlier, timed out answer).
_READALL_RE = re.compile(r'gpio readall[\r\n]+([0-9A-Fa-f]{8})[\r\n]*>$')

# (Bumper_v2 field, configuration key)
BUMPER_FIELDS = (
    ('low_bumper_center', 'low_center_bumper'),
    ('low_bumper_left', 'low_left_bumper'),
    ('low_bumper_right', 'low_right_bumper'),
    ('high_bumper_center', 'high_center_bumper'),
    ('high_bumper_left', 'high_left_bumper'),
    ('high_bumper_right', 'high_right_bumper'),
    ('bumper_state', 'state_bumper'),
)


def _make_monotonic():
    """time.monotonic() for Python 2 (CLOCK_MONOTONIC through librt), time.time() fallback.

    Timeouts and scheduling must not jump when the wall clock is stepped (NTP/GNSS sync).
    """
    try:
        import ctypes
        import ctypes.util

        class _Timespec(ctypes.Structure):
            _fields_ = [('tv_sec', ctypes.c_long), ('tv_nsec', ctypes.c_long)]

        librt = ctypes.CDLL(ctypes.util.find_library('rt') or 'librt.so.1', use_errno=True)
        clock_gettime = librt.clock_gettime
        clock_gettime.argtypes = [ctypes.c_int, ctypes.POINTER(_Timespec)]
        clock_monotonic = 1

        def monotonic():
            ts = _Timespec()
            if clock_gettime(clock_monotonic, ctypes.byref(ts)) != 0:
                raise OSError(ctypes.get_errno(), 'clock_gettime failed')
            return ts.tv_sec + ts.tv_nsec * 1e-9

        monotonic()
        return monotonic
    except Exception:  # pylint: disable=broad-except
        return time.time


monotonic = _make_monotonic()


class NumatoError(Exception):
    """Missing or malformed answer; the port itself may still be usable."""


class LinkLost(Exception):
    """The serial port is gone or unusable and has to be reopened."""


# --------------------------------------------------------------------------- helpers
def pin_to_index(pin):
    """Numato pin index: 0-9, then A-V for 10-31."""
    return str(pin) if pin < 10 else chr(55 + pin)


def parse_pin(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, long)) or \
            not 0 <= value < NUM_PINS:
        raise ValueError('{}: pin must be an integer in [0, {}], got {!r}'.format(
            name, NUM_PINS - 1, value))
    return value


def parse_logic(value, name):
    """True if the logic is inverted."""
    if value == 'Normal':
        return False
    if value == 'Inverted':
        return True
    raise ValueError("{}: logic must be 'Normal' or 'Inverted', got {!r}".format(name, value))


def parse_positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, long, float)) or value <= 0:
        raise ValueError('{} must be a positive number, got {!r}'.format(name, value))
    return float(value)


def debounce_samples(poll_rate, debounce_time):
    """Consecutive equal samples needed before an input change is accepted.

    Same as v1.0.5: ceil(poll_rate * debounce_time) + 1 samples, i.e. a level must hold for at
    least debounce_time. debounce_time <= 0 disables debouncing.
    """
    if debounce_time <= 0:
        return 1
    return max(1, int(ceil(poll_rate * debounce_time))) + 1


def parse_readall(answer):
    """32 bit pin mask of a "gpio readall" answer, or None if the answer is malformed."""
    match = _READALL_RE.search(answer)
    return int(match.group(1), 16) if match else None


class Debouncer(object):
    """Debounces the 32 inputs at once on bit masks.

    A pin takes a new level only after `samples` consecutive readings agree on it, so a glitch
    lasting fewer samples never reaches the output.
    """

    def __init__(self, samples):
        self.samples = samples
        self.history = []
        self.state = None

    def reset(self):
        del self.history[:]
        self.state = None

    @property
    def settled(self):
        return len(self.history) >= self.samples

    def update(self, raw):
        history = self.history
        history.append(raw)
        if len(history) > self.samples:
            del history[0]
        if self.state is None:
            self.state = raw
        elif len(history) == self.samples:
            ones = zeros = ALL_PINS
            for sample in history:
                ones &= sample
                zeros &= ~sample
            self.state = (self.state | ones) & ~zeros & ALL_PINS
        return self.state


# --------------------------------------------------------------------------- serial link
class SerialLink(object):
    """Command/answer transport to the Numato. Used only by the driver's I/O thread."""

    def __init__(self, port, baudrate, timeout):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._dev = None
        self._fd = None

    @property
    def is_open(self):
        return self._dev is not None

    def open(self):
        if not os.path.exists(self.port):
            raise LinkLost('{} not available'.format(self.port))
        try:
            dev = serial.Serial(port=self.port, baudrate=self.baudrate, timeout=0,
                                write_timeout=self.timeout, exclusive=True)
        except (serial.SerialException, OSError, ValueError) as e:
            raise LinkLost('cannot open {}: {}'.format(self.port, e))
        self._dev = dev
        self._fd = dev.fileno()
        self.flush_input()

    def close(self):
        dev, self._dev, self._fd = self._dev, None, None
        if dev is not None:
            try:
                dev.close()
            except Exception:  # pylint: disable=broad-except
                pass

    def flush_input(self):
        try:
            self._dev.reset_input_buffer()
        except Exception:  # pylint: disable=broad-except
            pass

    def transact(self, command):
        """Sends `command` and returns the answer up to and including the prompt.

        Raises NumatoError on a timeout or malformed answer and LinkLost if the port failed.
        """
        try:
            self._dev.write(command + '\r')
        except serial.SerialTimeoutException:
            raise NumatoError('write of {!r} timed out'.format(command))
        except (serial.SerialException, OSError) as e:
            raise LinkLost('write failed: {}'.format(e))

        start = monotonic()
        answer = ''
        while True:
            remaining = self.timeout - (monotonic() - start)
            if remaining <= 0:
                raise NumatoError('no complete answer to {!r} within {} s, got {!r}'.format(
                    command, self.timeout, answer))
            try:
                ready, _, _ = select.select([self._fd], [], [], remaining)
            except select.error as e:
                if e.args[0] == errno.EINTR:
                    continue
                raise LinkLost('select failed: {}'.format(e))
            if not ready:
                continue
            try:
                chunk = os.read(self._fd, MAX_ANSWER_LEN)
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EINTR):
                    continue
                raise LinkLost('read failed: {}'.format(e))
            if not chunk:
                raise LinkLost('device reports readiness to read but returned no data')
            answer += chunk
            if answer.endswith(PROMPT) and command in answer:
                return answer
            if len(answer) > MAX_ANSWER_LEN:
                raise NumatoError('answer to {!r} too long: {!r}'.format(command, answer))


# --------------------------------------------------------------------------- topics
class InputTopic(object):
    """One input topic: a Labjack_dout for a single pin or a Bumper_v2 for several pins.

    Published when its pins change and otherwise at its configured rate (at most once per
    poll cycle), only while somebody subscribes.
    """

    def __init__(self, topic, msg_type, fields, invert, rate, poll_period):
        self.fields = fields                    # [(msg field, pin)]
        self.mask = 0
        for _, pin in fields:
            self.mask |= 1 << pin
        self.invert = invert
        self.period = 1.0 / rate
        self.tolerance = poll_period / 2.0
        self.msg = msg_type()
        self.msg.header.frame_id = topic
        self.pub = rospy.Publisher(topic, msg_type, queue_size=1)
        self.reset()

    def reset(self):
        self.last_masked = None
        self.next_due = 0.0

    def update(self, state, stamp, now):
        masked = state & self.mask
        if masked == self.last_masked and now < self.next_due - self.tolerance:
            return
        if self.pub.get_num_connections() == 0:
            return
        if self.invert:
            state = ~state
        msg = self.msg
        for field, pin in self.fields:
            setattr(msg, field, bool((state >> pin) & 1))
        msg.header.stamp = stamp
        self.pub.publish(msg)
        if masked != self.last_masked or self.next_due + self.period < now:
            self.next_due = now + self.period
        else:
            self.next_due += self.period   # keeps the configured average rate
        self.last_masked = masked


# --------------------------------------------------------------------------- driver
class NumatoDriver(object):

    def __init__(self):
        self.port = rospy.get_param('~port', '/dev/ttyNUMATO')
        baudrate = rospy.get_param('~baudrate', 9600)
        timeout = parse_positive(rospy.get_param('~timeout', 0.5), '~timeout')
        self.poll_rate = parse_positive(rospy.get_param('~poll_rate', 30.0), '~poll_rate')
        debounce_time = float(rospy.get_param('~debounce_time', 0.06))
        self.stale_timeout = parse_positive(rospy.get_param('~stale_timeout', 1.0),
                                            '~stale_timeout')
        self.max_read_failures = int(parse_positive(rospy.get_param('~max_read_failures', 3),
                                                    '~max_read_failures'))
        self.reconnect_period = parse_positive(rospy.get_param('~reconnect_period', 1.0),
                                               '~reconnect_period')
        self.reset_outputs_on_shutdown = bool(rospy.get_param('~reset_outputs_on_shutdown',
                                                              True))
        if self.stale_timeout <= timeout:
            rospy.logwarn(LOGGER + '~stale_timeout ({} s) <= ~timeout ({} s): a single slow '
                          'answer invalidates the inputs'.format(self.stale_timeout, timeout))

        self.link = SerialLink(self.port, baudrate, timeout)
        self.debouncer = Debouncer(debounce_samples(self.poll_rate, debounce_time))
        self.failures = 0
        self.last_good = None

        # Data validity, shared with the watchdog
        self.state_lock = threading.Lock()
        self.valid = False
        self.state_pub = rospy.Publisher('~serial_port_state', Bool, queue_size=10, latch=True)
        self.state_pub.publish(False)

        # Outputs: desired physical level per pin, pins to (re)write, pins reset at shutdown
        self.out_lock = threading.Lock()
        self.desired = {}
        self.dirty = set()
        self.shutdown_levels = {}
        self.subscribers = []

        self.inputs = []
        self._load_config()

        self.io_thread = threading.Thread(target=self._io_loop, name='numato_io')
        self.io_thread.daemon = True
        self.watchdog_thread = threading.Thread(target=self._watchdog_loop,
                                                name='numato_watchdog')
        self.watchdog_thread.daemon = True

    # ------------------------------------------------------------------ configuration
    def _load_config(self):
        poll_period = 1.0 / self.poll_rate
        written = {}
        for name, cfg in sorted(rospy.get_param('~inputs', {}).items()):
            name = 'inputs/' + name
            pin = parse_pin(cfg['pin'], name)
            self.inputs.append(InputTopic(
                cfg['topic_name'], Labjack_dout, [('state', pin)],
                parse_logic(cfg['logic'], name),
                parse_positive(cfg['rate'], name + '/rate'), poll_period))

        for name, cfg in sorted(rospy.get_param('~bumper_v2', {}).items()):
            name = 'bumper_v2/' + name
            fields = [(field, parse_pin(cfg[key], '{}/{}'.format(name, key)))
                      for field, key in BUMPER_FIELDS if cfg.get(key) is not None]
            self.inputs.append(InputTopic(
                cfg['topic_name'], Bumper_v2, fields, parse_logic(cfg['logic'], name),
                parse_positive(cfg['rate'], name + '/rate'), poll_period))

        for name, cfg in sorted(rospy.get_param('~constants', {}).items()):
            name = 'constants/' + name
            pin = self._claim_output_pin(cfg['pin'], name, written)
            self.desired[pin] = bool(cfg['value']) != parse_logic(cfg['logic'], name)

        for name, cfg in sorted(rospy.get_param('~outputs', {}).items()):
            name = 'outputs/' + name
            pin = self._claim_output_pin(cfg['pin'], name, written)
            invert = parse_logic(cfg['logic'], name)
            # Not written until the first command arrives, like v1.0.5
            self.shutdown_levels[pin] = invert
            self.subscribers.append(rospy.Subscriber(
                cfg['topic_name'], Bool, self._output_callback, callback_args=(pin, invert),
                queue_size=10))

    @staticmethod
    def _claim_output_pin(value, name, written):
        pin = parse_pin(value, name)
        if pin in written:
            raise ValueError('{}: pin {} is already driven by {}'.format(name, pin, written[pin]))
        written[pin] = name
        return pin

    # ------------------------------------------------------------------ public
    def start(self):
        self.io_thread.start()
        self.watchdog_thread.start()

    def join(self):
        # Shutdown writes are bounded by the serial timeout per output
        self.io_thread.join(1.0 + self.link.timeout * (len(self.shutdown_levels) + 1))

    # ------------------------------------------------------------------ outputs
    def _output_callback(self, msg, args):
        pin, invert = args
        with self.out_lock:
            self.desired[pin] = bool(msg.data) != invert
            self.dirty.add(pin)

    def _write_outputs(self):
        with self.out_lock:
            if not self.dirty:
                return
            pins = sorted(self.dirty)
            self.dirty.clear()
        for i, pin in enumerate(pins):
            with self.out_lock:
                level = self.desired[pin]
            try:
                self.link.transact('gpio {} {}'.format('set' if level else 'clear',
                                                       pin_to_index(pin)))
            except Exception:
                with self.out_lock:
                    self.dirty.update(pins[i:])
                raise

    def _write_shutdown_outputs(self):
        if not (self.reset_outputs_on_shutdown and self.link.is_open):
            return
        for pin, level in sorted(self.shutdown_levels.items()):
            try:
                self.link.transact('gpio {} {}'.format('set' if level else 'clear',
                                                       pin_to_index(pin)))
            except Exception as e:  # pylint: disable=broad-except
                rospy.logwarn(LOGGER + 'Could not reset output pin {}: {}'.format(pin, e))
                return

    # ------------------------------------------------------------------ validity
    def _set_valid(self, valid, reason=''):
        with self.state_lock:
            if valid == self.valid:
                return
            self.valid = valid
            self.state_pub.publish(valid)
        if valid:
            rospy.loginfo(LOGGER + 'Input data valid')
        else:
            rospy.logerr(LOGGER + 'Input data invalid: {}'.format(reason))

    def _watchdog_loop(self):
        """Invalidates the data if the I/O thread stops delivering it, whatever the cause."""
        period = min(0.1, self.stale_timeout / 4.0)
        while not rospy.is_shutdown():
            time.sleep(period)
            if not self.io_thread.is_alive():
                self._set_valid(False, 'I/O thread is not running')
                rospy.logfatal_throttle(10.0, LOGGER + 'I/O thread is not running')
                continue
            if not self.inputs:
                continue
            with self.state_lock:
                age = None if self.last_good is None else monotonic() - self.last_good
                stale = self.valid and age is not None and age > self.stale_timeout
            if stale:
                self._set_valid(False, 'no fresh data for {:.2f} s'.format(age))

    # ------------------------------------------------------------------ I/O thread
    def _io_loop(self):
        period = 1.0 / self.poll_rate
        next_tick = monotonic()
        while not rospy.is_shutdown():
            try:
                self._cycle()
            except LinkLost as e:
                self._disconnect(str(e))
            except Exception as e:  # pylint: disable=broad-except
                # Never let the I/O thread die: start over from a fresh connection
                rospy.logerr(LOGGER + 'Unexpected error: {!r}'.format(e))
                self._disconnect('unexpected error')

            if not self.link.is_open:
                self._sleep(self.reconnect_period)
                next_tick = monotonic()
                continue
            next_tick += period
            now = monotonic()
            if next_tick < now - period:
                next_tick = now   # running late: do not try to catch up
            if next_tick > now:
                time.sleep(next_tick - now)

        try:
            self._write_shutdown_outputs()
        finally:
            self.link.close()

    @staticmethod
    def _sleep(duration):
        end = monotonic() + duration
        while not rospy.is_shutdown():
            remaining = end - monotonic()
            if remaining <= 0:
                return
            time.sleep(min(remaining, 0.1))

    def _cycle(self):
        if not self.link.is_open and not self._connect():
            return
        try:
            self._write_outputs()
            if self.inputs:
                self._poll()
        except NumatoError as e:
            self._read_failed(str(e))

    def _connect(self):
        try:
            self.link.open()
        except LinkLost as e:
            rospy.logerr_throttle(10.0, LOGGER + str(e))
            return False
        # Terminate any half sent command line left on the device
        try:
            self.link.transact('')
        except NumatoError:
            self.link.flush_input()
        self.debouncer.reset()
        self.failures = 0
        with self.state_lock:
            self.last_good = None
        for topic in self.inputs:
            topic.reset()
        with self.out_lock:
            self.dirty.update(self.desired)
        rospy.loginfo_throttle(10.0, LOGGER + 'Connected to port {}'.format(self.port))
        if not self.inputs:
            self._set_valid(True)
        return True

    def _disconnect(self, reason):
        self.link.close()
        self._set_valid(False, reason)
        rospy.logerr_throttle(10.0, LOGGER + 'Disconnected: {}'.format(reason))

    def _read_failed(self, reason):
        self.failures += 1
        self.link.flush_input()
        if self.failures >= self.max_read_failures:
            self._disconnect('{} consecutive failed reads, last: {}'.format(self.failures,
                                                                            reason))
        else:
            rospy.logwarn_throttle(1.0, LOGGER + 'Read failed: {}'.format(reason))

    def _poll(self):
        start = monotonic()
        answer = self.link.transact(READALL)
        stamp = rospy.Time.now()
        now = monotonic()
        raw = parse_readall(answer)
        if raw is None:
            raise NumatoError('malformed answer {!r}'.format(answer))
        if now - start > SLOW_ANSWER_WARN:
            rospy.logwarn_throttle(10.0, LOGGER + 'Slow answer: {:.0f} ms'.format(
                (now - start) * 1000.0))

        self.failures = 0
        with self.state_lock:
            age = None if self.last_good is None else now - self.last_good
            self.last_good = now
        if age is not None and age > self.stale_timeout:
            # Too long without data: sample a full debounce window again
            self._set_valid(False, 'no fresh data for {:.2f} s'.format(age))
            self.debouncer.reset()
        state = self.debouncer.update(raw)
        if not self.valid:
            if not self.debouncer.settled:
                return
            self._set_valid(True)
            for topic in self.inputs:
                topic.reset()
        for topic in self.inputs:
            topic.update(state, stamp, now)


def main():
    rospy.init_node('numato_driver')
    rospy.loginfo(LOGGER + 'Start Numato ROS!')
    try:
        driver = NumatoDriver()
    except (KeyError, TypeError, ValueError, AttributeError) as e:
        rospy.logfatal(LOGGER + 'Invalid configuration: {!r}'.format(e))
        sys.exit(1)
    driver.start()
    rospy.spin()
    driver.join()


if __name__ == '__main__':
    main()
