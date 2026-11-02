import contextlib
import io
import unittest
from deploy import request_heading_checkpoint


PREFIX = '/Catalyst/Numbers/Heading/'
COMMIT = '1' * 40
NONCE = 'a' * 32
TOKEN = NONCE + ':' + COMMIT


class Value:
    def __init__(self, value): self.data = value
    def isValid(self): return self.data is not None
    def value(self): return self.data


class Entry:
    def __init__(self, inst, key): self.inst, self.key = inst, key
    def getValue(self):
        if self.key == PREFIX + 'RestartAck':
            self.inst.ack_reads += 1
            if self.inst.requested and self.inst.ack_reads >= self.inst.ack_after:
                self.inst.values[self.key] = self.inst.reply
        return Value(self.inst.values.get(self.key))
    def setString(self, value):
        self.inst.values[self.key] = value
        self.inst.requested = True
        return True


class Instance:
    def __init__(self, protocol=1, ack_after=3, reply=TOKEN):
        self.values = {'/DriverStation/ControlWord': bytes(8), PREFIX + 'RestartProtocol': protocol}
        self.ack_reads, self.ack_after, self.reply = 0, ack_after, reply
        self.requested, self.connected = False, True
    def getEntry(self, key): return Entry(self, key)
    def flush(self): pass
    def isConnected(self): return self.connected


class HeadingDeployTest(unittest.TestCase):
    def invoke(self, inst, step=None, **kwargs):
        now = [0.0]
        def sleep(duration):
            now[0] += duration
            if step: step(inst)
        with contextlib.redirect_stdout(io.StringIO()):
            return request_heading_checkpoint(inst, COMMIT, timeout=.2, clock=lambda: now[0],
                                              sleep=sleep, nonce=NONCE, **kwargs)

    def test_unique_target_bound_ack_is_required(self):
        inst = Instance()
        self.assertTrue(self.invoke(inst))
        self.assertEqual(TOKEN, inst.values[PREFIX + 'RestartRequest'])
        for reply in ('old-nonce:' + COMMIT, NONCE + ':' + '2' * 40, ''):
            with self.subTest(reply=reply): self.assertFalse(self.invoke(Instance(reply=reply)))

    def test_old_build_has_explicit_first_upgrade_warning_and_no_fake_checkpoint(self):
        inst = Instance(protocol=None)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertFalse(request_heading_checkpoint(inst, COMMIT, nonce=NONCE))
        self.assertIn('first upgrade', output.getvalue())
        self.assertIn('preservation is not claimed', output.getvalue())
        self.assertFalse(inst.requested)

    def test_supported_protocol_without_checkpoint_is_advisory_and_never_claims_preservation(self):
        inst = Instance(ack_after=999)
        inst.values[PREFIX + 'Status'] = 'No known field heading'
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            now = [0]
            self.assertFalse(request_heading_checkpoint(inst, COMMIT, timeout=.1, nonce=NONCE,
                clock=lambda: now[0], sleep=lambda dt: now.__setitem__(0, now[0] + dt)))
        self.assertIn('No known field heading', output.getvalue())
        self.assertIn('preservation is not claimed', output.getvalue())

    def test_enabled_estop_disconnect_still_refuse_but_unsupported_heading_protocol_is_advisory(self):
        for bit in (58, 59):
            inst = Instance(ack_after=999)
            with self.subTest(bit=bit), self.assertRaises(ValueError):
                self.invoke(inst, lambda i: i.values.update({'/DriverStation/ControlWord': (1 << bit).to_bytes(8, 'little')}))
        with self.assertRaises(ValueError): self.invoke(Instance(ack_after=999), lambda i: setattr(i, 'connected', False))
        for protocol in (True, '1', 2):
            with self.subTest(protocol=protocol): self.assertFalse(self.invoke(Instance(protocol=protocol)))

    def test_cached_ack_invalid_target_or_nonce_never_counts_as_new_write(self):
        inst = Instance(); inst.values[PREFIX + 'RestartAck'] = TOKEN
        self.assertFalse(self.invoke(inst))
        self.assertFalse(inst.requested)
        for nonce, target in [('bad', COMMIT), (NONCE, 'bad'), ('b' * 1000, COMMIT)]:
            with self.subTest(nonce=nonce[:10]), self.assertRaises(ValueError):
                request_heading_checkpoint(Instance(), target, nonce=nonce)


if __name__ == '__main__': unittest.main()
