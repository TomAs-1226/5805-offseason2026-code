import unittest
from deploy import require_disabled
from ds_topics import driver_station_value

class DeployGuardTest(unittest.TestCase):
    def test_unknown_state_refuses_deploy(self):
        for raw in (None, 0, '', b'', b'\x00', b'\x00'*9):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                require_disabled(raw)
    def test_enabled_and_estopped_refuse_deploy(self):
        for bits in (1 << 58, 1 << 59, (1 << 58) | (1 << 59)):
            with self.assertRaises(ValueError): require_disabled(bits.to_bytes(8,'little'))
    def test_disabled_valid_word_passes(self):
        require_disabled(bytes(8))

    def test_native_enabled_wins_over_legacy_disabled(self):
        entries = {'/DriverStation/ControlWord': (1 << 58).to_bytes(8, 'little'),
                   '/FMSInfo/ControlWord': bytes(8)}
        with self.assertRaises(ValueError):
            require_disabled(driver_station_value(entries.get, 'ControlWord'))

    def test_malformed_native_never_uses_legacy_disabled(self):
        for native in (b'', b'\x00', 0, ''):
            entries = {'/DriverStation/ControlWord': native, '/FMSInfo/ControlWord': bytes(8)}
            with self.subTest(native=native), self.assertRaises(ValueError):
                require_disabled(driver_station_value(entries.get, 'ControlWord'))

    def test_alpha6_fallback_when_native_absent(self):
        entries = {'/FMSInfo/ControlWord': bytes(8)}
        require_disabled(driver_station_value(entries.get, 'ControlWord'))

if __name__ == '__main__': unittest.main()
