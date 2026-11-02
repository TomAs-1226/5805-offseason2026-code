import unittest
from field_kit import distance_m


class FieldKitUnitsTest(unittest.TestCase):
    def test_operator_tape_units_convert_to_robot_meters(self):
        for value, expected in [('12in', .3048), ('1 FT', .3048), ('30.48cm', .3048),
                                ('304.8mm', .3048), ('0.3048m', .3048), ('.3048', .3048), ('-12 in', -.3048)]:
            self.assertAlmostEqual(expected, distance_m(value))

    def test_unknown_or_nonfinite_units_do_not_become_measurements(self):
        for value in ('12 inches', '1e999m', 'nan', 'inf', '12deg', '', '1/2ft'):
            with self.assertRaises(ValueError):
                distance_m(value)
