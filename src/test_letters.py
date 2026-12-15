#!/usr/bin/env python3
# Unit tests for letters.py (no ROS): every A-Z glyph plans into dots, validation, limits.
import os
import string
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dot_plan as dp  # noqa: E402
import letters  # noqa: E402


class TestLetters(unittest.TestCase):
    def test_every_letter_has_a_glyph(self):
        self.assertEqual(set(letters.LETTERS), set(string.ascii_uppercase))
        for ch, strokes in letters.LETTERS.items():
            for st in strokes:
                self.assertGreaterEqual(len(st), 2, ch)
                for x, y in st:
                    self.assertTrue(0 <= x <= letters.GLYPH_W and 0 <= y <= letters.GLYPH_H, (ch, x, y))

    def test_every_letter_plans(self):
        for ch in string.ascii_uppercase:
            spec = letters.word_spec(ch)
            plan = dp.plan_dots(spec, spec['dot_size'], spec['dot_spacing'], 0.25)
            self.assertGreaterEqual(len(plan.dots), 3, ch)

    def test_lowercase_is_uppercased(self):
        self.assertEqual(letters.clean_word(' hello '), 'HELLO')

    def test_limits_and_bad_input(self):
        letters.clean_word('ABCDEFGHIJ')
        for bad in ('', '   ', None, 'ABCDEFGHIJK', 'AB1', 'A B', 'A-B', '--help', 'Ä'):
            with self.assertRaises(ValueError, msg=repr(bad)):
                letters.clean_word(bad)

    def test_word_is_as_wide_as_its_letters(self):
        spec = letters.word_spec('HI')
        self.assertAlmostEqual(spec['dot_size'], (letters.ADVANCE + letters.GLYPH_W) * letters.UNIT_M)

    def test_first_stroke_goes_up(self):
        for ch in string.ascii_uppercase:
            spec = letters.word_spec(ch)
            first = spec['segments'][0]['to']
            self.assertGreaterEqual(first[1], spec['start'][1], ch)      # never starts by driving backwards


if __name__ == '__main__':
    unittest.main()
