#!/usr/bin/env python3
# ---------------------------------------------------------
# Name:   Michael Leonhard
# Course: CSIS-370 Robotics, Dr. Liu
# Final Project - Dot drawing
#
# letters.py
# Pure Python (no ROS, no yaml): a stroke font for A-Z (uppercase only) and word_spec(), which turns a word of up to
# MAX_CHARS letters into a shape spec the dot planner (dot_plan.plan_dots) can draw, exactly like shapes/*.yaml.
#
# Each letter is a list of strokes; a stroke is a polyline of (x, y) points on a 3 x 4 grid (x right, y up, origin at
# the letter's lower-left). Curves are chamfered octagon-style: dots go on the vertices, so few segments are enough.
# Strokes of letters that would start by driving backwards (U V W Y J) are drawn from the bottom instead.
# Letters sit ADVANCE grid units apart. The word is rotated like smiley.yaml (rotate_deg -90) so its "up" points away
# from the robot and a person standing behind the robot reads it left to right.
# ---------------------------------------------------------

MAX_CHARS = 10
GLYPH_W, GLYPH_H = 3.0, 4.0
ADVANCE = 4.0                 # grid units from one letter's left edge to the next (a 1 unit gap)
UNIT_M = 0.05                 # metres per grid unit: letters are 0.20 m tall, a 10 letter word is about 1.95 m long
SPACING_M = 0.09              # dot spacing along strokes (m); every vertex also gets a dot. 0.07 is clearest, 0.10 gets gappy, 0.15 is unreadable

_O = [(1, 0), (2, 0), (3, 1), (3, 3), (2, 4), (1, 4), (0, 3), (0, 1), (1, 0)]
_P = [(0, 0), (0, 4), (2, 4), (3, 3), (2, 2), (0, 2)]

LETTERS = {
    'A': [[(0, 0), (1.5, 4), (3, 0)], [(0.75, 2), (2.25, 2)]],
    'B': [[(0, 2), (2, 2), (3, 3), (2, 4), (0, 4), (0, 0), (2, 0), (3, 1), (2, 2)]],
    'C': [[(3, 3), (2, 4), (1, 4), (0, 3), (0, 1), (1, 0), (2, 0), (3, 1)]],
    'D': [[(0, 0), (0, 4), (2, 4), (3, 3), (3, 1), (2, 0), (0, 0)]],
    'E': [[(3, 4), (0, 4), (0, 0), (3, 0)], [(0, 2), (2, 2)]],
    'F': [[(3, 4), (0, 4), (0, 0)], [(0, 2), (2, 2)]],
    'G': [[(3, 3), (2, 4), (1, 4), (0, 3), (0, 1), (1, 0), (2, 0), (3, 1), (3, 2), (1.5, 2)]],
    'H': [[(0, 4), (0, 0)], [(3, 4), (3, 0)], [(0, 2), (3, 2)]],
    'I': [[(0, 4), (3, 4)], [(1.5, 4), (1.5, 0)], [(0, 0), (3, 0)]],
    'J': [[(1, 0), (2, 0), (3, 1), (3, 4)], [(1, 0), (0, 1)]],
    'K': [[(0, 4), (0, 0)], [(3, 4), (0, 2), (3, 0)]],
    'L': [[(0, 4), (0, 0), (3, 0)]],
    'M': [[(0, 0), (0, 4), (1.5, 2), (3, 4), (3, 0)]],
    'N': [[(0, 0), (0, 4), (3, 0), (3, 4)]],
    'O': [_O],
    'P': [_P],
    'Q': [_O, [(2, 1), (3, 0)]],
    'R': [_P, [(1.5, 2), (3, 0)]],
    'S': [[(3, 3), (2, 4), (1, 4), (0, 3), (1, 2), (2, 2), (3, 1), (2, 0), (1, 0), (0, 1)]],
    'T': [[(0, 4), (3, 4)], [(1.5, 4), (1.5, 0)]],
    'U': [[(1, 0), (2, 0), (3, 1), (3, 4)], [(1, 0), (0, 1), (0, 4)]],
    'V': [[(1.5, 0), (3, 4)], [(1.5, 0), (0, 4)]],
    'W': [[(2.25, 0), (3, 4)], [(2.25, 0), (1.5, 2), (0.75, 0), (0, 4)]],
    'X': [[(0, 4), (3, 0)], [(3, 4), (0, 0)]],
    'Y': [[(1.5, 0), (1.5, 2), (3, 4)], [(1.5, 2), (0, 4)]],
    'Z': [[(0, 4), (3, 4), (0, 0), (3, 0)]],
}


def clean_word(text):
    """Uppercase and validate: 1..MAX_CHARS letters A-Z, nothing else. Raises ValueError with a plain message."""
    word = (text or '').strip().upper()
    if not word:
        raise ValueError('type a word first')
    if len(word) > MAX_CHARS:
        raise ValueError('"%s" is %d letters; the limit is %d' % (word, len(word), MAX_CHARS))
    bad = sorted({c for c in word if c not in LETTERS})
    if bad:
        raise ValueError('only the letters A-Z can be drawn (not %s)' % ' '.join(repr(c) for c in bad))
    return word


def word_strokes(word):
    """The word as a list of polylines in grid units, letters left to right."""
    out = []
    for i, ch in enumerate(clean_word(word)):
        for stroke in LETTERS[ch]:
            out.append([(x + i * ADVANCE, float(y)) for x, y in stroke])
    return out


def word_spec(text):
    """A shape spec (the same dict shape_geometry.load_shape returns) that draws the word, for plan_dots."""
    word = clean_word(text)
    strokes = word_strokes(word)
    first = strokes[0]
    if first[1][1] < first[0][1]:
        strokes[0] = first[::-1]          # start going up (= forward for the robot) so it does not turn around first
    segments = []
    for k, stroke in enumerate(strokes):
        if k:
            segments.append({'type': 'move', 'to': [stroke[0][0], stroke[0][1]]})
        segments.extend({'type': 'line', 'to': [x, y]} for x, y in stroke[1:])
    width = (len(word) - 1) * ADVANCE + GLYPH_W
    return {'name': 'text-' + word, 'start': [strokes[0][0][0], strokes[0][0][1]], 'segments': segments,
            'dot_size': max(width, GLYPH_H) * UNIT_M, 'dot_spacing': SPACING_M, 'rotate_deg': -90.0}


if __name__ == '__main__':
    import sys
    print(word_spec(sys.argv[1] if len(sys.argv) > 1 else 'HELLO'))
