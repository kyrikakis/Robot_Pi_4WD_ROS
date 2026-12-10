"""Nav2 error codes in words: python3 -m pytest src/rainbow_brain/test."""

from rainbow_brain.nav_errors import describe


def test_codes_in_words():
    assert describe(104).startswith('my path kept looking blocked')
    assert describe(703).startswith('something is too close to turn')
    assert describe(205) == 'my own spot looks blocked on the map (navigation error 205)'
    assert describe(9999) == 'navigation error 9999'
    assert describe(104, 'Nav2 said something') == 'Nav2 said something'
