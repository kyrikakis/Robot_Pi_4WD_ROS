from rainbow_voice.speech_node import is_greek


def test_is_greek():
    assert is_greek('Πάω στην κουζίνα!')
    assert is_greek('Γεια σου Stefanos, τι κάνεις;')     # a Latin name in Greek
    assert not is_greek('Hello! Rainbow here.')
    assert not is_greek('')
