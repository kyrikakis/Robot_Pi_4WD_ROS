"""Parsing of nmcli and iw output for the System tab's Wi-Fi (rainbow_web/wifi.py)."""

import asyncio

from rainbow_web import wifi


def test_split_terse_escapes():
    assert wifi.split_terse(r'My\:Net:72:WPA2') == ['My:Net', '72', 'WPA2']
    assert wifi.split_terse(r'back\\slash::') == ['back\\slash', '', '']


def test_nmcli_list_keeps_strongest_and_skips_hidden():
    text = '\n'.join([r'Home:40:WPA2', r'Home:81:WPA2', r':60:WPA2', r'Cafe:30:--',
                      r'Odd\:Name:55:WPA1 WPA2'])
    nets = wifi.parse_nmcli_list(text)
    assert set(nets) == {'Home', 'Cafe', 'Odd:Name'}
    assert nets['Home']['signal'] == 81 and nets['Home']['secure']
    assert not nets['Cafe']['secure']


IW = """BSS 11:22:33:44:55:66(on wlan0)
\tcapability: ESS Privacy ShortSlotTime (0x0411)
\tsignal: -48.00 dBm
\tSSID: Home
\tRSN:\t * Version: 1
BSS 11:22:33:44:55:67(on wlan0)
\tcapability: ESS ShortSlotTime (0x0401)
\tsignal: -80.00 dBm
\tSSID: Caf\\xc3\\xa9
BSS 11:22:33:44:55:68(on wlan0)
\tsignal: -70.00 dBm
\tSSID: Home
\tRSN:\t * Version: 1
BSS 11:22:33:44:55:69(on wlan0)
\tsignal: -60.00 dBm
\tSSID:
"""


def test_iw_scan():
    nets = wifi.parse_iw_scan(IW)
    assert set(nets) == {'Home', 'Café'}
    assert nets['Home'] == {'ssid': 'Home', 'signal': 100, 'secure': True}
    assert nets['Café']['signal'] == 40 and not nets['Café']['secure']


def test_check():
    w = wifi.Wifi()
    assert w.check('', '') is not None
    assert w.check('Home', 'short') is not None
    assert w.check('Home', '') is None
    assert w.check('Home', 'longenough') is None
    w.busy = True
    assert w.check('Home', 'longenough') is not None


def test_run_reports_missing_command():
    code, _, _ = asyncio.run(wifi.run(['/nonexistent/cmd'], host=False))
    assert code == 127
