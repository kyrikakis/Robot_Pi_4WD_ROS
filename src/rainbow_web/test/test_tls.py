import shutil
import subprocess

import pytest

from rainbow_web import tls

needs_openssl = pytest.mark.skipif(shutil.which('openssl') is None, reason='no openssl')


def test_alt_names_are_stable():
    assert tls.alt_names(['rainbow.local', 'localhost', 'rainbow.local'], ['192.168.1.172']) \
        == 'DNS:localhost,DNS:rainbow.local,IP:192.168.1.172'


@needs_openssl
def test_certificate_chain_and_names(tmp_path):
    d = str(tmp_path / 'tls')
    crt, key, ca = tls.ensure(d, ['rainbow.local', 'localhost'], ['192.168.1.172', '127.0.0.1'])
    # signed by the authority, for a server, with the robot's names
    subprocess.run(['openssl', 'verify', '-CAfile', ca, crt], check=True,
                   stdout=subprocess.DEVNULL)
    text = subprocess.run(['openssl', 'x509', '-in', crt, '-noout', '-text'],
                          capture_output=True, text=True, check=True).stdout
    assert 'DNS:rainbow.local' in text and 'IP Address:192.168.1.172' in text
    assert 'TLS Web Server Authentication' in text
    # kept while nothing changes; remade (same authority) when an address changes
    before = open(crt).read()
    tls.ensure(d, ['rainbow.local', 'localhost'], ['192.168.1.172', '127.0.0.1'])
    assert open(crt).read() == before
    ca_before = open(ca).read()
    tls.ensure(d, ['rainbow.local', 'localhost'], ['192.168.1.50', '127.0.0.1'])
    assert open(crt).read() != before and open(ca).read() == ca_before
