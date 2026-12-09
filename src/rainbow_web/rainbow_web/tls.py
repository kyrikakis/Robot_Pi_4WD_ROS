"""HTTPS for the phone page: the robot's own certificate authority.

A page on plain http gets none of the browser features that need a secure context
(Screen Wake Lock, WebCodecs, the microphone). rainbow.local cannot have a public
certificate, so the robot makes its own authority (10 years) and signs a server
certificate with it for its names and home IPv4 addresses. Each phone installs the
authority once (http://rainbow.local/ca); from then on https://rainbow.local is
trusted. The private keys stay in tls_dir (the data volume), readable by root only.

The server certificate lasts SERVER_DAYS (iOS refuses longer than 825 days from a
custom authority) and is remade within RENEW_DAYS of its end, or when the names or
addresses change. Uses the openssl command (in the image).
"""

import os
import subprocess

CA_DAYS = 3650
SERVER_DAYS = 800
RENEW_DAYS = 30


def _openssl(*args, cwd):
    subprocess.run(['openssl', *args], cwd=cwd, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)


def alt_names(hosts, ips):
    """Return the subjectAltName value: DNS names, then IP addresses, in a stable order."""
    names = [f'DNS:{h}' for h in sorted(set(hosts))]
    names += [f'IP:{ip}' for ip in sorted(set(ips))]
    return ','.join(names)


def _valid_for(path, seconds, cwd):
    """Whether the certificate at path is still valid that many seconds from now."""
    result = subprocess.run(['openssl', 'x509', '-checkend', str(int(seconds)), '-noout',
                             '-in', path], cwd=cwd, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
    return result.returncode == 0


def ensure(tls_dir, hosts, ips):
    """Make (or keep) the authority and the server certificate.

    Returns (server_cert, server_key, ca_cert) paths. Raises on failure (no openssl,
    no write access): the caller then serves plain http only.
    """
    os.makedirs(tls_dir, exist_ok=True)
    os.chmod(tls_dir, 0o700)
    ca_key = os.path.join(tls_dir, 'ca.key')
    ca_crt = os.path.join(tls_dir, 'ca.crt')
    key = os.path.join(tls_dir, 'server.key')
    crt = os.path.join(tls_dir, 'server.crt')
    sans_file = os.path.join(tls_dir, 'server.sans')

    if not (os.path.exists(ca_key) and os.path.exists(ca_crt)):
        _openssl('req', '-x509', '-new', '-newkey', 'ec', '-pkeyopt',
                 'ec_paramgen_curve:prime256v1', '-nodes', '-sha256',
                 '-keyout', 'ca.key', '-out', 'ca.crt', '-days', str(CA_DAYS),
                 '-subj', '/O=Rainbow robot/CN=Rainbow robot CA',
                 '-addext', 'basicConstraints=critical,CA:TRUE',
                 '-addext', 'keyUsage=critical,keyCertSign,cRLSign',
                 '-addext', 'subjectKeyIdentifier=hash', cwd=tls_dir)
        os.chmod(ca_key, 0o600)
        for stale in (crt, key, sans_file):      # a new authority: a new server cert
            if os.path.exists(stale):
                os.remove(stale)

    sans = alt_names(hosts, ips)
    current = open(sans_file).read().strip() if os.path.exists(sans_file) else ''
    if (os.path.exists(crt) and os.path.exists(key) and current == sans
            and _valid_for(crt, RENEW_DAYS * 86400, tls_dir)):
        return crt, key, ca_crt

    cn = sorted(set(hosts))[0] if hosts else 'rainbow.local'
    with open(os.path.join(tls_dir, 'server.ext'), 'w') as f:
        f.write('basicConstraints=CA:FALSE\n'
                'keyUsage=critical,digitalSignature,keyEncipherment\n'
                'extendedKeyUsage=serverAuth\n'
                f'subjectAltName={sans}\n'
                'subjectKeyIdentifier=hash\n'
                'authorityKeyIdentifier=keyid\n')
    _openssl('req', '-new', '-newkey', 'ec', '-pkeyopt', 'ec_paramgen_curve:prime256v1',
             '-nodes', '-keyout', 'server.key', '-out', 'server.csr',
             '-subj', f'/O=Rainbow robot/CN={cn}', cwd=tls_dir)
    os.chmod(key, 0o600)
    _openssl('x509', '-req', '-in', 'server.csr', '-CA', 'ca.crt', '-CAkey', 'ca.key',
             '-CAcreateserial', '-out', 'server.crt', '-days', str(SERVER_DAYS), '-sha256',
             '-extfile', 'server.ext', cwd=tls_dir)
    with open(sans_file, 'w') as f:
        f.write(sans + '\n')
    return crt, key, ca_crt


def home_ipv4():
    """Return this machine's IPv4 addresses phones can reach (not loopback or Docker's)."""
    try:
        out = subprocess.run(['hostname', '-I'], capture_output=True, text=True,
                             timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    return [a for a in out.split()
            if '.' in a and not a.startswith(('127.', '172.17.'))]
