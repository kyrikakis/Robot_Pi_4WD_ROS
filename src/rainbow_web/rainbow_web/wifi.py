"""The Pi host's Wi-Fi, for the phone page: status, networks in range, join one, forget one.

NetworkManager runs on the host, not in this container. The container is privileged
and shares the host's PID namespace, so the host's own nmcli runs here through
`nsenter -t 1` (the host's mount, network and UTS namespaces): no D-Bus or nmcli in the
image. The host's fallback (pi-files/rainbow-hotspot.sh) opens the robot's own network
`rainbow-hotspot` when no saved one is in range; while this module switches networks
it leaves the Wi-Fi alone (the hold file).

While the hotspot is up NetworkManager does not scan; the networks then come from
`iw ... scan ap-force`, else from the last scan the fallback saved.
"""

import asyncio
import re
import time

HOST = ['nsenter', '-t', '1', '-m', '-n', '-u', '-i', '--']
AP = 'rainbow-hotspot'
IFACE = 'wlan0'
HOLD = '/run/rainbow-hotspot.hold'          # host path: the fallback waits while it exists
SCAN_CACHE = '/run/rainbow-wifi-scan.txt'   # host path: nmcli -t SSID,SIGNAL,SECURITY


def split_terse(line):
    """Split one line of `nmcli -t` output: fields by ':', with '\\:' and '\\\\' escaped."""
    fields, cur, esc = [], [], False
    for ch in line:
        if esc:
            cur.append(ch)
            esc = False
        elif ch == '\\':
            esc = True
        elif ch == ':':
            fields.append(''.join(cur))
            cur = []
        else:
            cur.append(ch)
    fields.append(''.join(cur))
    return fields


def parse_nmcli_list(text):
    """Networks from `nmcli -t -f SSID,SIGNAL,SECURITY dev wifi list`: the strongest per SSID."""
    nets = {}
    for line in text.splitlines():
        f = split_terse(line)
        if len(f) < 3 or not f[0]:
            continue
        signal = int(f[1]) if f[1].isdigit() else 0
        secure = f[2].strip() not in ('', '--')
        if f[0] not in nets or signal > nets[f[0]]['signal']:
            nets[f[0]] = {'ssid': f[0], 'signal': signal, 'secure': secure}
    return nets


def _unescape_iw(ssid):
    raw = re.sub(rb'\\x([0-9a-fA-F]{2})', lambda m: bytes([int(m.group(1), 16)]),
                 ssid.encode('latin-1', 'replace'))
    return raw.decode('utf-8', 'replace')


def parse_iw_scan(text):
    """Networks from `iw dev wlan0 scan`: the strongest per SSID, signal as 0-100."""
    nets, cur = {}, None

    def done():
        if cur and cur.get('ssid'):
            old = nets.get(cur['ssid'])
            if old is None or cur['signal'] > old['signal']:
                nets[cur['ssid']] = cur

    for line in text.splitlines():
        s = line.strip()
        if line.startswith('BSS '):
            done()
            cur = {'ssid': '', 'signal': 0, 'secure': False}
        elif cur is None:
            continue
        elif s.startswith('signal:'):
            try:
                dbm = float(s.split()[1])
            except (IndexError, ValueError):
                continue
            cur['signal'] = int(max(0, min(100, 2 * (dbm + 100))))
        elif s.startswith('SSID:'):
            cur['ssid'] = _unescape_iw(s[5:].strip())
        elif s.startswith(('RSN:', 'WPA:')) or (s.startswith('capability:') and 'Privacy' in s):
            cur['secure'] = True
    done()
    return nets


async def run(args, timeout=20.0, host=True):
    """Run a command (on the host by default): (exit code, stdout, stderr)."""
    cmd = (HOST + list(args)) if host else list(args)
    try:
        proc = await asyncio.create_subprocess_exec(
            *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    except OSError as e:
        return 127, '', str(e)
    try:
        out, err = await asyncio.wait_for(proc.communicate(), timeout)
    except asyncio.TimeoutError:
        proc.kill()
        await proc.wait()
        return 124, '', 'timed out'
    return proc.returncode, out.decode(errors='replace'), err.decode(errors='replace')


async def nmcli(*args, timeout=20.0):
    return await run(['nmcli'] + list(args), timeout)


class Wifi:
    """What the page shows and asks; one switch at a time."""

    def __init__(self, logger=None):
        self.log = logger
        self.busy = False
        self.last = ''          # how the last switch went, shown on the page

    async def profiles(self):
        """Saved Wi-Fi client profiles: [{'uuid', 'name', 'ssid'}] (the hotspot left out)."""
        code, out, _ = await nmcli('-t', '-f', 'NAME,UUID,TYPE', 'con', 'show')
        result = []
        if code != 0:
            return result
        for line in out.splitlines():
            f = split_terse(line)
            if len(f) < 3 or f[2] != '802-11-wireless':
                continue
            code, info, _ = await nmcli('-t', '-f', '802-11-wireless.ssid,802-11-wireless.mode',
                                        'con', 'show', 'uuid', f[1])
            fields = dict(split_terse(x)[:2] for x in info.splitlines() if ':' in x)
            if fields.get('802-11-wireless.mode') == 'ap' or f[0] == AP:
                continue
            result.append({'uuid': f[1], 'name': f[0],
                           'ssid': fields.get('802-11-wireless.ssid', f[0])})
        return result

    async def current(self):
        """(connection name or '', its ssid or '', address or '')."""
        code, out, _ = await nmcli('-t', '-f', 'GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS',
                                   'dev', 'show', IFACE)
        if code != 0:
            return '', '', ''
        fields = {}
        for line in out.splitlines():
            f = split_terse(line)
            if len(f) >= 2:
                fields.setdefault(f[0].split('[')[0], f[1])
        if not fields.get('GENERAL.STATE', '').startswith('100'):
            return '', '', ''
        con = fields.get('GENERAL.CONNECTION', '')
        addr = fields.get('IP4.ADDRESS', '').split('/')[0]
        code, ssid, _ = await nmcli('-g', '802-11-wireless.ssid', 'con', 'show', 'id', con)
        return con, ssid.strip() if code == 0 else con, addr

    async def status(self):
        con, ssid, addr = await self.current()
        saved = await self.profiles()
        code, ap_ssid, _ = await nmcli('-g', '802-11-wireless.ssid', 'con', 'show', 'id', AP)
        return {'mode': 'hotspot' if con == AP else ('client' if con else 'none'),
                'ssid': ssid, 'address': addr,
                'hotspot': ap_ssid.strip() if code == 0 else '',
                'saved': sorted({p['ssid'] for p in saved}), 'busy': self.busy,
                'last': self.last}

    async def scan(self):
        """Networks in range, strongest first: [{'ssid', 'signal', 'secure', 'saved'}]."""
        con, cur_ssid, _ = await self.current()
        nets = {}
        if con == AP:
            code, out, _ = await run(['iw', 'dev', IFACE, 'scan', 'ap-force'], timeout=15)
            if code == 0:
                nets = parse_iw_scan(out)
            if not nets:
                code, out, _ = await run(['cat', SCAN_CACHE], timeout=5)
                nets = parse_nmcli_list(out) if code == 0 else {}
        else:
            code, out, _ = await nmcli('-t', '-f', 'SSID,SIGNAL,SECURITY', 'dev', 'wifi', 'list',
                                       'ifname', IFACE, '--rescan', 'yes', timeout=25)
            if code == 0:
                nets = parse_nmcli_list(out)
        saved = {p['ssid'] for p in await self.profiles()}
        for n in nets.values():
            n['saved'] = n['ssid'] in saved
            n['current'] = con != AP and n['ssid'] == cur_ssid
        return sorted(nets.values(), key=lambda n: -n['signal'])

    def check(self, ssid, password):
        """An error for the page, or None."""
        if not ssid or len(ssid.encode()) > 32:
            return 'a network name has 1-32 characters'
        if password and not 8 <= len(password) <= 63:
            return 'a Wi-Fi password has 8-63 characters'
        if self.busy:
            return 'already switching networks'
        return None

    async def switch(self, ssid, password='', hidden=False):
        """Join `ssid` (saved or new). On failure, back to the network it was on."""
        self.busy = True
        self.last = f'joining {ssid}...'
        await run(['touch', HOLD], timeout=5)
        try:
            prev, _, _ = await self.current()
            before = {p['uuid'] for p in await self.profiles()}
            saved = [p for p in await self.profiles() if p['ssid'] == ssid]
            await asyncio.sleep(1.0)            # let the page get its answer first
            if prev:
                await nmcli('con', 'down', 'id', prev)
                await asyncio.sleep(2.0)
            if saved:
                if password:
                    await nmcli('con', 'modify', 'uuid', saved[0]['uuid'],
                                'wifi-sec.key-mgmt', 'wpa-psk', 'wifi-sec.psk', password)
                code, _, err = await nmcli('--wait', '40', 'con', 'up', 'uuid',
                                           saved[0]['uuid'], 'ifname', IFACE, timeout=50)
            else:
                await nmcli('dev', 'wifi', 'rescan', 'ifname', IFACE)
                await asyncio.sleep(5.0)
                args = ['--wait', '40', 'dev', 'wifi', 'connect', ssid, 'ifname', IFACE]
                if password:
                    args += ['password', password]
                if hidden:
                    args += ['hidden', 'yes']
                code, _, err = await nmcli(*args, timeout=50)
            if code == 0:
                self.last = f'joined {ssid} at {time.strftime("%H:%M")}'
                return
            reason = (err.strip().splitlines() or ['failed'])[-1]
            self.last = f'could not join {ssid} ({reason})'
            for p in await self.profiles():     # a failed new network is not kept
                if p['uuid'] not in before:
                    await nmcli('con', 'delete', 'uuid', p['uuid'])
            if prev:
                await nmcli('--wait', '40', 'con', 'up', 'id', prev, 'ifname', IFACE, timeout=50)
        finally:
            await run(['rm', '-f', HOLD], timeout=5)
            self.busy = False
            if self.log:
                self.log.info(f'wifi: {self.last}')

    async def forget(self, ssid):
        """Delete the saved network. The one it is on: answer first, then delete it, and
        open the robot's own network at once unless another saved one is joined."""
        con, cur_ssid, _ = await self.current()
        uuids = [p['uuid'] for p in await self.profiles() if p['ssid'] == ssid]
        if not uuids:
            return False, f'{ssid} is not saved'
        if self.busy:
            return False, 'already switching networks'
        if con and con != AP and cur_ssid == ssid:
            asyncio.ensure_future(self._forget_current(ssid, uuids))
            return True, (f'forgetting {ssid}: this page drops now. The robot joins another '
                          'saved network, else opens its own within about 20 s')
        gone = 0
        for uuid in uuids:
            code, _, _ = await nmcli('con', 'delete', 'uuid', uuid)
            gone += code == 0
        return gone > 0, f'forgot {ssid}' if gone else f'could not forget {ssid}'

    async def _forget_current(self, ssid, uuids):
        self.busy = True
        await run(['touch', HOLD], timeout=5)
        try:
            await asyncio.sleep(1.0)            # let the page get its answer first
            for uuid in uuids:
                await nmcli('con', 'delete', 'uuid', uuid)
            for _ in range(15):                 # another saved network in range?
                await asyncio.sleep(1.0)
                con, _, _ = await self.current()
                if con:
                    break
            if not con:
                await nmcli('--wait', '30', 'con', 'up', 'id', AP, 'ifname', IFACE, timeout=40)
            con, _, _ = await self.current()
            where = 'its own network' if con == AP else con or 'no network'
            self.last = f'forgot {ssid}; now on {where}'
        finally:
            await run(['rm', '-f', HOLD], timeout=5)
            self.busy = False
            if self.log:
                self.log.info(f'wifi: {self.last}')
