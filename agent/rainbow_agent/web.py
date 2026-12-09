"""The robot's window on the internet: web search (Brave), the weather (Open-Meteo)
and songs (YouTube, found with yt-dlp).

Only the agent's tools use it, and only on the turns the guards allow
(guards.wants_search, guards.wants_weather): nothing said leaves the house
otherwise. Search sends the model's query to Brave (key in <root>/data/brave_key
or $BRAVE_API_KEY), with safe search strict. The weather sends only the place
set in <root>/data/weather.yaml ({place: Stockholm}, or latitude/longitude),
else the city of this Mac's time zone. A song is looked up on YouTube (yt-dlp, no
key): its audio stream's URL goes to the robot, whose speech node plays it with
ffmpeg (the URL is good for hours, from the same home internet connection).

Every call returns a dict for the model ({'ok': ..., 'message': ...}); network
failures are reported, never raised.
"""

import asyncio
import html
import json
import os
from pathlib import Path
import re
import time
import urllib.error
import urllib.parse
import urllib.request

import yaml

BRAVE_URL = 'https://api.search.brave.com/res/v1/web/search'
FORECAST_URL = 'https://api.open-meteo.com/v1/forecast'
GEOCODE_URL = 'https://geocoding-api.open-meteo.com/v1/search'
USER_AGENT = 'rainbow-agent/0.1'
TIMEOUT = 8.0
MAX_RESULTS = 4
MAX_SNIPPET = 300

# WMO weather codes (Open-Meteo), in words a child understands
WEATHER_CODES = {
    0: 'clear sky', 1: 'mostly clear', 2: 'partly cloudy', 3: 'cloudy',
    45: 'foggy', 48: 'foggy with frost',
    51: 'light drizzle', 53: 'drizzle', 55: 'heavy drizzle',
    56: 'freezing drizzle', 57: 'freezing drizzle',
    61: 'light rain', 63: 'rain', 65: 'heavy rain',
    66: 'freezing rain', 67: 'freezing rain',
    71: 'light snow', 73: 'snow', 75: 'heavy snow', 77: 'snow grains',
    80: 'rain showers', 81: 'rain showers', 82: 'heavy rain showers',
    85: 'snow showers', 86: 'heavy snow showers',
    95: 'thunderstorm', 96: 'thunderstorm with hail', 99: 'thunderstorm with hail',
}


def _get_json(url, params, headers=None):
    """GET url?params as JSON (blocking; run it in a thread)."""
    request = urllib.request.Request(
        f'{url}?{urllib.parse.urlencode(params)}',
        headers={'User-Agent': USER_AGENT, 'Accept': 'application/json', **(headers or {})})
    with urllib.request.urlopen(request, timeout=TIMEOUT) as response:
        return json.loads(response.read().decode('utf-8'))


def plain(text, limit=MAX_SNIPPET):
    """A snippet as plain text: no tags (Brave marks matches with <strong>), entities
    decoded, at most limit characters."""
    text = html.unescape(re.sub(r'<[^>]+>', '', str(text or '')))
    text = ' '.join(text.split())
    return text if len(text) <= limit else text[:limit].rsplit(' ', 1)[0] + '...'


def search_results(data, limit=MAX_RESULTS):
    """Brave's answer as a short list for the model: title, snippet, site, age."""
    out = []
    for r in ((data or {}).get('web') or {}).get('results') or []:
        item = {'title': plain(r.get('title'), 120),
                'snippet': plain(' '.join([r.get('description') or '',
                                           *(r.get('extra_snippets') or [])[:1]]))}
        site = urllib.parse.urlparse(r.get('url') or '').netloc
        if site:
            item['site'] = site.removeprefix('www.')
        if r.get('age'):
            item['age'] = plain(r['age'], 40)
        out.append(item)
        if len(out) == limit:
            break
    return out


def describe_weather(data, place):
    """Open-Meteo's forecast as a few facts for the model."""
    current = data.get('current') or {}
    daily = data.get('daily') or {}
    out = {'ok': True, 'place': place}
    if current:
        out['now'] = {
            'sky': WEATHER_CODES.get(current.get('weather_code'), 'unknown'),
            'temperature_c': current.get('temperature_2m'),
            'feels_like_c': current.get('apparent_temperature'),
            'wind_kmh': current.get('wind_speed_10m'),
            'precipitation_mm': current.get('precipitation'),
        }
    days = []
    for i, name in enumerate(['today', 'tomorrow']):
        try:
            days.append({
                'day': name,
                'sky': WEATHER_CODES.get(daily['weather_code'][i], 'unknown'),
                'min_c': daily['temperature_2m_min'][i],
                'max_c': daily['temperature_2m_max'][i],
                'chance_of_rain_percent': daily['precipitation_probability_max'][i],
            })
        except (KeyError, IndexError, TypeError):
            break
    if days:
        out['forecast'] = days
    return out


def timezone_city():
    """The city of this computer's time zone ('Europe/Stockholm' -> 'Stockholm')."""
    zone = os.environ.get('TZ', '')
    if not zone:
        try:
            zone = str(Path('/etc/localtime').resolve()).split('zoneinfo/', 1)[1]
        except (IndexError, OSError):
            return ''
    return zone.rsplit('/', 1)[-1].replace('_', ' ')


class Web:
    """search(query), weather() and song(query); getter and extract are replaced in
    tests."""

    def __init__(self, cfg, getter=_get_json, extract=None):
        self.cfg = cfg
        self.get = getter
        self.extract = extract      # yt-dlp's search (None: the real one)
        self._place = None          # (name, latitude, longitude), looked up once

    def brave_key(self):
        key = os.environ.get('BRAVE_API_KEY', '').strip()
        if not key and self.cfg.brave_key.exists():
            key = self.cfg.brave_key.read_text().strip()
        return key

    async def _fetch(self, url, params, headers=None):
        return await asyncio.to_thread(self.get, url, params, headers)

    async def search(self, query):
        query = ' '.join(str(query or '').split())[:200]
        if not query:
            return {'ok': False, 'message': 'no search words given'}
        key = self.brave_key()
        if not key:
            return {'ok': False, 'message': 'web search is not set up (no Brave key): say '
                    'you cannot search the internet right now'}
        try:
            data = await self._fetch(BRAVE_URL, {
                'q': query, 'count': MAX_RESULTS + 2, 'safesearch': 'strict',
                'text_decorations': 'false', 'extra_snippets': 'true'},
                {'X-Subscription-Token': key})
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as e:
            return {'ok': False, 'message': f'the search did not work ({_why(e)})'}
        results = search_results(data)
        if not results:
            return {'ok': True, 'query': query, 'results': [],
                    'message': 'nothing found: say so'}
        return {'ok': True, 'query': query, 'results': results,
                'today': time.strftime('%d %B %Y'),
                'message': 'answer from these results only, in one or two short sentences; '
                           'if they do not answer the question, say you could not find it'}

    async def song(self, query):
        """A song for the robot to play: {'ok', 'title', 'url', ...} or why not."""
        query = ' '.join(str(query or '').split())[:150]
        if not query:
            return {'ok': False, 'message': 'no song given'}
        try:
            found = await asyncio.to_thread(find_song, query, self.extract,
                                            self.cfg.deno)
        except Exception as e:  # yt-dlp raises its own errors (YouTube changes often)
            return {'ok': False, 'message': f'could not find the song ({type(e).__name__})'}
        if not found:
            return {'ok': False, 'message': f'found no song for "{query}"'}
        return {'ok': True, **found}

    async def place(self):
        """Where the weather is for: weather.yaml, else the time zone's city."""
        if self._place:
            return self._place
        settings = {}
        if self.cfg.weather_file.exists():
            settings = yaml.safe_load(self.cfg.weather_file.read_text()) or {}
        name = str(settings.get('place') or '').strip() or timezone_city()
        if settings.get('latitude') is not None and settings.get('longitude') is not None:
            self._place = (name or 'home', float(settings['latitude']),
                           float(settings['longitude']))
            return self._place
        if not name:
            return None
        data = await self._fetch(GEOCODE_URL, {'name': name, 'count': 1, 'format': 'json'})
        found = (data or {}).get('results') or []
        if not found:
            return None
        self._place = (found[0].get('name') or name, float(found[0]['latitude']),
                       float(found[0]['longitude']))
        return self._place

    async def weather(self):
        try:
            place = await self.place()
            if place is None:
                return {'ok': False, 'message': 'I do not know where home is for the '
                        'weather (no place set): say so'}
            name, lat, lon = place
            data = await self._fetch(FORECAST_URL, {
                'latitude': lat, 'longitude': lon, 'timezone': 'auto', 'forecast_days': 2,
                'current': 'temperature_2m,apparent_temperature,weather_code,'
                           'wind_speed_10m,precipitation',
                'daily': 'weather_code,temperature_2m_max,temperature_2m_min,'
                         'precipitation_probability_max'})
        except (urllib.error.URLError, TimeoutError, ValueError, OSError, KeyError) as e:
            return {'ok': False, 'message': f'could not get the weather ({_why(e)})'}
        out = describe_weather(data, name)
        out['message'] = ('answer what they asked in one or two short sentences, with round '
                          'numbers in degrees Celsius')
        return out


def find_song(query, extract=None, deno=None):
    """The best YouTube match for query: {'title', 'url' (audio stream), 'headers',
    'duration'}; None if nothing fits. Blocking (yt-dlp); run it in a thread. deno: the
    agent's own Deno (install.sh), which YouTube's JavaScript challenges need."""
    if extract is None:
        import yt_dlp

        def extract(q):
            opts = {'quiet': True, 'no_warnings': True, 'skip_download': True,
                    'noplaylist': True, 'format': 'bestaudio[ext=m4a]/bestaudio/best',
                    # IPv4: the stream URL is tied to the address that asked; the robot
                    # shares the Mac's public IPv4 (NAT), not its IPv6 address
                    'source_address': '0.0.0.0',
                    'js_runtimes': {'deno': {'path': str(deno)} if deno else {}}}
            with yt_dlp.YoutubeDL(opts) as ydl:
                return ydl.extract_info(f'ytsearch3:{q}', download=False)
    info = extract(query) or {}
    for entry in info.get('entries') or [info]:
        if not entry or not entry.get('url') or (entry.get('age_limit') or 0) >= 18:
            continue
        if entry.get('is_live'):
            continue
        return {'title': plain(entry.get('title'), 120),
                'url': entry['url'],
                'headers': {k: v for k, v in (entry.get('http_headers') or {}).items()
                            if k in ('User-Agent', 'Referer', 'Origin')},
                'duration': entry.get('duration')}
    return None


def _why(error):
    if isinstance(error, urllib.error.HTTPError):
        return f'HTTP {error.code}'
    return type(error).__name__
