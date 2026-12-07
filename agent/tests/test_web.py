"""Web search, weather and songs (rainbow_agent.web) and when the agent offers them."""

import asyncio
import json

from rainbow_agent.config import Config
from rainbow_agent.guards import asked_to_play, wants_music, wants_search, wants_weather
from rainbow_agent.robot import SimRobot
from rainbow_agent.web import find_song, plain, search_results, timezone_city, Web
from test_agent import FakeLLM, make, message, tool_call


def run(coro):
    return asyncio.run(coro)


def offered(request):
    return {t['function']['name'] for t in request.get('tools') or []}


BRAVE = {'web': {'results': [
    {'title': 'FIFA World Cup 2022 - <strong>Argentina</strong>',
     'url': 'https://www.example.org/wc', 'description': 'Argentina won &amp; Messi...',
     'age': '2 days ago', 'extra_snippets': ['On penalties against France.']},
    {'title': 'Second', 'url': 'https://b.example.com/x', 'description': 'More.'},
]}}

FORECAST = {
    'current': {'temperature_2m': 4.2, 'apparent_temperature': 1.1, 'weather_code': 61,
                'wind_speed_10m': 12.0, 'precipitation': 0.3},
    'daily': {'weather_code': [61, 3], 'temperature_2m_max': [6.0, 5.0],
              'temperature_2m_min': [2.0, 1.0], 'precipitation_probability_max': [80, 20]},
}


class Getter:
    def __init__(self, *answers):
        self.answers = list(answers)
        self.requests = []

    def __call__(self, url, params, headers=None):
        self.requests.append((url, params, headers))
        return self.answers.pop(0)


def cfg(tmp_path):
    return Config(root=tmp_path, brave_key=tmp_path / 'brave_key',
                  weather_file=tmp_path / 'weather.yaml')


# Guards

def test_rainbow_is_not_rain_and_games_are_not_music():
    assert not wants_weather('Hey Rainbow, go to the kitchen')
    assert wants_weather('Rainbow, is it raining?') and wants_weather('what is the weather')
    assert wants_weather('do I need a coat today?')
    assert wants_music('play baby shark') and wants_music('Rainbow, play Let it go')
    assert wants_music('can you play some music?') and wants_music("let's play some music")
    assert not wants_music("let's play a game") and not wants_music('play with me')
    assert not wants_music('play hide and seek')
    assert asked_to_play('play baby shark') and asked_to_play("let's play some music")
    assert asked_to_play('put on some music') and asked_to_play('can you play frozen?')
    assert wants_music('I like to listen to music')
    assert not asked_to_play('I like to listen to music')
    assert not asked_to_play("let's play a game")


def test_search_only_when_asked_or_offered():
    assert wants_search('search for dinosaurs') and wants_search('can you look it up?')
    assert not wants_search('who won the world cup?')
    assert wants_search('yes please', 'I am not sure. Shall I search for it?')
    assert not wants_search('yes please', 'Do you want to play a game?')
    assert not wants_search('no thanks', 'Shall I search for it?')


# The web module

def test_search_results_are_short_and_plain():
    results = search_results(BRAVE)
    assert results[0] == {'title': 'FIFA World Cup 2022 - Argentina',
                          'snippet': 'Argentina won & Messi... On penalties against France.',
                          'site': 'example.org', 'age': '2 days ago'}
    assert results[1]['site'] == 'b.example.com'
    assert len(plain('word ' * 200, 50)) <= 53


def test_search_without_a_key_says_so(tmp_path, monkeypatch):
    monkeypatch.delenv('BRAVE_API_KEY', raising=False)
    web = Web(cfg(tmp_path), getter=Getter())
    result = run(web.search('world cup'))
    assert not result['ok'] and 'not set up' in result['message']


def test_search_sends_the_key_and_safe_search(tmp_path, monkeypatch):
    monkeypatch.delenv('BRAVE_API_KEY', raising=False)
    c = cfg(tmp_path)
    c.brave_key.write_text('secret\n')
    getter = Getter(BRAVE)
    result = run(Web(c, getter=getter).search('who won the world cup'))
    assert result['ok'] and result['results'][0]['site'] == 'example.org'
    _, params, headers = getter.requests[0]
    assert headers == {'X-Subscription-Token': 'secret'}
    assert params['q'] == 'who won the world cup' and params['safesearch'] == 'strict'


def test_weather_from_a_set_place(tmp_path):
    c = cfg(tmp_path)
    c.weather_file.write_text('place: Athens\n')
    getter = Getter({'results': [{'name': 'Athens', 'latitude': 37.98,
                                  'longitude': 23.73}]}, FORECAST, FORECAST)
    web = Web(c, getter=getter)
    result = run(web.weather())
    assert result['ok'] and result['place'] == 'Athens'
    assert result['now']['sky'] == 'light rain' and result['now']['temperature_c'] == 4.2
    assert result['forecast'][1] == {'day': 'tomorrow', 'sky': 'cloudy', 'min_c': 1.0,
                                     'max_c': 5.0, 'chance_of_rain_percent': 20}
    assert getter.requests[0][1]['name'] == 'Athens'
    assert getter.requests[1][1]['latitude'] == 37.98
    run(web.weather())                      # the place is looked up once
    assert len(getter.requests) == 3


def test_weather_failure_is_reported(tmp_path):
    c = cfg(tmp_path)
    c.weather_file.write_text('latitude: 59.3\nlongitude: 18.1\n')

    def broken(url, params, headers=None):
        raise OSError('no network')
    result = run(Web(c, getter=broken).weather())
    assert not result['ok'] and 'OSError' in result['message']


def test_timezone_city(monkeypatch):
    monkeypatch.setenv('TZ', 'America/New_York')
    assert timezone_city() == 'New York'


def test_song_skips_adult_and_live_videos():
    info = {'entries': [
        {'title': 'Adult', 'url': 'u1', 'age_limit': 18},
        {'title': 'Live', 'url': 'u2', 'is_live': True},
        {'title': 'Baby Shark Dance', 'url': 'u3', 'duration': 137,
         'http_headers': {'User-Agent': 'UA', 'Cookie': 'no'}},
    ]}
    song = find_song('baby shark', extract=lambda q: info)
    assert song == {'title': 'Baby Shark Dance', 'url': 'u3', 'headers': {'User-Agent': 'UA'},
                    'duration': 137}
    assert find_song('x', extract=lambda q: {'entries': []}) is None


def test_song_lookup_errors_are_reported(tmp_path):
    def broken(q):
        raise RuntimeError('YouTube changed')
    result = run(Web(cfg(tmp_path), extract=broken).song('baby shark'))
    assert not result['ok'] and 'could not find' in result['message']


# The conversation

class FakeWeb:
    def __init__(self):
        self.calls = []

    async def search(self, query):
        self.calls.append(('search', query))
        return {'ok': True, 'results': [{'title': 'Argentina', 'snippet': 'won'}]}

    async def weather(self):
        self.calls.append(('weather',))
        return {'ok': True, 'now': {'sky': 'sunny', 'temperature_c': 20}}

    async def song(self, query):
        self.calls.append(('song', query))
        return {'ok': True, 'title': 'Baby Shark Dance', 'url': 'https://yt/audio',
                'headers': {'User-Agent': 'UA'}}


def with_web(*script):
    conv, llm, robot = make(*script)
    conv.web = FakeWeb()
    return conv, llm, robot


def test_internet_tools_are_offered_only_when_asked():
    conv, llm, _ = with_web(message('A joke!'), message('Who knows!'))
    run(conv.user_says('tell me a joke'))
    run(conv.user_says('who won the world cup?'))
    for request in llm.requests:
        assert not offered(request) & {'web_search', 'weather', 'play_music'}


def test_search_when_asked():
    conv, llm, robot = with_web(
        message(calls=[tool_call('web_search', query='world cup winner')]),
        message('Argentina won it!'))
    assert run(conv.user_says('search who won the world cup')) == 'Argentina won it!'
    assert 'web_search' in offered(llm.requests[0])
    assert conv.web.calls == [('search', 'world cup winner')]
    assert robot.calls == []                        # never sent to the robot


def test_yes_to_the_offer_allows_one_search():
    conv, llm, _ = with_web(
        message('I am not sure. Shall I search for it?'),
        message(calls=[tool_call('web_search', query='world cup')]), message('Argentina!'),
        message('Bye!'))
    run(conv.user_says('who won the world cup?'))
    assert 'web_search' not in offered(llm.requests[0])
    run(conv.user_says('yes please'))
    assert 'web_search' in offered(llm.requests[1])
    run(conv.user_says('cool, thanks'))
    assert 'web_search' not in offered(llm.requests[-1])


def test_a_tool_not_offered_is_refused():
    conv, _, _ = with_web(message(calls=[tool_call('web_search', query='x')]),
                          message('Hmm.'))
    run(conv.user_says('what is a dinosaur?'))
    assert conv.web.calls == []
    assert 'not available' in json.loads(conv.messages[2]['content'])['message']


def test_weather_question_gets_the_weather_tool():
    conv, llm, _ = with_web(message(calls=[tool_call('weather')]), message('Sunny, 20!'))
    assert run(conv.user_says('Rainbow, what is the weather like?')) == 'Sunny, 20!'
    assert offered(llm.requests[0]) >= {'weather'}
    assert 'web_search' not in offered(llm.requests[0])
    assert conv.web.calls == [('weather',)]


def test_play_finds_the_song_plays_it_and_stops_listening():
    conv, llm, robot = with_web(
        message(calls=[tool_call('play_music', query='baby shark')]),
        message('Here comes Baby Shark!'))
    assert run(conv.user_says('play baby shark')) == 'Here comes Baby Shark!'
    assert robot.calls == [('play_music', {'url': 'https://yt/audio',
                                           'title': 'Baby Shark Dance',
                                           'headers': {'User-Agent': 'UA'}})]
    assert robot.playing == 'Baby Shark Dance'
    assert conv.go_on is False
    tool_result = json.loads(conv.messages[2]['content'])
    assert 'url' not in tool_result                 # the model gets the title only


def test_play_request_answered_with_words_is_retried():
    conv, llm, robot = with_web(
        message('Which version would you like?'),
        message(calls=[tool_call('play_music', query='let it go')]), message('Let it go!'))
    run(conv.user_says('play let it go'))
    assert robot.calls[0][0] == 'play_music'


def test_no_web_means_no_internet():
    llm = FakeLLM(message(calls=[tool_call('weather')]), message('I cannot check.'))
    from rainbow_agent.conversation import Conversation
    conv = Conversation(llm, 'm', SimRobot(time_scale=0.0), Config())
    run(conv.user_says('is it raining?'))
    assert 'no internet' in json.loads(conv.messages[2]['content'])['message']


def test_a_reply_with_end_conversation_is_the_one_spoken():
    from rainbow_agent.conversation import Conversation
    llm = FakeLLM(message('Light rain today, take an umbrella!',
                          calls=[tool_call('end_conversation')]))
    conv = Conversation(llm, 'm', SimRobot(time_scale=0.0), Config())
    assert run(conv.user_says('thanks, bye')) == 'Light rain today, take an umbrella!'
    assert conv.go_on is False and len(llm.requests) == 1
    assert conv.messages[-1]['role'] == 'tool'      # every tool call has its result


def test_music_talk_is_not_forced_into_a_song():
    conv, llm, robot = with_web(message('I love music too!'))
    assert run(conv.user_says('I like to listen to music')) == 'I love music too!'
    assert len(llm.requests) == 1 and robot.calls == []
