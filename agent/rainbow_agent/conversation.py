"""A conversation with Rainbow: the session and the model's tool loop.

One turn: the user's text (or a robot event) goes to the model with the
system prompt (persona + the robot's current state), the session so far and
the tools. The model may call skills (at most max_tool_calls per turn); each
result goes back to it, and its final text is the reply, to be spoken.

Turns run one at a time. After session_idle seconds without a turn, a new
session starts. With a memory (rainbow_agent.memory), the finished session is
summarised and stored in the background, and a new session starts by
recalling what is relevant to its first words; memory failures are logged and
never break the conversation.

Robot events: a failure starts a turn (the robot should tell someone); other
events are noted and the model sees them with the next turn.

Guards (rainbow_agent.guards): a clear request for an action that got no tool
call is retried once, with a note that nothing happened (llama-server's
tool_choice "required" does not force a call with this model); invented place descriptions and
rooms are dropped; only one move runs per turn.

The internet (rainbow_agent.web): web_search, weather and play_music are offered
only on the turns that ask for them (guards.wants_search, wants_weather,
wants_music); a call to one that was not offered is refused. A song found plays
on the robot and ends the conversation (it would hear the music as speech).

Status (rainbow_agent.status, for Foxglove): each turn reports thinking, the skill
being called, the reply, its time, tool calls and tokens, and the session's size.
"""

import asyncio
import json
import re
import time

from rainbow_agent.guards import (asked_to_play, check_remember_face, ground_args, MOVES,
                                  said_no, said_yes, says_goodbye, wants_action, wants_music,
                                  wants_other_first, wants_photo, wants_relocalize, wants_search,
                                  wants_weather, wants_where)
from rainbow_agent.persona import last_here, system_prompt, when
from rainbow_agent.skills import ON_REQUEST, tools_for
from rainbow_agent.status import Status

EVENT_PREFIX = '[Robot event] '
# Events the agent answers at once (the others wait for the next thing said)
SPOKEN_EVENTS = {'failed', 'face_unknown', 'face_joined', 'caller'}
NUDGE = (EVENT_PREFIX + 'You answered without calling a tool, so nothing happened. '
         'Call the matching tool now; do not reply with text.')
NAME_CHECK = re.compile(r'did\s+i\s+get\s+(that|your\s+name)\s+right', re.IGNORECASE)
SWITCH_NUDGE = (EVENT_PREFIX + 'They want you to meet the other person first: call '
                'switch_face now; do not reply with text.')
PHOTO_NUDGE = (EVENT_PREFIX + 'You have not taken a photo, so you cannot know what is there. '
               'Call capture_photo now; do not reply with text.')
WHERE_NUDGE = (EVENT_PREFIX + 'You have not checked where you are now (you may have moved, '
               'and a photo can show another room through a door). Call where_am_i now; '
               'do not reply with text.')
ASK_TO_TURN = "I still don't know. Can I turn around?"
MAX_SENTENCES = 3
MAX_WORDS = 40
TRANSLATE = ('Translate what the person said from Greek into English. Write only the '
             'translation, nothing else. Write names of people and places in Latin '
             'letters (Στέφανος: Stefanos, κουζίνα: kitchen).')
TO_GREEK = ('Translate this into simple, natural Greek, in the Greek alphabet. Write only '
            'the translation, nothing else.')
GREEK_NOTE = ('They spoke Greek: «{greek}». Reply in Greek, in the Greek alphabet, '
              'never in English.')


def has_greek(text):
    """Mostly Greek letters (a reply may carry a Latin name)."""
    greek = sum('\u0370' <= c <= '\u03ff' or '\u1f00' <= c <= '\u1fff' for c in text)
    return greek > sum(c.isascii() and c.isalpha() for c in text)


# Emoji and pictographs, and markdown marks: espeak would read them out or choke
_UNSPEAKABLE = re.compile(r'[\U0001F000-\U0001FAFF☀-➿️‍]|[*_#`]+')


def speakable(text):
    """The reply as one plain line for espeak: no emoji, markdown or line breaks."""
    text = _UNSPEAKABLE.sub('', text)
    text = re.sub(r'^\s*(?:[-•]|\d+\.)\s+', '', text, flags=re.MULTILINE)
    # At most a few sentences: a looping model must not make the robot ramble
    sentences = re.split(r'(?<=[.!?])\s+', ' '.join(text.split()))
    text = ' '.join(sentences[:MAX_SENTENCES])
    words = text.split()
    if len(words) > MAX_WORDS:
        text = ' '.join(words[:MAX_WORDS]).rstrip(',;:') + '.'
    return text


def describe_stranger(event):
    """A face_unknown event: alone, among others (ask whom to meet first), or the next
    stranger after a face was saved."""
    if event.get('after'):
        return (f"I have learned {event['after']}'s face; someone else I do not know is here "
                'too and I turned my head to them: ask their name')
    others = list(event.get('others_known') or [])
    unknown = int(event.get('others_unknown') or 0)
    if not others and not unknown:
        return 'someone I do not know has been in front of my camera for a few seconds'
    parts = []
    if unknown:
        parts.append('another person I do not know' if unknown == 1
                     else f'{unknown} other people I do not know')
    if others:
        parts.append(' and '.join(others) + ', whom I know')
    note = (f'someone I do not know is in front of my camera, with {" and ".join(parts)}; '
            'I turned my head to the closest one I do not know. ')
    if unknown:
        return note + ('Greet them and ask which of them I should get to know first: the '
                       'one I am looking at, or the other one (switch_face turns to the '
                       'other one); then ask that one their name')
    return note + 'Greet them all and ask the one I am looking at their name'


def describe_event(event):
    kind = event.get('kind')
    if kind == 'arrived':
        return f"arrived at the {event['place']}"
    if kind == 'failed':
        return event.get('message') or f"could not get to the {event.get('place')}"
    if kind == 'lost':
        return 'I turned around but still do not know where I am'
    if kind == 'localized':
        return 'I looked around and now I know where I am'
    if kind == 'relocalized':
        return ('I worked out where I am from my lidar' if event.get('confirmed') else
                'I worked out roughly where I am from my lidar; it settles when I move')
    if kind == 'relocalize_help':
        return 'my lidar could not tell where I am'
    if kind == 'face_seen':
        if event.get('greet'):
            return (f"I can see {event.get('name')} (face recognition), who just came by"
                    f'{last_here(event)}: greet them by name in a few words (a long time '
                    'away: welcome them back)')
        greeted = event.get('last_greeted')
        return (f"I can see {event.get('name')} (face recognition)"
                + (f'; I greeted them {when(greeted)}' if greeted else ''))
    if kind == 'battery_low':
        return (f"my battery is empty ({event.get('volts')} V): I stopped everything and "
                'will not drive until I am charged; I already said so out loud')
    if kind == 'battery_ok':
        return 'my battery is charged again; I can drive again'
    if kind == 'caller':
        name = event.get('name')
        if event.get('greet') is False:
            return (f'{name} just called me ("hey Rainbow") and I turned to look at them '
                    f'(face recognition); I greeted them {when(event["last_greeted"])}' if
                    event.get('last_greeted') else f'{name} just called me ("hey Rainbow")'
                    ) + ': no greeting again, just ask what they want in a few words'
        return (f'{name} just called me ("hey Rainbow") and I turned to look at them (face '
                f'recognition){last_here(event)}: greet {name} by name in a fun, fancy way, '
                'in one or two short sentences')
    if kind == 'face_unknown':
        return describe_stranger(event)
    if kind == 'face_joined':
        who = event.get('name') or 'someone I do not know'
        if event.get('greet') is False:
            return f'{who} is here too (face recognition); I greeted them a while ago'
        return (f'{who} just came into view while I am talking with someone else: say a '
                'quick hello to them and that you will get to them in a moment, then repeat '
                'your last question to the person you were talking to (do not ask the '
                'newcomer anything yet, and never save their face now)')
    if kind == 'track_lost':
        return f"I lost sight of the {event.get('target')} I was following with my head"
    if kind == 'lifted':
        return 'someone picked me up: I stopped and will not drive until I am put down'
    if kind == 'put_down':
        if event.get('relocalizing'):
            return ('I was put down somewhere: I no longer know where I am until I '
                    'look around')
        return 'I was put down'
    if kind == 'stopped_by_voice':
        return ('someone said stop, so I stopped everything: moving, my head, talking, and '
                'the conversation is over until they call me again')
    if kind == 'cancelled':
        return f"the trip to the {event.get('place')} was cancelled"
    if kind == 'link_restored':
        away = '; '.join(describe_event(e) for e in event.get('while_away') or [])
        return 'reconnected to my body' + (f'; while I was away: {away}' if away else '')
    return json.dumps(event)


def skill_line(name, args, result):
    """'turn(degrees=90) -> turned 90 degrees', for the log and Foxglove."""
    args_text = ', '.join(f'{k}={v!r}' for k, v in (args or {}).items())
    status = result.get('message') or ('ok' if result.get('ok') else 'failed')
    return f'{name}({args_text}) -> {status}'


class Conversation:

    def __init__(self, llm, model, robot, cfg, on_tool=None, memory=None, log=print,
                 status=None, web=None):
        self.llm = llm                  # an openai.AsyncOpenAI (or a fake in tests)
        self.model = model
        self.robot = robot
        self.cfg = cfg
        self.on_tool = on_tool          # callback(name, args, result), for display
        self.web = web                  # rainbow_agent.web.Web (None: no internet)
        self.allowed = set()            # on-request tools offered in this turn
        self.offer_relocalize = 0       # where_am_i asked whether it may turn: next 2 turns
        self.lock = asyncio.Lock()
        self.messages = []
        self.pending_events = []
        self.confirmed_names = set()   # names the person said yes to (remember_face)
        self.unsaved_names = set()     # confirmed, but remember_face did not save them
        self.forgotten = set()         # names forgotten (forget_face) in this session
        self.looks_different = set()   # names saved with a face unlike the one in view
        self.whom_first = False        # asked which of two strangers to meet first
        self.several_people = False    # more than one person in view: switch_face offered
        self.asides = set()            # ids of replies to a newcomer (face_joined)
        self.greeted = set()           # callers greeted by name in this session
        self.last_turn = 0.0
        self.memory = memory
        self.log = log
        self.memories = []              # recalled for this session
        self.session_started = time.time()
        self._storing = set()
        self.status = status or Status(robot, model)
        self.turns = 0
        self.tokens = [0, 0]            # prompt, completion: this turn
        self.turn_calls = 0
        # After the latest reply: go on listening for an answer without the wake word
        # (True, the default) or the conversation is over (end_conversation was called)
        self.go_on = True
        # The language of the last person's words ('en' or 'el', from Whisper): the
        # replies, robot events included, follow it until a new session
        self.language = 'en'

    def on_request(self, said):
        """The internet tools this turn's words ask for."""
        allowed = set()
        if wants_search(said, self._last_reply()):
            allowed.add('web_search')
        if wants_weather(said):
            allowed.add('weather')
        if wants_music(said):
            allowed.add('play_music')
        return allowed

    async def internet(self, name, args):
        """web_search, weather or play_music, if this turn offered it."""
        if name not in self.allowed:
            return {'ok': False, 'message': f'{name} is not available: they did not ask for it'}
        if self.web is None:
            return {'ok': False, 'message': 'no internet here: say you cannot do that now'}
        self.status.set(phase='calling_skill', skill=name)
        try:
            if name == 'web_search':
                result = await self.web.search(args.get('query'))
            elif name == 'weather':
                result = await self.web.weather()
            else:
                result = await self.play(args.get('query'))
        finally:
            self.status.set(phase='thinking', skill='')
        self.status.set(last_skill=skill_line(name, args, result))
        return result

    async def play(self, query):
        """Find the song and have the robot play it; the conversation ends with it."""
        found = await self.web.song(query)
        if not found.get('ok'):
            return found
        result = await self.robot.call('play_music', {
            'url': found['url'], 'title': found['title'], 'headers': found.get('headers') or {}})
        if not result.get('ok'):
            return {'ok': False, 'message': result.get('message') or 'could not play it'}
        self.go_on = False          # listening now would take the music for speech
        return {'ok': True, 'title': found['title'],
                'message': f'playing "{found["title"]}" now: say so in a few words (the '
                           'song name only, no questions); it plays until someone says stop'}

    def forget_name(self, name):
        """A face forgotten: its name is not the speaker's, nor confirmed, any more."""
        low = name.lower()
        self.forgotten.add(low)
        self.confirmed_names = {n for n in self.confirmed_names if n.lower() != low}
        self.unsaved_names = {n for n in self.unsaved_names if n.lower() != low}
        self.greeted = {n for n in self.greeted if n.lower() != low}
        self.looks_different.discard(low)

    def new_session(self):
        """Start afresh; the finished session goes to memory in the background."""
        if self.memory is not None and self.messages:
            task = asyncio.ensure_future(self._store(self.messages, self.session_started))
            self._storing.add(task)
            task.add_done_callback(self._storing.discard)
        self.messages = []
        self.pending_events = []
        self.confirmed_names = set()   # names the person said yes to (remember_face)
        self.unsaved_names = set()     # confirmed, but remember_face did not save them
        self.forgotten = set()         # names forgotten (forget_face) in this session
        self.looks_different = set()   # names saved with a face unlike the one in view
        self.whom_first = False        # asked which of two strangers to meet first
        self.several_people = False    # more than one person in view: switch_face offered
        self.asides = set()            # ids of replies to a newcomer (face_joined)
        self.greeted = set()           # callers greeted by name in this session
        self.language = 'en'
        self.memories = []
        self.session_started = time.time()
        self.turns = 0
        self.status.session_started = None
        self.status.set(session_turns=0, memories=0)

    async def _store(self, messages, started):
        try:
            stored = await self.memory.store_session(messages, started)
            if stored:
                self.log(f'remembered: {stored[0]} facts: {stored[1]}')
        except Exception as e:  # memory must never break the conversation
            self.log(f'could not store the session: {type(e).__name__}: {e}')

    async def close(self):
        """End the session now (shutdown) and wait until it is stored."""
        self.new_session()
        if self._storing:
            await asyncio.gather(*self._storing, return_exceptions=True)

    def close_if_idle(self):
        """End the session if it has been idle long enough (call now and then)."""
        if self.messages and time.monotonic() - self.last_turn > self.cfg.session_idle:
            self.new_session()

    async def _recall(self, text):
        if self.memory is None:
            return
        try:
            self.memories = await self.memory.recall(text)
        except Exception as e:
            self.log(f'could not recall: {type(e).__name__}: {e}')

    async def translate(self, text, to='en'):
        """Greek words into English (to 'en'): the guards, the grounding of names and
        places and the yes/no checks all work on English words. The model replies in
        Greek; to 'el' turns a reply it wrote in English anyway into Greek."""
        try:
            response = await self.llm.chat.completions.create(
                model=self.model, temperature=0.0, max_tokens=200, messages=[
                    {'role': 'system', 'content': TRANSLATE if to == 'en' else TO_GREEK},
                    {'role': 'user', 'content': text}])
            english = (response.choices[0].message.content or '').strip()
        except Exception as e:
            self.log(f'could not translate: {type(e).__name__}: {e}')
            return text
        return english or text

    async def user_says(self, text, speaker=None, speaker_greet=None, language='en'):
        """The user's words (already transcribed). Returns the reply text.

        language: what Whisper heard ('en' or 'el'). Greek is translated into English
        for the agent, which then replies in Greek.

        speaker: who is talking, by face recognition (they called the robot): greeted
        by name, once per session. speaker_greet False: the robot greeted them within
        the hour (its people record), so not again."""
        async with self.lock:
            self._maybe_new_session()
            self.language = 'el' if language == 'el' else 'en'
            greek = None
            if self.language == 'el':
                greek = text
                text = await self.translate(greek)
                self.log(f'translated: {greek!r} -> {text!r}')
            if not self.messages:
                await self._recall(text)
            for note in self.pending_events:
                self.messages.append({'role': 'user', 'content': EVENT_PREFIX + note})
            self.pending_events = []
            if speaker and speaker.lower() in self.forgotten:
                speaker = None      # forgotten: a stranger now, whatever the robot says
            if speaker and speaker_greet is False:
                self.greeted.add(speaker)
            if speaker and speaker not in self.greeted:
                self.greeted.add(speaker)
                self.messages.append({'role': 'user', 'content': EVENT_PREFIX + (
                    f'{speaker} is the one talking to me (face recognition): start the '
                    f'reply by greeting {speaker} by name in a fun, fancy way, then answer.')})
            elif speaker:
                # Every turn: the agent asked a recognised owner their name again when
                # Whisper turned their words into nonsense
                self.messages.append({'role': 'user', 'content': EVENT_PREFIX + (
                    f'{speaker} is talking to me (face recognition): I know them; never '
                    'ask their name. If their words make no sense, ask them to say it '
                    'again.')})
            self.messages.append({'role': 'user', 'content': text})
            if greek:
                # Right after their words: the rule at the end of the system prompt alone
                # was not enough (the model answered the English translation in English)
                self.messages.append({'role': 'user', 'content': EVENT_PREFIX +
                                      GREEK_NOTE.format(greek=greek)})
            if said_no(text) and NAME_CHECK.search(self._latest_reply()):
                # Misheard a name (Whisper spells uncommon names its own way): asking
                # again gets the same mistake; letters are heard right
                self.messages.append({'role': 'user', 'content': EVENT_PREFIX +
                                      'I misheard their name: ask them to spell it, letter '
                                      'by letter.'})
            reply = await self._reported_turn(text)
            if self.go_on and says_goodbye(text) and not (reply or '').rstrip().endswith('?'):
                # Only "ok, thanks" (or bye, never mind): the model kept listening after
                # "You're welcome" and the head followed them on (2026-12-12)
                self.go_on = False
                self.log(f'conversation over: {text!r} is a goodbye')
            if greek and reply and not has_greek(reply):
                greek_reply = await self.translate(reply, 'el')
                self.log(f'reply in Greek: {reply!r} -> {greek_reply!r}')
                reply = greek_reply
            return reply

    async def handled_locally(self, text, action):
        """The robot understood a simple command itself; keep the session in step."""
        async with self.lock:
            self._maybe_new_session()
            self.messages.append({'role': 'user', 'content': text})
            self.messages.append({'role': 'user', 'content': EVENT_PREFIX +
                                  f'I understood that myself and {action}; already answered.'})
            self.last_turn = time.monotonic()

    async def robot_event(self, event):
        """An event from the robot. Returns a reply to speak, or None (always in quiet mode)."""
        note = describe_event(event)
        spoken = event.get('kind') in SPOKEN_EVENTS or (
            event.get('kind') == 'face_seen' and event.get('greet'))
        if event.get('kind') == 'face_joined' and event.get('greet') is False:
            spoken = False          # greeted within the hour: no hello again
        if getattr(self.robot, 'quiet', False):
            spoken = False          # quiet: say nothing unless someone talks to us
        if not spoken:
            self.pending_events.append(note)
            return None
        async with self.lock:
            if event.get('kind') == 'caller':
                self._maybe_new_session()
            self.messages.append({'role': 'user', 'content': EVENT_PREFIX + note})
            if event.get('kind') == 'face_unknown':
                self.whom_first = bool(event.get('others_unknown'))
                self.several_people = bool(event.get('others_unknown')
                                           or event.get('others_known') or event.get('after'))
            if event.get('kind') == 'face_joined':
                self.several_people = True
            reply = await self._reported_turn()
            if event.get('kind') == 'face_joined' and self.messages[-1]['role'] == 'assistant':
                # A hello to the newcomer: the question before it is still the open one
                self.asides.add(id(self.messages[-1]))
            if event.get('kind') == 'caller' and reply:
                self.greeted.add(str(event.get('name')))
            return reply

    def _maybe_new_session(self):
        if self.messages and time.monotonic() - self.last_turn > self.cfg.session_idle:
            self.new_session()

    def _latest_reply(self):
        for m in reversed(self.messages[:-1]):
            if m['role'] == 'assistant' and m.get('content') and id(m) not in self.asides:
                return m['content']
        return ''

    def asked_question(self):
        """The robot's latest words were a question (its answer is coming)."""
        for m in reversed(self.messages):
            if m['role'] == 'assistant' and m.get('content') and id(m) not in self.asides:
                return m['content'].rstrip().endswith('?')
            if m['role'] == 'user' and isinstance(m['content'], str) \
                    and not m['content'].startswith(EVENT_PREFIX):
                return False
        return False

    def _last_reply(self):
        """The robot's last spoken reply before the person's latest words."""
        seen_user = False
        for m in reversed(self.messages):
            if m['role'] == 'user' and isinstance(m['content'], str) \
                    and not m['content'].startswith(EVENT_PREFIX):
                seen_user = True
            elif seen_user and m['role'] == 'assistant' and m.get('content') \
                    and id(m) not in self.asides:
                return m['content']
        return ''

    def _recent_user_words(self, n=3):
        said = [m['content'] for m in self.messages
                if m['role'] == 'user' and isinstance(m['content'], str)
                and not m['content'].startswith(EVENT_PREFIX)]
        return ' '.join(said[-n:])

    async def _complete(self, tools=True, extra=()):
        system = {'role': 'system',
                  'content': system_prompt(self.robot.snapshot(), self.memories,
                                           self.language)}
        kwargs = {'tools': tools_for(self.several_people, self.allowed)} if tools else {}
        response = await self.llm.chat.completions.create(
            model=self.model, messages=[system, *self.messages, *extra],
            temperature=self.cfg.temperature, max_tokens=self.cfg.max_reply_tokens,
            **kwargs)
        usage = getattr(response, 'usage', None)
        if usage is not None:
            self.tokens[0] += getattr(usage, 'prompt_tokens', 0) or 0
            self.tokens[1] += getattr(usage, 'completion_tokens', 0) or 0
        return response.choices[0].message

    async def _reported_turn(self, said=None):
        """_turn, with its status for Foxglove."""
        if self.status.session_started is None:
            self.status.session_started = time.monotonic()
        self.tokens = [0, 0]
        self.turn_calls = 0
        self.go_on = True
        self.status.set(phase='thinking', skill='', memories=len(self.memories))
        start = time.monotonic()
        reply = ''
        try:
            reply = await self._turn(said)
            return reply
        finally:
            self.turns += 1
            self.status.set(phase='idle', skill='', last_reply=reply,
                            turn_seconds=round(time.monotonic() - start, 2),
                            tool_calls=self.turn_calls, prompt_tokens=self.tokens[0],
                            completion_tokens=self.tokens[1], session_turns=self.turns)

    async def _call_first(self, name, called):
        """Call a skill before the model, as if it had (a tool call and its result in the
        session), for questions whose tool is certain."""
        call_id = f'first-{name}-{self.turns}'
        self.messages.append({'role': 'assistant', 'content': '', 'tool_calls': [
            {'id': call_id, 'type': 'function',
             'function': {'name': name, 'arguments': '{}'}}]})
        self.status.set(phase='calling_skill', skill=name)
        result = await self.robot.call(name, {})
        self.status.set(phase='thinking', skill='', last_skill=skill_line(name, {}, result))
        if name == 'where_am_i' and result.get('ask_to_turn'):
            self.offer_relocalize = 2
        if self.on_tool:
            self.on_tool(name, {}, result)
        self.messages.append({'role': 'tool', 'tool_call_id': call_id,
                              'content': json.dumps(result)})
        called.add(name)
        self.turn_calls += 1
        return result

    async def _turn(self, said=None):
        """said: the person's words that started this turn (None for robot events)."""
        calls = 0
        moved = False
        called = set()          # skills called in this turn
        photo_nudged = False
        where_nudged = False
        self.allowed = self.on_request(said) if said else set()
        if said and (self.offer_relocalize or wants_relocalize(said)):
            # Their answer to "may I turn?", or asked outright ("find where you are")
            self.allowed.add('relocalize')
        self.offer_relocalize = max(0, self.offer_relocalize - 1)
        if said and wants_where(said) and not wants_relocalize(said):
            # "Where are you?": asked at once, before the model (it took ~3 s to decide;
            # the brain's lidar look and its "Let me check." start ~0.5 s after they
            # stopped talking now); the model then only words the answer
            result = await self._call_first('where_am_i', called)
            calls += 1
            if result.get('ask_to_turn'):
                # The lidar could not tell: one short fixed question, no model (the owner:
                # "short!"; the model said "I'm not sure where I am. I need to turn a little
                # to find out. Is it safe?")
                reply = ASK_TO_TURN
                self.messages.append({'role': 'assistant', 'content': reply})
                self.last_turn = time.monotonic()
                return reply
        while True:
            message = await self._complete(tools=calls < self.cfg.max_tool_calls)
            tool_calls = message.tool_calls or []
            if not tool_calls and calls == 0 and said and (
                    wants_action(said, self._last_reply()) or 'web_search' in self.allowed
                    or wants_relocalize(said)
                    or ('play_music' in self.allowed and asked_to_play(said))):
                # Asked to act but only talked: retry once with a note (not kept)
                retry = await self._complete(extra=[
                    {'role': 'assistant', 'content': message.content or ''},
                    {'role': 'user', 'content': NUDGE}])
                if retry.tool_calls:
                    message, tool_calls = retry, retry.tool_calls
            if said and self.whom_first and calls == 0 and wants_other_first(said) and \
                    not any(c.function.name == 'switch_face' for c in tool_calls):
                # They chose the other person: the model said so but did not turn
                retry = await self._complete(extra=[
                    {'role': 'assistant', 'content': message.content or ''},
                    {'role': 'user', 'content': SWITCH_NUDGE}])
                if retry.tool_calls:
                    message, tool_calls = retry, retry.tool_calls
            if said and calls == 0:
                self.whom_first = False     # answered (or not): asked once
            if not tool_calls and said and wants_photo(said) and 'capture_photo' not in called \
                    and not photo_nudged and calls < self.cfg.max_tool_calls:
                # Asked what it sees but about to answer without a photo: it would invent
                photo_nudged = True
                retry = await self._complete(extra=[
                    {'role': 'assistant', 'content': message.content or ''},
                    {'role': 'user', 'content': PHOTO_NUDGE}])
                if retry.tool_calls:
                    message, tool_calls = retry, retry.tool_calls
            if not tool_calls and said and wants_where(said) and 'where_am_i' not in called \
                    and 'relocalize' not in called and not where_nudged \
                    and calls < self.cfg.max_tool_calls:
                # "Where are you?" answered from memory or a photo said "the living room" when
                # it had driven elsewhere, or saw the room through its door (2026-12-10)
                where_nudged = True
                retry = await self._complete(extra=[
                    {'role': 'assistant', 'content': message.content or ''},
                    {'role': 'user', 'content': WHERE_NUDGE}])
                if retry.tool_calls:
                    message, tool_calls = retry, retry.tool_calls
            entry = {'role': 'assistant', 'content': message.content or ''}
            if tool_calls:
                entry['tool_calls'] = [
                    {'id': c.id, 'type': 'function',
                     'function': {'name': c.function.name,
                                  'arguments': c.function.arguments}}
                    for c in tool_calls]
            self.messages.append(entry)
            if not tool_calls:
                self.last_turn = time.monotonic()
                return speakable(message.content or '')
            if (message.content or '').strip() and \
                    all(c.function.name == 'end_conversation' for c in tool_calls):
                # A reply with end_conversation is the last word: asked again after the
                # tool result, the model said a second, odd goodbye ("Good night!" to a
                # weather answer) and that was spoken instead
                for c in tool_calls:
                    self.messages.append({'role': 'tool', 'tool_call_id': c.id, 'content':
                                          json.dumps({'ok': True, 'message': 'stopped listening'})})
                self.go_on = False
                self.turn_calls += len(tool_calls)
                self.last_turn = time.monotonic()
                return speakable(message.content)
            photos = []
            for c in tool_calls:
                calls += 1
                self.turn_calls += 1
                try:
                    args = json.loads(c.function.arguments or '{}')
                except json.JSONDecodeError:
                    args = None
                name = c.function.name
                called.add(name)
                if name == 'remember_face' and isinstance(args, dict) and \
                        args.get('same_person') and not (
                            str(args.get('name', '')).strip().lower() in self.looks_different
                            and said_yes(self._recent_user_words(1))):
                    # Only after "a face called X that looks different" and their yes
                    args = dict(args, same_person=False)
                if not isinstance(args, dict):
                    result = {'ok': False, 'message': 'arguments were not a JSON object'}
                elif name == 'remember_face' and (problem := check_remember_face(
                        str(args.get('name', '')), self._recent_user_words(),
                        self._last_reply(), self._recent_user_words(1),
                        self.confirmed_names)):
                    result = {'ok': False, 'message': problem}
                elif name in ON_REQUEST:
                    result = await self.internet(name, args)
                elif name == 'relocalize' and 'relocalize' not in self.allowed:
                    result = {'ok': False, 'message': 'only after where_am_i asked whether you '
                              'may turn and the person said yes'}
                elif name == 'end_conversation':
                    self.go_on = False
                    result = {'ok': True, 'message': 'I stop listening after this reply'}
                elif name in MOVES and moved:
                    result = {'ok': False, 'message': 'only one move per request; '
                              'tell the person what you did and let them ask again'}
                else:
                    args, dropped = ground_args(name, args, self._recent_user_words())
                    self.status.set(phase='calling_skill', skill=name)
                    result = await self.robot.call(name, args)
                    self.status.set(phase='thinking', skill='',
                                    last_skill=skill_line(name, args, result))
                    if dropped:
                        result['note'] = (f'{" and ".join(dropped)} left out: only save what '
                                          'the person said')
                    if name == 'where_am_i' and result.get('ask_to_turn'):
                        self.offer_relocalize = 2
                    if name == 'remember_face':
                        # Said yes to it: it stays confirmed (e.g. for after a forget_face)
                        said_name = str(args.get('name', '')).strip()
                        self.confirmed_names.add(said_name)
                        self.forgotten.discard(said_name.lower())
                        if result.get('ok'):
                            self.unsaved_names.discard(said_name)
                        else:
                            self.unsaved_names.add(said_name)
                        if 'looks different' in str(result.get('message', '')):
                            self.looks_different.add(said_name.lower())
                    if name == 'forget_face' and result.get('ok'):
                        gone = str(result.get('name') or args.get('name', '')).strip()
                        self.forget_name(gone)
                        # "I'm not Bambu": the confirmed name refused for Bambu's face
                        waiting = [n for n in self.unsaved_names if n.lower() != gone.lower()]
                        if waiting:
                            result['next'] = f'now call remember_face(name="{waiting[-1]}")'
                        else:
                            result['next'] = ('they are a stranger to you now: do not use '
                                              'their name or ask it again')
                    moved = moved or name in MOVES
                if self.on_tool:
                    self.on_tool(name, args, result)
                if result.get('image'):
                    # Tool results are text only: the photo follows as a message
                    photos.append(result.pop('image'))
                    result['photo'] = 'attached below'
                self.messages.append({'role': 'tool', 'tool_call_id': c.id,
                                      'content': json.dumps(result)})
            for photo in photos:
                self.messages.append({'role': 'user', 'content': [
                    {'type': 'text', 'text': EVENT_PREFIX + 'The photo from my camera:'},
                    {'type': 'image_url',
                     'image_url': {'url': f'data:image/jpeg;base64,{photo}'}}]})
