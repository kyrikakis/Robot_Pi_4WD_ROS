"""Agent tests with a scripted fake model (no servers, no downloads)."""

import asyncio
import json
from types import SimpleNamespace as NS

from rainbow_agent.config import Config
from rainbow_agent.conversation import Conversation, EVENT_PREFIX
from rainbow_agent.evaluate import check, value_matches
from rainbow_agent.guards import (check_remember_face, said_no, said_yes, says_goodbye,
                                  wants_action,
                                  wants_other_first,
                                  wants_photo)
from rainbow_agent.robot import SimRobot
from rainbow_agent.skills import NAMES, TOOLS
import yaml

TOOL_NAMES = [t['function']['name'] for t in TOOLS]


def tool_call(skill, **args):
    return NS(id=f'call-{skill}', function=NS(name=skill, arguments=json.dumps(args)))


def message(content='', calls=None):
    return NS(choices=[NS(message=NS(content=content, tool_calls=calls))])


class FakeLLM:
    """Returns the scripted messages in order; records every request."""

    def __init__(self, *script):
        self.script = list(script)
        self.requests = []
        self.chat = NS(completions=NS(create=self.create))

    async def create(self, **kwargs):
        self.requests.append(kwargs)
        return self.script.pop(0)


def run(coro):
    return asyncio.run(coro)


def make(*script, robot=None, **cfg):
    robot = robot or SimRobot(time_scale=0.0)
    llm = FakeLLM(*script)
    return Conversation(llm, 'm', robot, Config(**cfg)), llm, robot


def test_tool_loop_runs_skill_and_returns_reply():
    conv, llm, robot = make(
        message(calls=[tool_call('go_to_place', place='Kitchen')]),
        message('On my way to the kitchen!'))
    reply = run(conv.user_says('go to the kitchen'))
    assert reply == 'On my way to the kitchen!'
    assert robot.calls == [('go_to_place', {'place': 'Kitchen'})]
    tool_msg = conv.messages[2]
    assert tool_msg['role'] == 'tool' and json.loads(tool_msg['content'])['ok']
    # The system prompt carries the robot's state, and tools are offered
    assert 'Known places' in llm.requests[0]['messages'][0]['content']
    assert llm.requests[0]['tools']


def test_tool_call_cap_forces_a_reply():
    calls = [message(calls=[tool_call('where_am_i')]) for _ in range(2)]
    conv, llm, robot = make(*calls, message('Done.'), max_tool_calls=2)
    assert run(conv.user_says('where?')) == 'Done.'
    assert 'tools' not in llm.requests[-1]
    assert len(robot.calls) == 2


def test_bad_arguments_are_reported_to_the_model():
    bad = NS(id='x', function=NS(name='turn', arguments='not json'))
    conv, _, robot = make(message(calls=[bad]), message('Oops.'))
    run(conv.user_says('turn'))
    assert robot.calls == []
    assert not json.loads(conv.messages[2]['content'])['ok']


def test_events_failure_starts_a_turn_others_wait():
    conv, llm, _ = make(message('Hi!'), message("I couldn't reach the balcony."))
    assert run(conv.robot_event({'kind': 'arrived', 'place': 'sofa'})) is None
    run(conv.user_says('hello'))
    contents = [m['content'] for m in llm.requests[0]['messages']]
    assert EVENT_PREFIX + 'arrived at the sofa' in contents
    reply = run(conv.robot_event({'kind': 'failed', 'place': 'balcony', 'message': 'blocked'}))
    assert reply == "I couldn't reach the balcony."


def test_quiet_mode_mutes_event_replies():
    conv, llm, robot = make(message('Hi!'))
    robot.quiet = True
    assert run(conv.robot_event({'kind': 'failed', 'place': 'balcony', 'message': 'x'})) is None
    assert run(conv.robot_event({'kind': 'face_unknown'})) is None
    assert llm.requests == []
    assert run(conv.user_says('hello')) == 'Hi!'     # asked: still answers


def test_idle_session_starts_fresh():
    conv, _, _ = make(message('One.'), message('Two.'), session_idle=0.0)
    run(conv.user_says('a'))
    run(conv.user_says('b'))
    assert [m['content'] for m in conv.messages if m['role'] == 'user'] == ['b']


def test_sim_robot_moves_and_fails():
    async def scenario():
        robot = SimRobot(time_scale=0.0)
        assert (await robot.call('go_to_place', {'place': 'the kitchen'}))['ok']
        assert (await robot.events.get()) == {'kind': 'arrived', 'place': 'kitchen'}
        where = await robot.call('where_am_i', {})
        assert 'kitchen' in where['description']
        await robot.call('go_to_place', {'place': 'balcony'})
        assert (await robot.events.get())['kind'] == 'failed'
        assert not (await robot.call('go_to_place', {'place': 'garage'}))['ok']
        assert not (await robot.call('drive_forward', {'meters': 3}))['ok']
        assert not (await robot.call('turn', {'wrong': 1}))['ok']
    run(scenario())


def test_end_conversation_is_decided_by_the_agent_not_the_robot():
    conv, llm, robot = make(
        message(calls=[tool_call('end_conversation')]), message('Bye bye!'),
        message('T-Rex, of course!'))
    assert run(conv.user_says('thanks, bye!')) == 'Bye bye!'
    assert conv.go_on is False
    assert robot.calls == []                        # never sent to the robot
    assert run(conv.user_says('which dinosaur do you like?')) == 'T-Rex, of course!'
    assert conv.go_on is True                       # each turn decides afresh


def test_a_bare_thanks_ends_the_conversation_even_if_the_model_kept_listening():
    conv, _, _ = make(message("You're welcome, Stefanos. I'm here if you need me."),
                      message('Sure, what would you like?'), message('The kitchen is that way.'))
    run(conv.user_says('Ok, thanks.'))
    assert conv.go_on is False
    run(conv.user_says('Thanks, but wait'))         # more than a closing: a question back
    assert conv.go_on is True
    run(conv.user_says('Thanks, where is the kitchen?'))
    assert conv.go_on is True


def test_says_goodbye_only_for_closings():
    for text in ('Ok, thanks.', 'Thank you!', 'Never mind.', 'Good night, Rainbow.',
                 "Thanks, that's all.", 'No thanks.', 'Bye bye!', 'Great, thanks!'):
        assert says_goodbye(text), text
    for text in ('Ok.', 'Yes.', 'Thanks, can you go to the kitchen?',
                 'Never mind, look left.', 'Thank you, what is your name?', ''):
        assert not says_goodbye(text), text


def test_every_tool_has_a_sim_handler():
    robot = SimRobot()
    assert all(hasattr(robot, f'_{n}') for n in NAMES)


def test_eval_matching():
    assert value_matches('kids', 'kids room')
    assert value_matches({'min': 45, 'max': 135}, 90)
    assert value_matches({'abs': 180}, -180)
    assert value_matches(0.3, 0.33) and not value_matches(0.3, 0.5)
    assert value_matches(True, True) and not value_matches(True, 'yes')
    case = {'expect': [{'name': 'go_to_place', 'args': {'place': 'hallway'}},
                       {'name': 'stop'}]}
    assert check(case, [('go_to_place', {'place': 'Hallway'}), ('stop', {})], ['Ok.']) == []
    assert check(case, [('stop', {}), ('go_to_place', {'place': 'hallway'})], ['Ok.'])
    assert check({'forbid': ['any']}, [('stop', {})], ['Ok.'])
    assert check({}, [], ['**Hi**']) and check({}, [], ['- one\n- two'])


def test_eval_cases_file_is_valid():
    path = __file__.rsplit('/tests/', 1)[0] + '/eval/cases.yaml'
    cases = yaml.safe_load(open(path))
    ids = [c['id'] for c in cases]
    assert len(ids) == len(set(ids))
    for case in cases:
        says = case['say'] if isinstance(case['say'], list) else [case['say']]
        assert all((isinstance(s, str) and s) or (isinstance(s, dict) and s.get('event'))
                   for s in says), case['id']
        for exp in case.get('expect') or []:
            assert exp['name'] in TOOL_NAMES, case['id']
        for name in case.get('forbid') or []:
            assert name == 'any' or name in TOOL_NAMES, case['id']


def test_replies_are_made_speakable():
    from rainbow_agent.conversation import speakable
    assert speakable('Why?\nBecause it had a **virus**! 😊') == 'Why? Because it had a virus!'
    assert speakable('- one\n- two\n1. three') == 'one two three'
    assert speakable("I'm fine, thanks.") == "I'm fine, thanks."
    assert speakable('One. Two. Three. Four. Five.') == 'One. Two. Three.'
    assert len(speakable('I am ready to go ' * 30).split()) == 40


def test_eval_catches_invented_content():
    case = {'expect': [{'name': 'save_place',
                        'args': {'name': 'nook', 'description': {'empty': True}}}],
            'reply_not': ['sun']}
    assert check(case, [('save_place', {'name': 'nook'})], ['Saved.']) == []
    assert check(case, [('save_place', {'name': 'nook', 'description': 'cozy'})], ['Saved.'])
    assert check(case, [('save_place', {'name': 'nook'})], ['Saved, the sun is out.'])


def test_guards_action_words():
    from rainbow_agent.guards import wants_action
    for text in ('Stop!', 'stop', 'Wait', 'Go to the kitchen.', 'go home now', 'Turn left',
                 'Move forward a bit', 'Remember this spot as the nook',
                 'This is the bathroom, remember it.', 'Forget the hallway',
                 "Let's call the sofa the couch from now on.",
                 'Yes, the desk is right where you think it is.',
                 'Rainbow, what do you see?', "What's in front of you?",
                 'Look at this!', 'Remember my face, I am Mia', 'Be quiet please.',
                 'You can talk again.', 'Good night Rainbow.', 'Go to sleep'):
        assert wants_action(text), text
    for text in ('What is your name?', 'Do you remember my name?', 'Tell me a joke',
                 "Don't stop believing is a song", 'I like turning pages'):
        assert not wants_action(text), text


def test_guards_ground_args():
    from rainbow_agent.guards import ground_args
    said = 'Remember this spot as the reading corner, by the window.'
    args, dropped = ground_args('save_place', {'name': 'reading corner',
                                               'description': 'by the window',
                                               'room': 'kids room'}, said)
    assert args == {'name': 'reading corner', 'description': 'by the window'}
    assert dropped == ['room']
    assert ground_args('turn', {'degrees': 90}, '') == ({'degrees': 90}, [])
    said = 'This is the bathroom, remember it.'
    args, _ = ground_args('save_place', {'name': 'bathroom', 'description': 'bathroom',
                                         'room': 'bathroom'}, said)
    assert args == {'name': 'bathroom', 'room': 'bathroom'}


def test_forced_retry_when_action_asked_but_only_talked():
    conv, llm, robot = make(message('I stopped.'), message(calls=[tool_call('stop')]),
                            message('Stopped.'))
    assert run(conv.user_says('Stop!')) == 'Stopped.'
    assert robot.calls == [('stop', {})]
    assert 'nothing happened' in llm.requests[1]['messages'][-1]['content']
    # The nudge is not kept in the session
    assert not any('nothing happened' in str(m.get('content')) for m in conv.messages)
    # No retry for plain talk
    conv, llm, robot = make(message('I am Rainbow.'))
    run(conv.user_says('What is your name?'))
    assert len(llm.requests) == 1


def test_one_move_per_turn_and_invented_args_dropped():
    conv, _, robot = make(
        message(calls=[tool_call('drive_forward', meters=0.5),
                       tool_call('drive_forward', meters=0.5)]),
        message(calls=[tool_call('save_place', name='nook', description='cozy chair')]),
        message('Done.'))
    run(conv.user_says('Drive forward five meters'))
    assert robot.calls == [('drive_forward', {'meters': 0.5}), ('save_place', {'name': 'nook'})]
    results = [json.loads(m['content']) for m in conv.messages if m['role'] == 'tool']
    assert not results[1]['ok'] and 'one move' in results[1]['message']
    assert 'note' in results[2]


def test_handled_locally_keeps_the_session_in_step():
    conv, llm, _ = make(message('Sure!'))
    run(conv.handled_locally('go to the kitchen', 'started going to kitchen'))
    run(conv.user_says('thanks'))
    contents = [m['content'] for m in llm.requests[0]['messages']]
    assert 'go to the kitchen' in contents
    assert any('understood that myself' in c for c in contents)


def test_whisper_silence_hallucinations_are_dropped():
    from rainbow_agent.stt import is_speech
    assert not is_speech(' Thank you. ') and not is_speech('') and not is_speech('you')
    assert is_speech('Go to the kitchen.')
    assert not is_speech('¢$!') and not is_speech("a ʤ0'-%$!")
    assert is_speech("What's 2 plus 2?")
    # only English and Greek: other scripts and Whisper's subtitle credits are noise
    assert is_speech('Πήγαινε στην κουζίνα.')
    for noise in ('symb книгу Mariício appliulsion', 'symb Kashuar zodiac enquanto消',
                  'symbไป mest pillars', 'symb moons mirað och', 'میںчи',
                  'Subtitulado por Jnkoil'):
        assert not is_speech(noise), noise
    from rainbow_agent.stt import answer_text
    assert answer_text('symb книгу') == '' and answer_text('Ναι.') == 'Ναι.'
    assert not is_speech('You can make it very special. You can make it very special. '
                         'You can make it very special.')


def test_unsure_segments_are_dropped():
    from rainbow_agent.stt import confident_text
    good = {'text': ' Go to the kitchen.', 'no_speech_prob': 0.05, 'avg_logprob': -0.2,
            'compression_ratio': 1.1}
    noise = {'text': ' And then he said', 'no_speech_prob': 0.8, 'avg_logprob': -0.5,
             'compression_ratio': 1.2}
    garbled = {'text': ' Sakis the pot', 'no_speech_prob': 0.1, 'avg_logprob': -1.3,
               'compression_ratio': 1.0}
    loop = {'text': ' la la la la la la', 'no_speech_prob': 0.1, 'avg_logprob': -0.3,
            'compression_ratio': 3.0}
    text, dropped = confident_text([noise, good, garbled, loop])
    assert text == 'Go to the kitchen.' and len(dropped) == 3
    # An answer: a quiet, unsure "yes" is kept unless it is also likely no speech
    yes = {'text': ' Yes.', 'no_speech_prob': 0.55, 'avg_logprob': -0.9,
           'compression_ratio': 0.6}
    assert confident_text([yes])[0] == ''
    assert confident_text([yes], lenient=True)[0] == ''
    yes['no_speech_prob'] = 0.3
    assert confident_text([yes], lenient=True)[0] == 'Yes.'


class FakeMemory:

    def __init__(self):
        self.stored = []
        self.recalled = []

    async def store_session(self, messages, started):
        self.stored.append([m['content'] for m in messages if m['role'] == 'user'])
        return 'summary', []

    async def recall(self, text):
        self.recalled.append(text)
        return ['Fact: Mia likes dinosaurs.']


def test_memory_recall_at_start_and_store_at_end():
    async def scenario():
        memory = FakeMemory()
        llm = FakeLLM(message('Hi Mia!'), message('T-Rex!'), message('Hello again!'))
        conv = Conversation(llm, 'm', SimRobot(time_scale=0.0), Config(), memory=memory,
                            log=lambda m: None)
        await conv.user_says('Hi, I am Mia')
        await conv.user_says('Favourite dinosaur?')
        assert memory.recalled == ['Hi, I am Mia']          # only at the session start
        assert 'Mia likes dinosaurs' in llm.requests[0]['messages'][0]['content']
        conv.last_turn -= 1000
        conv.close_if_idle()
        await conv.close()
        assert memory.stored == [['Hi, I am Mia', 'Favourite dinosaur?']]
        await conv.user_says('Hello')                         # a new session recalls again
        assert memory.recalled[-1] == 'Hello'
    run(scenario())


def test_memory_failures_do_not_break_the_conversation():
    class Broken(FakeMemory):
        async def recall(self, text):
            raise RuntimeError('embeddings server down')

        async def store_session(self, messages, started):
            raise RuntimeError('model down')

    async def scenario():
        logs = []
        conv = Conversation(FakeLLM(message('Hi!')), 'm', SimRobot(time_scale=0.0), Config(),
                            memory=Broken(), log=logs.append)
        assert await conv.user_says('Hello') == 'Hi!'
        await conv.close()
        return logs
    logs = run(scenario())
    assert any('could not recall' in m for m in logs)
    assert any('could not store' in m for m in logs)


class ReportingRobot(SimRobot):
    """A SimRobot that records what the agent reports for Foxglove."""

    def __init__(self):
        super().__init__(time_scale=0.0)
        self.reports = []
        self.logs = []

    def report(self, status):
        self.reports.append(dict(status))

    def log_line(self, level, text):
        self.logs.append((level, text))


def test_status_reports_a_turn():
    robot = ReportingRobot()
    first = message(calls=[tool_call('turn', degrees=90)])
    first.usage = NS(prompt_tokens=900, completion_tokens=20)
    second = message('Turned left.')
    second.usage = NS(prompt_tokens=950, completion_tokens=5)
    conv, _, _ = make(first, second, robot=robot)
    assert run(conv.user_says('turn left')) == 'Turned left.'
    phases = [r['phase'] for r in robot.reports if 'phase' in r]
    assert phases == ['thinking', 'calling_skill', 'thinking', 'idle']
    assert any(r.get('skill') == 'turn' for r in robot.reports)
    s = conv.status.fields
    assert s['last_reply'] == 'Turned left.' and s['last_skill'].startswith('turn(degrees=90)')
    assert s['tool_calls'] == 1 and s['session_turns'] == 1
    assert (s['prompt_tokens'], s['completion_tokens']) == (1850, 25)
    assert all('uptime' in r for r in robot.reports)
    conv.new_session()
    assert conv.status.fields['session_turns'] == 0


def test_remember_face_needs_a_said_and_confirmed_name():
    # Never a name nobody said
    assert 'never guess' in check_remember_face('Alex', 'remember my face', '', 'remember my face')
    # Said, but not yet said back and confirmed
    said = "remember my face, I'm Stefanos"
    assert 'did I get that right' in check_remember_face('Stefanos', said, '', said)
    # Said back, then yes
    assert check_remember_face('Stefanos', said + ' yes', 'Stefanos, did I get that right?',
                               'Yes.') is None
    # Said back, but the answer is no
    assert check_remember_face('Stefanos', said + ' no', 'Stefanos, right?', 'No.') is not None
    # A spelled-out name counts as said
    spelled = "my name is Stefan. No, it's S T E F A N O S. Yes"
    assert check_remember_face('Stefanos', spelled, 'Stefanos, is that right?',
                               "Yes, that's right.") is None


def test_yes_to_a_name_check_wants_action():
    assert wants_action('Yes.', 'Stefanos, did I get that right?')
    assert not wants_action('Yes.', 'Are you okay?')
    assert not wants_action('Yes.', '')
    assert wants_action("I'm Stefanos.", 'Hello, I am Rainbow. What is your name?')
    assert not wants_action("I'm tired.", 'How are you?')


def test_a_confirmed_name_stays_confirmed():
    # After a yes earlier in the conversation, saving again needs no new yes
    assert check_remember_face('Stefanos', "I'm not Bambu", 'Is that right?', "I'm not Bambu",
                               confirmed={'Stefanos'}) is None
    assert check_remember_face('Maria', "I'm not Bambu", '', "I'm not Bambu",
                               confirmed={'Stefanos'}) is not None


def test_wants_photo():
    assert wants_photo('Look down and tell me what you see.')
    assert wants_photo('What do you see?')
    assert wants_photo("What's in front of you?")
    assert not wants_photo('Look down.')
    assert not wants_photo('Where are you?')


def test_wants_where():
    from rainbow_agent.guards import wants_where
    for text in ('Where are you now?', 'Which room are you in?', 'Do you know where you are?',
                 'Where are we?', 'Just find where you are.', 'Find yourself',
                 'Can you work out where you are?'):
        assert wants_where(text), text
    assert not wants_where('Where is the kitchen?')
    assert not wants_where('What do you see?')


def test_where_question_calls_where_am_i_before_the_model():
    conv, llm, robot = make(message("I'm near summer's room."))
    assert run(conv.user_says('Where are you now?')) == "I'm near summer's room."
    assert [c[0] for c in robot.calls] == ['where_am_i']
    assert len(llm.requests) == 1                          # the model only words it
    sent = llm.requests[0]['messages']
    assert sent[-1]['role'] == 'tool' and sent[-2]['tool_calls'][0]['function']['name'] \
        == 'where_am_i'


def test_relocalize_only_after_asking_to_turn():
    conv, llm, robot = make(message(calls=[tool_call('relocalize')]), message('Done.'))
    run(conv.user_says('Spin around a bit.'))
    assert 'relocalize' not in [c[0] for c in robot.calls]      # refused: not offered
    tools = llm.requests[0]['tools']
    assert 'relocalize' not in [t['function']['name'] for t in tools]
    conv.offer_relocalize = 2                                  # where_am_i asked
    llm.script[:] = [message(calls=[tool_call('relocalize')]), message('Found it!')]
    run(conv.user_says('Yes, go ahead.'))
    assert 'relocalize' in [c[0] for c in robot.calls]
    assert 'relocalize' in [t['function']['name'] for t in llm.requests[-2]['tools']]


def test_look_around_offers_relocalize():
    from rainbow_agent.guards import wants_relocalize
    for text in ('Look around.', 'Please relocalize.'):
        assert wants_relocalize(text), text
    for text in ('Where are you?', 'Just find where you are.'):    # look first, then ask
        assert not wants_relocalize(text), text
    # Said "I am turning" but called nothing: nudged, and the tool is offered
    conv, llm, robot = make(message('I am turning to find out.'),
                            message(calls=[tool_call('relocalize')]), message('Found it!'))
    run(conv.user_says('Look around, please.'))
    assert 'relocalize' in [c[0] for c in robot.calls]


def test_questions_about_itself_want_a_tool():
    assert wants_action('Which places do you know?')
    assert wants_action('Where are you right now?')
    assert wants_action('How is your battery?')


def test_a_short_answer_to_a_question_is_kept():
    from rainbow_agent.stt import answer_text
    assert answer_text('You.') == 'Yes.'
    assert answer_text(' Thank you. ') == 'Thank you.'
    assert answer_text('Okay.') == 'Okay.'
    assert answer_text('') == '' and answer_text(' . ') == ''
    assert wants_action('Okay.', 'Stefanos, did I get that right?')


def test_names_for_whisper(tmp_path):
    from rainbow_agent.stt import known_names
    f = tmp_path / 'names.txt'
    f.write_text('Stefanos\n# a comment\n\nMyrto  # the kids\n')
    assert known_names(f, {'Maria'}) == ['Stefanos', 'Myrto', 'Maria']
    assert known_names(tmp_path / 'missing.txt') == []


def test_said_no():
    assert said_no('No.') and said_no("No, it's Stefanos") and said_no("That's wrong")
    assert not said_no('Yes.') and not said_no('Nobody knows')


def test_said_yes_in_a_noisy_answer():
    assert said_yes('Yes.') and said_yes('Okay!') and said_yes('Right, that is it')
    # A long follow-up with noise before the yes (the name check looped on it)
    assert said_yes("Hmm, the... yes, that's right.") and said_yes('Uh, yeah')
    assert not said_yes("No, that's not right") and not said_yes('Mm, no, wrong.')
    assert not said_yes('the living room') and not said_yes('I am not sure')
    assert check_remember_face('Stefanos', 'my name is Stefanos',
                               'Stefanos, did I get that right?', 'Mm, the, yes.') is None


def test_name_check_takes_spellings_of_the_same_name():
    # Whisper wrote "Stephanos", the model saved "Stefanos" (the face was never saved)
    assert check_remember_face('Stefanos', 'my name is Stephanos',
                               'Stephanos, did I get that right?', 'Yes.') is None
    assert check_remember_face('Sofia', "I'm Sophia", 'Sofia, did I get that right?',
                               'yes') is None
    assert 'did not say' in check_remember_face('Steve', 'my name is Stefanos',
                                                'Steve, did I get that right?', 'yes')


def test_caller_is_greeted_by_name_once_per_session():
    conv, llm, robot = make(message('Ahoy Stefanos, captain of the house! I am great.'),
                            message('You are welcome!'))
    run(conv.user_says('how are you?', speaker='Stefanos'))
    notes = [m['content'] for m in conv.messages if m['role'] == 'user']
    assert any('greeting Stefanos by name' in n for n in notes)
    run(conv.user_says('thanks', speaker='Stefanos'))
    notes = [m['content'] for m in conv.messages if m['role'] == 'user']
    assert sum('greeting Stefanos by name' in n for n in notes) == 1
    # Later turns still say who is talking (it asked a known owner their name again)
    assert sum('never ask their name' in n for n in notes) == 1


def test_caller_event_is_spoken():
    conv, llm, robot = make(message('Well hello, Stefanos, my favourite human!'))
    reply = run(conv.robot_event({'kind': 'caller', 'name': 'Stefanos'}))
    assert 'Stefanos' in reply and 'Stefanos' in conv.greeted


def test_sim_robot_looks_around_before_a_trip_with_a_rough_position():
    robot = SimRobot(time_scale=0.0)
    robot.certainty = 'roughly'
    result = run(robot.call('go_to_place', {'place': 'kitchen'}))
    assert result['ok'] and 'find' in result['message']


def test_a_stranger_among_others_is_asked_whom_first():
    from rainbow_agent.conversation import describe_event
    alone = describe_event({'kind': 'face_unknown'})
    assert 'someone I do not know' in alone and 'switch_face' not in alone
    two = describe_event({'kind': 'face_unknown', 'others_known': [], 'others_unknown': 1})
    assert 'another person I do not know' in two and 'switch_face' in two
    with_mia = describe_event({'kind': 'face_unknown', 'others_known': ['Mia'],
                               'others_unknown': 0})
    assert 'Mia, whom I know' in with_mia and 'switch_face' not in with_mia
    after = describe_event({'kind': 'face_unknown', 'after': 'Stefanos'})
    assert "Stefanos's face" in after and 'ask their name' in after


def test_a_newcomer_is_spoken_to_at_once():
    conv, llm, robot = make(message('Hello there! One moment.'))
    assert run(conv.robot_event({'kind': 'face_joined', 'name': ''})) == \
        'Hello there! One moment.'
    assert 'someone I do not know just came into view' in llm.requests[0]['messages'][-1][
        'content']


def test_switch_face_in_the_simulator():
    robot = SimRobot(time_scale=0.0)
    assert not run(robot.call('switch_face', {}))['ok']
    robot.others_in_view = 1
    assert run(robot.call('switch_face', {}))['ok']


def test_other_one_first_is_recognised():
    for text in ['Start with my friend.', 'The other one.', 'Her first!', 'My sister first',
                 'begin with him please', 'him']:
        assert wants_other_first(text), text
    for text in ["Me first! I'm Stefanos.", "I'm Stefanos.", 'Hello!', 'me']:
        assert not wants_other_first(text), text


def test_choosing_the_other_person_turns_to_them():
    robot = SimRobot(time_scale=0.0)
    robot.others_in_view = 1
    conv, llm, robot = make(
        message('Hello! Which of you should I get to know first?'),
        message("Okay, your friend first! What's their name?"),
        message(calls=[tool_call('switch_face')]),
        message("Hi! What's your name?"), robot=robot)
    run(conv.robot_event({'kind': 'face_unknown', 'others_unknown': 1}))
    assert run(conv.user_says('Start with my friend.')) == "Hi! What's your name?"
    assert robot.calls == [('switch_face', {})]
    # Asked once: "the other one" later is no choice of whom to meet
    assert not conv.whom_first


def test_a_hello_to_a_newcomer_keeps_the_name_question_open():
    conv, llm, robot = make(
        message('Stefanos, did I get that right?'),
        message('Hello there, one moment!'))
    run(conv.user_says("I'm Stefanos."))
    run(conv.robot_event({'kind': 'face_joined', 'name': ''}))
    assert conv.asked_question()        # still waiting for the yes
    conv.messages.append({'role': 'user', 'content': 'Yes.'})
    assert conv._last_reply() == 'Stefanos, did I get that right?'


def test_a_name_given_to_whom_first_starts_saving():
    for question in ['Which of you should I get to know first?',
                     'Would you like me to get to know you first, or the other person?']:
        assert wants_action("Me first! I'm Stefanos.", question), question


def test_switch_face_is_offered_only_with_several_people():
    def offered(llm):
        return {t['function']['name'] for t in llm.requests[-1]['tools']}
    conv, llm, robot = make(message('Hi! What is your name?'),
                            message('Which of you first?'), message('Hello!'))
    run(conv.robot_event({'kind': 'face_unknown'}))
    assert 'switch_face' not in offered(llm)
    run(conv.robot_event({'kind': 'face_unknown', 'others_unknown': 1}))
    assert 'switch_face' in offered(llm)
    conv.new_session()
    run(conv.user_says('hello'))
    assert 'switch_face' not in offered(llm)


def test_forget_me_wants_action():
    for text in ('Can you please forget my name?', 'Delete my name.', 'Forget me.',
                 'Please forget about me', 'forget who I am', 'remove my face'):
        assert wants_action(text), text
    assert not wants_action('I always forget my keys')


def test_forget_me_forgets_the_one_talking():
    robot = SimRobot(time_scale=0.0)
    robot.faces = {'Stefanos': 1, 'Mia': 1}
    robot.face_in_view = 'Stefanos'
    conv, llm, robot = make(
        message(calls=[tool_call('forget_face', name='me')]),
        message('Done, I forgot you.'),
        message('Hello! What is your name?'),
        robot=robot)
    conv.confirmed_names = {'Stefanos', 'Mia'}
    run(conv.user_says('Can you please forget my name?', speaker='Stefanos'))
    assert robot.calls == [('forget_face', {'name': 'me'})]
    result = json.loads(conv.messages[-2]['content'])
    assert result['ok'] and result['name'] == 'Stefanos'
    # Not told to save another confirmed name (Mia is saved), nor Stefanos still known
    assert 'remember_face' not in result['next']
    assert 'Stefanos' not in conv.confirmed_names and 'Stefanos' not in robot.faces
    run(conv.user_says('Hi again', speaker='Stefanos'))
    notes = [m['content'] for m in conv.messages if isinstance(m.get('content'), str)]
    assert not any('Stefanos is talking to me' in n for n in notes)


def test_forget_me_without_a_known_face_is_refused():
    conv, llm, robot = make(
        message(calls=[tool_call('forget_face', name='me')]),
        message('I do not know you yet.'))
    run(conv.user_says('Delete my name.'))
    assert not json.loads(conv.messages[-2]['content'])['ok']


def test_a_wrong_name_is_fixed_after_forgetting_it():
    robot = SimRobot(time_scale=0.0)
    robot.face_in_view = 'Bambu'
    robot.faces = {'Bambu': 1}
    conv, llm, robot = make(
        message(calls=[tool_call('forget_face', name='Bambu')]),
        message('Forgot Bambu.'), robot=robot)
    conv.confirmed_names = {'Stefanos'}
    conv.unsaved_names = {'Stefanos'}   # refused: "I already know this face as Bambu"
    run(conv.user_says("That's wrong, I'm not Bambu."))
    result = json.loads(conv.messages[-2]['content'])
    assert result['next'] == 'now call remember_face(name="Stefanos")'


def test_clock_and_when():
    import time as _t
    from rainbow_agent.persona import clock_line, part_of_day, when
    now = _t.mktime((2026, 12, 6, 21, 40, 0, 0, 0, -1))
    assert clock_line(now) == 'Sunday 6 December 2026, 21:40 (evening)'
    assert part_of_day(8) == 'morning' and part_of_day(23) == 'night'
    assert when(now - 30, now) == 'just now'
    assert when(now - 600, now) == '10 minutes ago'
    assert when(now - 2 * 3600, now) == '2 hours ago (today 19:40)'
    assert when(now - 24 * 3600, now) == 'yesterday at 21:40'
    assert when(now - 3 * 86400, now) == '3 days ago (Thursday 21:40)'


def test_the_clock_is_in_the_system_prompt():
    conv, llm, robot = make(message('Hi!'))
    run(conv.user_says('hello'))
    assert 'Right now: ' in llm.requests[0]['messages'][0]['content']
    assert ' 2' in llm.requests[0]['messages'][0]['content'].split('Right now: ')[1][:30]


def test_greeted_recently_is_not_greeted_again():
    from rainbow_agent.conversation import describe_event
    import time as _t
    note = describe_event({'kind': 'caller', 'name': 'Stefanos', 'greet': False,
                           'last_greeted': _t.time() - 600})
    assert 'no greeting again' in note and '10 minutes ago' in note
    # A known face joining within the hour: no hello
    conv, llm, robot = make()
    assert run(conv.robot_event({'kind': 'face_joined', 'name': 'Mia', 'greet': False})) \
        is None
    assert llm.requests == []
    # A speaker greeted within the hour: no fancy greeting note
    conv, llm, robot = make(message('Sure.'))
    run(conv.user_says('Turn on the lights', speaker='Stefanos', speaker_greet=False))
    notes = ' '.join(m['content'] for m in conv.messages if isinstance(m.get('content'), str))
    assert 'fancy' not in notes and 'Stefanos is talking to me' in notes


def test_welcome_back_after_a_long_time():
    from rainbow_agent.conversation import describe_event
    import time as _t
    note = describe_event({'kind': 'face_seen', 'name': 'Mia', 'greet': True,
                           'previous': _t.time() - 3 * 86400, 'visits': 4})
    assert 'last here 3 days ago' in note and 'welcome them back' in note


def test_greek_is_speech():
    from rainbow_agent.stt import is_speech
    assert is_speech('Πήγαινε στην κουζίνα.')
    assert is_speech('Γεια σου Rainbow, τι κάνεις;')
    assert not is_speech('Υπότιτλοι AUTHORWAVE') and not is_speech('Ευχαριστώ.')


def test_whisper_keeps_to_english_and_greek():
    from rainbow_agent.stt import Whisper
    w = Whisper.__new__(Whisper)
    w.model_dir, w.dropped, w.language = 'm', [], 'en'
    calls = []

    def fake(audio, language=None, **kw):
        calls.append(language)
        detected = {'el.wav': 'el', 'cy.wav': 'cy'}[audio] if language is None else language
        return {'text': f' {detected} ', 'language': detected}
    w._transcribe = fake
    import rainbow_agent.stt as stt
    real = stt.read_wav
    stt.read_wav = lambda path: path        # the fake takes the name as the audio
    try:
        assert w.transcribe('el.wav')[0] == 'el' and w.language == 'el'
        assert calls == [None]
        calls.clear()
        # another language on a short clip: English is forced
        assert w.transcribe('cy.wav')[0] == 'en' and w.language == 'en'
        assert calls == [None, 'en']
        calls.clear()
        # in a Greek conversation: Greek
        assert w.transcribe('cy.wav', prefer='el')[0] == 'el' and calls == [None, 'el']
    finally:
        stt.read_wav = real


def test_greek_is_translated_and_answered_in_greek():
    conv, llm, robot = make(
        message('Go to the kitchen.'),                  # the translation
        message(calls=[tool_call('go_to_place', place='Kitchen')]),
        message('Πάω στην κουζίνα!'))
    reply = run(conv.user_says('Πήγαινε στην κουζίνα.', language='el'))
    assert reply == 'Πάω στην κουζίνα!'
    assert robot.calls == [('go_to_place', {'place': 'Kitchen'})]
    assert 'tools' not in llm.requests[0]               # translating: no tools
    assert llm.requests[0]['messages'][-1]['content'] == 'Πήγαινε στην κουζίνα.'
    # the agent works on the English words, and is told to reply in Greek
    assert conv.messages[0]['content'] == 'Go to the kitchen.'
    assert 'reply in Greek' in llm.requests[1]['messages'][0]['content']
    # the Greek words right after the translation, with the rule
    assert 'Πήγαινε στην κουζίνα.' in conv.messages[1]['content']
    # English again: English replies
    llm.script.append(message('Hi!'))
    run(conv.user_says('hello'))
    assert 'reply in Greek' not in llm.requests[-1]['messages'][0]['content']


def test_english_reply_to_greek_is_made_greek():
    conv, llm, _ = make(
        message('You are kind.'),            # the translation into English
        message('You are very kind.'),       # the model answered in English anyway
        message('Είσαι πολύ ευγενικός.'))    # into Greek
    assert run(conv.user_says('Είσαι καλός.', language='el')) == 'Είσαι πολύ ευγενικός.'
    assert llm.requests[2]['messages'][0]['content'].startswith('Translate this into')


def test_unknown_where_asks_the_short_question_without_the_model():
    from rainbow_agent.conversation import ASK_TO_TURN

    class Lost(SimRobot):
        async def _where_am_i(self):
            return {'ok': True, 'certainty': 'lost', 'description': "I'm not sure where I am.",
                    'ask_to_turn': True}

    conv, llm, robot = make(robot=Lost(time_scale=0.0))
    assert run(conv.user_says('Where are you?')) == ASK_TO_TURN
    assert llm.requests == []                              # no model at all
    assert conv.offer_relocalize == 2                       # their yes may turn it
