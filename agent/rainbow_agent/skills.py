"""The robot's skills as tools for the model (OpenAI function-calling format).

One to one with rainbow_brain's skills (docs/brain.md), worded for the model:
angles in degrees here, converted to radians when sent to the brain.
"""


def _tool(name, description, properties=None, required=()):
    return {
        'type': 'function',
        'function': {
            'name': name,
            'description': description,
            'parameters': {
                'type': 'object',
                'properties': properties or {},
                'required': list(required),
            },
        },
    }


_TEXT = {'type': 'string'}

TOOLS = [
    _tool('go_to_place',
          'Drive to a named place on the map (use list_places for the names; "home" is '
          'the place named home). Not sure where you are: you first turn in place to '
          'find yourself (the person asking for the trip allows that), and you only drive '
          'once you are sure; the result says so: tell them you are looking around first. '
          'Refused when you cannot find yourself now: then say so and never pretend you '
          'are going. Returns at once with "started"; arriving or failing comes later as a robot '
          'event. A new move replaces the one running.',
          {'place': {'type': 'string', 'description': 'name of a known place'}},
          ['place']),
    _tool('turn',
          'Turn in place. Positive turns left, negative right.',
          {'degrees': {'type': 'number', 'description': '-360 to 360'}},
          ['degrees']),
    _tool('drive_forward',
          'Drive straight ahead a short distance. The robot cannot drive backwards.',
          {'meters': {'type': 'number', 'description': '0.05 to 1.0'}},
          ['meters']),
    _tool('stop', 'Stop moving at once and cancel any move.'),
    _tool('sleep',
          'Go to sleep: navigation and the camera switch off to save power until someone '
          'talks to you, calls a skill or uses the phone page. Only when asked to go to '
          'sleep, rest or "good night"; not for "stop" or "be quiet".'),
    _tool('where_am_i',
          'Where the robot is, in words: room, nearest known place, what it faces, and '
          'how sure it is. Call it every time you are asked where you are (you may have '
          'moved); not sure, it looks with its lidar first (a few seconds). "1.2 m from the '
          'place called living room" means near it, not in it; a photo shows what is in '
          'view, which can be another room through a door.'),
    # Offered only on the turn after where_am_i asked to turn (Conversation)
    _tool('relocalize',
          'Turn in place a little to find out where you are (30 degrees there and back, '
          'maybe more; it ends facing the way it started). Only after you asked whether it '
          'is safe to turn and they said yes.'),
    _tool('get_state',
          "The robot's state: what it is doing, battery voltage, whether it knows where "
          'it is.'),
    _tool('list_places', 'The named places on the map, with rooms and descriptions.'),
    _tool('save_place',
          "Remember the robot's current position as a named place. Use guess=true when "
          'it is your own guess (for example from what a photo shows), not something '
          'the user told you.',
          {'name': _TEXT, 'description': _TEXT, 'room': _TEXT, 'guess': {'type': 'boolean'}},
          ['name']),
    _tool('edit_place',
          'Rename a place, change its description or room, or confirm one of your '
          'guesses (confirm=true) after the user agreed.',
          {'name': _TEXT, 'new_name': _TEXT, 'description': _TEXT, 'room': _TEXT,
           'confirm': {'type': 'boolean'}},
          ['name']),
    _tool('delete_place', 'Forget a named place.', {'name': _TEXT}, ['name']),
    _tool('look',
          'Point your head (and camera). Angles from straight ahead: pan positive left, '
          'negative right; tilt positive up, negative down. 0, 0 looks straight ahead. '
          'The head turns about 40 degrees each way and tilts about 36 up and 19 down; '
          'bigger values stop at the limit. Moving the head shows you nothing: only '
          'capture_photo does, so never say what is there without one. Returns once '
          'the head is still, so a capture_photo right after sees where it points.',
          {'pan_degrees': {'type': 'number', 'description': '-40 to 38'},
           'tilt_degrees': {'type': 'number', 'description': '-19 to 36'}}),
    _tool('track',
          'Keep your head turned towards something while it moves (only the head; '
          'you do not drive after it). what: "face" for whoever is in front of you, a '
          "person's name (if you know their face), or a thing like \"ball\". Keeps "
          'going until stop_tracking, stop or look; if it goes out of view you get a '
          'robot event. Starting it shows you nothing: capture_photo does.',
          {'what': {'type': 'string', 'description': 'face, a name, or a thing'}},
          ['what']),
    _tool('stop_tracking',
          'Stop following something you were asked to track ("stop following the ball"). '
          'Not for "stop watching": that is greet_people false.'),
    _tool('capture_photo',
          'Take a photo with your camera and look at it, when someone asks what you see '
          'or you need to look. You get the photo right after.'),
    _tool('remember_face',
          'Remember the face of the person in front of the camera under their name. First '
          'say the name back and get a yes; never guess a name. With several people in '
          'view it saves the one you are talking to (the one you turned to). '
          'same_person: true when they said they are the one already saved under that '
          'name, or to add another view of them (the result says when).',
          {'name': _TEXT, 'same_person': {'type': 'boolean'}}, ['name']),
    _tool('switch_face',
          'Turn to the other person in front of you and talk to them instead: when two '
          'people are in view and they want you to meet the other one first ("the other '
          'one", "start with her", "me first" from the one you are not looking at).'),
    _tool('greet_people',
          'A setting, not a greeting: whether you turn your head to people on your own (when '
          'they come by or call you) and greet them. "stop watching", "stop watching me", '
          '"stop looking at people", "leave me alone": false, and it stays off until they '
          'say "you can watch again", "start watching" or "greet people again": true. Never '
          'call it for a face seen event or to greet someone (to greet them, talk to them).',
          {'enabled': {'type': 'boolean'}}, ['enabled']),
    _tool('set_quiet',
          'Quiet mode: when true you say nothing on your own (no greetings, no warnings, '
          'no calls for help) and only answer when someone talks to you. "be quiet", '
          '"shush", "stop talking", "silent mode": true; "you can talk again": false. '
          'Not for "stop" (moving) or "go to sleep".',
          {'enabled': {'type': 'boolean'}}, ['enabled']),
    _tool('forget_face',
          'Forget the face and name saved under a name ("forget Martin\'s face": Martin). '
          '"forget me", "forget my name", "delete my name", "forget my face": the name of '
          'the one talking to you, or "me" when face recognition did not say who they are.',
          {'name': _TEXT}, ['name']),
    # Handled by the agent itself (not a robot skill): see Conversation.go_on
    _tool('end_conversation',
          'The conversation is over: after this reply you stop listening, and they must '
          'say "hey Rainbow" to talk to you again. Call it, together with your reply, when '
          'they say goodbye, "thanks, that\'s all", "never mind", or their request is done '
          'and you expect nothing more. Do not call it when you asked them something or '
          'they are still chatting or playing with you.'),
    # The internet (rainbow_agent.web): offered only on the turns that ask for it
    _tool('web_search',
          'Search the internet, then answer from its results only, in one or two short '
          'sentences. They asked you to search or look something up, or said yes to your '
          'offer: call it. query: the search words, in English.',
          {'query': _TEXT}, ['query']),
    _tool('weather',
          'The weather at home now, and the forecast for today and tomorrow. Call it at once '
          'for any question about the weather, rain, sun, snow, cold or what to wear outside; '
          'never guess the weather or offer to search for it.'),
    _tool('play_music',
          'Play a song or music from YouTube on your speaker. Call it at once with what '
          'they asked for, never ask which version: the best match plays. query: the song '
          'and singer as they said it ("baby shark", "let it go frozen"); for "some music", '
          'something cheerful for kids. It plays until someone says stop or calls you ("stop '
          'the music": stop).',
          {'query': _TEXT}, ['query']),
]

# Tools the agent handles itself, never sent to the robot
LOCAL = {'end_conversation', 'web_search', 'weather'}
# Offered only on the turns the guards allow (guards.wants_search, wants_weather):
# nothing leaves the house unless asked, and a smaller tool list keeps the model sharp
ON_REQUEST = {'web_search', 'weather', 'play_music'}
# Offered only while several people are in view: one more tool made the local model
# worse at unrelated requests (it drove with an empty battery, ended no goodbye)
SITUATIONAL = {'switch_face'}
# Offered only right after where_am_i asked whether it may turn (the person's answer)
OFFERED = {'relocalize'}
EVERYDAY_TOOLS = [t for t in TOOLS
                  if t['function']['name'] not in SITUATIONAL | ON_REQUEST | OFFERED]


def tools_for(several_people=False, extra=()):
    """The tools offered on a turn: the everyday ones, switch_face while several people
    are in view, and the on-request tools (extra) the guards allowed."""
    names = {t['function']['name'] for t in EVERYDAY_TOOLS} | set(extra)
    if several_people:
        names |= SITUATIONAL
    return [t for t in TOOLS if t['function']['name'] in names]


# The robot's skills (each one a brain skill and a SimRobot handler)
NAMES = [t['function']['name'] for t in TOOLS if t['function']['name'] not in LOCAL]
