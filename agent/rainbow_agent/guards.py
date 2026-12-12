"""Deterministic guards around the model's tool use (the prompt alone is not enough).

- wants_action: the person clearly asked for an action. If the model replies
  without calling a tool, the conversation retries once with a note.
- ground_args: a place's description or room is kept only if the person said
  it; the model otherwise makes them up ("a cozy spot with a soft chair"). A
  description that only repeats the name is dropped too.
- MOVES: at most one move per turn ("drive five meters" became six 0.5 m drives).
- wants_photo: asked what it sees, the model answers only after capture_photo
  (after "look down" it described a red toy car without a photo).
- check_remember_face: a face is saved only under a name the person said, after
  the robot said it back and the person said yes (the model saved names at once
  and invented "Alex" when none was said).
- wants_other_first: asked which of two people to meet first, they chose the
  other one; the model only talked ("I'll get to know your friend first") and
  never called switch_face.
- wants_search / wants_weather / wants_music: the internet tools are offered only
  on the turns that ask for them (nothing said leaves the house otherwise); a
  yes to the robot's "Shall I search for it?" counts as asking.
"""

import re

MOVES = {'go_to_place', 'turn', 'drive_forward'}

_ACTION = re.compile(r"""
    ^\W*(stop|halt|freeze|wait)\b                       # "stop!", "wait"
  | \bstop\W*$
  | \b(go|drive|come|head)\s+(to|home|back|over)\b      # go to the kitchen, go home
  | \bturn\s+(left|right|around|to)\b
  | \b(move|drive|go)\s+forward\b
  | \bremember\s+(this|that|it|here)\b                  # remember this spot as X
  | \bthis\s+is\s+(the|my|our)\b.*\bremember\b          # this is the bathroom, remember it
  | \b(save|call|name)\s+(this|that|it|here)\b
  | \b(stop|start)\s+watching\b | \bwatch\s+again\b    # the watching setting
  | \bcall\s+the\s+\w+(\s+\w+)?\s+the\b                 # call the sofa the couch
  | \bforget\s+(the|about\s+the)\b
  | ^\W*yes\b.*\b(right|correct)\b                     # yes, the desk is right
  | \b(what|who)\s+(do|can)\s+you\s+see\b              # seeing needs a photo
  | \bcan\s+you\s+see\b | \blook\s+(at|around)\b | \bin\s+front\s+of\s+you\b
  | \blook\s+(left|right|up|down|straight)\b
  | \b(watch|track)\s+(me|the|him|her|it|them)\b | \bkeep\s+(looking|an\s+eye)\b
  | \bfollow\s+(me|the|him|her|it|them)\s+with\s+your\s+(eyes|head)\b
  | \bstop\s+(watching|following|tracking)\b
  | \bremember\s+my\s+face\b
  | \b(which|what)\s+places\b | \bwhere\s+are\s+you\b | \byour\s+battery\b  # ask the tools
  | \b(stop|don'?t|no\s+more)\s+greet | \bgreet\s+(people|everyone|us)\b | \bleave\s+me\s+alone\b
  | \bforget\s+(my|me|his|her|their)\b.*\bface\b | \bforget\s+\w+'s\s+face\b
  | \b(forget|delete|remove|erase)\s+(about\s+)?(me|myself|my\s+(name|face))\b
  | \bforget\s+who\s+i\s+am\b
  | \bbe\s+(quiet|silent)\b | \b(quiet|silent)\s+mode\b | \bshush\b    # set_quiet
  | \bstop\s+talking\b | \byou\s+can\s+(talk|speak)\b | \b(talk|speak)\s+again\b
  | \bgo\s+to\s+sleep\b | \bgood\s*night\b                           # sleep
""", re.IGNORECASE | re.VERBOSE)

_FILLER = {'the', 'and', 'with', 'near', 'next', 'from', 'that', 'this', 'there', 'its',
           "it's", 'for', 'are', 'is', 'room'}


_PHOTO = re.compile(r"""
    \b(what|who)\s+(do|can)\s+you\s+see\b | \bcan\s+you\s+see\b
  | \b(tell|show)\s+me\s+what\b | \bwhat('?s|\s+is)\s+(there|in\s+front)\b
  | \bwhat\s+you\s+see\b | \bdescribe\s+what\b
""", re.IGNORECASE | re.VERBOSE)


def said_yes(text):
    """A yes: at the start ("okay", "right" too), or a clear yes anywhere with no no
    (a noisy follow-up came out of Whisper as "... yes, that's right": the name check
    asked "did I get that right?" again and again)."""
    text = text or ''
    return bool(_YES.search(text)) or (bool(_YES_ANYWHERE.search(text))
                                       and not _NEGATION.search(text))


def said_no(text):
    return bool(re.search(r"^\W*(no|nope|wrong|not\s+(quite|right)|that'?s\s+(not|wrong))\b",
                          text or '', re.IGNORECASE))


_OTHER_FIRST = re.compile(r"""
    \b(the\s+other|my\s+\w+|your\s+friend|him|her|them|she|he)\b.*\b(first|start)\b
  | \b(start|begin)\s+with\s+(the\s+other|my\s+\w+|him|her|them)\b
  | \bthe\s+other\s+(one|person|kid|girl|boy|guy)\b
  | ^\W*(not\s+me|him|her)\W*$
""", re.IGNORECASE | re.VERBOSE)


def wants_other_first(text):
    """Asked which of two people to meet first, they chose the other one."""
    return bool(_OTHER_FIRST.search(text or ''))


# "Find where you are" means "where are you" (the owner): look first, ask before turning
_WHERE = re.compile(r"""
    \bwhere\s+(are|r)\s+(you|we)\b | \bwhere\s+(you|we)\s+are\b | \bwhich\s+room\b
  | \bwhat\s+room\b | \bwhere\s+is\s+rainbow\b | \bfind\s+yourself\b
""", re.IGNORECASE | re.VERBOSE)


def wants_where(text):
    """The person asked where the robot is: only where_am_i knows (it may have moved)."""
    return bool(_WHERE.search(text or ''))


# Asking it to turn to find itself, like the voice command "look around" or the button
_RELOCALIZE = re.compile(r"""
    \blook\s+around\b | \brelocali[sz]e\b
""", re.IGNORECASE | re.VERBOSE)


def wants_relocalize(text):
    """The person asked it to turn to find where it is ("look around", "relocalize")."""
    return bool(_RELOCALIZE.search(text or ''))


def wants_photo(text):
    """The person asked what the robot sees: answering needs a photo."""
    return bool(_PHOTO.search(text or ''))


def wants_action(text, last_reply=''):
    """The person asked for an action, or answered the robot's question about a name:
    a yes to "Stefanos, did I get that right?" is the go-ahead to save the face, and
    an answer to "What is your name?" starts saving it (the guard then has the
    name said back first)."""
    if _ACTION.search(text or ''):
        return True
    reply = (last_reply or '').rstrip()
    if not reply.endswith('?'):
        return False
    if _ASKED_NAME.search(reply) and _GIVES_NAME.search(text or ''):
        return True
    return said_yes(text) and bool(_CHECKING.search(reply))


def _words(text):
    return re.findall(r"[a-z0-9']+", str(text).lower())


def grounded(value, said):
    """True if every meaningful word of value appears in what the person said."""
    words = [w for w in _words(value) if len(w) > 2 and w not in _FILLER]
    heard = set(_words(said))
    return all(w in heard or w.rstrip('s') in heard or w + 's' in heard for w in words)


def ground_args(name, args, said):
    """Drop invented description/room from place calls. Returns (args, dropped keys)."""
    if name not in ('save_place', 'edit_place'):
        return args, []
    args = dict(args)
    name_words = set(_words(args.get('name', '')))
    dropped = [k for k in ('description', 'room') if args.get(k) and (
        not grounded(args[k], said)
        or (k == 'description' and set(_words(args[k])) <= name_words))]
    for k in dropped:
        del args[k]
    return args, dropped


# The robot asking for a name, and someone giving one
# "What is your name?", and "Which of you should I get to know first?" (answered
# "Me first, I'm Stefanos": the model then forgot to say the name back)
_ASKED_NAME = re.compile(r'\byour\s+name\b|\bwhich\b.*\bfirst\b|\bfirst\b.*\bor\b',
                         re.IGNORECASE)
_GIVES_NAME = re.compile(r"\b(i'?m|i\s+am|my\s+name'?s?|name\s+is|call\s+me|it'?s)\b",
                         re.IGNORECASE)
# The robot checking something it heard: "Stefanos, did I get that right?"
_CHECKING = re.compile(r'\b(right|correct|get\s+that|is\s+that|spell|are\s+you\s+the)\b',
                       re.IGNORECASE)
_YES = re.compile(r'^\W*(yes|yeah|yep|yup|ok|okay|sure|correct|right|exactly'
                  r"|that'?s\s+(it|right|correct))\b",
                  re.IGNORECASE)
_YES_ANYWHERE = re.compile(r"\b(yes|yeah|yep|yup|correct|exactly|that'?s\s+(it|right|correct))\b",
                           re.IGNORECASE)
_NEGATION = re.compile(r"\b(no|nope|not|wrong|don'?t|isn'?t)\b", re.IGNORECASE)


def _sound(word):
    """A name as it sounds, so spellings of one name match ("Stephanos" / "Stefanos",
    "Sophia" / "Sofia", "Katy" / "Katie"): Whisper and the model spell names their own
    way, and the name check refused the owner's face."""
    w = word.lower()
    for a, b in (('ph', 'f'), ('ck', 'k'), ('c', 'k'), ('q', 'k'), ('y', 'i'), ('ie', 'i'),
                 ('ee', 'i'), ('th', 't')):
        w = w.replace(a, b)
    return re.sub(r'(.)\1+', r'\1', w)       # double letters: "Anna" / "Ana"


def _heard_names(said):
    """The words said, plus spelled-out names joined up ("S T E F A N O S")."""
    words = _words(said)
    out = set(words)
    run = ''
    for w in words + ['']:
        if len(w) == 1 and w.isalpha():
            run += w
            continue
        if len(run) > 1:
            out.add(run)
        run = ''
    return out


def check_remember_face(name, said, last_reply, last_said, confirmed=()):
    """None if remember_face(name) may go ahead, else what the model should do instead.

    said: the person's recent words; last_reply: the robot's previous reply;
    last_said: the person's latest words; confirmed: names the person already
    said yes to in this conversation.
    """
    name_words = _words(name)
    if name_words and ' '.join(name_words) in {' '.join(_words(c)) for c in confirmed}:
        return None
    heard = {_sound(w) for w in _heard_names(said)}
    if not name_words or not all(_sound(w) in heard for w in name_words):
        return ('not saved: the person did not say that name. Ask them their name; '
                'never guess one')
    said_back = {_sound(w) for w in _words(last_reply)}
    if not all(_sound(w) in said_back for w in name_words) or not said_yes(last_said):
        return (f'not saved yet: say the name back ("{name}, did I get that right?") and '
                'call remember_face only after they say yes')
    return None


# The internet, only when asked (rainbow_agent.web). "Rainbow" must never count as rain.
_SEARCH = re.compile(r"""
    \b(search|google)\b
  | \blook\s+(it\s+|that\s+|this\s+)?up\b
  | \b(find|check)\s+(it\s+|that\s+)?(out\s+)?(online|on\s+the\s+(internet|web))\b
  | \b(on|in)\s+the\s+(internet|web)\b
""", re.IGNORECASE | re.VERBOSE)
_OFFERED_SEARCH = re.compile(r'\b(search|look\s+(it\s+|that\s+)?up|internet|online)\b',
                             re.IGNORECASE)
_WEATHER = re.compile(r"""
    \b(weather|forecast|umbrella|temperature)\b
  | \b(rain|raining|rainy|snow|snowing|snowy|sunny|windy|stormy|thunder|foggy)\b
  | \b(hot|cold|warm|chilly|freezing)\b.*\boutside\b
  | \boutside\b.*\b(hot|cold|warm|chilly|freezing)\b
  | \b(wear|need)\s+(a\s+)?(coat|jacket|hat|gloves|scarf)\b
""", re.IGNORECASE | re.VERBOSE)
# "play <a song>", "put on some music"; not "let's play a game", "play with me"
_PLAY = re.compile(r"""
    ^\W*(hey\s+)?(rainbow\W+)?(please\s+)?play\b
  | \b(can|could|would|will)\s+you\s+(please\s+)?play\b
  | \b(i\s+want|i'?d\s+like)\s+to\s+(hear|listen)\b
  | \bput\s+on\b
  | \blet'?s\s+(play|hear|listen\s+to)\b.*\b(song|music|tune)
""", re.IGNORECASE | re.VERBOSE)
_MUSIC = re.compile(r"""
    \b(song|songs|music|tune|tunes|lullaby|nursery\s+rhymes?|album|playlist)\b
  | \bplay\b.*\bby\s+\w+
  | \bplay\b.*\bfrom\s+(frozen|moana|encanto|the\s+movie|the\s+film)\b
""", re.IGNORECASE | re.VERBOSE)
_GAME = re.compile(r"""
    \b(game|games|guess|guessing|hide\s+and\s+seek|pretend|tag|catch|ball|football)\b
  | \bplay\s+(with|together|outside|again\s+with)\b
  | \blet'?s\s+play\b
""", re.IGNORECASE | re.VERBOSE)


# Nothing but a closing: "ok, thanks", "thank you", "bye", "good night", "that's all",
# "never mind", "no thanks". The model answered "Ok, thanks" with "You're welcome, I'm
# here if you need me" and kept listening (2026-12-12): the words alone decide.
_GOODBYE_WORDS = re.compile(r"""
    \b(?:good\s*night|goodbye|night\s+night|see\s+you(?:\s+later)?|bye(?:\s*bye)?
      |thanks?(?:\s+(?:a\s+lot|so\s+much|very\s+much|again))?|thank\s+you(?:\s+(?:so|very)
      \s+much)?|that'?s\s+(?:all|it|enough)|that\s+is\s+all|never\s*mind
      |nothing(?:\s+else)?|i'?m\s+(?:good|fine|done)|we'?re\s+done|all\s+right|alright
      |ok(?:ay)?|fine|great|good|cool|perfect|nice|no|nope|so|cheers|later|rainbow|robot
      |then|you|very|much)\b
""", re.IGNORECASE | re.VERBOSE)
_CLOSING = re.compile(r"""
    \b(?:thanks?|thank\s+you|cheers|bye|goodbye|good\s*night|night\s+night|see\s+you
      |that'?s\s+(?:all|it|enough)|that\s+is\s+all|never\s*mind|we'?re\s+done)\b
""", re.IGNORECASE | re.VERBOSE)


def says_goodbye(text):
    """Their words are only a closing (thanks, goodbye, never mind, that's all)."""
    text = (text or '').strip()
    if not _CLOSING.search(text):
        return False
    return not re.sub(r"[\s.,!?'-]+", ' ', _GOODBYE_WORDS.sub(' ', text)).strip()


def wants_search(text, last_reply=''):
    """They asked to search or look something up, or said yes to the robot's offer."""
    if _SEARCH.search(text or ''):
        return True
    reply = (last_reply or '').rstrip()
    return reply.endswith('?') and bool(_OFFERED_SEARCH.search(reply)) and said_yes(text)


def wants_weather(text):
    return bool(_WEATHER.search(text or ''))


def wants_music(text):
    """They asked to play a song or music (music words win over game words: "let's
    play some music")."""
    text = text or ''
    if (_PLAY.search(text) or re.search(r'\b(play|hear|listen)\b', text, re.IGNORECASE)) \
            and _MUSIC.search(text):
        return True
    return bool(_PLAY.search(text)) and not _GAME.search(text)


def asked_to_play(text):
    """A clear request to play something ("play baby shark", "put on some music"), not
    only music talked about ("I like to listen to music"): the model must act on it."""
    text = text or ''
    return bool(_PLAY.search(text)) and (bool(_MUSIC.search(text)) or not _GAME.search(text))
