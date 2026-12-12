"""Nav2's error codes in words (nav2_msgs actions, Lyrical), for the agent and the phone.

"could not get to the bedroom: navigation error 104" said nothing; the words follow
"could not get to <place>: ".
"""

NAV2_ERRORS = {
    # Any action server (Lyrical)
    1: 'navigation turned the request down',
    2: 'the request did not reach navigation',
    # ComputePathToPose (the planner)
    200: 'the planner failed',
    201: 'the planner is not set up right',
    202: 'my position on the map was not available',
    203: 'I am outside the map',
    204: 'the goal is outside the map',
    205: 'my own spot looks blocked on the map',
    206: 'the goal looks blocked on the map',
    207: 'planning took too long',
    208: 'there is no free way there',
    # FollowPath (the controller)
    100: 'the controller failed',
    101: 'the controller is not set up right',
    102: 'my position on the map was not available',
    103: 'the path was not usable',
    104: 'my path kept looking blocked',
    105: 'I stopped making progress',
    106: 'I could not find a safe way to move',
    107: 'following the path took too long',
    108: 'the controller gave up waiting',
    # Spin, BackUp, DriveOnHeading (the behaviours)
    700: 'turning failed',
    701: 'turning took too long',
    702: 'my position on the map was not available',
    703: 'something is too close to turn',
    710: 'backing up failed',
    711: 'backing up took too long',
    712: 'my position on the map was not available',
    713: 'backing up was asked wrongly',
    714: 'something is behind me',
    720: 'driving ahead failed',
    721: 'driving ahead took too long',
    722: 'my position on the map was not available',
    723: 'something is in front of me',
    724: 'driving ahead was asked wrongly',
}


def describe(code, message=''):
    """Words for a Nav2 result: its own message if any, else the code's meaning."""
    if message:
        return message
    words = NAV2_ERRORS.get(int(code))
    return f'{words} (navigation error {code})' if words else f'navigation error {code}'
