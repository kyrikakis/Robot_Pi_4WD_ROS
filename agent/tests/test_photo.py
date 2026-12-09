"""A photo from capture_photo reaches the model as an image (fakes only)."""

import asyncio
import base64
import json
from types import SimpleNamespace as NS

from rainbow_agent.config import Config
from rainbow_agent.conversation import Conversation

JPEG = base64.b64encode(b'\xff\xd8 fake jpeg \xff\xd9').decode('ascii')


class FakeRobot:

    async def call(self, name, args):
        if name == 'capture_photo':
            return {'ok': True, 'image': JPEG}
        return {'ok': True, 'message': f'{name} done'}

    def snapshot(self):
        return 'Activity: idle.'


class FakeLLM:

    def __init__(self, *replies):
        self.replies = list(replies)
        self.chat = NS(completions=NS(create=self.create))

    async def create(self, **kwargs):
        reply = self.replies.pop(0)
        return NS(choices=[NS(message=reply if isinstance(reply, NS) else
                              NS(content=reply, tool_calls=None))])


def test_a_photo_reaches_the_model_as_an_image():
    call = NS(id='c1', function=NS(name='capture_photo', arguments='{}'))
    llm = FakeLLM(NS(content='', tool_calls=[call]), 'I see a sofa!')
    conv = Conversation(llm, 'm', FakeRobot(), Config())
    assert asyncio.run(conv.user_says('What do you see?')) == 'I see a sofa!'
    tool_msg = next(m for m in conv.messages if m['role'] == 'tool')
    assert 'image' not in json.loads(tool_msg['content'])
    photo_msg = conv.messages[-2]
    assert photo_msg['role'] == 'user'
    assert photo_msg['content'][1]['image_url']['url'].endswith(JPEG)
