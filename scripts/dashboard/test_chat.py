import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import chat  # noqa: E402


def test_commands():
    p = chat.parse_command
    assert p('follow me') == 'follow'
    assert p('Come here') == 'come'
    assert p('stay') == 'stay'
    assert p('stop exploring') == 'stay'
    assert p('please explore the room') == 'explore'
    assert p('emergency stop') == 'estop'
    assert p('stop') == 'stop'
    assert p("what's the battery") == 'status'


def test_conversation_and_negation_are_not_commands():
    p = chat.parse_command
    assert p("don't follow me") is None
    assert p('tell me a joke about robots') is None
    assert p('') is None and p(None) is None
    assert p('i was thinking that we could maybe explore later today after lunch') is None


def test_llm_reply_is_none_without_server():
    assert chat.llm_reply('', 'm', 's', [], 'hi') is None
    assert chat.llm_reply('http://127.0.0.1:9', 'm', 's', [], 'hi', timeout=1) is None


def test_explore_mishears_are_whole_utterances_only():
    assert chat.is_explore_mishear('Floor.')
    assert chat.is_explore_mishear(' explorer ')
    assert not chat.is_explore_mishear('the floor is wet')
    assert not chat.is_explore_mishear('')


def test_explore_synonyms():
    for t in ('wander', 'roam', 'patrol', 'survey', 'scan the room', 'map the room', 'look around', 'go explore'):
        assert chat.parse_command(t) == 'explore', t
    assert chat.parse_command('stop exploring') == 'stay'
    assert chat.parse_command("don't wander") is None


def test_stop_is_honoured_even_with_negation_or_long_lines():
    p = chat.parse_command
    assert p('stop, it is not safe') == 'stop'
    assert p("don't hit the wall, stop") == 'stop'
    assert p("please stop moving right now, it's going to hit the table") == 'stay'
    assert p('emergency stop now please, the dog is in the way of the robot') == 'estop'


def test_ordinary_sentences_do_not_start_motion():
    p = chat.parse_command
    for t in ("let's look at the map", 'search the shelf', 'what does the map show', 'what is here',
              'tell me about the room', 'is it going to scan the room?', 'the boxes are here on the floor'):
        assert p(t) is None, t
    assert p('here') == 'come' and p('Come here.') == 'come'


def test_voice_explore_needs_a_whole_short_utterance():
    assert chat.is_voice_explore('Explore.') and chat.is_voice_explore('floor') and chat.is_voice_explore('wander')
    assert not chat.is_voice_explore('we should explore the old building tomorrow')
    assert not chat.is_voice_explore('the floor is wet')
