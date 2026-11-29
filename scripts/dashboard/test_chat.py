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
    for t in ('wander', 'roam', 'patrol', 'survey', 'scan the room', 'map', 'look around', 'go explore'):
        assert chat.parse_command(t) == 'explore', t
    assert chat.parse_command('stop exploring') == 'stay'
    assert chat.parse_command("don't wander") is None
