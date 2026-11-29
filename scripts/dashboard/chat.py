"""Chat and voice commands for the dashboard: a small grammar for robot commands, and an
optional local LLM (any OpenAI-compatible server on the robot, e.g. Ollama) for everything else.

The LLM never chooses an action. Commands are matched here, by words; the LLM only talks.
"""
import json
import re
import urllib.error
import urllib.request

ACTIONS = ('follow', 'come', 'stay', 'explore', 'stop', 'estop', 'status')
MOTION = ('follow', 'come', 'explore')

# audio_recog intents -> actions. Fetch and Give need an arm and are not implemented.
INTENT_ACTION = {'FOLLOW': 'follow', 'COME': 'come', 'STAY': 'stay'}

_STOP_RULES = (  # always honoured: negation, length and questions do not block a stop
    ('estop', r"\b(e-?stop|emergency)\b"),
    ('stay', r"\b(stay|sit|halt|freeze|stop (exploring|following|moving)|stand (still|down))\b"),
    ('stop', r"\bstop\b"),
)
_MOTION_RULES = (  # short imperatives only (see parse_command)
    ('explore', r"\b(explore|exploring|exploration|wander|roam|patrol|survey|look around|go around|"
                r"(map|scan) the (room|area))\b"),
    ('follow', r"\b(follow|heel|come with me)\b"),
    ('come', r"^(come|come here|here)\W*$"),
)
_STATUS = r"\b(status|battery|how are you|what are you doing)\b"
_QUESTION = r"^(what|how|why|who|where|when|is|are|does|do|can|could|would|should|tell|let'?s)\b|\?"


def parse_command(text):
    """The action a line asks for, or None for ordinary conversation.

    A stop is matched first and always honoured. Motion needs a short imperative: at most 4
    words, no negation, not a question.
    """
    t = (text or '').lower().strip()
    if not t:
        return None
    for action, pat in _STOP_RULES:
        if re.search(pat, t):
            return action
    if re.search(_STATUS, t):
        return 'status'
    if len(t.split()) > 4 or re.search(r"\b(don'?t|do not|never|not)\b", t) or re.search(_QUESTION, t):
        return None
    for action, pat in _MOTION_RULES:
        if re.search(pat, t):
            return action
    return None


# The speech model on the operator laptop writes "explore" as "floor" every time (2026-11-28),
# and "explore" is not one of audio_recog's five commands, so no vocabulary biases it. Only a
# whole utterance counts, and only from voice; motion still needs the arming switch.
EXPLORE_MISHEARS = {'floor', 'explorer', 'the floor', 'explore the floor', 'explored', 'explor', 'x floor'}


def is_explore_mishear(text):
    t = re.sub(r"[^a-z ]", '', (text or '').lower()).strip()
    return t in EXPLORE_MISHEARS


def is_voice_explore(text):
    """A spoken line that starts exploring: a whole short utterance, never a sentence."""
    return len((text or '').split()) <= 3 and (parse_command(text) == 'explore' or is_explore_mishear(text))


HELP = ("I can follow (hold the tag at 1 m), come (closer), explore (also: wander, roam, patrol, "
        "survey, scan the room, map the room, look around), stay, stop, e-stop, and report status. Motion needs the "
        "'let chat move the robot' switch.")


def llm_reply(url, model, system, history, text, timeout=25.0):
    """One reply from an OpenAI-compatible chat server, or None if it is not there."""
    if not url:
        return None
    msgs = [{'role': 'system', 'content': system}]
    for h in history[-6:]:
        msgs.append({'role': 'user' if h['role'] == 'you' else 'assistant', 'content': h['text']})
    msgs.append({'role': 'user', 'content': text})
    body = json.dumps({'model': model, 'messages': msgs, 'max_tokens': 120, 'temperature': 0.4}).encode()
    req = urllib.request.Request(url.rstrip('/') + '/v1/chat/completions', data=body,
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            out = json.load(r)
        return str(out['choices'][0]['message']['content']).strip()[:600] or None
    except (urllib.error.URLError, OSError, ValueError, KeyError, IndexError):
        return None
