#!/usr/bin/env python3
"""Forward audio_recog's JSON events to the dashboard's Voice panel (runs on the operator's computer).

    cd audio_recog && scripts/run --json | python3 /path/to/scripts/voice_bridge.py \
        'http://<tailscale-ip>:8080/?token=<control token>'

Only the standard library. The link is the control link from scripts/dashboard_url.sh.
The dashboard shows them and runs recognized commands (motion only while its arming switch is on). A failed POST
is reported once per outage and never stops the voice loop.
"""
import json
import sys
import urllib.error
import urllib.request
from urllib.parse import parse_qs, urlparse


def endpoint(link):
    u = urlparse(link)
    token = parse_qs(u.query).get('token', [''])[0]
    if not u.scheme or not u.netloc or not token:
        raise SystemExit('need the control link: http://host:port/?token=...')
    return f'{u.scheme}://{u.netloc}/api/voice?token={token}'


def main(argv):
    if len(argv) != 2:
        raise SystemExit(__doc__)
    url = endpoint(argv[1])
    failing = False
    for line in sys.stdin:
        line = line.strip()
        if not line.startswith('{'):
            continue
        try:
            json.loads(line)
            req = urllib.request.Request(url, data=line.encode(), headers={'Content-Type': 'application/json'})
            urllib.request.urlopen(req, timeout=3).read()
            failing = False
        except urllib.error.HTTPError as e:
            if e.code in (401, 403) and not failing:
                print(f'[voice_bridge] dashboard refused the token (HTTP {e.code}): use the control link', file=sys.stderr, flush=True)
                failing = True
            # 400 = an event the dashboard does not show (Status etc.): skipped silently
        except (urllib.error.URLError, OSError, ValueError) as e:
            if not failing:
                print(f'[voice_bridge] dashboard unreachable or rejected an event: {e}', file=sys.stderr, flush=True)
            failing = True


if __name__ == '__main__':
    main(sys.argv)
