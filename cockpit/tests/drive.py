#!/usr/bin/env python3
"""drive.py <address of `cockpit.sh open`> <what>...: drives a running cockpit without a browser, as the page does, and prints what the log said.

  what: seconds:forward:right[:b]   the stick so (each -1..1; b: its button held), e.g. 2:1:0:b  1:0:1:b  0.5:0:0:b  3:0:0
        seconds:-                   say nothing at all
        place                       the chair is put elsewhere
        say:WORDS[@U,V]             a wish in words, as a voice assistant sends it; @: the touched point, in shares of the picture's width and height
        second                      a second browser tries to drive
        save:FILE[:VIEW]            the newest picture"""
import json
import queue
import statistics
import sys
import threading
import time
from http.client import HTTPConnection
from urllib.parse import urlsplit

url = urlsplit(sys.argv[1])


class Page:
    def __init__(self):
        self.h = HTTPConnection(url.hostname, url.port, timeout=5)

    def ask(self, method, path, body=None, token=None):
        self.h.request(method, path, None if body is None else json.dumps(body), {"Content-Type": "application/json", **({"X-Driver": token} if token else {})})
        r = self.h.getresponse()
        return r, r.read()


class Eyes(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.number, self.ages, self.at, self.size, self.jpeg, self.view = -1, [], [], [], b"", "egg"

    def run(self):
        p = Page()
        while True:
            t = time.monotonic()
            r, body = p.ask("GET", "/picture/%s?after=%d" % (self.view, self.number))
            if r.status == 200:
                self.number, self.jpeg = int(r.headers["X-Number"]), body
                self.ages.append(float(r.headers["X-Age-Ms"]))
                self.at.append(time.monotonic())
                self.size.append(len(body))


def main():
    eyes, hand, n = Eyes(), Page(), 0
    eyes.start()
    time.sleep(1.5)
    r, b = hand.ask("POST", "/drive", dict(code=url.fragment))
    token = json.loads(b)["token"]
    if not token:
        sys.exit(json.loads(b)["why"])
    since = max([e["n"] for e in json.loads(hand.ask("GET", "/state?after=-1")[1])["events"]] or [0])
    trips, hands = [], [queue.Queue() for _ in range(4)]        # as the page does: one lost packet must not hold up the messages after it

    def send(mine):
        p = Page()
        while True:
            t, m = mine.get()
            p.ask("POST", "/stick", m, token)
            trips.append(1000 * (time.monotonic() - t))
    for q in hands:
        threading.Thread(target=send, args=(q,), daemon=True).start()
    for what in sys.argv[2:]:
        if what == "second":
            print("second browser:", json.loads(Page().ask("POST", "/drive", dict(code=url.fragment))[1]))
            continue
        if what == "place":
            hand.ask("POST", "/place", {}, token)
            time.sleep(3)
            continue
        if what.startswith("say:"):
            words, _, at = what[4:].partition("@")
            u, v = map(float, at.split(",")) if at else (None, None)
            hand.ask("POST", "/ask", dict(say=words, **(dict(u=u, v=v, seen=eyes.number) if at else {})), token)
            continue
        if what.startswith("save:"):
            _, name, *view = what.split(":")
            if view and view[0] != eyes.view:
                eyes.view, eyes.number = view[0], -1
                time.sleep(0.7)
            open(name, "wb").write(eyes.jpeg)
            continue
        sec, *w = what.split(":")
        end = time.monotonic() + float(sec)
        while time.monotonic() < end:
            if w[0] != "-":
                n += 1
                t = time.monotonic()
                hands[n % len(hands)].put((t, dict(n=n, forward=float(w[0]), right=float(w[1]), button=len(w) > 2, seen=eyes.number)))
            time.sleep(0.05)
        s = json.loads(hand.ask("GET", "/state?after=%d" % since, token=token)[1])
        for e in s["events"]:
            print("  %(time)s %(who)-9s | %(asked)s | %(did)s | %(why)s" % e)
            since = e["n"]
        print("%s -> %s, %.2f m/s, pose %s, %s, %s" % (what, s["word"], s["speed"], s["pose"], s["rate"], s["ms"]))
    hand.ask("POST", "/leave", {}, token)
    if len(eyes.at) > 5:
        gaps = [1000 * (b - a) for a, b in zip(eyes.at, eyes.at[1:])]
        print("pictures: %.1f /s, gap median %.0f worst %.0f ms; age when sent median %.0f worst %.0f ms; %.0f kB; joystick round trip median %.1f worst %.0f ms" % (
            1000 / statistics.mean(gaps), statistics.median(gaps), max(gaps), statistics.median(eyes.ages), max(eyes.ages), statistics.mean(eyes.size) / 1000,
            statistics.median(trips or [0]), max(trips or [0])))


main()
