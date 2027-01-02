"""rules.py: a member of chariot-intent's rules (Metis), run a tick at a time by the compiler `metisc`: some milliseconds a tick, and only asked when something
is new.  Rules(domains/park_domain.llp, metisc, "idle").tick(["park_at(touched,back)", …]) → [(rule, {W: back}, what it says)]"""
import re
import subprocess
import tempfile
from pathlib import Path


class Rules:
    def __init__(self, program, metisc, *start):
        self.metisc, self.state, self.text = str(metisc), list(start), Path(program).read_text()
        world, own = self.text.split("% the member's own", 1)
        self.own = set(re.findall(r"^pred (\w+)", own.split("\nstage ")[0], re.M))
        self.says = dict((name, said) for said, name in re.findall(r"^  %% (.*)\n  (\w+) \[dyn\]", self.text, re.M))

    def tick(self, facts):
        """FACTS: every word of the world that holds now."""
        # a file of its own each tick: nothing is left behind, whatever happens
        with tempfile.NamedTemporaryFile("w", suffix=".llp") as f:
            f.write(self.text + "".join("#init %s 1\n" % a for a in self.state + list(facts)) + "#steps 12\n#seeds 1\n")
            f.flush()
            r = subprocess.run([self.metisc, "--run", f.name], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=5)
        if r.returncode:
            raise RuntimeError("the rules do not run: " + (r.stdout + r.stderr)[-400:])
        end = re.search(r"^F \d+ \S+ ?(.*)$", r.stdout, re.M)[1]
        self.state = [a for a, n in re.findall(r"(\w+(?:\([^)]*\))?):(\d+)", end) if a.split("(")[0] in self.own]
        out = []
        for name, bound in (q for line in re.findall(r"^T \d+ (\w.*)$", r.stdout, re.M) for q in re.findall(r"(\w+)(?:\[([^\]]*)\])?(?:\s|$)", line)):
            binds = dict(q.split("=") for q in bound.split(",") if q)
            out.append((name, binds, re.sub(r"\{(\w+)\}", lambda m: WORDS.get(binds.get(m[1]), binds.get(m[1], "")), self.says.get(name, ""))))
        return out

    def is_(self, name):
        return any(a.split("(")[0] == name for a in self.state)


WORDS = {"nose": "nose first", "back": "back first", "side": "along the wall", "person": "somebody is near", "unsure": "I am not sure enough where I am",
         "aside": "to the side", "askew": "askew", "along": "too short or too far"}


class Words:
    """What a person says, as one of the words of chariot-intent, domains/task/intent.yaml: the interface a voice assistant delegates to. The assistant turns
    speech into {"intent": "PARK", "spot": "TOUCHED", "stand": "BACK"}; here it is checked against the same file. {"say": "park here"} is understood only if it is
    one of the file's examples: no model runs here."""

    def __init__(self, path):
        import yaml
        self.spec = yaml.safe_load(Path(path).read_text())
        self.known = {self._plain(e[0]): e[1] for e in self.spec["examples"]}

    @staticmethod
    def _plain(text):
        return " ".join(re.sub(r"[^a-z' ]", " ", text.lower()).split())

    def word(self, m):
        """→ (word, [its values]), or (None, why not)"""
        if isinstance(m.get("say"), str):
            m = self.known.get(self._plain(m["say"]))
            if m is None:
                return None, "not one of the sentences known here"
        verb = next((v for v in self.spec["verbs"] if v["verb"] == m.get("intent")), None)
        row = next((r for r in self.spec["map"] if r["verb"] == m.get("intent")), None)
        if not verb or not row:
            return None, "not something the chair does"
        values = [self.spec["values"][s].get(m.get(s)) if isinstance(m.get(s), str) else None for s in verb.get("slots", [])]
        return (row["act"], values) if all(values) else (None, "a value is missing or unknown")
