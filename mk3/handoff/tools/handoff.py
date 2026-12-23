"""Puts the section "## Now" of every note in mk3/handoff into HANDOFF.md at the root of the repository, between its two "live" marks, with the time each
note was last changed. Run by save.sh before every commit; by hand: python3 mk3/handoff/tools/handoff.py. Writes only when something changed."""
import datetime, glob, os, re, sys
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../.."))
ORDER = "verification wheel body freeze control stairs autonomy slam recognition world town film nature things".split()
MARK = ("<!-- live:start -->", "<!-- live:end -->")
MAX = 16                                                                # lines taken from one note


def now(text):
    m = re.search(r"^## Now\b[^\n]*\n(.*?)(?=^#{1,2} |\Z)", text, re.S | re.M)
    return [l.rstrip() for l in m.group(1).strip().split("\n")] if m and m.group(1).strip() else None


def live(folder):
    notes = {os.path.basename(f)[:-3]: f for f in glob.glob(os.path.join(folder, "*.md")) if not f.endswith("README.md")}
    out = []
    for n in sorted(notes, key=lambda n: (ORDER.index(n) if n in ORDER else 99, n)):
        t = datetime.datetime.fromtimestamp(os.path.getmtime(notes[n]), datetime.timezone.utc)
        l = now(open(notes[n]).read())
        out += [f"### {n} (`mk3/handoff/{n}.md`, changed {t:%d %b, %H:%M} UTC)"]
        out += (l[:MAX] + (["- (more in the note)"] if len(l) > MAX else [])) if l else ["- no section \"Now\" in this note yet: read the note, and check its date"]
        out += [""]
    return "\n".join(out)


def put(text, block):
    a, b = text.index(MARK[0]) + len(MARK[0]), text.index(MARK[1])
    return text[:a] + "\n" + block + text[b:]


if __name__ == "__main__":
    f = os.path.join(ROOT, "HANDOFF.md"); old = open(f).read(); new = put(old, live(os.path.join(ROOT, "mk3/handoff")))
    if new != old:
        open(f + ".new", "w").write(new); os.replace(f + ".new", f)
    print("HANDOFF.md", "changed" if new != old else "unchanged")
