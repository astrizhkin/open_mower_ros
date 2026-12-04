#!/usr/bin/env python3
"""Bidirectional quote gate for the agent pages (task-218).

The quote check that backs the "verified" bar used to run in one direction only: a hand-typed
list of strings, each grep -F'd against the committed transcripts. That list can only ever ask
"is this string in the artifacts?" — it can never ask "does this page quote something the
artifacts do not contain?", because a fabricated quote never enters the list. It also satisfied
every quote against ANY transcript, so a generic line like `VERDICT: PASS` could be confirmed
by an unrelated log.

This gate starts from the pages and names the source per quote:

  DIRECTION A (pages -> transcripts). Quoted output lines are enumerated FROM THE PAGES, in
  three shapes:
    (fence)            every non-blank line inside a plain ``` fence;
    (proving-comment)  every `# ` comment inside a ```bash fence immediately followed by a
                       `# transcript:` line — the pages' own proving-line shape, which excludes
                       the page's prose comments without a prefix heuristic;
    (inline)           a backticked span in prose that looks like instrument output (space,
                       length, output-shape signal, not a command or path).
  Each quote is then checked against the transcript the PAGE NAMES for it: the `# transcript:`
  line inside the same fence, a `raw/…log` citation within 3 lines of a plain fence's boundary,
  or a citation on the same line as an inline span.
    attributed quote not in the named transcript but in another  -> FAIL wrong-evidence
    attributed or unattributed quote in no transcript at all     -> FAIL fabricated
    unattributed quote that exists somewhere                     -> UNATTRIBUTED (reported:
                       the page names no source — the N2 class; visible, not silently passed)

  DIRECTION B (transcripts -> pages). Every `.log` citation in the pages must resolve to a file
  that was loaded (a dangling citation is a page claiming evidence that is not there -> FAIL).
  Transcripts cited by NO page are reported with counts — a transcript is not required to be
  quoted, so this direction reports, it does not fail.

EXIT CODES — the split is the contract, never collapse it:
  0  every quote traced, every citation resolved
  1  the answer is no: a quote no named transcript contains, a quote no transcript contains,
     or a citation naming a file that is not there
  2  could not ask: no transcripts loaded, a page missing or unreadable, or zero quotes
     examined — a check that examined nothing never reports green

WHAT THIS CHECK CANNOT SEE (state it, do not lean past it):
  * Whether a quoted line was actually PRODUCED BY THE COMMAND the page claims. It checks that
    the page's string appears in the transcript the page names — a transcript may contain the
    same line from another command, from an echo, or from the harness printing it. Text-level
    identity is the whole reach of this instrument.
  * Whether a transcript is genuine, complete, or the run it claims (timestamps, ordering,
    and the environment a transcript was produced in are outside its scope).
  * Quotes embedded inside comment prose or inside backticks-within-comments are not enumerated;
    neither are partial inline quotes of a longer transcript line. The inline filter is a
    heuristic calibrated on the wave-1 pages; a prose span that mimics output becomes a quote.
  * Attribution is positional (same fence / within 3 lines of the fence / same line). A citation
    placed further away is not attribution — the page must put the source where the quote is.
  * Matching is substring (grep -F semantics): a quote that is a prefix or fragment of a longer
    transcript line matches. Byte-exact whole-line quoting is the pages' discipline, not this
    gate's proof.

Usage:
  python3 tools/quote_gate.py --tree <repo-root> \
      --artifacts <dir-with-transcripts> [--artifacts <dir> ...] [--pages <file>]

  --pages names a file listing the page paths (one per line, relative to --tree).
  Default: the six wave-1 agent pages.
"""
import argparse
import os
import re
import sys

DEFAULT_PAGES = [
    "AGENTS.md",
    "docker/AGENTS.md",
    "docker/dev/ros2/AGENTS.md",
    "tools/AGENTS.md",
    "src/open_mower/launch/AGENTS.md",
    "src/lib/ftc_local_planner/AGENTS.md",
]

# a citation: any path-like token ending in .log (raw/… or a full team/… path)
CITE_RE = re.compile(r"[A-Za-z0-9._/-]+\.log(?![A-Za-z0-9])")
# inline span candidates: >= 12 chars, must contain a space. Spans are taken by ALTERNATION
# (split on backticks, odd segments are inside a span): a length-limited regex pairs the
# closing tick of a short span with the opening tick of the next and captures the prose
# between them — that artifact produced nine false "fabricated" quotes on the first run.
def spans_of(line):
    parts = line.split("`")
    return [p for i, p in enumerate(parts) if i % 2 == 1]
# output-shape signals for an inline span
OUTPUT_HEAD = re.compile(
    r"^(Summary|VERDICT|CHECK|ERROR|ASSERTED|APPLIED|MANIFEST|REFUSAL|no drift|== kept|APPLIED)\b")
QUOTED_TOKEN = re.compile(r"'[^']+'")
# spans that are commands, paths, flags, ids — not quoted output
NOT_A_QUOTE = re.compile(
    r"^(\./|docker |docker/|docker$|python3 |colcon |ros2 |cd |bash |source |export |git |sleep |"
    r"--|omqa-|install/|src/|tools/|team/|raw/|log/|build/|params/)")
CMD_FORM = re.compile(r"^[A-Za-z0-9_./-]+\.(py|sh|bash)\b")
HEXLIKE = re.compile(r"^[0-9a-f]{12,}$")


def load_transcripts(dirs):
    """Every *.log under the given directories, keyed by basename."""
    logs = {}
    for d in dirs:
        for dirpath, _dirs, files in os.walk(d):
            for f in sorted(files):
                if f.endswith(".log"):
                    p = os.path.join(dirpath, f)
                    try:
                        with open(p, encoding="utf-8", errors="replace") as fh:
                            logs.setdefault(f, []).append((p, fh.read()))
                    except OSError as e:
                        print(f"CANNOT-ASK  unreadable transcript {p}: {e}", file=sys.stderr)
    return logs


def parse_fences(lines):
    """Yield (kind, open_idx, close_idx, body) for every fence. 0-based, body exclusive."""
    i = 0
    while i < len(lines):
        s = lines[i].strip()
        if s.startswith("```"):
            info = s[3:].strip()
            j = i + 1
            while j < len(lines) and lines[j].strip() != "```":
                j += 1
            yield ("bash" if info == "bash" else "plain", i, j)
            i = j + 1
            continue
        i += 1


def citations_in(text):
    return CITE_RE.findall(text)


def enumerate_quotes(page, lines):
    """Quotes from the page: (kind, lineno, quote, [attributed transcript basenames])."""
    out = []
    fence_spans = []
    for kind, a, b in parse_fences(lines):
        fence_spans.append((a, b))
        if kind == "plain":
            # attribution: a citation within 3 lines of either fence boundary
            window = lines[max(0, a - 3):a] + lines[b + 1:b + 4]
            attr = sorted({c for w in window for c in citations_in(w)})
            for k in range(a + 1, b):
                if lines[k].strip():
                    out.append(("fence", k + 1, lines[k], attr))
        else:  # bash: proving comments are `# …` lines immediately followed by `# transcript:`
            for k in range(a + 1, b):
                if lines[k].startswith("# ") and k + 1 < b and lines[k + 1].startswith("# transcript:"):
                    attr = sorted({c for c in citations_in(lines[k + 1])})
                    out.append(("proving-comment", k + 1, lines[k][2:], attr))
    in_fence = [False] * len(lines)
    for a, b in fence_spans:
        for k in range(a, min(b + 1, len(lines))):
            in_fence[k] = True
    for k, ln in enumerate(lines):
        if in_fence[k]:
            continue
        attr = sorted({c for c in citations_in(ln)})
        for s in spans_of(ln):
            s = s.strip()
            if len(s) < 12 or " " not in s or NOT_A_QUOTE.match(s) or CMD_FORM.match(s) or HEXLIKE.match(s):
                continue
            if s.endswith((".log", ".md", ".sh", ".py", ".txt")):
                continue
            if not (OUTPUT_HEAD.match(s) or QUOTED_TOKEN.search(s)
                    or (re.search(r": ", s) and re.search(r"\d", s))):
                continue
            out.append(("inline", k + 1, s, attr))
    return out


def find_in_all(quote, logs):
    hits = []
    for name, entries in sorted(logs.items()):
        n = sum(text.count(quote) for _p, text in entries)
        if n:
            hits.append(f"{name}x{n}")
    return hits


def main():
    ap = argparse.ArgumentParser(description="bidirectional page<->transcript quote gate")
    ap.add_argument("--tree", required=True, help="repository root the pages live in")
    ap.add_argument("--artifacts", action="append", default=[],
                    help="directory to walk for *.log transcripts (repeatable)")
    ap.add_argument("--pages", help="file listing page paths relative to --tree, one per line")
    args = ap.parse_args()

    pages = DEFAULT_PAGES
    if args.pages:
        try:
            with open(args.pages, encoding="utf-8") as fh:
                pages = [l.strip() for l in fh if l.strip() and not l.startswith("#")]
        except OSError as e:
            print(f"CANNOT-ASK  cannot read page list {args.pages}: {e}", file=sys.stderr)
            return 2

    logs = load_transcripts(args.artifacts)
    if not logs:
        print("CANNOT-ASK  no transcripts found under the --artifacts directories — "
              "the gate cannot ask anything", file=sys.stderr)
        return 2

    print("quote_gate — bidirectional")
    print(f"  tree      : {args.tree}")
    print(f"  artifacts : {', '.join(args.artifacts)}")
    print(f"  pages     : {len(pages)}")
    print(f"  transcripts loaded: {len(logs)}")

    quotes, page_citations = [], {}
    for p in pages:
        path = os.path.join(args.tree, p)
        try:
            with open(path, encoding="utf-8") as fh:
                lines = fh.read().split("\n")
        except OSError as e:
            print(f"CANNOT-ASK  cannot read page {path}: {e}", file=sys.stderr)
            return 2
        page_citations[p] = citations_in("\n".join(lines))
        quotes.extend((p, kind, ln, q, attr) for kind, ln, q, attr in enumerate_quotes(p, lines))

    if not quotes:
        print("CANNOT-ASK  zero quoted lines enumerated — a check that examined nothing "
              "does not report green", file=sys.stderr)
        return 2

    print(f"\nDIRECTION A — quoted output lines enumerated from the pages: {len(quotes)}")
    fails = 0
    n_attr = n_unattr = 0
    by_kind = {"fence": 0, "proving-comment": 0, "inline": 0}
    for page, kind, ln, q, attr in quotes:
        by_kind[kind] += 1
        # resolve attributed citations to loaded transcripts; unresolved -> dangling
        resolved, dangling = [], []
        for c in attr:
            base = c.rsplit("/", 1)[-1]
            (resolved if base in logs else dangling).append(c)
        hits_all = find_in_all(q, logs)
        where_named = []
        for c in resolved:
            base = c.rsplit("/", 1)[-1]
            n = sum(text.count(q) for _p, text in logs[base])
            if n:
                where_named.append(f"{base}x{n}")
        loc = f"{page}:{ln}"
        if dangling:
            fails += 1
            print(f"FAIL-DANGLING-CITATION {loc:<44} [{kind:15}] <<{q[:70]}>>")
            print(f"    the page names a transcript that is not among the loaded files: "
                  f"{', '.join(dangling)}")
            continue
        if resolved:
            n_attr += 1
            if where_named:
                print(f"OK            {loc:<44} [{kind:15}] <<{q[:70]}>>")
                print(f"    named: {', '.join(resolved)}  found: {', '.join(where_named)}")
            elif hits_all:
                fails += 1
                print(f"FAIL-WRONG-EVIDENCE {loc:<44} [{kind:15}] <<{q[:70]}>>")
                print(f"    named: {', '.join(resolved)} — the line is NOT in the named transcript")
                print(f"    it is in: {', '.join(hits_all)} — a different transcript is not "
                      f"the source the page claims")
            else:
                fails += 1
                print(f"FAIL-FABRICATED   {loc:<44} [{kind:15}] <<{q[:70]}>>")
                print("    no loaded transcript contains this line at all")
        else:
            n_unattr += 1
            if hits_all:
                print(f"UNATTRIBUTED-OK {loc:<44} [{kind:15}] <<{q[:70]}>>")
                print(f"    exists in: {', '.join(hits_all)} — but the page names no transcript "
                      f"beside the line; name its source to make this quote strict")
            else:
                fails += 1
                print(f"FAIL-FABRICATED   {loc:<44} [{kind:15}] <<{q[:70]}>>")
                print("    no loaded transcript contains this line at all, and the page names none")

    print(f"\n  examined quotes: {len(quotes)}  "
          f"(fence {by_kind['fence']} / proving-comment {by_kind['proving-comment']} / "
          f"inline {by_kind['inline']})")
    print(f"  attributed to a named transcript: {n_attr}   unattributed (existence-checked "
          f"only): {n_unattr}   failures: {fails}")

    print("\nDIRECTION B — citations and transcripts")
    cited = set()
    unresolved = []
    for p, cites in page_citations.items():
        for c in cites:
            base = c.rsplit("/", 1)[-1]
            if base in logs:
                cited.add(base)
            else:
                unresolved.append((p, c))
    uncited = sorted(set(logs) - cited)
    print(f"  citations found in the pages: {sum(len(v) for v in page_citations.values())} "
          f"({len(cited)} resolve)")
    if unresolved:
        # dangling citations already failed above when they carried a quote; a dangling
        # citation with no quote beside it still means the page points at missing evidence
        for p, c in unresolved:
            print(f"  DANGLING-CITATION {p}: {c} — names no loaded file")
        fails += len({c for _p, c in unresolved})
    print(f"  transcripts loaded: {len(logs)}   cited by at least one page: {len(cited)}   "
          f"cited by NO page: {len(uncited)}")
    for t in uncited:
        print(f"    uncited: {t}")

    if fails:
        print(f"\nVERDICT: FAIL — {fails} quote(s) or citation(s) could not be traced. exit 1")
        return 1
    print("\nVERDICT: PASS — every quoted line traced to a transcript; both directions reported. "
          "exit 0")
    return 0


if __name__ == "__main__":
    sys.exit(main())
