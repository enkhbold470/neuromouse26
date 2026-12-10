"""Tell whether two STEP files describe the same model.

    python3 same_step.py OLD.step NEW.step     # exit 0: same, 1: different

OpenCascade writes the same model with its entities numbered and ordered
differently on every run, stamps the time in the header, and numbers assembly
occurrences with a counter that runs over every model built in the same
process, so a byte comparison says every regenerated STEP changed.

This gives every entity a hash of its own text in which each reference
(#123, outside quoted labels) is replaced by the hash of the entity it points
to, so the hash covers everything the entity is built from, and compares the
two files' hashes as a multiset.  Renumbered and reordered entities compare
equal; any changed coordinate, colour or name does not, and neither does a
colour or name moved to another shape, because the record that ties them
together points at different things.  The header timestamp and the
occurrence ids are blanked first.

hardware/regenerate.sh keeps the committed file when this says "same", so
git only sees models that really changed.
"""

import collections
import hashlib
import re
import sys

REF = re.compile(r"#(\d+)")
ENTITY = re.compile(r"#(\d+)\s*=\s*(.*)", re.S)
STAMP = re.compile(r"FILE_NAME\('[^']*','[^']*'")
OCCURRENCE = re.compile(r"NEXT_ASSEMBLY_USAGE_OCCURRENCE\('[^']*'")
TOKEN = re.compile(r"'(?:[^']|'')*'|[^';]+|;")
STRING = re.compile(r"('(?:[^']|'')*')")


def statements(text):
    """The file's statements, split on ';' outside quoted strings."""
    buf = []
    for tok in TOKEN.findall(text):
        if tok == ";":
            yield " ".join("".join(buf).split())
            buf = []
        else:
            buf.append(tok)


def signature(path):
    with open(path, encoding="latin-1") as f:
        text = f.read()
    text = OCCURRENCE.sub("NEXT_ASSEMBLY_USAGE_OCCURRENCE(", STAMP.sub("FILE_NAME(", text))
    body, other = {}, collections.Counter()
    for st in statements(text):
        m = ENTITY.match(st)
        if m:
            body[m.group(1)] = m.group(2)
        elif st:
            other[st] += 1

    # each body as [code, 'string', code, ...]: a "#1" inside a quoted label
    # ('Context #1') is text, not a reference
    parts = {eid: STRING.split(b) for eid, b in body.items()}
    deps = {eid: [r for r in dict.fromkeys(REF.findall(" ".join(p[0::2]))) if r in body]
            for eid, p in parts.items()}

    done = {}
    for root in body:
        if root in done:
            continue
        # depth first, one reference at a time; `path` holds only the entities
        # being worked on, so a reference back into it is a real cycle
        path, stack = {root}, [(root, iter(deps[root]))]
        while stack:
            eid, todo = stack[-1]
            nxt = next((r for r in todo if r not in done and r not in path), None)
            if nxt is not None:
                path.add(nxt)
                stack.append((nxt, iter(deps[nxt])))
                continue
            # every reference is hashed by now, except one back into the path,
            # which hashes as "#cycle"
            sub = lambda m: "#" + done.get(m.group(1), "cycle")
            text = "".join(REF.sub(sub, s) if i % 2 == 0 else s for i, s in enumerate(parts[eid]))
            done[eid] = hashlib.blake2b(text.encode("latin-1"), digest_size=12).hexdigest()
            path.discard(eid)
            stack.pop()
    return collections.Counter(done.values()) + other


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    try:
        sys.exit(0 if signature(sys.argv[1]) == signature(sys.argv[2]) else 1)
    except FileNotFoundError:
        sys.exit(1)
