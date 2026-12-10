"""Tell whether two STEP files describe the same model.

    python3 same_step.py OLD.step NEW.step     # exit 0: same, 1: different

OpenCascade writes the same model with its entities numbered and ordered
differently on every run, stamps the time in the header, and numbers assembly
occurrences with a counter that runs over every model built in the same
process, so a byte comparison says every regenerated STEP changed.

This gives every entity a hash of its own text in which each reference
(#123) is replaced by the hash of the entity it points to, so the hash covers
everything the entity is built from, and compares the two files' hashes as a
multiset.  Renumbered and reordered entities compare equal; any changed
coordinate, colour or name does not, and neither does a colour or name moved
to another shape, because the record that ties them together points at
different things.  The header timestamp and the occurrence ids are blanked
first.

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

    done = {}
    for root in body:
        stack, on_stack = [root], {root}
        while stack:
            eid = stack[-1]
            if eid in done:
                on_stack.discard(stack.pop())
                continue
            todo = [r for r in dict.fromkeys(REF.findall(body[eid])) if r in body and r not in done and r not in on_stack]
            if todo:
                stack.extend(todo)
                on_stack.update(todo)
                continue
            # a reference back into the stack is a cycle: it hashes as "#cycle"
            text = REF.sub(lambda m: "#" + done.get(m.group(1), "cycle"), body[eid])
            done[eid] = hashlib.blake2b(text.encode("latin-1"), digest_size=12).hexdigest()
            on_stack.discard(stack.pop())
    return collections.Counter(done.values()) + other


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    try:
        sys.exit(0 if signature(sys.argv[1]) == signature(sys.argv[2]) else 1)
    except FileNotFoundError:
        sys.exit(1)
