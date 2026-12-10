"""Tell whether two STEP files describe the same model.

    python3 same_step.py OLD.step NEW.step     # exit 0: same, 1: different

OpenCascade writes the same model with its colour records in a different
order on every run, stamps the time in the header, and numbers assembly
occurrences with a counter that runs over every model built in the same
process, so a byte comparison says every regenerated STEP changed.  This
compares the entity lines with entity numbers, occurrence ids and the header
timestamp blanked, as a multiset: reordered records compare equal, any
changed coordinate, colour or name does not.
hardware/regenerate.sh keeps the committed file when this says "same", so
git only sees models that really changed.
"""

import collections
import re
import sys

REF = re.compile(r"#\d+")
STAMP = re.compile(r"FILE_NAME\('[^']*','[^']*'")
OCCURRENCE = re.compile(r"NEXT_ASSEMBLY_USAGE_OCCURRENCE\('[^']*'")


def signature(path):
    with open(path, encoding="latin-1") as f:
        text = f.read()
    text = STAMP.sub("FILE_NAME(", text)
    text = OCCURRENCE.sub("NEXT_ASSEMBLY_USAGE_OCCURRENCE(", text)
    # one STEP entity may span several lines; split on the terminating ';'
    return collections.Counter(REF.sub("#", " ".join(e.split())) for e in text.split(";"))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    try:
        sys.exit(0 if signature(sys.argv[1]) == signature(sys.argv[2]) else 1)
    except FileNotFoundError:
        sys.exit(1)
