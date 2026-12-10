"""Join KiCad's board STEP and the robot's other parts into one STEP file.

    python assemble.py BOARD.step PARTS.step OUT.step

BOARD.step comes from `kicad-cli pcb export step --drill-origin ...`, whose
origin is the EasyEDA board origin (the converter puts KiCad's drill origin
there) with the board's bottom face at Z=0 -- the frame make_models.py draws
the robot's other parts in.  Both files are read into one OpenCascade XCAF
document, so names and colours are kept.  Needs OCP (installed with CadQuery).
"""

import sys

from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFApp import XCAFApp_Application


def merge(paths, out):
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.InitDocument(doc)
    for path in paths:
        reader = STEPCAFControl_Reader()
        reader.SetColorMode(True)
        reader.SetNameMode(True)
        reader.SetLayerMode(True)
        if reader.ReadFile(path) != IFSelect_RetDone:
            sys.exit("cannot read " + path)
        if not reader.Transfer(doc):
            sys.exit("cannot transfer " + path)
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    writer.SetLayerMode(True)
    if not writer.Transfer(doc, STEPControl_AsIs):
        sys.exit("cannot write the assembly")
    if writer.Write(out) != IFSelect_RetDone:
        sys.exit("cannot write " + out)
    print("wrote", out)


if __name__ == "__main__":
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    merge(sys.argv[1:-1], sys.argv[-1])
