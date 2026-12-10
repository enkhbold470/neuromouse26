"""Convert a STEP assembly (with XCAF colours and names) to GLB for Blender.

    python step2glb.py IN.step OUT.glb [LINEAR_DEFLECTION_MM]

Needs OCP (installed with CadQuery).  The GLB is Y-up in metres, as glTF
expects; Blender's importer turns it back to Z-up.
"""

import sys
import time

from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.Message import Message_ProgressRange
from OCP.RWGltf import RWGltf_CafWriter, RWGltf_WriterTrsfFormat
from OCP.RWMesh import RWMesh_CoordinateSystem
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TColStd import TColStd_IndexedDataMapOfStringString
from OCP.TDF import TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def convert(src, dst, deflection=0.02):
    t0 = time.time()
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    reader.SetLayerMode(True)
    if reader.ReadFile(src) != IFSelect_RetDone:
        sys.exit("cannot read " + src)
    reader.Transfer(doc)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels = TDF_LabelSequence()
    shapes.GetFreeShapes(labels)
    for i in range(1, labels.Length() + 1):
        BRepMesh_IncrementalMesh(shapes.GetShape_s(labels.Value(i)), deflection, False, 0.3, True)
    writer = RWGltf_CafWriter(TCollection_AsciiString(dst), True)
    writer.SetTransformationFormat(RWGltf_WriterTrsfFormat.RWGltf_WriterTrsfFormat_Compact)
    conv = writer.ChangeCoordinateSystemConverter()
    conv.SetInputLengthUnit(0.001)
    conv.SetInputCoordinateSystem(RWMesh_CoordinateSystem.RWMesh_CoordinateSystem_Zup)
    writer.Perform(doc, TColStd_IndexedDataMapOfStringString(), Message_ProgressRange())
    print("wrote %s (%.0f s)" % (dst, time.time() - t0))


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    convert(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.02)
