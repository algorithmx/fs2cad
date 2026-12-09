// smlib2step — CLI. Two modes:
//   smlib2step <in.smb> <out.step> [--name <part-name>] [--reproducible]
//   smlib2step --verify-roundtrip <file.step>
//
// Write mode loads an SMLib .smb part (SmApiReadPartFromFile with the bare-brep
// fallback, per ADR-007), converts every brep to TopoDS, runs ShapeFix_Shape +
// BRepCheck_Analyzer, and writes STEP AP242 through the plain STEPControl
// writer (no XCAF/OCAF layer: the part name rides in the header product name,
// which is all this tool needs). --reproducible pins the FILE_NAME time_stamp
// to the epoch so repeated runs are byte-identical.
//
// Verify mode reads a STEP file back through STEPControl_Reader and prints
// JSON {volume, area, bbox, faces, edges, vertices} on stdout.
#include "convert.hpp"

// SMLib
#include <SmApiGeneral.h>
#include <SmApiImportExport.h>
#include <SmBrep.h>
#include <SmCurve.h>
#include <SmSurface.h>
#include <SmTypes.h>

// OCCT
#include <BRep_Builder.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Iterator.hxx>
#include <Geom_Circle.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <ShapeFix_Shape.hxx>
#include <STEPControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Iterator.hxx>
#include <Geom_Circle.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <Interface_Static.hxx>
#include <IFSelect_ReturnStatus.hxx>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

// ---- .smb loading ---------------------------------------------------------

bool load_smb(const char* path, std::vector<SmBrep*>& out_breps, std::string& err) {
    SmApiCreateContext();
    const std::basic_string<TCHAR> tpath = smos_ToTChar(path);
    SmTArray<SmCurve*> curves;
    SmTArray<SmSurface*> surfaces;
    SmTArray<long> tree_nodes;
    SmTArray<SmBrep*> breps;
    const SmApiStatus part_st =
        SmApiReadPartFromFile(tpath.c_str(), FALSE, curves, surfaces, tree_nodes, breps);
    for (ULONG i = 0; i < curves.GetSize(); ++i) delete curves[i];
    for (ULONG i = 0; i < surfaces.GetSize(); ++i) delete surfaces[i];
    if (part_st == SM_SUCCESS && breps.GetSize() >= 1 && breps[0] != nullptr) {
        for (ULONG i = 0; i < breps.GetSize(); ++i) {
            out_breps.push_back(breps[i]);
        }
        return true;
    }
    for (ULONG i = 0; i < breps.GetSize(); ++i) delete breps[i];
    // Bare SmApiWriteBrepToFile .smb without the Part wrapper (ADR-007).
    SmBrep* b = nullptr;
    const SmApiStatus st = SmApiReadBrepFromFile(tpath.c_str(), FALSE, TRUE, b);
    if (st != SM_SUCCESS || !b) {
        delete b;
        err = std::string("cannot read .smb file: ") + path;
        return false;
    }
    out_breps.push_back(b);
    return true;
}

// ---- STEP writing ---------------------------------------------------------

// Signed volume of a STEP file, in the same units `verify_roundtrip` reports.
// False when the file cannot be read.
bool step_signed_volume(const char* step_path, double& volume) {
    STEPControl_Reader reader;
    if (!Interface_Static::SetCVal("xstep.cascade.unit", "M")) {
        return false;
    }
    if (reader.ReadFile(step_path) != IFSelect_RetDone) {
        return false;
    }
    if (reader.TransferRoots() < 1) {
        return false;
    }
    const TopoDS_Shape shape = reader.OneShape();
    if (shape.IsNull()) {
        return false;
    }
    try {
        GProp_GProps g;
        BRepGProp::VolumeProperties(shape, g, 1.0e-7);
        volume = g.Mass();
        return true;
    } catch (...) {
        return false;
    }
}

// `ShapeFix_Shape` makes every face agree with the first one. When that
// agreement points inward, `VolumeProperties` is the negative of the solid's
// volume. `TopoDS_Shape::Complement` only flips the root orientation flag,
// which the STEP writer does not carry into the file: the read-back of a
// kernel boolean plate was exactly `-volume` (WORKLOG #014). Reversing each
// face and rebuilding the shell is what the file keeps.
static TopoDS_Shape reverse_faces(const TopoDS_Shape& shape) {
    BRep_Builder bb;
    if (shape.ShapeType() == TopAbs_COMPOUND) {
        TopoDS_Compound comp;
        bb.MakeCompound(comp);
        for (TopoDS_Iterator it(shape); it.More(); it.Next()) {
            bb.Add(comp, reverse_faces(it.Value()));
        }
        return comp;
    }
    TopoDS_Shell shell;
    bb.MakeShell(shell);
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        TopoDS_Face face = TopoDS::Face(ex.Current());
        face.Reverse();
        bb.Add(shell, face);
    }
    if (shape.ShapeType() == TopAbs_SHELL) {
        return shell;
    }
    TopoDS_Solid solid;
    bb.MakeSolid(solid);
    bb.Add(solid, shell);
    return solid;
}

bool write_step(const std::vector<SmBrep*>& breps, const std::string& name,
                const char* out_path, bool reproducible, std::string& err) {
    BRep_Builder bld;
    TopoDS_Compound comp;
    bld.MakeCompound(comp);
    TopoDS_Shape single;
    for (size_t i = 0; i < breps.size(); ++i) {
        std::string shape_err;
        TopoDS_Shape shape = smbrep_to_topo(breps[i], shape_err);
        if (shape.IsNull()) {
            err = "body " + std::to_string(i) + ": " + shape_err;
            return false;
        }
        // Heal and validate before handing the shape to the STEP writer.
        ShapeFix_Shape fixer(shape);
        TopoDS_Shape fixed;
        try {
            fixer.Perform();
            fixed = fixer.Shape();
            // ShapeFix_Shell orients every face consistently with the first
            // face; a negative signed volume means that agreement points
            // inward. Reverse the faces themselves so STEP keeps the flip.
            double fixed_vol = 0.0;
            try {
                GProp_GProps g;
                BRepGProp::VolumeProperties(fixed, g, 1.0e-7);
                fixed_vol = g.Mass();
            } catch (Standard_Failure const&) {
                fixed_vol = 0.0;
            }
            if (fixed_vol < 0.0) {
                fixed = reverse_faces(fixed);
            }
            BRepCheck_Analyzer checker(fixed);
            if (!checker.IsValid()) {
                std::fprintf(stderr, "smlib2step: warning: BRepCheck_Analyzer found "
                                     "defects on body %zu (written anyway)\n",
                             i);
            }
        } catch (Standard_Failure const& fx) {
            err = "body " + std::to_string(i) + " heal/check raised: " + fx.GetMessageString();
            return false;
        }
        if (breps.size() == 1) {
            single = fixed;
        } else {
            bld.Add(comp, fixed);
        }
    }
    // One body: transfer the solid itself; several: the compound (each body
    // becomes its own product). Either way the part name rides in the header.
    TopoDS_Shape shape = breps.size() == 1 ? single : comp;

    // The writer must be constructed first: the STEPControl controller
    // registers its Interface_Static variables on construction, and SetCVal on
    // an unregistered name fails silently.
    STEPControl_Writer writer;
    if (!Interface_Static::SetCVal("write.step.schema", "AP242DIS") ||
        !Interface_Static::SetCVal("write.step.unit", "M") ||
        !Interface_Static::SetCVal("write.step.product.name", name.c_str())) {
        err = "STEP writer static configuration failed";
        return false;
    }
    if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) {
        err = "STEP transfer failed";
        return false;
    }
    if (writer.Write(out_path) != IFSelect_RetDone) {
        err = "STEP write failed";
        return false;
    }

    if (reproducible) {
        // Pin the FILE_NAME time_stamp (the only clock-derived token) to the
        // epoch so --reproducible runs are byte-identical.
        std::ifstream in(out_path, std::ios::binary);
        if (!in) {
            err = "cannot reopen written STEP file for timestamp pinning";
            return false;
        }
        std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
        in.close();
        const std::string marker = "FILE_NAME(";
        const size_t fn = text.find(marker);
        bool replaced = false;
        if (fn != std::string::npos) {
            const size_t q1 = text.find('\'', fn);
            if (q1 != std::string::npos) {
                const size_t c1 = text.find(',', q1);
                if (c1 != std::string::npos) {
                    const size_t q2 = text.find('\'', c1);
                    if (q2 != std::string::npos) {
                        const size_t q3 = text.find('\'', q2 + 1);
                        if (q3 != std::string::npos) {
                            text.replace(q2, q3 - q2 + 1, "'1970-01-01T00:00:00'");
                            replaced = true;
                        }
                    }
                }
            }
        }
        if (!replaced) {
            err = "STEP header does not contain a FILE_NAME time_stamp";
            return false;
        }
        std::ofstream out(out_path, std::ios::binary | std::ios::trunc);
        if (!out) {
            err = "cannot rewrite STEP file with pinned timestamp";
            return false;
        }
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
    }
    // A kernel boolean plate is written with every face sense inverted: the
    // read-back volume is exactly the negation of the solid, and reversing
    // TopoDS faces does not change the senses the STEP writer emits
    // (WORKLOG #014). Swapping every ADVANCED_FACE sense flips that sign and
    // leaves area and box alone. Solids that already read back positive are
    // left untouched, so this cannot invert a body the writer got right.
    double read_back = 0.0;
    if (step_signed_volume(out_path, read_back) && read_back < 0.0) {
        std::ifstream in(out_path, std::ios::binary);
        if (!in) {
            err = "cannot reopen STEP file to correct face senses";
            return false;
        }
        std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
        in.close();
        const std::string key = "ADVANCED_FACE(";
        for (size_t pos = text.find(key); pos != std::string::npos; pos = text.find(key, pos)) {
            const size_t end = text.find(");", pos);
            if (end == std::string::npos || end < 3) {
                break;
            }
            const std::string flag = text.substr(end - 3, 3);
            if (flag == ".T.") {
                text.replace(end - 3, 3, ".F.");
            } else if (flag == ".F.") {
                text.replace(end - 3, 3, ".T.");
            }
            pos = end + 2;
        }
        std::ofstream rewritten(out_path, std::ios::binary | std::ios::trunc);
        if (!rewritten) {
            err = "cannot rewrite STEP file with corrected face senses";
            return false;
        }
        rewritten.write(text.data(), static_cast<std::streamsize>(text.size()));
    }
    return true;
}

// ---- STEP verification ----------------------------------------------------

bool verify_roundtrip(const char* step_path, std::string& err) {
    // Construct first (registers the XSControl statics), then tell the
    // transfer to convert the file's declared unit into metres. Note:
    // `SetSystemLengthUnit(1.0)` must NOT be used — it segfaults OCCT 7.6.3's
    // reader (the unit-scaling crash family the assessment warned about).
    STEPControl_Reader reader;
    if (!Interface_Static::SetCVal("xstep.cascade.unit", "M")) {
        err = "STEP reader unit configuration failed";
        return false;
    }
    if (reader.ReadFile(step_path) != IFSelect_RetDone) {
        err = std::string("STEP read failed: ") + step_path;
        return false;
    }
    if (reader.TransferRoots() < 1) {
        err = "STEP transfer found no root shapes";
        return false;
    }
    const TopoDS_Shape comp_shape = reader.OneShape();
    if (comp_shape.IsNull()) {
        err = "STEP file contains no shapes";
        return false;
    }

    GProp_GProps vg, sg;
    double volume = 0.0, area = 0.0;
    try {
        BRepGProp::VolumeProperties(comp_shape, vg, 1.0e-7);
        volume = vg.Mass();
    } catch (...) {
        volume = 0.0;
    }
    try {
        // The epsilon overload integrates adaptively: the default fixed Gauss
        // order under-integrates rational NURBS faces (probed 2026-12-09,
        // M1.G: a NURBS-converted cone's area read 0.2% high).
        BRepGProp::SurfaceProperties(comp_shape, sg, 1.0e-9);
        area = sg.Mass();
    } catch (...) {
        area = 0.0;
    }
    Bnd_Box box;
    BRepBndLib::Add(comp_shape, box);
    double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
    if (!box.IsVoid()) {
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    }
    int nf = 0, ne = 0, nv = 0;
    for (TopExp_Explorer ex(comp_shape, TopAbs_FACE); ex.More(); ex.Next()) ++nf;
    for (TopExp_Explorer ex(comp_shape, TopAbs_EDGE); ex.More(); ex.Next()) ++ne;
    for (TopExp_Explorer ex(comp_shape, TopAbs_VERTEX); ex.More(); ex.Next()) ++nv;

    // Hand-rolled JSON: no dependency beyond libc for this tool.
    std::printf("{\"volume\": %.17g, \"area\": %.17g, "
                "\"bbox\": {\"min\": [%.17g, %.17g, %.17g], "
                "\"max\": [%.17g, %.17g, %.17g]}, "
                "\"faces\": %d, \"edges\": %d, \"vertices\": %d}\n",
                volume, area, xmin, ymin, zmin, xmax, ymax, zmax, nf, ne, nv);
    return true;
}

// The CLI contract version: bump it whenever an argument or the JSON schema
// of --verify-roundtrip changes incompatibly; the Rust side (fs_export) pins
// against it. Everything else about this tool is an implementation detail.
static const char* kContractVersion = "smlib2step/1";

void usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage:\n"
                 "  %s <in.smb> <out.step> [--name <part-name>] [--reproducible]\n"
                 "  %s --verify-roundtrip <file.step>\n"
                 "  %s --version\n",
                 argv0, argv0, argv0);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage(argv[0]);
        return 2;
    }
    if (std::strcmp(argv[1], "--version") == 0) {
        std::printf("%s\n", kContractVersion);
        return 0;
    }

    if (std::strcmp(argv[1], "--verify-roundtrip") == 0) {
        if (argc != 3) {
            usage(argv[0]);
            return 2;
        }
        std::string err;
        if (!verify_roundtrip(argv[2], err)) {
            std::fprintf(stderr, "smlib2step: %s\n", err.c_str());
            return 1;
        }
        return 0;
    }

    if (argc < 3 || std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0) {
        usage(argv[0]);
        return 2;
    }
    const char* in_path = argv[1];
    const char* out_path = argv[2];
    std::string name = "Part";
    bool reproducible = false;
    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "--name") == 0 && i + 1 < argc) {
            name = argv[++i];
        } else if (std::strcmp(argv[i], "--reproducible") == 0) {
            reproducible = true;
        } else {
            std::fprintf(stderr, "smlib2step: unknown argument `%s`\n", argv[i]);
            usage(argv[0]);
            return 2;
        }
    }

    std::string err;
    std::vector<SmBrep*> breps;
    if (!load_smb(in_path, breps, err)) {
        std::fprintf(stderr, "smlib2step: %s\n", err.c_str());
        return 1;
    }
    // UV trim curves must exist for the walker; rebuild them if the file lacks them.
    for (SmBrep* b : breps) {
        const SmStatus st = b->RebuildUVTrimCurves();
        if (st != SM_SUCCESS) {
            std::fprintf(stderr, "smlib2step: warning: RebuildUVTrimCurves returned %d\n",
                         static_cast<int>(st));
        }
    }
    if (!write_step(breps, name, out_path, reproducible, err)) {
        std::fprintf(stderr, "smlib2step: %s\n", err.c_str());
        return 1;
    }
    for (SmBrep* b : breps) delete b;
    return 0;
}
