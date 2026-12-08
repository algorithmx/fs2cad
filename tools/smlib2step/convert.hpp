// smlib2step — direct SmBrep -> TopoDS -> STEP AP242 converter (out-of-process, per ADR-003).
//
// Walks an SMLib brep (analytic surfaces + B-spline surfaces, 3D edge curves +
// UV pcurves) and builds an OCCT TopoDS solid, which STEPCAFControl_Writer then
// writes as STEP AP242. Keeps OCCT's LGPL dependency in a separate process.
#ifndef SMLIB2STEP_CONVERT_HPP
#define SMLIB2STEP_CONVERT_HPP

#include <TopoDS_Shape.hxx>
#include <string>

class SmBrep;

// Converts `brep` into a TopoDS solid. On failure returns a null shape and
// fills `error` with a reason. The brep is not modified.
TopoDS_Shape smbrep_to_topo(SmBrep* brep, std::string& error);

#endif // SMLIB2STEP_CONVERT_HPP
