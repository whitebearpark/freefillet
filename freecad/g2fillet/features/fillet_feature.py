"""Parametric G1/G2/G3 fillet (Part::FeaturePython).

The object keeps a link to its base solid and edge names, recomputes on any change, and on
failure shows the unmodified base shape with the reason in its Status property: it never
leaves a broken shape in the document.
"""
import FreeCAD as App
import Part

from ..core.fillet import g2_fillet

CONTINUITY = ["G1", "G2", "G3"]
MODES = ["Equivalent radius", "Chord length"]


class G2Fillet:
    def __init__(self, obj, base=None, edges=None):
        obj.Proxy = self
        self.setup(obj)
        if base is not None:
            obj.Base = (base, list(edges or []))

    def setup(self, obj):
        props = obj.PropertiesList

        def add(kind, name, group, doc, *defaults):
            """Add a property once (also on old files); defaults are assigned in order."""
            if name not in props:
                obj.addProperty(kind, name, group, doc)
                for d in defaults:
                    setattr(obj, name, d)

        add("App::PropertyLinkSub", "Base", "Fillet", "Solid and the edges to fillet")
        add("App::PropertyEnumeration", "Continuity", "Fillet", "Continuity with the neighbour faces",
            CONTINUITY, "G2")
        add("App::PropertyEnumeration", "SizeMode", "Fillet",
            "Equivalent radius: contact lines where a rolling ball of this radius touches. "
            "Chord length: this distance between the two contact lines", MODES)
        add("App::PropertyLength", "Size", "Fillet", "Radius or chord, per Size Mode", 2.0)
        add("App::PropertyFloatConstraint", "Tension", "Fillet",
            "Cross-section fullness, 0 (tight) to 1 (full)", (0.5, 0.0, 1.0, 0.05))
        add("App::PropertyLength", "Setback", "Fillet",
            "Where edges meet at a corner: distance from the vertex at which each edge fillet stops "
            "(0 = 2 x radius, as Fusion 360)", 0.0)
        add("App::PropertyString", "Status", "Result", "Result of the last recompute")
        obj.setEditorMode("Status", 1)
        add("App::PropertyString", "Continuity_Report", "Result", "Measured continuity on each seam")
        obj.setEditorMode("Continuity_Report", 1)

    def onDocumentRestored(self, obj):
        self.setup(obj)

    def execute(self, obj):
        if not obj.Base or not obj.Base[0]:
            obj.Status = "No base solid"
            return
        base, names = obj.Base[0], obj.Base[1]
        shape = base.Shape.copy()
        edges = []
        for n in names:
            try:
                edges.append(shape.getElement(n))
            except Exception:  # noqa: BLE001 - reported to the user below
                obj.Status = f"Edge {n} no longer exists on {base.Label}; re-select the edges"
                obj.Shape = shape
                return
        k = CONTINUITY.index(obj.Continuity) + 1
        mode = "radius" if obj.SizeMode == MODES[0] else "chord"
        setback = float(obj.Setback) if float(obj.Setback) > 0 else None
        res = g2_fillet(shape, edges, float(obj.Size), continuity=k, tension=float(obj.Tension), mode=mode,
                        setback=setback)
        obj.Shape = res.shape
        if res.ok:
            obj.Status = "OK" + (": " + "; ".join(m for m in res.messages if m.startswith("WARNING")) if
                                 any(m.startswith("WARNING") for m in res.messages) else "")
            obj.Continuity_Report = " || ".join(f"{lab}: {rep.summary()}" for lab, rep in res.reports)
        else:
            obj.Status = "Failed: " + "; ".join(res.messages)
            obj.Continuity_Report = ""
            App.Console.PrintWarning(f"{obj.Label}: {obj.Status}\n")

    def dumps(self):
        return None

    def loads(self, state):
        return None


class ViewProviderG2Fillet:
    def __init__(self, vobj):
        vobj.Proxy = self

    def attach(self, vobj):
        self.Object = vobj.Object

    def getIcon(self):
        from ..resources import icon_path
        return icon_path("G2Fillet.svg")

    def claimChildren(self):
        return [self.Object.Base[0]] if self.Object.Base and self.Object.Base[0] else []

    def onDelete(self, vobj, subelements):
        if vobj.Object.Base and vobj.Object.Base[0]:
            vobj.Object.Base[0].ViewObject.Visibility = True
        return True

    def dumps(self):
        return None

    def loads(self, state):
        return None


def make_g2_fillet(base, edge_names, size=2.0, continuity="G2", tension=0.5, mode=MODES[0], doc=None):
    doc = doc or App.ActiveDocument
    obj = doc.addObject("Part::FeaturePython", "G2Fillet")
    G2Fillet(obj, base, edge_names)
    obj.Size = size
    obj.Continuity = continuity
    obj.Tension = tension
    obj.SizeMode = mode
    if App.GuiUp:
        ViewProviderG2Fillet(obj.ViewObject)
        base.ViewObject.Visibility = False
    doc.recompute()
    return obj
