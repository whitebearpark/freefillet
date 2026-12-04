"""G2 Fillet workbench: curvature-continuous fillets and the tools to judge them."""
import FreeCAD as App
import FreeCADGui as Gui

from .resources import icon_path


def _selected_edges_or_faces(kinds=("Edge",)):
    out = []
    for s in Gui.Selection.getSelectionEx():
        names = [n for n in s.SubElementNames if any(n.startswith(k) for k in kinds)]
        if names:
            out.append((s.Object, names))
    return out


class CmdCreateFillet:
    def GetResources(self):
        return {"Pixmap": icon_path("G2Fillet.svg"), "MenuText": "G2/G3 Fillet",
                "ToolTip": "Curvature-continuous fillet (G1/G2/G3) on the selected solid edges"}

    def IsActive(self):
        return bool(_selected_edges_or_faces())

    def Activated(self):
        from .features.fillet_feature import make_g2_fillet
        sel = _selected_edges_or_faces()
        if len(sel) != 1:
            App.Console.PrintError("Select edges on one solid.\n")
            return
        base, names = sel[0]
        App.ActiveDocument.openTransaction("G2 Fillet")
        obj = make_g2_fillet(base, names)
        App.ActiveDocument.commitTransaction()
        Gui.Selection.clearSelection()
        Gui.Selection.addSelection(obj)
        App.Console.PrintMessage(f"{obj.Label}: {obj.Status}\n")


class CmdComb:
    def GetResources(self):
        return {"Pixmap": icon_path("Comb.svg"), "MenuText": "Curvature comb",
                "ToolTip": "Curvature comb on the selected edges, or on cross-sections of the selected faces"}

    def IsActive(self):
        return bool(_selected_edges_or_faces(("Edge", "Face")))

    def Activated(self):
        from .analysis.comb import make_comb
        make_comb(_selected_edges_or_faces(("Edge", "Face")))


class CmdReport:
    def GetResources(self):
        return {"Pixmap": icon_path("Report.svg"), "MenuText": "Continuity report",
                "ToolTip": "Measure G0-G3 continuity between two selected faces along their shared edges"}

    def IsActive(self):
        return bool(_selected_edges_or_faces(("Face",)))

    def Activated(self):
        from .analysis.continuity import seam_report, shared_edges
        faces = [o.Shape.getElement(n) for o, ns in _selected_edges_or_faces(("Face",)) for n in ns]
        if len(faces) == 1:
            # one face: report against every neighbour
            o, ns = _selected_edges_or_faces(("Face",))[0]
            f = faces[0]
            pairs = [(f, g) for g in o.Shape.Faces if not g.isSame(f) and shared_edges(f, g)]
        elif len(faces) == 2:
            pairs = [tuple(faces)]
        else:
            App.Console.PrintError("Select one face (report all its seams) or two adjacent faces.\n")
            return
        for a, b in pairs:
            for e in shared_edges(a, b):
                App.Console.PrintMessage(seam_report(b, a, e).summary() + "\n")


class CmdZebra:
    def GetResources(self):
        return {"Pixmap": icon_path("Zebra.svg"), "MenuText": "Zebra stripes",
                "ToolTip": "Zebra stripes (uses the Curves workbench's zebra tool when installed)"}

    def IsActive(self):
        return True

    def Activated(self):
        cmds = [c for c in Gui.listCommands() if "zebra" in c.lower() and not c.startswith("G2Fillet")]
        if cmds:
            Gui.runCommand(cmds[0])
        else:
            App.Console.PrintWarning("Zebra stripes need the Curves workbench (Addon Manager: 'Curves').\n")


class G2FilletWorkbench(Gui.Workbench):
    MenuText = "G2 Fillet"
    ToolTip = "Curvature-continuous (G2/G3) fillets"
    Icon = icon_path("G2Fillet.svg")

    def Initialize(self):
        cmds = ["G2Fillet_Create", "G2Fillet_Comb", "G2Fillet_Report", "G2Fillet_Zebra"]
        self.appendToolbar("G2 Fillet", cmds)
        self.appendMenu("G2 Fillet", cmds)

    def GetClassName(self):
        return "Gui::PythonWorkbench"


Gui.addCommand("G2Fillet_Create", CmdCreateFillet())
Gui.addCommand("G2Fillet_Comb", CmdComb())
Gui.addCommand("G2Fillet_Report", CmdReport())
Gui.addCommand("G2Fillet_Zebra", CmdZebra())
Gui.addWorkbench(G2FilletWorkbench())
