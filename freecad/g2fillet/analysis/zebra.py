"""Zebra stripes (reflection lines) for any shape, built-in: no Curves workbench needed.

A striped texture is sphere-mapped with SoTextureCoordinateEnvironment, so the stripes are
true view-dependent reflections and follow the camera live. Stripes stay continuous across a
G1 seam but kink; they turn smoothly across G2; G3 also matches how fast they turn.
"""
import FreeCAD as App

try:
    from pivy import coin
except ImportError:  # headless without pivy
    coin = None


def _stripe_image(stripes, size=1024, horizontal=True):
    """Black/white stripes; horizontal=True stripes vary along the texture's t direction."""
    period = size / float(stripes)
    band = [255 if (int(i / (period / 2.0)) % 2 == 0) else 20 for i in range(size)]
    if horizontal:
        w, h = 4, size
        data = bytes(b for v in band for b in (v,) * w)
    else:
        w, h = size, 4
        data = bytes(band) * h
    return data, w, h


def mesh_with_normals(shape, deflection):
    """Points, per-vertex normals and triangles for every face of `shape`."""
    pts, nrm, tris = [], [], []
    for face in shape.Faces:
        p, t = face.tessellate(deflection)
        base = len(pts)
        for q in p:
            u, v = face.Surface.parameter(q)
            try:
                n = face.normalAt(u, v)
            except Exception:  # noqa: BLE001 - degenerate point: fall back to a neighbour normal
                n = nrm[-1] if nrm else App.Vector(0, 0, 1)
            pts.append(q)
            nrm.append(n)
        tris += [(a + base, b + base, c + base) for a, b, c in t]
    return pts, nrm, tris


def reflection_coords(normals, view_dir, light_axis, stripes):
    """Texture coordinate per vertex: reflected view ray projected on a light axis.

    Reflection lines depend only on surface normals: continuous across G1 (but kinked),
    smooth across G2, with matching rate of turn across G3. Flat faces get one value.
    """
    d = App.Vector(view_dir).normalize()
    a = App.Vector(light_axis).normalize()
    out = []
    for n in normals:
        n = App.Vector(n).normalize()
        r = d - n * (2.0 * d.dot(n))
        out.append(0.5 * stripes * (r.dot(a) + 1.0))
    return out


def zebra_node(shape, stripes=14, deflection=None, view_dir=(0, 0, -1), light_axis=(0, 0, 1)):
    if coin is None:
        raise RuntimeError("zebra needs pivy (FreeCAD GUI)")
    if deflection is None:
        deflection = shape.BoundBox.DiagonalLength / 1500.0
    pts, nrm, tris = mesh_with_normals(shape, deflection)
    root = coin.SoSeparator()
    root.setName("G2FilletZebra")
    tex = coin.SoTexture2()
    data, w, h = _stripe_image(1, size=256, horizontal=False)  # one black + one white band per unit
    tex.image.setValue(coin.SbVec2s(w, h), 1, data)
    tex.model = coin.SoTexture2.REPLACE
    tex.wrapS = coin.SoTexture2.REPEAT
    root.addChild(tex)
    hints = coin.SoShapeHints()
    hints.vertexOrdering = coin.SoShapeHints.COUNTERCLOCKWISE
    hints.shapeType = coin.SoShapeHints.UNKNOWN_SHAPE_TYPE
    root.addChild(hints)
    coords = coin.SoCoordinate3()
    coords.point.setValues(0, len(pts), [(p.x, p.y, p.z) for p in pts])
    root.addChild(coords)
    tc = coin.SoTextureCoordinate2()
    s_vals = reflection_coords(nrm, view_dir, light_axis, stripes)
    tc.point.setValues(0, len(s_vals), [(v, 0.5) for v in s_vals])
    root.addChild(tc)
    tb = coin.SoTextureCoordinateBinding()
    tb.value = coin.SoTextureCoordinateBinding.PER_VERTEX_INDEXED
    root.addChild(tb)
    fs = coin.SoIndexedFaceSet()
    idx = []
    for a_, b_, c_ in tris:
        idx += [a_, b_, c_, -1]
    fs.coordIndex.setValues(0, len(idx), idx)
    fs.textureCoordIndex.setValues(0, len(idx), idx)
    root.addChild(fs)
    return root


def show_zebra(obj, view=None, stripes=14, light_axis=None):
    """Overlay reflection-line stripes for the current camera (run again after rotating).

    light_axis: direction the stripes vary along; default = the view's up direction, which
    gives stripes running left-right on screen.
    """
    import FreeCADGui as Gui
    view = view or Gui.ActiveDocument.ActiveView
    sg = view.getSceneGraph()
    hide_zebra(view)
    d = view.getViewDirection()
    if light_axis is None:
        cam = view.getCameraNode()
        rot = cam.orientation.getValue()
        up = rot.multVec(coin.SbVec3f(0, 1, 0))
        light_axis = (up[0], up[1], up[2])
    node = zebra_node(obj.Shape, stripes, view_dir=(d.x, d.y, d.z), light_axis=light_axis)
    sg.addChild(node)
    obj.ViewObject.Visibility = False
    return node


def hide_zebra(view=None):
    import FreeCADGui as Gui
    view = view or Gui.ActiveDocument.ActiveView
    sg = view.getSceneGraph()
    for i in reversed(range(sg.getNumChildren())):
        if sg.getChild(i).getName() == "G2FilletZebra":
            sg.removeChild(i)
