"""uv run python -m rc_cad.export  ->  build/*.stl, build/*.step, docs/img/*.png"""
from pathlib import Path
import cadquery as cq
import vtk
from . import car, corner

CAD = Path(__file__).resolve().parents[1]
BUILD, IMG = CAD / "build", CAD.parent / "docs" / "img"
RGB = {"orange": (.95, .5, .1), "dark": (.18, .19, .21), "light": (.78, .79, .8),
       "black": (.09, .09, .1), "metal": (.6, .62, .65), "yellow": (.9, .8, .2),
       "red": (.85, .2, .12), "green": (.4, .8, .3), "blue": (.15, .35, .75),
       "panel": (.88, .87, .82)}


def render(items, path, eye, size=(1500, 1000), zoom=1.3):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for colour, shape in items:
        verts, tris = shape.val().tessellate(0.1, 0.2)
        pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
        for v in verts:
            pts.InsertNextPoint(v.x, v.y, v.z)
        for t in tris:
            cells.InsertNextCell(3, t)
        pd = vtk.vtkPolyData()
        pd.SetPoints(pts)
        pd.SetPolys(cells)
        nrm = vtk.vtkPolyDataNormals()
        nrm.SetInputData(pd)
        nrm.SetFeatureAngle(30)
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(nrm.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(*RGB[colour])
        a.GetProperty().SetAmbient(.25)
        a.GetProperty().SetSpecular(.15)
        ren.AddActor(a)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    win.AddRenderer(ren)
    cam = ren.GetActiveCamera()
    cam.SetPosition(*eye)
    cam.SetViewUp(0, 0, 1)
    ren.ResetCamera()
    cam.Zoom(zoom)
    ren.ResetCameraClippingRange()
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    w = vtk.vtkPNGWriter()
    w.SetFileName(str(path))
    w.SetInputConnection(grab.GetOutputPort())
    w.Write()


def main():
    BUILD.mkdir(exist_ok=True)
    IMG.mkdir(parents=True, exist_ok=True)
    pr = corner.parts()
    asm = cq.Assembly()
    for n, s in pr.items():
        if n in corner.PRINTED:
            cq.exporters.export(s, str(BUILD / f"{n}.stl"), tolerance=0.05, angularTolerance=0.1)
        asm.add(s, name=n, color=cq.Color(*RGB[car.COL[n]]))
    asm.export(str(BUILD / "corner.step"))
    full = car.build()
    asm = cq.Assembly()
    for i, (n, c, s) in enumerate(full):
        asm.add(s, name=f"{i}_{n}", color=cq.Color(*RGB[c]))
    asm.export(str(BUILD / "car_concept.step"))

    half = cq.Workplane("XY").box(200, 200, 200).translate((-100, 0, 0))
    render([(car.COL[n], s if n == "motor" else s.intersect(half)) for n, s in pr.items()],
           IMG / "corner_section.png", (400, 0, 60))
    render([(car.COL[n], corner.steer(s, 20) if n in corner.STEERED else s)
            for n, s in pr.items()], IMG / "corner.png", (-300, -330, 170))
    render([(c, s) for _, c, s in car.build(18)], IMG / "car_concept.png", (500, 420, 300), zoom=1.5)


if __name__ == "__main__":
    main()
