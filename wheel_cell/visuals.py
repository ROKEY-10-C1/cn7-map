"""Local render meshes, shared USD instances and physically based finishes."""
from math import cos, sin, tau
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

from fitment import ARCH_RADIUS, BODY_LENGTH, BODY_WIDTH, WHEELBASE

LIB = "/AssetLibrary"
RUBBER = (.016, .019, .023)
CONCRETE = (.26, .267, .27)
ALLOY = (.62, .64, .67)
BRUSHED = (.30, .306, .312)
ZINC = (.48, .49, .50)
PAINT = (.80, .81, .83)          # silver-white body, as in the layout image
GLASS = (.014, .018, .022)
PANEL = (.61, .615, .61)
ROBOT_YELLOW = (.88,.42,.03)    # orange robot powder coat

FINISHES = {
    RUBBER: ("Rubber", 0., .78),
    CONCRETE: ("Concrete", .04, .52),
    ALLOY: ("MachinedAlloy", .88, .28),
    BRUSHED: ("BrushedSteel", .68, .37),
    ZINC: ("Zinc", .72, .51),
    PAINT: ("VehiclePaint", .53, .24),
    ROBOT_YELLOW: ("RobotPowderCoat", .16, .35),
    GLASS: ("TintedGlass", .22, .13),
    PANEL: ("PowderCoat", .13, .55),
}


def finish(shape, rgb, override=None):
    prim = shape.GetPrim()
    stage = prim.GetStage()
    name, metal, rough = override or FINISHES.get(
        rgb, ("Color_" + "_".join(str(round(c*255)) for c in rgb), .09, .49))
    path = f"/Looks/{name}"
    mat = UsdShade.Material.Get(stage, path)
    if not mat:
        mat = UsdShade.Material.Define(stage, path)
        surface = UsdShade.Shader.Define(stage, path+"/Surface")
        surface.CreateIdAttr("UsdPreviewSurface")
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
        surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        emissions = {"HeadlampLED": (.62, .76, .96), "TailLampLED": (.40, .016, .011),
                     "AMRStatus": (.02, .27, .85)}
        if name in emissions:
            glow = emissions[name]
            surface.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*glow))
        if rgb == PAINT:
            surface.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(.75)
            surface.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(.21)
        surface.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)
    shape.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])


def mesh(stage, path, points, counts, indices, rgb, double=False, material=None):
    item = UsdGeom.Mesh.Define(stage, path)
    item.CreatePointsAttr(points)
    item.CreateFaceVertexCountsAttr(counts)
    item.CreateFaceVertexIndicesAttr(indices)
    item.CreateSubdivisionSchemeAttr("none")
    item.CreateDoubleSidedAttr(double)
    item.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(item.GetPointsAttr().Get()))
    finish(item, rgb, material)
    return item


def add_instance(stage, path, asset):
    item = UsdGeom.Xform.Define(stage, path)
    item.GetPrim().GetReferences().AddInternalReference(asset)
    item.GetPrim().SetInstanceable(True)
    return item


def copy_mesh(stage, path, source, matrix, color, preserve_normals=True):
    old = UsdGeom.Mesh(source)
    points = [matrix.Transform(Gf.Vec3d(p)) for p in old.GetPointsAttr().Get()]
    item = mesh(stage, path, points, old.GetFaceVertexCountsAttr().Get(),
                old.GetFaceVertexIndicesAttr().Get(), color, bool(old.GetDoubleSidedAttr().Get()))
    item.CreateOrientationAttr(old.GetOrientationAttr().Get())
    normals = old.GetNormalsAttr().Get()
    if normals and preserve_normals:
        normal_matrix = matrix.GetInverse().GetTranspose()
        item.CreateNormalsAttr([normal_matrix.TransformDir(Gf.Vec3d(n)).GetNormalized()
                                for n in normals])
        item.SetNormalsInterpolation(old.GetNormalsInterpolation())
    return item


class VisualAssets:
    def __init__(self, stage, root: Path, robot_file=None, amr_file=None):
        library = UsdGeom.Xform.Define(stage, LIB)
        library.CreateVisibilityAttr("invisible")
        self.stage = stage
        bundled = Path(__file__).resolve().parent/"assets"
        robot_file = robot_file or root/"M0609/robot/m0609_rg2_d455_edit.usd"
        if not robot_file.is_file():
            robot_file = bundled/"d455_tool.usda"
        robot = Usd.Stage.Open(str(robot_file))
        cache = UsdGeom.XformCache()
        self.robot_tools(robot, cache)
        self.has_amr = amr_file is not None
        if amr_file:
            source_stage = Usd.Stage.Open(str(amr_file))
            source = source_stage.GetDefaultPrim()
            if not source:
                raise ValueError("AMR USD must declare a default prim")
            amr_cache = UsdGeom.XformCache()
            unit = UsdGeom.GetStageMetersPerUnit(source_stage)
            convert = Gf.Matrix4d().SetScale(unit)
            if UsdGeom.GetStageUpAxis(source_stage) == "Y":
                convert = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0),90))*convert
            root_inverse = amr_cache.GetLocalToWorldTransform(source).GetInverse()
            asset = UsdGeom.Xform.Define(stage, LIB+"/AMR")
            for i, part in enumerate(Usd.PrimRange(source, Usd.TraverseInstanceProxies())):
                if self.render_mesh(part):
                    colors = UsdGeom.Gprim(part).GetDisplayColorAttr().Get()
                    copy_mesh(stage, f"{LIB}/AMR/Part_{i}", part,
                              amr_cache.GetLocalToWorldTransform(part)*root_inverse*convert,
                              tuple(colors[0]) if colors else PANEL)
            if not asset.GetPrim().GetChildren():
                raise ValueError("AMR USD default prim must contain render meshes")
        sedan_body(stage)

    @staticmethod
    def render_mesh(prim):
        return (prim.IsA(UsdGeom.Mesh)
                and UsdGeom.Imageable(prim).ComputePurpose() in ("default", "render")
                and UsdGeom.Imageable(prim).ComputeVisibility() != "invisible"
                and "collisions" not in prim.GetPath().pathString.split("/"))

    def robot_tools(self, source, cache):
        if source.GetDefaultPrim().GetName() == "D455":
            self.cached_tools(source)
            return
        robot = source.GetDefaultPrim().GetPath()
        flange = source.GetPrimAtPath(robot.AppendChild("link_6"))
        origin = cache.GetLocalToWorldTransform(flange).GetInverse()
        tools = UsdGeom.Xform.Define(self.stage, LIB+"/D455")
        for name in ("angle_bracket","quick_changer"):
            node = source.GetPrimAtPath(robot.AppendChild(name))
            if not node:
                continue
            for i, part in enumerate(Usd.PrimRange(node, Usd.TraverseInstanceProxies())):
                if self.render_mesh(part) and part.GetName() not in ("Camera_module","USB_C"):
                    rgb = GLASS if part.GetName()=="Glass" else BRUSHED
                    copy_mesh(self.stage,f"{LIB}/D455/{name}_{i}",part,
                              cache.GetLocalToWorldTransform(part)*origin,rgb)
        color_camera = source.GetPrimAtPath(
            robot.AppendPath("angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color"))
        if color_camera and color_camera.IsA(UsdGeom.Camera):
            original = UsdGeom.Camera(color_camera)
            camera = UsdGeom.Camera.Define(self.stage, LIB+"/D455/ColorOptics")
            camera.SetFromCamera(original.GetCamera())
            transform = cache.GetLocalToWorldTransform(color_camera)*origin
            camera.MakeMatrixXform().Set(transform)
        if not tools.GetPrim().GetChildren():
            raise ValueError("The tool source USD must contain the D455 bracket and exterior meshes")

    def cached_tools(self, source):
        UsdGeom.Xform.Define(self.stage, LIB+"/D455")
        for part in source.GetDefaultPrim().GetChildren():
            path = f"{LIB}/D455/{part.GetName()}"
            if part.IsA(UsdGeom.Camera):
                camera = UsdGeom.Camera.Define(self.stage, path)
                camera.SetFromCamera(UsdGeom.Camera(part).GetCamera())
                continue
            colors = UsdGeom.Gprim(part).GetDisplayColorAttr().Get()
            rgb = tuple(round(c, 3) for c in colors[0]) if colors else BRUSHED
            copy_mesh(self.stage, path, part, Gf.Matrix4d(1), GLASS if rgb == GLASS else BRUSHED)

    def tire_instance(self, path, wheel, damaged):
        name = f"{LIB}/Tire_{wheel.inches}" + ("_Rejected" if damaged else "")
        if not self.stage.GetPrimAtPath(name):
            UsdGeom.Xform.Define(self.stage, name)
            from wheel_geometry import profile

            r = wheel.radius
            half = wheel.width / 2
            bead = wheel.inner
            profile(self.stage, name+"/Rubber", [
                (bead, -.80*half), (.88*r, -half), (.95*r, -.96*half),
                (.988*r, -.79*half), (r, -.59*half), (r, .59*half),
                (.988*r, .79*half), (.95*r, .96*half), (.88*r, half),
                (bead, .80*half),
            ], RUBBER, divisions=64)
            if damaged:
                # A small modeled sidewall cut makes the injected rejection visible.
                r = wheel.radius*.91
                z = wheel.width*.488
                points = [(r-.021, -.019, z), (r+.023, .012, z),
                          (r-.003, .019, z+.003), (r-.027, -.012, z+.003)]
                mesh(self.stage, name+"/SidewallCut", points, [4], [0, 1, 2, 3],
                     (.26, .18, .14), double=True)
        add_instance(self.stage, path, name)

def sedan_body(stage):
    """Sculpt the local CN7 envelope with separate closures, glass and wheel arches."""
    from scipy.interpolate import PchipInterpolator

    root = LIB+"/Body"
    UsdGeom.Xform.Define(stage, root)
    # longitudinal position, max half-width, deck/shoulder height, lower sill
    stations = np.array([
        (-BODY_LENGTH/2,.680,1.43,1.185), (-2.28,.822,1.54,1.115),
        (-2.08,.882,1.59,1.040), (-1.72,.910,1.62,1.019),
        (-WHEELBASE/2,BODY_WIDTH/2,1.618,1.013), (-.90,.901,1.612,1.010),
        (-.12,.895,1.603,1.008), (.68,.898,1.594,1.009),
        (1.18,.910,1.578,1.018), (WHEELBASE/2,BODY_WIDTH/2,1.557,1.031),
        (1.83,.892,1.505,1.053), (2.12,.851,1.463,1.074),
        (2.30,.793,1.430,1.115), (BODY_LENGTH/2,.638,1.394,1.183)])
    form = PchipInterpolator(stations[:,0], stations[:,1:])
    # The outer side tapers at the sill and transitions into a curved shoulder.
    profile = np.array([[.816,0.], [.890,.10], [.954,.26], [.977,.43],
                        [.975,.55], [.991,.66], [1.,.75], [.992,.82],
                        [.964,.89], [.895,.95], [.79,.985], [.62,1.00],
                        [.40,1.009], [.20,1.013], [0.,1.014]])
    side_form = PchipInterpolator(np.linspace(0, 1, len(profile)), profile, axis=0)

    def surface(x, ratio, sign=1, offset=0):
        width, top, bottom = form(x)
        dx = abs(abs(x)-WHEELBASE/2)
        arch = ARCH_RADIUS
        if dx < arch:
            bottom = max(bottom, .94+(arch**2-dx**2)**.5)
        y, z = side_form(ratio)
        return (x, sign*(width*y+offset), bottom+(top-bottom)*z)

    xs = sorted(set(np.linspace(-BODY_LENGTH/2,BODY_LENGTH/2,49)) |
                {x+delta for x in (-WHEELBASE/2,WHEELBASE/2) for delta in np.linspace(-ARCH_RADIUS,ARCH_RADIUS,17)})
    rs = sorted(set(np.linspace(0,1,len(profile))))
    points = [surface(x, r, sign) for x in xs for sign, r in
              [*((1, r) for r in rs), *((-1, r) for r in rs[-2::-1])]]
    n = 2*len(rs)-1
    faces = [(i*n+j, (i+1)*n+j, (i+1)*n+j+1, i*n+j+1)
             for i in range(len(xs)-1) for j in range(n-1)]
    skin = mesh(stage, root+"/StampedBody", points, [4]*len(faces),
                [v for face in faces for v in reversed(face)], PAINT, double=True)
    grid = np.asarray(points).reshape(len(xs), n, 3)
    normals = np.cross(np.gradient(grid, axis=1), np.gradient(grid, axis=0))
    normals /= np.maximum(1e-8, np.linalg.norm(normals, axis=-1, keepdims=True))
    skin.CreateNormalsAttr(normals.reshape(-1,3).tolist())
    skin.SetNormalsInterpolation("vertex")

    for tag, x in (("Tail", xs[0]), ("Nose", xs[-1])):
        end = [surface(x,r,sign) for sign,r in
               [*((1,r) for r in rs), *((-1,r) for r in rs[-2::-1])]]
        # Fans contain the shaped apron while leaving the suspension cavity open.
        center = (x, 0., sum(p[2] for p in end)/len(end)-.09)
        mesh(stage, root+f"/{tag}Apron", [*end, center], [3]*n,
             [v for j in range(n) for v in (n,j,(j+1)%n)], PAINT, double=True)

    # Separate pillar solids and glazing ribbons around a crowned cabin.
    roof_form = PchipInterpolator(
        [-1.53,-1.42,-1.10,-.79,-.45,.04,.37,.72,1.10],
        [[.735,1.600],[.682,1.654],[.645,1.810],[.614,1.978],[.601,2.029],
         [.590,2.053],[.580,2.041],[.646,1.840],[.739,1.594]], axis=0)
    sections = sorted(set(np.linspace(-1.53,1.10,26)) |
                      {-1.49,-1.38,-.76,-.71,-.26,-.213,.45,.49,1.04})
    cross = np.linspace(-1.,1.,13)
    canopy = []
    for x in sections:
        roof_width,z = roof_form(x)
        base_z = form(x)[1]-.007
        for v in cross:
            u = abs(v)
            if u < .78:
                y = roof_width*(v/.78)
                gr = z+(.028*(1-u**2/.78**2))*min(1.,(z-base_z)/.35)
            else:
                rise = (1.-u)/.22
                y = (roof_width+(form(x)[0]*.88-roof_width)*(1.-rise))*np.sign(v)
                gr = base_z+(z-base_z)*rise
            canopy.append((x,y,gr))
    for material,label in ((PAINT,"RoofAndPillars"),(GLASS,"Glazing")):
        polys=[]
        for i, (x0,x1) in enumerate(zip(sections,sections[1:])):
            x=(x0+x1)/2
            for j, (v0,v1) in enumerate(zip(cross,cross[1:])):
                v=abs((v0+v1)/2)
                glass = (-1.49 < x < -.76 or .49 < x < 1.04) and v < .71
                glass |= (v > .79 and ((-1.38 < x < -.71) or (-.71 < x < -.26)
                                     or (-.213 < x < .45)))
                if glass == (material == GLASS):
                    a=i*len(cross)+j
                    polys.extend([a,a+len(cross),a+len(cross)+1,a+1])
        mesh(stage, root+"/"+label, canopy, [4]*(len(polys)//4), polys, material, double=True)
