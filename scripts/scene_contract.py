"""Read-only OpenUSD checks for the authored Mobile FR3 Duo stages.

No Kit or PhysX plugin is required. These checks cover static composition and
joint wiring. Motion, contacts and sensor images require a separate live test.
"""
from math import isclose, isfinite

from pxr import Usd, UsdGeom, UsdPhysics


_ROBOT = "/mobile_fr3_duo_v0_2"
_JOINTS = _ROBOT + "/joints/"
_HANDS = {
    "left": _ROBOT + "/left_Robotiq_2F_85/left__Robotiq_2F_85",
    "right": _ROBOT + "/right_Robotiq_2F_85/right_Robotiq_2F_85",
}
_KITCHENS = ("kitchen", "kitchen_vr", "kitchen_plate_vr_ready")


def _require(ok, where, message):
    if not ok:
        raise ValueError(f"{where}: {message}")


def _prim(stage, path, schema=None):
    prim = stage.GetPrimAtPath(path)
    _require(prim and prim.IsActive() and prim.IsDefined() and prim.IsLoaded(), path,
             "expected a loaded, active, defined prim")
    if schema:
        _require(prim.IsA(schema), path, f"expected {schema.__name__}, found {prim.GetTypeName()}")
    return prim


def _dynamic(stage, path):
    p = _prim(stage, path)
    _require(p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetAttribute("physics:rigidBodyEnabled").Get()
             and not p.GetAttribute("physics:kinematicEnabled").Get(), path, "expected a dynamic rigid body")
    return p


def _targets(prim, name, target):
    rel = prim.GetRelationship(name)
    actual = [str(t) for t in rel.GetTargets()] if rel else []
    expected = [] if target is None else [target]
    _require(actual == expected, prim.GetPath(), f"{name} expected {expected}, found {actual}")


def _joint(stage, path, a, b, axis=None, *, linear=False, driven=False, limits=None, rigid_targets=True):
    kind = UsdPhysics.FixedJoint if axis is None else (
        UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint)
    p = _prim(stage, path, kind)
    _require(p.GetAttribute("physics:jointEnabled").Get(), path, "joint is disabled")
    for i, body in enumerate((a, b)):
        _targets(p, f"physics:body{i}", body)
        if body:
            # Dishwasher joints target meshes on their parent rigid bodies.
            (_dynamic if rigid_targets else _prim)(stage, body)
    if axis:
        _require(p.GetAttribute("physics:axis").Get() == axis, path, f"expected axis {axis}")
        lo, hi = (p.GetAttribute(f"physics:{k}Limit").Get() for k in ("lower", "upper"))
        _require(lo is not None and hi is not None and lo < hi, path, "invalid travel limits")
        if limits:
            _require(isclose(lo, limits[0], abs_tol=1e-4) and isclose(hi, limits[1], abs_tol=1e-4),
                     path, f"expected limits {limits}, found {(lo, hi)}")
    if driven:
        mode = "linear" if linear else "angular"
        _require(p.HasAPI(UsdPhysics.DriveAPI, mode), path, f"missing {mode} drive")
        drive = UsdPhysics.DriveAPI(p, mode)
        force = drive.GetMaxForceAttr().Get()
        stiffness = drive.GetStiffnessAttr().Get()
        damping = drive.GetDampingAttr().Get()
        _require(force and force > 0 and ((stiffness or 0) > 0 or (damping or 0) > 0),
                 path, "drive cannot exert force")
    return p


def _collides(prim):
    return prim.HasAPI(UsdPhysics.CollisionAPI) and prim.GetAttribute("physics:collisionEnabled").Get()


def _colliders(stage, path):
    count = sum(1 for p in Usd.PrimRange(_prim(stage, path)) if p.IsA(UsdGeom.Gprim) and _collides(p))
    _require(count > 0, path, "missing enabled collision geometry")
    return count


def _base(stage):
    base = _dynamic(stage, _ROBOT + "/base_link")
    _require(base.HasAPI(UsdPhysics.ArticulationRootAPI), base.GetPath(), "missing articulation root")
    _joint(stage, _JOINTS + "base_joint", _ROBOT + "/base", str(base.GetPath()))
    _joint(stage, _JOINTS + "rocker_arm_joint", _ROBOT + "/base_link", _ROBOT + "/rocker_arm_link", "X")
    wheels = []
    modules = (("front", "left", "base_link"), ("rear", "right", "rocker_arm_link"))
    for index, (end, side, support) in enumerate(modules):
        for module, powered in ((f"argo_drive_{end}", True), (f"caster_{end}_{side}", False)):
            link = f"{_ROBOT}/{module}"
            _joint(stage, _JOINTS + module + "_fixed_joint", f"{_ROBOT}/{support}", link + "_fixed_link")
            steer = f"tmrv0_2_joint_{2 * index}" if powered else module + "_steering_joint"
            roll = f"tmrv0_2_joint_{2 * index + 1}" if powered else module + "_joint"
            _joint(stage, _JOINTS + steer, link + "_fixed_link", link + "_steering_link", "Z", driven=powered)
            _joint(stage, _JOINTS + roll, link + "_steering_link", link + "_link", "Y", driven=powered)
            if powered:
                wheels.extend((steer, roll))
    _joint(stage, _JOINTS + "franka_spine_fixed_joint", _ROBOT + "/base_link", _ROBOT + "/franka_spine")
    lift = _joint(stage, _JOINTS + "franka_spine_vertical_joint", _ROBOT + "/franka_spine",
                  _ROBOT + "/franka_spine_support", "Z", linear=True, driven=True, limits=(0, 0.85))
    _joint(stage, _JOINTS + "mount_joint", _ROBOT + "/franka_spine_support", _ROBOT + "/mount_link")
    target = lift.GetAttribute("drive:linear:physics:targetPosition").Get()
    _require(target is not None and 0 <= target <= 0.850001, lift.GetPath(), "invalid lift target")
    return {"articulation": str(base.GetPath()), "drive_joints": wheels}, {
        "joint": lift.GetName(), "target_m": round(target, 6), "limits_m": [0, 0.85]}


def _arm(stage, side):
    arm = f"{_ROBOT}/{side}_fr3v2_link"
    base = f"{_ROBOT}/{side}_base"
    _joint(stage, _JOINTS + side + "_base_joint", _ROBOT + "/mount_link", base)
    _joint(stage, _JOINTS + f"{side}_fr3v2_{side}_base_joint", base, arm + "0")
    names = []
    for i in range(1, 8):
        name = f"{side}_fr3v2_joint{i}"
        joint = _joint(stage, _JOINTS + name, arm + str(i - 1), arm + str(i), "Z", driven=True)
        _require(all(isfinite(joint.GetAttribute(f"physics:{k}Limit").Get()) for k in ("lower", "upper")),
                 joint.GetPath(), "missing arm limits")
        names.append(name)
    _joint(stage, _JOINTS + f"{side}_fr3v2_joint8", arm + "7", arm + "8")
    return names


def _gripper(stage, side, hand):
    _joint(stage, hand + "/base_link/AssemblerFixedJoint", f"{_ROBOT}/{side}_fr3v2_link8", hand + "/base_link")
    prefix = f"{hand}/Joints/{side}_"
    driver = prefix + "right_finger_joint"
    _joint(stage, driver, hand + "/base_link", hand + "/left_outer_knuckle", "Z", driven=True, limits=(0, 47))
    followers = {}
    for finger in ("left", "right"):
        _joint(stage, f"{hand}/{finger}_outer_finger/FixedJoint",
               f"{hand}/{finger}_outer_knuckle", f"{hand}/{finger}_outer_finger")
    for key, source, target, axis, gear in (
        ("outer_knuckle", "base_link", "right_outer_knuckle", "rotZ", -1),
        ("left_inner_finger", "left_outer_finger", "left_inner_finger", "rotX", 1),
        ("right_inner_finger", "right_outer_finger", "right_inner_finger", "rotX", -1),
        ("left_inner_finger_knuckle", "left_inner_finger", "left_inner_knuckle", "rotX", 1),
        ("right_inner_finger_knuckle", "right_inner_finger", "right_inner_knuckle", "rotX", 1),
    ):
        path = prefix + key + "_joint"
        p = _joint(stage, path, f"{hand}/{source}", f"{hand}/{target}", "Z")
        # Standalone USD filters unregistered PhysX APIs from GetAppliedSchemas().
        schemas = p.GetMetadata("apiSchemas")
        _require(schemas and "PhysxMimicJointAPI:" + axis in schemas.GetAppliedItems(), path, "missing mimic API")
        mimic = f"physxMimicJoint:{axis}:"
        _targets(p, mimic + "referenceJoint", driver)
        _require(p.GetAttribute(mimic + "gearing").Get() == gear, path, f"expected mimic gearing {gear}")
        followers[p.GetName()] = gear
    return {"driver": driver.rsplit("/", 1)[1], "mimic_gearing": followers}


def _pad(stage, cache, hand, key, finger):
    pad = f"{hand}/gelsight_mini_gelpad_{key}finger"
    case = f"{hand}/gelsight_mini_case_{key}finger"
    link = f"{hand}/{finger}_inner_finger"
    _joint(stage, link + "/gsmini_case_joint", case, link)
    _joint(stage, case + "/gsmini_gel_joint", pad, case)
    camera = _prim(stage, case + "/Camera", UsdGeom.Camera)
    mesh = _prim(stage, pad + "/mesh", UsdGeom.Mesh)
    _require(_collides(mesh) and mesh.HasAPI(UsdPhysics.MeshCollisionAPI)
             and mesh.GetAttribute("physics:approximation").Get() == "convexHull",
             mesh.GetPath(), "expected an enabled convex hull")
    points = mesh.GetAttribute("points").Get()
    counts = mesh.GetAttribute("faceVertexCounts").Get()
    indices = mesh.GetAttribute("faceVertexIndices").Get()
    _require(points and counts and indices and len(points) == 10248 and len(counts) == 3416
             and all(n == 3 for n in counts) and len(indices) == 3 * len(counts)
             and 0 <= min(indices) <= max(indices) < len(points), mesh.GetPath(), "invalid low-resolution gel topology")
    # Compare in the camera frame so a task's arm and base poses cannot affect this test.
    to_camera = cache.GetLocalToWorldTransform(mesh) * cache.GetLocalToWorldTransform(camera).GetInverse()
    coords = zip(*(to_camera.Transform(p) for p in points))
    for axis, values, (lo, hi) in zip("XYZ", coords, ((-12.875, 12.375), (-10.42, 10.42), (-28, -24))):
        _require(all(map(isfinite, values)) and abs(1000 * min(values) - lo) < 0.2
                 and abs(1000 * max(values) - hi) < 0.2, mesh.GetPath(), f"incorrect gel registration along camera {axis}")
    return {"camera": str(camera.GetPath()), "collider": str(mesh.GetPath()), "vertices": len(points)}


def _robot(stage, scene):
    base, lift = _base(stage)
    cameras = {"head": _ROBOT + "/zedmini/zed_mini_camera_link/zed_mini_left_camera_frame/head_Camera"}
    if scene in _KITCHENS:
        cameras["head"] += "_square"
    arms, hands, pads = {}, {}, {}
    cache = UsdGeom.XformCache()
    for side, hand in _HANDS.items():
        arms[side] = _arm(stage, side)
        hands[side] = _gripper(stage, side, hand)
        cameras[side] = f"{_ROBOT}/{side}_d405_camera_with_mount/d405_camera_link/{side}_Camera"
        for finger in ("left", "right"):
            key = f"{side}_{finger}"
            pads[key] = _pad(stage, cache, hand, key, finger)
    for path in cameras.values():
        _prim(stage, path, UsdGeom.Camera)
    return {"base": base, "lift": lift, "arms": arms, "grippers": hands, "pads": pads, "rgb_cameras": cameras}


def _door(stage):
    gate = "/World/model_door001_vali_gate_welded/"
    frame, leaf, handle = (gate + name for name in ("E_bodyM1_1", "E_leaf_2", "E_handle_4"))
    _joint(stage, frame + "/FixedJoint", None, frame)
    _joint(stage, leaf + "/RevoluteJoint_door001", frame, leaf, "Z", limits=(0, 180))
    _joint(stage, handle + "/RevoluteJoint", leaf, handle, "Y", limits=(-36.741695, 16.297987))
    width = _prim(stage, leaf + "/E_Group_3").GetAttribute("xformOp:scale").Get()
    _require(width and isclose(width[0], 1.4, abs_tol=1e-5), leaf, "expected the 1.4x doorway")
    lever = _prim(stage, handle + "/E_Component3_6/P_cb4c2acd9b5c2981", UsdGeom.Mesh)
    _require(lever.GetAttribute("physics:approximation").Get() == "sdf" and
             lever.GetAttribute("physxSDFMeshCollision:sdfResolution").Get() == 128, handle,
             "expected front lever SDF at resolution 128")
    hulls = sum(1 for p in Usd.PrimRange(_prim(stage, frame + "/gate/gate"))
                if p.IsA(UsdGeom.Mesh) and _collides(p) and p.GetAttribute("physics:approximation").Get() == "convexHull")
    _require(hulls == 19, frame, "expected 19 frame collision hulls")
    return {"frame_hulls": hulls, "lever_sdf_resolution": 128, "leaf_width_scale": 1.4, "hinge_axis": "Z", "handle_axis": "Y",
            "colliders": {p.rsplit("/", 1)[1]: _colliders(stage, p) for p in (frame, leaf, handle)}}


def _warehouse(stage):
    box = "/World/LogisticBox_01"
    mass = _dynamic(stage, box).GetAttribute("physics:mass").Get()
    _require(mass == 2.0, box, "expected a 2 kg tote")
    _require(not _collides(_prim(stage, box + "/box/box", UsdGeom.Mesh)), box, "duplicate mesh collider")
    blocks = _prim(stage, box + "/ExactColliders").GetChildren()
    _require(len(blocks) == 38 and all(p.IsA(UsdGeom.Cube) and _collides(p) for p in blocks),
             box, "expected 38 enabled cube colliders")
    shelves = ["/World/HeavyDutySteelShelving_" + side for side in ("Left", "Right")]
    cache = UsdGeom.XformCache()
    centers = [cache.GetLocalToWorldTransform(_prim(stage, p)).ExtractTranslation() for p in shelves]
    separation = (centers[0] - centers[1]).GetLength()
    _require(isfinite(separation) and separation > 0, "shelves", "invalid shelf separation")
    return {"box_mass_kg": mass, "box_colliders": len(blocks), "shelf_distance_m": round(separation, 6),
            "shelf_colliders": [_colliders(stage, p) for p in shelves]}


def _kitchen(stage, scene):
    washer = "/World/Kitchen/Dishwasher054_01/"
    fixed = washer + "Dishwasher054_Body001/Dishwasher054_Body001"
    door = washer + "Dishwasher054_Door001"
    panel = door + "/Dishwasher054_Door001"
    rack = washer + "Dishwasher054_Container001"
    plate = "/World/TaskAssets/Plate01/Kitchen_Disk001_01"
    _dynamic(stage, door)
    _dynamic(stage, rack)
    _joint(stage, panel + "/RevoluteJoint", fixed, panel, "X", limits=(0, 80), rigid_targets=False)
    _joint(stage, rack + "/PrismaticJoint", fixed, rack, "Y", linear=True, limits=(-0.285, 0), rigid_targets=False)
    _dynamic(stage, plate)
    _prim(stage, plate, UsdGeom.Mesh)
    # The general VR stage precedes slot setup. The other two layers add the
    # guides and set plate mass. Runtime scripts can still choose a new pose.
    result = {"door_limit_deg": 80, "rack_travel_m": 0.285, "door_colliders": _colliders(stage, panel),
              "handle_colliders": _colliders(stage, rack + "/UpperRackPullHandle"),
              "plate_colliders": _colliders(stage, plate)}
    if scene != "kitchen_vr":
        guides = rack + "/PlateGuides"
        slots = [p.GetName() for p in _prim(stage, guides).GetChildren() if p.GetName().startswith("Slot")]
        _require(sorted(slots) == [f"Slot{i:02}" for i in range(1, 7)], guides, "expected six plate slots")
        mass = _prim(stage, plate).GetAttribute("physics:mass").Get()
        _require(mass and isclose(mass, 0.11712, abs_tol=1e-5), plate, "unexpected plate mass")
        result.update(plate_mass_kg=round(mass, 6), slots=sorted(slots), guide_colliders=_colliders(stage, guides))
    return result


def check_stage(stage, scene: str) -> dict:
    """Return a JSON-safe report. Raise ValueError on a broken scene contract."""
    _require(scene in ("robot", "door", "warehouse", *_KITCHENS), scene, "unknown scene")
    _require(stage, scene, "missing stage")
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    up = UsdGeom.GetStageUpAxis(stage)
    _require(meters == 1.0 and up == "Z", scene, "expected metres with Z up")
    robot = _robot(stage, scene)
    if scene == "door":
        task = _door(stage)
    elif scene == "warehouse":
        task = _warehouse(stage)
    elif scene in _KITCHENS:
        task = _kitchen(stage, scene)
    else:
        task = {}
    return {"scene": scene, "meters_per_unit": meters, "up_axis": str(up), "robot": robot, "task": task}
