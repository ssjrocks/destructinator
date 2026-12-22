# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Creates the project's generated content, so it can be rebuilt from the repository:
the structure material, the ground material, the effects' materials and the test-block map.

Run inside the editor:  tools/editor.sh --script tools/editor/make_content.py
The editor quits when the script returns. Everything it makes is overwritten on each run.
"""
import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
MP = unreal.MaterialProperty


def log(msg):
    unreal.log("make_content: " + msg)


def existing(path, name):
    """The material at path/name if it exists. Content runs never delete or empty an existing material:
    deleting it cuts the links to it from classes and levels already loaded (the building class finds
    M_Structure when the editor starts), and deleting its nodes trips an engine assertion
    (UE 5.9, MarkAsGarbage on a rooted expression). An existing one only gets its defaults updated;
    to change a graph, delete the .uasset while the editor is closed and run this again."""
    full = path + "/" + name
    return unreal.load_asset(full) if EAL.does_asset_exist(full) else None


def set_defaults(mat, defaults):
    """Sets the default values of a material's parameters by name ({name: value}), for the parameters that
    feed its outputs directly or through one node (the custom-data nodes here)."""
    seen = []
    for prop in (MP.MP_BASE_COLOR, MP.MP_METALLIC, MP.MP_ROUGHNESS):
        node = MEL.get_material_property_input_node(mat, prop)
        if node:
            seen.append(node)
            seen.extend(n for n in MEL.get_inputs_for_material_expression(mat, node) if n)
    done = set()
    for e in seen:
        try:
            name = str(e.get_editor_property("parameter_name"))
        except Exception:
            continue
        if name in defaults:
            e.set_editor_property("default_value", defaults[name])
            done.add(name)
    if done != set(defaults):
        raise RuntimeError("%s: parameters not found: %s" % (mat.get_name(), sorted(set(defaults) - done)))
    MEL.recompile_material(mat)


def connect(a, a_out, b, b_in):
    # Pin names differ between "DefaultValue" and its display name in some versions.
    for name in (b_in, b_in.replace("Value", " Value")):
        if MEL.connect_material_expressions(a, a_out, b, name):
            return
    raise RuntimeError("could not connect to input %s" % b_in)


STEEL = unreal.LinearColor(0.20, 0.21, 0.23, 1.0)  # matches kSteel in DestructBuilding.cpp


def structure_material():
    """Members and slabs: colour, metallic and roughness from per-instance custom data (0-2, 3, 4), so
    one instanced mesh can show steel, concrete and inspect colours. Plain meshes (debris, charges) get
    the BaseColor / Metallic / Roughness parameters instead."""
    path, name = "/Game/Destruct", "M_Structure"
    defaults = {"BaseColor": STEEL, "Metallic": 0.45, "Roughness": 0.55}
    mat = existing(path, name)
    if mat:
        set_defaults(mat, defaults)
    else:
        mat = AT.create_asset(name, path, unreal.Material, unreal.MaterialFactoryNew())
        base = MEL.create_material_expression(mat, unreal.MaterialExpressionVectorParameter, -900, -200)
        base.set_editor_property("parameter_name", "BaseColor")
        base.set_editor_property("default_value", defaults["BaseColor"])
        rgb = MEL.create_material_expression(mat, unreal.MaterialExpressionPerInstanceCustomData3Vector, -500, -200)
        rgb.set_editor_property("data_index", 0)
        connect(base, "", rgb, "DefaultValue")
        MEL.connect_material_property(rgb, "", MP.MP_BASE_COLOR)
        for index, pname, prop, y in ((3, "Metallic", MP.MP_METALLIC, 100), (4, "Roughness", MP.MP_ROUGHNESS, 250)):
            param = MEL.create_material_expression(mat, unreal.MaterialExpressionScalarParameter, -900, y)
            param.set_editor_property("parameter_name", pname)
            param.set_editor_property("default_value", defaults[pname])
            data = MEL.create_material_expression(mat, unreal.MaterialExpressionPerInstanceCustomData, -500, y)
            data.set_editor_property("data_index", index)
            connect(param, "", data, "DefaultValue")
            MEL.connect_material_property(data, "", prop)
        mat.set_editor_property("used_with_instanced_static_meshes", True)
        MEL.recompile_material(mat)
    EAL.save_asset(path + "/" + name)
    log(name)


def ground_material():
    path, name = "/Game/Destruct", "M_Ground"
    if existing(path, name):
        log(name + " kept")
        return
    mat = AT.create_asset(name, path, unreal.Material, unreal.MaterialFactoryNew())
    colour = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant3Vector, -500, -100)
    colour.set_editor_property("constant", unreal.LinearColor(0.16, 0.16, 0.15, 1.0))  # weathered asphalt
    MEL.connect_material_property(colour, "", MP.MP_BASE_COLOR)
    rough = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, -500, 100)
    rough.set_editor_property("r", 0.9)
    MEL.connect_material_property(rough, "", MP.MP_ROUGHNESS)
    MEL.recompile_material(mat)
    EAL.save_asset(path + "/" + name)
    log(name)


def soft_edge(mat, x, y, rim):
    """1 where a sphere faces the camera, falling to 0 at its rim: (1 - fresnel)^rim. The higher rim is, the
    softer the blob (a glow far brighter than the scene needs a high one, or its faint rim still shows blown out)."""
    fres = MEL.create_material_expression(mat, unreal.MaterialExpressionFresnel, x, y)
    fres.set_editor_property("exponent", 1.5)
    fres.set_editor_property("base_reflect_fraction", 0.0)
    inv = MEL.create_material_expression(mat, unreal.MaterialExpressionOneMinus, x + 200, y)
    MEL.connect_material_expressions(fres, "", inv, "")
    power = MEL.create_material_expression(mat, unreal.MaterialExpressionPower, x + 400, y)
    MEL.connect_material_expressions(inv, "", power, "Base")
    exp = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, x + 200, y + 120)
    exp.set_editor_property("r", rim)
    MEL.connect_material_expressions(exp, "", power, "Exp")
    return power


def effect_material(name, glow):
    """Effects (DestructEffects.cpp): per-instance RGB (custom data 0-2) and a level (3). Glow: unlit and
    additive, emissive RGB x level. Smoke: lit translucent, base colour RGB, opacity level; both fade to
    nothing at a sphere's rim, so a sphere reads as a soft puff."""
    path = "/Game/Destruct"
    if existing(path, name):
        log(name + " kept")
        return
    mat = AT.create_asset(name, path, unreal.Material, unreal.MaterialFactoryNew())
    rgb = MEL.create_material_expression(mat, unreal.MaterialExpressionPerInstanceCustomData3Vector, -900, -200)
    rgb.set_editor_property("data_index", 0)
    level = MEL.create_material_expression(mat, unreal.MaterialExpressionPerInstanceCustomData, -900, 0)
    level.set_editor_property("data_index", 3)
    edge = soft_edge(mat, -1100, 250, 12.0 if glow else 3.0)
    faded = MEL.create_material_expression(mat, unreal.MaterialExpressionMultiply, -500, 100)
    MEL.connect_material_expressions(level, "", faded, "A")
    MEL.connect_material_expressions(edge, "", faded, "B")
    if glow:
        mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
        mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
        emissive = MEL.create_material_expression(mat, unreal.MaterialExpressionMultiply, -300, -100)
        MEL.connect_material_expressions(rgb, "", emissive, "A")
        MEL.connect_material_expressions(faded, "", emissive, "B")
        MEL.connect_material_property(emissive, "", MP.MP_EMISSIVE_COLOR)
    else:
        mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
        MEL.connect_material_property(rgb, "", MP.MP_BASE_COLOR)
        rough = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, -500, 300)
        rough.set_editor_property("r", 1.0)
        MEL.connect_material_property(rough, "", MP.MP_ROUGHNESS)
        MEL.connect_material_property(faded, "", MP.MP_OPACITY)
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    MEL.recompile_material(mat)
    EAL.save_asset(path + "/" + name)
    log(name)


def flame_material():
    """A held tool's flame or hot tip (DestructHeldTool.cpp): additive and unlit, emissive Colour x Level (parameters,
    set every frame), soft at a sphere's rim like the effects."""
    path, name = "/Game/Destruct", "M_Flame"
    if existing(path, name):
        log(name + " kept")
        return
    mat = AT.create_asset(name, path, unreal.Material, unreal.MaterialFactoryNew())
    colour = MEL.create_material_expression(mat, unreal.MaterialExpressionVectorParameter, -900, -200)
    colour.set_editor_property("parameter_name", "Colour")
    colour.set_editor_property("default_value", unreal.LinearColor(1.0, 0.6, 0.2, 1.0))
    level = MEL.create_material_expression(mat, unreal.MaterialExpressionScalarParameter, -900, 0)
    level.set_editor_property("parameter_name", "Level")
    level.set_editor_property("default_value", 0.0)
    edge = soft_edge(mat, -1100, 250, 6.0)
    faded = MEL.create_material_expression(mat, unreal.MaterialExpressionMultiply, -500, 100)
    MEL.connect_material_expressions(level, "", faded, "A")
    MEL.connect_material_expressions(edge, "", faded, "B")
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    emissive = MEL.create_material_expression(mat, unreal.MaterialExpressionMultiply, -300, -100)
    MEL.connect_material_expressions(colour, "", emissive, "A")
    MEL.connect_material_expressions(faded, "", emissive, "B")
    MEL.connect_material_property(emissive, "", MP.MP_EMISSIVE_COLOR)
    MEL.recompile_material(mat)
    EAL.save_asset(path + "/" + name)
    log(name)


def movable(actor):
    actor.root_component.set_mobility(unreal.ComponentMobility.MOVABLE)


def test_block():
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    path = "/Game/Maps/TestBlock"
    if EAL.does_asset_exist(path):
        # Rebuilt in place: deleting a map the editor has open (it is the startup map) doesn't free its
        # name until the editor restarts, so a new one can't be made there in the same run.
        if not les.load_level(path):
            raise RuntimeError("load_level failed")
        for a in eas.get_all_level_actors():
            if not isinstance(a, (unreal.WorldSettings, unreal.Brush)):
                eas.destroy_actor(a)
    elif not les.new_level(path):
        raise RuntimeError("new_level failed")

    def spawn(cls, x=0.0, y=0.0, z=0.0, pitch=0.0, yaw=0.0, label=None):
        a = eas.spawn_actor_from_class(cls, unreal.Vector(x, y, z), unreal.Rotator(roll=0.0, pitch=pitch, yaw=yaw))
        if label:
            a.set_actor_label(label)
        return a

    # Lighting: everything dynamic (no baked light; buildings break). Sun in physical units (lux).
    sun = spawn(unreal.DirectionalLight, z=3000, pitch=-38, yaw=-55, label="Sun")
    movable(sun)
    light = sun.get_component_by_class(unreal.DirectionalLightComponent)
    light.set_editor_property("intensity", 75000.0)
    light.set_editor_property("atmosphere_sun_light", True)
    spawn(unreal.SkyAtmosphere, label="SkyAtmosphere")
    sky = spawn(unreal.SkyLight, z=3000, label="SkyLight")
    movable(sky)
    sky.get_component_by_class(unreal.SkyLightComponent).set_editor_property("real_time_capture", True)
    fog = spawn(unreal.ExponentialHeightFog, label="Fog")
    fog.get_component_by_class(unreal.ExponentialHeightFogComponent).set_editor_property("fog_density", 0.008)
    ppv = spawn(unreal.PostProcessVolume, label="PostProcess")
    ppv.set_editor_property("unbound", True)

    # Ground: 2 km square, top at z = 0 (the buildings' ground plane).
    cube = unreal.load_asset("/Engine/BasicShapes/Cube.Cube")
    ground = spawn(unreal.StaticMeshActor, z=-50, label="Ground")
    ground.set_actor_scale3d(unreal.Vector(2000, 2000, 1))
    smc = ground.static_mesh_component
    smc.set_static_mesh(cube)
    smc.set_material(0, unreal.load_asset("/Game/Destruct/M_Ground"))

    # The test block: a 10-storey 4x4-bay and a 30-storey 6x6-bay steel tower, 100 m apart, a 10-storey
    # 4x4-bay concrete tower 80 m from the first, a five-storey brick walk-up (25 x 60 ft) between the
    # first tower and the player's start, and a 12-storey concrete block of flats (36 x 12 m) past the concrete
    # tower, its front to +Y, where it falls if its front is cut away. (Scripts number buildings in this order.)
    for x, y, floors, bays, system, label in (
            (0, 0, 10, 4, unreal.DestructSystem.STEEL_FRAME, "Tower10"),
            (10000, 0, 30, 6, unreal.DestructSystem.STEEL_FRAME, "Tower30"),
            (0, 8000, 10, 4, unreal.DestructSystem.CONCRETE_FRAME, "Concrete10"),
            (-4000, -1500, 5, 4, unreal.DestructSystem.BRICK_WALKUP, "Walkup5"),
            (6000, 9000, 12, 6, unreal.DestructSystem.CONCRETE_BLOCK, "Block12")):
        b = spawn(unreal.DestructBuilding, x=x, y=y, label=label)
        b.set_editor_property("system", system)
        b.set_editor_property("floors", floors)
        b.set_editor_property("bays_x", bays)
        b.set_editor_property("bays_y", bays)

    spawn(unreal.PlayerStart, x=-5000, y=-5000, z=100, yaw=45, label="PlayerStart")
    if not les.save_current_level():
        raise RuntimeError("save_current_level failed")
    log("TestBlock saved")


structure_material()
ground_material()
effect_material("M_EffectGlow", True)
effect_material("M_EffectSmoke", False)
flame_material()
test_block()
log("done")
