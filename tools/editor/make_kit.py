# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Makes the building kit (docs/kit.md): the material M_Kit, whose surfaces are worked out in a Custom node from
tools/editor/kit_material.hlsl, and the kit's Nanite meshes, which the game's editor module builds in code
(console command dc.MakeKit, Source/DestructGame/Private/DestructKitBuilder.cpp).

Run inside the editor:  tools/editor.sh --script tools/editor/make_kit.py
An existing M_Kit keeps its graph and only gets the shader code again (make_content.existing says why graphs are
never rebuilt in place: to change the graph, delete M_Kit.uasset while the editor is closed). The meshes are made
again on every run.
"""
import os

import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
MP = unreal.MaterialProperty
PATH = "/Game/Destruct/Kit"
MESHES = ["Box", "BoxChamfer", "Cornice", "WindowFrame", "Chunk", "ConcreteEnd", "SlabEdge", "BrickCluster",
          "BrickFew", "SteelI", "SteelBox", "TimberEnd", "GlassShard",
          "GlassPane"]  # EKitMesh, DestructKit.h
# The Custom node's inputs, in the order kit_material.hlsl describes them.
INPUTS = ["UV0", "UV1", "AX", "AY", "AZ", "NW", "Tint", "Met", "Rough", "Surf", "Up", "Off", "Rnd", "Depth", "CamV"]


def log(msg):
    unreal.log("make_kit: " + msg)


def shader_code():
    root = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
    with open(os.path.join(root, "tools", "editor", "kit_material.hlsl")) as f:
        return f.read()


def connect_in(src, src_out, dst, name):
    for pin in (name, "Input", ""):
        if MEL.connect_material_expressions(src, src_out, dst, pin):
            return
    raise RuntimeError("could not connect to %s.%s" % (dst.get_name(), name))


def connect_out(src, names, prop):
    for name in names:
        if MEL.connect_material_property(src, name, prop):
            return
    raise RuntimeError("could not connect %s to %s" % (names[0], prop))


def compile_material(mat):
    try:
        MEL.recompile_material(mat)
    except RuntimeError as e:  # -nullrhi (tools/editor.sh --nullrhi): saved as it is, compiled where it is first drawn
        log("M_Kit not compiled here (%s)" % str(e).split(":")[-1].strip())


def kit_material():
    name = "M_Kit"
    full = PATH + "/" + name
    if EAL.does_asset_exist(full):
        mat = unreal.load_asset(full)
        custom = MEL.get_material_property_input_node(mat, MP.MP_BASE_COLOR)
        if not isinstance(custom, unreal.MaterialExpressionCustom):
            raise RuntimeError("M_Kit's base colour does not come from its Custom node")
        custom.set_editor_property("code", shader_code())
        compile_material(mat)
        EAL.save_asset(full)
        log("M_Kit: shader code updated")
        return mat

    mat = AT.create_asset(name, PATH, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("used_with_nanite", True)
    mat.set_editor_property("tangent_space_normal", False)  # the Custom node works out world-space normals

    custom = MEL.create_material_expression(mat, unreal.MaterialExpressionCustom, -200, 0)
    custom.set_editor_property("description", "Kit surfaces (kit_material.hlsl)")
    custom.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    inputs = []
    for n in INPUTS:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        inputs.append(ci)
    custom.set_editor_property("inputs", inputs)
    outputs = []
    for n, t in (("KitRough", "CMOT_FLOAT1"), ("KitMetal", "CMOT_FLOAT1"), ("KitNormal", "CMOT_FLOAT3"),
                 ("KitAO", "CMOT_FLOAT1")):
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", getattr(unreal.CustomMaterialOutputType, t))
        outputs.append(co)
    custom.set_editor_property("additional_outputs", outputs)
    custom.set_editor_property("code", shader_code())

    y = [-700]

    def source(cls, **props):
        e = MEL.create_material_expression(mat, cls, -700, y[0])
        y[0] += 90
        for k, v in props.items():
            e.set_editor_property(k, v)
        return e

    sources = {
        "UV0": source(unreal.MaterialExpressionTextureCoordinate, coordinate_index=0),
        "UV1": source(unreal.MaterialExpressionTextureCoordinate, coordinate_index=1),
    }
    for n, v in (("AX", (1, 0, 0)), ("AY", (0, 1, 0)), ("AZ", (0, 0, 1))):
        axis = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant3Vector, -1000, y[0])
        axis.set_editor_property("constant", unreal.LinearColor(v[0], v[1], v[2], 1.0))
        # "Instance & Particle Space": in the pixel shader "Local" is the component's space, not the instance's
        # (MaterialTemplate.ush, GetLocalToWorld3x3), so it would give every instance the size 1 m.
        t = source(unreal.MaterialExpressionTransform,
                   transform_source_type=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_INSTANCE,
                   transform_type=unreal.MaterialVectorCoordTransform.TRANSFORM_WORLD)
        connect_in(axis, "", t, "Input")
        sources[n] = t
    sources["NW"] = source(unreal.MaterialExpressionVertexNormalWS)
    sources["Tint"] = source(unreal.MaterialExpressionPerInstanceCustomData3Vector, data_index=0)
    for n, i in (("Met", 3), ("Rough", 4), ("Surf", 5), ("Up", 6)):
        sources[n] = source(unreal.MaterialExpressionPerInstanceCustomData, data_index=i)
    sources["Off"] = source(unreal.MaterialExpressionPerInstanceCustomData3Vector, data_index=7)
    sources["Rnd"] = source(unreal.MaterialExpressionPerInstanceRandom)
    sources["Depth"] = source(unreal.MaterialExpressionPixelDepth)
    sources["CamV"] = source(unreal.MaterialExpressionCameraVectorWS)
    for n in INPUTS:
        connect_in(sources[n], "", custom, n)

    connect_out(custom, ("return", ""), MP.MP_BASE_COLOR)
    connect_out(custom, ("KitRough",), MP.MP_ROUGHNESS)
    connect_out(custom, ("KitMetal",), MP.MP_METALLIC)
    connect_out(custom, ("KitNormal",), MP.MP_NORMAL)
    connect_out(custom, ("KitAO",), MP.MP_AMBIENT_OCCLUSION)
    compile_material(mat)
    EAL.save_asset(full)
    log("M_Kit made")
    return mat


def kit_meshes():
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    unreal.SystemLibrary.execute_console_command(world, "dc.MakeKit")
    missing = [m for m in MESHES if not EAL.does_asset_exist(PATH + "/SM_Kit" + m)]
    if missing:
        raise RuntimeError("dc.MakeKit did not make: " + ", ".join(missing))
    for m in MESHES:
        EAL.save_asset(PATH + "/SM_Kit" + m, only_if_is_dirty=False)
    log("%d meshes saved" % len(MESHES))


kit_material()
kit_meshes()
