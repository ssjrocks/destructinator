# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Makes M_CityFront, the material of the city massing's walls (docs/maps.md, "Buildings"): windows, piers and
spandrels worked out in a Custom node from tools/editor/city_front_material.hlsl, on the wall's own colour (parameters
BaseColor, Metallic and Roughness, as M_Structure has them).

Run inside the editor:  tools/editor.sh --script tools/editor/make_city_front.py   (--nullrhi will do)
An existing M_CityFront keeps its graph and only gets the shader code again (as make_kit.py does; to change the graph,
delete M_CityFront.uasset while the editor is closed).
"""
import os

import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
MP = unreal.MaterialProperty
PATH, NAME = "/Game/Destruct/Kit", "M_CityFront"
FULL = PATH + "/" + NAME
# The Custom node's inputs, in the order city_front_material.hlsl describes them.
INPUTS = ["UV0", "UV1", "UV2", "UV3", "Tint", "Met", "Rough", "NW", "Depth", "CamV"]


def shader_code():
    root = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
    with open(os.path.join(root, "tools", "editor", "city_front_material.hlsl")) as f:
        return f.read()


def compile_and_save(mat):
    try:
        MEL.recompile_material(mat)
    except RuntimeError as e:  # -nullrhi: saved as it is, compiled where it is first drawn
        unreal.log("make_city_front: not compiled here (%s)" % str(e).split(":")[-1].strip())
    EAL.save_asset(FULL, only_if_is_dirty=False)


def make():
    if EAL.does_asset_exist(FULL):
        mat = unreal.load_asset(FULL)
        custom = MEL.get_material_property_input_node(mat, MP.MP_BASE_COLOR)
        if not isinstance(custom, unreal.MaterialExpressionCustom):
            raise RuntimeError(NAME + "'s base colour does not come from its Custom node")
        custom.set_editor_property("code", shader_code())
        compile_and_save(mat)
        unreal.log("make_city_front: shader code updated")
        return

    mat = AT.create_asset(NAME, PATH, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_property("num_customized_u_vs", 0)
    custom = MEL.create_material_expression(mat, unreal.MaterialExpressionCustom, -200, 0)
    custom.set_editor_property("description", "City fronts (city_front_material.hlsl)")
    custom.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    inputs = []
    for n in INPUTS:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        inputs.append(ci)
    custom.set_editor_property("inputs", inputs)
    outputs = []
    for n in ("FrontRough", "FrontMetal"):
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT1)
        outputs.append(co)
    custom.set_editor_property("additional_outputs", outputs)
    custom.set_editor_property("code", shader_code())

    y = [-500]

    def source(cls, **props):
        e = MEL.create_material_expression(mat, cls, -700, y[0])
        y[0] += 90
        for k, v in props.items():
            e.set_editor_property(k, v)
        return e

    sources = {"UV%d" % i: source(unreal.MaterialExpressionTextureCoordinate, coordinate_index=i) for i in range(4)}
    sources["Tint"] = source(unreal.MaterialExpressionVectorParameter, parameter_name="BaseColor",
                             default_value=unreal.LinearColor(0.4, 0.4, 0.4, 1.0))
    sources["Met"] = source(unreal.MaterialExpressionScalarParameter, parameter_name="Metallic", default_value=0.0)
    sources["Rough"] = source(unreal.MaterialExpressionScalarParameter, parameter_name="Roughness", default_value=0.85)
    sources["NW"] = source(unreal.MaterialExpressionVertexNormalWS)
    sources["Depth"] = source(unreal.MaterialExpressionPixelDepth)
    sources["CamV"] = source(unreal.MaterialExpressionCameraVectorWS)
    for n in INPUTS:
        if not any(MEL.connect_material_expressions(sources[n], "", custom, pin) for pin in (n, "Input", "")):
            raise RuntimeError("could not connect " + n)
    for out, prop in ((("return", ""), MP.MP_BASE_COLOR), (("FrontRough",), MP.MP_ROUGHNESS), (("FrontMetal",), MP.MP_METALLIC)):
        if not any(MEL.connect_material_property(custom, o, prop) for o in out):
            raise RuntimeError("could not connect %s" % out[0])
    compile_and_save(mat)
    unreal.log("make_city_front: made")


make()
