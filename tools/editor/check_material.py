# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Prints a material's graph (what feeds each output, each expression's inputs) and its usage flags.
    tools/editor.sh --script tools/editor/check_material.py   (checks /Game/Destruct/M_Structure)"""
import unreal

MEL = unreal.MaterialEditingLibrary
mat = unreal.load_asset("/Game/Destruct/M_Structure")


def log(m):
    unreal.log("check_material: " + m)


def describe(e):
    if e is None:
        return "nothing"
    extra = []
    for p in ("data_index", "parameter_name", "default_value", "const_default_value"):
        try:
            extra.append("%s=%s" % (p, e.get_editor_property(p)))
        except Exception:
            pass
    return "%s(%s)" % (e.get_class().get_name(), ", ".join(extra))


log("used_with_instanced_static_meshes=%s" % mat.get_editor_property("used_with_instanced_static_meshes"))
for prop in (unreal.MaterialProperty.MP_BASE_COLOR, unreal.MaterialProperty.MP_METALLIC, unreal.MaterialProperty.MP_ROUGHNESS):
    node = MEL.get_material_property_input_node(mat, prop)
    log("%s <- %s" % (prop, describe(node)))
    if node:
        for i, inp in enumerate(MEL.get_inputs_for_material_expression(mat, node)):
            log("    input %d <- %s" % (i, describe(inp)))
