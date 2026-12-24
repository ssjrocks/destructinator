# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Creates the effects stream's generated content (docs/effects.md): M_DustVolume, the material that draws a dust box.

Run inside the editor:  tools/editor.sh --script tools/editor/make_effects.py
An existing material is kept (deleting one the game's classes have loaded trips engine assertions, see
make_content.py): to change its graph, delete Content/Destruct/M_DustVolume.uasset with the editor closed and run
this again.
"""
import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
MP = unreal.MaterialProperty
PATH = "/Game/Destruct"


def log(msg):
    unreal.log("make_effects: " + msg)


# The ray march, in the camera-relative frame (the camera at the origin, cm). It runs on the cube's back faces only
# (the material is two-sided and draws without a depth test, so the far side of the box is always there), along the
# part of the view ray inside the bounds of the box's visible dust (CloudLo, CloudHi: box-local cm, from the last
# step) and in front of the scene.
#
# Per step: the dust's extinction (1/m) from the box's volume texture, looked up off the ray (bent by smooth noise in
# two sizes, lumps about six and two cells across, typically a cell or two, drifting with the wind) so a cloud's edge
# billows in and out rather than following the cells. Where the dust thins out (from 0.5 /m down to 0.002 /m) it is
# eroded by billow noise (inverted Worley, lumps about a cell and a half across: cauliflower), harder the thinner it
# is (Erode), as in Schneider's "The real-time volumetric cloudscapes of Horizon Zero Dawn" (2015); inside, the noise
# varies the density by Detail. All this stands for the turbulence finer than the grid.
# Steps are half a cell in clear air and thin dust and shorten in dense dust to an optical depth of about 0.3 each (no
# shorter than 0.08 cell), so the light of a dense cloud is taken near its surface, not a step deep inside it. Light
# scattered toward the camera: from the sun (Henyey-Greenstein, g = 0.6, through the optical depth to the sun baked
# per cell, plus two octaves for light scattered more than once, each with half the weight, half the optical depth and
# half the anisotropy of the one before (times MS), after Wrenninge et al., "Oz: the great and volumetric", 2013),
# from the sky (the scene's sky light, attenuated by the dust above) and from the ground (16 %
# of the sun and sky on it, an estimate for asphalt and concrete). Each step's share is integrated exactly over its
# length (Hillaire, "Physically based sky, atmosphere and cloud rendering in Frostbite", 2016). The dust thins out
# over the last two cells to the box's sides and top, so a cloud running out of it has no hard edge. Out: the
# dust's light (cd/m^2) over the scene behind it (the opaque scene's colour, through the ray's transmittance), at full
# opacity, or nothing where the ray meets no dust. (Unreal 5.9 converts materials to Substrate, and there an unlit
# translucent material's opacity between 0 and 1 hid the scene behind it entirely, with its colour weighted by the
# opacity: thin dust came out dark, a black rim round the cloud, in every blend mode tried, alpha composite,
# translucent and a Substrate unlit BSDF alike; at 0 and 1 the opacity works.) Translucent things behind the dust in the
# same pixel are covered by it, not seen through it.
MARCH = r"""
if (Sign > 0 || Debug > 5.5) return float4(0, 0, 0, 0);
float3 size = BoxSize.xyz;
float3 lo = BoxRel.xyz;
float cell = size.x / max(Dims.x, 1.0);
float tBack = length(PRel.xyz);
float3 dir = PRel.xyz / max(tBack, 1e-3);
float tScene = SceneZ * tBack / max(PixelZ, 1e-3);
float3 cmin = max(CloudLo.xyz - 3 * Warp * cell, 0);
float3 cmax = min(CloudHi.xyz + 3 * Warp * cell, size);
if (any(cmax <= cmin)) return float4(0, 0, 0, 0);
float3 sg = step(0, dir) * 2 - 1;
float3 inv = sg / max(abs(dir), 1e-6);
float3 ta = (lo + cmin) * inv;
float3 tb = (lo + cmax) * inv;
float3 tn = min(ta, tb);
float3 tf = max(ta, tb);
float t0 = max(max(tn.x, tn.y), max(tn.z, 0.0));
float t1 = min(min(tf.x, tf.y), min(tf.z, min(tBack, tScene)));
if (t1 <= t0) return float4(0, 0, 0, 0);
float base = max(0.5 * cell, (t1 - t0) / max(Steps, 4.0));
float jit = frac(52.9829189 * frac(dot(Parameters.SvPosition.xy, float2(0.06711056, 0.00583715)) + 0.6180339 * View.StateFrameIndexMod8));
float3 s = normalize(Sun.xyz);
float mu = dot(dir, s);
float g = 0.6;
float hg = (1 - g * g) / (4 * PI * pow(max(1 + g * g - 2 * g * mu, 1e-4), 1.5));
float g1 = 0.5 * g, g2 = 0.25 * g;
float hg1 = (1 - g1 * g1) / (4 * PI * pow(max(1 + g1 * g1 - 2 * g1 * mu, 1e-4), 1.5));
float hg2 = (1 - g2 * g2) / (4 * PI * pow(max(1 + g2 * g2 - 2 * g2 * mu, 1e-4), 1.5));
float3 sky = max(SkyUp.xyz, 0);
float3 ground = (0.16 / PI) * (SunE.xyz * max(s.z, 0) + PI * sky);
float T = 1;
float3 L = 0;
float t = t0 + jit * min(base, t1 - t0);
[loop] for (float i = 0; i < 2 * Steps && t < t1; i += 1)
{
    float3 q = dir * t - lo;
    float3 m = (q - Wind.xyz * (100 * Time)) / cell;
    float3 w1 = Noise.SampleLevel(NoiseSampler, m / 24.0, 0).gba - 0.5;
    float3 w2 = Noise.SampleLevel(NoiseSampler, m / 8.0 + 0.37, 0).gba - 0.5;
    float3 warp = (5 * w1 + 2 * w2) * (Warp * cell);
    float4 d = Dust.SampleLevel(DustSampler, (q + warp) / size, 0);
    float h = base;
    if (d.x > 1e-5)
    {
        float n1 = Noise.SampleLevel(NoiseSampler, m / 6.0, 0).x;
        float n2 = Noise.SampleLevel(NoiseSampler, (m - float3(0, 0, 40 * Time / cell)) / 2.0, 0).y;
        float3 u = q / size;
        float edge = saturate(min(u.x, 1 - u.x) * Dims.x * 0.5) * saturate(min(u.y, 1 - u.y) * Dims.y * 0.5) * saturate((1 - u.z) * Dims.z * 0.5);
        float lump = 0.7 * n1 + 0.3 * n2;
        float c = saturate(log2(d.x / 0.002) / 8.0);
        float keep = smoothstep(Erode * (1 - lump) - 0.3, Erode * (1 - lump) + 0.3, c);
        float k = edge * d.x * keep * (1 + Detail * (lump - 0.5)) * 0.01;
        h = clamp(0.3 / max(k, 1e-9), 0.08 * cell, base);
        float a = exp(-k * min(h, t1 - t));
        float3 amb = 0.5 * sky * (0.35 + 0.65 * exp(-0.5 * d.z)) + 0.5 * ground;
        float3 J = SunE.xyz * (hg * exp(-d.y) + MS * (0.5 * hg1 * exp(-0.5 * d.y) + 0.25 * hg2 * exp(-0.25 * d.y))) + amb;
        if (Debug > 0.5) J = Debug < 1.5 ? 20000 * exp(-d.y) : (Debug < 2.5 ? 10000 : amb);
        L += T * Albedo.xyz * J * (1 - a);
        T *= a;
        if (T < 0.01) break;
    }
    t += h;
}
if (T > 0.9995) return float4(0, 0, 0, 0);
if (Debug > 3.5) return float4(Debug < 4.5 ? lerp(Behind.xyz, 10000 * Albedo.xyz, 0.5) : (1 - T) * 20000, 1);
return float4(L + T * Behind.xyz, 1);
"""


def param(mat, cls, name, x, y, value=None):
    e = MEL.create_material_expression(mat, cls, x, y)
    e.set_editor_property("parameter_name", name)
    if value is not None:
        e.set_editor_property("default_value", value)
    return e


def rgb(mat, src, x, y):
    m = MEL.create_material_expression(mat, unreal.MaterialExpressionComponentMask, x, y)
    for c in ("r", "g", "b"):
        m.set_editor_property(c, True)
    MEL.connect_material_expressions(src, "", m, "")
    return m


def dust_material():
    name = "M_DustVolume"
    if EAL.does_asset_exist(PATH + "/" + name):
        log(name + " kept")
        return
    mat = AT.create_asset(name, PATH, unreal.Material, unreal.MaterialFactoryNew())
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    # (The march does its own light and extinction along the ray: the scene's fog, taken at the box's back face, would
    # be applied to the whole ray, and over the scene behind it a second time.)
    mat.set_editor_property("use_translucency_vertex_fog", False)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("disable_depth_test", True)

    custom = MEL.create_material_expression(mat, unreal.MaterialExpressionCustom, -200, 0)
    custom.set_editor_property("code", MARCH)
    custom.set_editor_property("description", "Dust ray march")
    custom.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT4)
    names = ["Dust", "Noise", "PRel", "BoxRel", "BoxSize", "Dims", "SceneZ", "PixelZ", "Sign", "Time", "Sun", "SunE",
             "SkyUp", "Albedo", "Wind", "Detail", "MS", "Steps", "Warp", "CloudLo", "CloudHi", "Debug", "Erode", "Behind"]
    inputs = []
    for n in names:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        inputs.append(ci)
    custom.set_editor_property("inputs", inputs)

    vol = unreal.load_asset("/Engine/EngineResources/DefaultVolumeTexture")
    y = -900

    def feed(expr, pin):
        if not MEL.connect_material_expressions(expr, "", custom, pin):
            raise RuntimeError("could not connect " + pin)

    for n in ("Dust", "Noise"):
        t = param(mat, unreal.MaterialExpressionTextureObjectParameter, n, -900, y)
        t.set_editor_property("texture", vol)
        feed(t, n)
        y += 150
    prel = MEL.create_material_expression(mat, unreal.MaterialExpressionWorldPosition, -900, y)
    prel.set_editor_property("world_position_shader_offset", unreal.WorldPositionIncludedOffsets.WPT_CAMERA_RELATIVE)
    feed(prel, "PRel")
    y += 120
    box_min = param(mat, unreal.MaterialExpressionVectorParameter, "BoxMin", -1300, y, unreal.LinearColor(0, 0, 0, 0))
    to_cam = MEL.create_material_expression(mat, unreal.MaterialExpressionTransformPosition, -700, y)
    to_cam.set_editor_property("transform_source_type", unreal.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD)
    to_cam.set_editor_property("transform_type", unreal.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_TRANSLATED_WORLD)
    MEL.connect_material_expressions(rgb(mat, box_min, -1000, y), "", to_cam, "")
    feed(to_cam, "BoxRel")
    y += 150
    for n, v in (("BoxSize", unreal.LinearColor(10000, 10000, 5000, 0)), ("Dims", unreal.LinearColor(64, 64, 32, 0))):
        feed(param(mat, unreal.MaterialExpressionVectorParameter, n, -900, y, v), n)
        y += 150
    for cls, pin in ((unreal.MaterialExpressionSceneDepth, "SceneZ"), (unreal.MaterialExpressionPixelDepth, "PixelZ"),
                     (unreal.MaterialExpressionTwoSidedSign, "Sign"), (unreal.MaterialExpressionTime, "Time")):
        feed(MEL.create_material_expression(mat, cls, -900, y), pin)
        y += 100
    for n, v in (("Sun", unreal.LinearColor(0.5, -0.6, 0.62, 0)), ("SunE", unreal.LinearColor(60000, 60000, 58000, 0)),
                 ("CloudLo", unreal.LinearColor(0, 0, 0, 0)), ("CloudHi", unreal.LinearColor(0, 0, 0, 0)),
                 ("Albedo", unreal.LinearColor(0.88, 0.86, 0.83, 0)), ("Wind", unreal.LinearColor(2.6, 1.5, 0, 0))):
        feed(param(mat, unreal.MaterialExpressionVectorParameter, n, -900, y, v), n)
        y += 150
    # The scene's sky light as seen looking straight up, blurred over the sky (roughness 1): the sky's radiance
    # on the dust, consistent with what lights the rest of the scene.
    sky = MEL.create_material_expression(mat, unreal.MaterialExpressionSkyLightEnvMapSample, -700, y)
    up = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant3Vector, -900, y)
    up.set_editor_property("constant", unreal.LinearColor(0, 0, 1, 0))
    one = MEL.create_material_expression(mat, unreal.MaterialExpressionConstant, -900, y + 80)
    one.set_editor_property("r", 1.0)
    MEL.connect_material_expressions(up, "", sky, "Direction")
    MEL.connect_material_expressions(one, "", sky, "Roughness")
    feed(sky, "SkyUp")
    y += 200
    # The scene behind the box (opaque surfaces only, before translucency), which the march lays its dust over.
    feed(MEL.create_material_expression(mat, unreal.MaterialExpressionSceneColor, -700, y), "Behind")
    y += 100
    for n, v in (("Detail", 0.6), ("Erode", 0.6), ("MS", 1.0), ("Steps", 48.0), ("Warp", 1.0), ("Debug", 0.0)):
        feed(param(mat, unreal.MaterialExpressionScalarParameter, n, -900, y, v), n)
        y += 100

    colour = MEL.create_material_expression(mat, unreal.MaterialExpressionComponentMask, 100, -60)
    for c in ("r", "g", "b"):
        colour.set_editor_property(c, True)
    MEL.connect_material_expressions(custom, "", colour, "")
    alpha = MEL.create_material_expression(mat, unreal.MaterialExpressionComponentMask, 100, 80)
    alpha.set_editor_property("a", True)
    MEL.connect_material_expressions(custom, "", alpha, "")
    MEL.connect_material_property(colour, "", MP.MP_EMISSIVE_COLOR)
    MEL.connect_material_property(alpha, "", MP.MP_OPACITY)
    try:
        MEL.recompile_material(mat)
    except RuntimeError as e:  # an editor run with -nullrhi can't compile: the game compiles it when it loads it
        log("not compiled here: " + str(e).split(":")[-1].strip())
    EAL.save_asset(PATH + "/" + name)
    log(name)


dust_material()
log("done")
