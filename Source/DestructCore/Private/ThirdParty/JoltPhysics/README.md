# Jolt Physics 5.7.0 (vendored)

From https://github.com/jrouwe/JoltPhysics, tag v5.7.0, MIT licence (LICENSE here). Only the library sources
(`Jolt/`), without the GPU compute back ends (DX12, Metal, Vulkan) and the shader programs (only the shader
folder's headers, which the CPU code includes), which we don't use.
Unchanged otherwise: update by replacing this folder with a newer tag's files, the same way.

DestructCore compiles it as part of itself (Unreal and the standalone CMake build alike), so the game sees
only DestructCore's own debris API (Public/Physics), never Jolt's types.
