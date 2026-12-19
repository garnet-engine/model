# Garnet Model

`require "garnet-model"` provides renderer-independent mesh assets, node
hierarchies, skins, and clips. Build a procedural asset with `Model::Builder`
or supply geometry to `Mesh3D` directly. `Model::Geometry`
builds a centered unit box with per-face UVs and normals, lofts, tubes, sweeps and surfaces of revolution. Sweep frames are
parallel transported. Optional end caps are intended for planar convex
profiles. Repeated placements share their original mesh streams.

Sample a model with `asset.pose(time, clip: clip, loop: true)`. A pose exposes
`draws` and `joint_matrix(node_index)` for attachments. Use
`pose.draws(mesh_names: Set{"hat", "coat"})` to select named parts while
gathering a consistent skeleton. Draws carry shared skin binding streams and
the instance's palette. CPU skinning is available via `gpu_skinning: false`
and is used for rigs above the shared GPU palette limit. CPU-skinned and
morphed meshes keep the source mesh's UV sets (including `extra_uvs`) and
vertex colours.

Publish these draws through `Scene::Components::Drawables3D` to use the same
World hierarchy, projection and material system as procedural shapes.

Clips can use step, linear and cubic channels for transforms and morph
weights. `pose.blend(other, amount)` blends local transforms and morph
weights before constructing the joint palette.

Pass a `Math::Transform3D` to `Builder#group` or `Builder#place` for nodes targeted by translation, rotation or scale channels. Matrix placements support static geometry and affine composition.

Use `Player` to give each model instance its own clock and transitions.
`asset.instantiate` creates one, matching `instantiate` on Spine, Effekseer
and Lottie assets.

```crystal
player = asset.instantiate
player.play(idle, loop: true)
player.advance(frame_delta)
player.play(walk, loop: true, fade: 180.milliseconds)
player.advance(frame_delta)
entity << Garnet::Scene::Components::Drawables3D.new(player.pose.draws)
```

A new fade starts at the visible pose, including when it interrupts a
running fade. Games supply the frame delta and choose when to play each
clip. One-shot playback clamps at the last key, and `finished?` accounts
for a fade that is still in progress. Use
`asset.bind_clip(clip, from: source_asset)` to remap tracks between
compatible rigs by unique node name. Supply `nodes:` with explicit
source-to-target indices where names differ.

For manual publication and scheduled ECS playback, see the optional [model scene adapter](../model-scene/README.md).

## Animation graphs, bone masks, root motion, and IK

- **Masked blending:** `pose.blend(other, amount, asset.bone_mask({"arm_r" => 1.0_f32}))` blends selected joints independently.
- **IK solvers (`Garnet::Model::IK`):** `IK.two_bone(pose, root, mid, effector, target, pole: ...)` for limbs, `IK.fabrik(pose, chain, target)` for arbitrary joint chains, and `IK.aim(pose, node, target)` for look-at / turret targeting.
- **Graph playback (`Garnet::Model::GraphPlayer`):** evaluates a multi-layer `Garnet::Animation::AnimationGraph` (1D/2D blend spaces, state transitions, bone masks, events), extracts per-step `RootMotionDelta` while optionally stripping root translation from the pose, and applies IK constraints.

## Automatic LOD Chains

- `Asset#with_lods(settings = LODSettings.new)` non-destructively generates UV-seam-safe QEM `LODLevel` chains for static primitives above `min_triangles` while leaving skinned and morphed primitives untouched.
- `Pose#lod_draws(level)` and `Pose#lod_chain` emit multi-tier draws preserving node transforms, materials, PBR maps, and tangent frames for scene-level LOD extraction.

GraphPlayer starts from the bind pose. The first layer follows the same weight, additive and bone mask rules as subsequent layers.

### Editing poses

Use `Pose#with_joint` to replace a local transform and `branch_mask` to
select descendants. PoseLibrary saves named rest-relative poses as JSON.
RigPose.apply accepts a source-to-target joint name mapping, a distance scale,
an optional base pose and a mirror flag. Supply the left/right mapping when
mirroring between limbs. Duplicate joint names are ambiguous and rejected.
Asset.bake_poses builds translation, rotation and scale channels from timed
poses. Asset.trajectory samples a chosen joint along a clip.

### Authoring skeletal clips

`RigMotion.new(asset)` addresses unique named TRS nodes. Use `key` to write
ordinary property keys, `pose` to sample, and `bake` to convert an imported
take or solved motion into reduced FK channels. The source asset is immutable.
Pass these clips to `GraphPlayer.new(asset, graph, motions: clips)` to mix
them with imported takes. Hosts with a graph clock can pass the evaluated
layers to `evaluate_raw_pose`.

Channels use `$rig/field/joint`. Move, turn (rotation vector in degrees) and
scale are offsets from bind. Two-bone IK, FABRIK, pole and aim points use
model coordinates. Key weight to release a planted hand or foot, length to
choose a FABRIK chain, and limit to cap bind-relative turn. IK follows track
order. Parent constraints use `RigMotion.parent_field(source)` and a local
offset in the source frame. They follow solved joints in dependency order,
rejecting cycles and conflicting solvers. Matrix-only nodes are read-only.

For cross-skeleton baking, pass `destination: target_rig` to the block form of `RigMotion#bake`. Return a pose on that rig for each source sample. Recorded channels use the destination skeleton’s names, order and rest transforms.
