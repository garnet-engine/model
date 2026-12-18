require "spec"
require "../src/garnet-model"

private def make_chain_asset : Garnet::Model::Asset
  # Four-node vertical chain: root(0) -> upper(1) -> lower(2) -> hand(3), each 1.0 unit along +Y.
  # Plus a root-motion clip "walk" and an upper-body clip "wave".
  nodes = [
    Garnet::Model::Node.new("root", nil, transform: Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32))),
    Garnet::Model::Node.new("upper", 0, transform: Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32))),
    Garnet::Model::Node.new("lower", 1, transform: Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32))),
    Garnet::Model::Node.new("hand", 2, transform: Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32))),
  ]

  idle_clip = Garnet::Model::Clip.new("idle", [
    Garnet::Model::Channel.translation(0, [0.seconds, 1.second], [
      Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32),
      Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32),
    ]),
  ])

  walk_clip = Garnet::Model::Clip.new("walk", [
    Garnet::Model::Channel.translation(0, [0.seconds, 1.second], [
      Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32),
      Garnet::Math::Vec3.new(0_f32, 0_f32, 2_f32),
    ]),
  ])

  run_clip = Garnet::Model::Clip.new("run", [
    Garnet::Model::Channel.translation(0, [0.seconds, 1.second], [
      Garnet::Math::Vec3.new(0_f32, 0_f32, 0_f32),
      Garnet::Math::Vec3.new(0_f32, 0_f32, 6_f32),
    ]),
  ])

  wave_clip = Garnet::Model::Clip.new("wave", [
    Garnet::Model::Channel.translation(2, [0.seconds, 1.second], [
      Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32),
      Garnet::Math::Vec3.new(1_f32, 1_f32, 0_f32),
    ]),
  ])

  Garnet::Model::Asset.new(nodes, clips: [idle_clip, walk_clip, run_clip, wave_clip])
end

describe Garnet::Model::IK do
  it "solves analytic two-bone IK to the target with pole control and preserves bone lengths" do
    asset = make_chain_asset
    rest = asset.pose
    target = Garnet::Math::Vec3.new(1.0_f32, 2.0_f32, 0.5_f32)
    pole = Garnet::Math::Vec3.new(0.0_f32, 2.0_f32, 2.0_f32)

    solved = Garnet::Model::IK.two_bone(rest, 1, 2, 3, target, pole: pole)
    eff = solved.joint_position(3)
    (eff - target).length.should be_close(0_f32, 0.02_f32)

    # Bone segment lengths remain preserved.
    (solved.joint_position(2) - solved.joint_position(1)).length.should be_close(1.0_f32, 0.01_f32)
    (solved.joint_position(3) - solved.joint_position(2)).length.should be_close(1.0_f32, 0.01_f32)
  end

  it "solves FABRIK on a 4-joint chain and Aim IK on a single joint" do
    asset = make_chain_asset
    rest = asset.pose
    target = Garnet::Math::Vec3.new(1.5_f32, 1.8_f32, 0.75_f32)

    solved = Garnet::Model::IK.fabrik(rest, [0, 1, 2, 3], target, iterations: 16, tolerance: 0.001_f32)
    (solved.joint_position(3) - target).length.should be_close(0_f32, 0.03_f32)

    aim_target = Garnet::Math::Vec3.new(3.0_f32, 1.0_f32, 0.0_f32)
    aimed = Garnet::Model::IK.aim(rest, 1, aim_target, forward: Garnet::Math::Vec3.new(0_f32, 0_f32, 1_f32))
    rot = Garnet::Math::Quaternion.from_matrix(aimed.joint_matrix(1))
    facing = rot.rotate(Garnet::Math::Vec3.new(0_f32, 0_f32, 1_f32))
    facing.x.should be_close(1.0_f32, 0.01_f32)
    facing.z.should be_close(0.0_f32, 0.01_f32)
  end
end

describe Garnet::Model::GraphPlayer do
  it "blends idle/walk/run via 1D blend space, fires footstep events, extracts root motion, masks layers, and applies IK" do
    asset = make_chain_asset
    blend = Garnet::Animation::BlendSpace1D.new("speed", [
      Garnet::Animation::BlendSample1D.new("idle", 0.0),
      Garnet::Animation::BlendSample1D.new("walk", 1.0),
      Garnet::Animation::BlendSample1D.new("run", 2.0),
    ])
    base = Garnet::Animation::GraphLayer.new("base", "locomotion", [
      Garnet::Animation::StateNode.new("locomotion", Garnet::Animation::StateMotion.blend_1d(blend),
        [Garnet::Animation::ClipEvent.new(0.4, "footstep", "right")]),
    ])
    upper = Garnet::Animation::GraphLayer.new("upper", "wave", [
      Garnet::Animation::StateNode.new("wave", Garnet::Animation::StateMotion.clip("wave")),
    ], weight: 1.0_f32, mask: Garnet::Animation::BoneMask.new("arm", {"lower" => 1.0_f32}))

    graph = Garnet::Animation::AnimationGraph.new([
      Garnet::Animation::ParameterDef.new("speed", Garnet::Animation::ParameterKind::Float, default_float: 0.0),
    ], [base, upper])

    player = Garnet::Model::GraphPlayer.new(asset, graph, root_motion_node: 0)
    # Speed 1.5 = 50% walk (z=2) + 50% run (z=6) => 4.0 units/sec root motion along +Z.
    player.set_float("speed", 1.5)
    events, motion = player.advance(0.5.seconds)

    events.map(&.name).should eq(["footstep"])
    motion.translation.z.should be_close(2.0_f32, 0.05_f32)

    # Root translation is stripped from the rendered pose, while upper-body mask moves "lower".
    pose = player.pose
    pose.joint_position(0).z.should be_close(0.0_f32, 1e-4_f32)
    pose.joint_position(2).x.should be_close(0.5_f32, 0.05_f32)

    # Add two-bone IK and verify the effector tracks the target.
    ik_target = Garnet::Math::Vec3.new(1.0_f32, 2.0_f32, 0.0_f32)
    player.two_bone_ik << Garnet::Model::TwoBoneIKConstraint.new(1, 2, 3, ik_target)
    ik_pose = player.pose
    (ik_pose.joint_position(3) - ik_target).length.should be_close(0_f32, 0.03_f32)
  end

  it "integrates looping root motion across clip wrap without negative teleport spikes" do
    asset = make_chain_asset
    blend = Garnet::Animation::BlendSpace1D.new("speed", [
      Garnet::Animation::BlendSample1D.new("walk", 1.0),
      Garnet::Animation::BlendSample1D.new("run", 2.0),
    ])
    base = Garnet::Animation::GraphLayer.new("base", "locomotion", [
      Garnet::Animation::StateNode.new("locomotion", Garnet::Animation::StateMotion.blend_1d(blend)),
    ])
    graph = Garnet::Animation::AnimationGraph.new([
      Garnet::Animation::ParameterDef.new("speed", Garnet::Animation::ParameterKind::Float, default_float: 1.5),
    ], [base])

    player = Garnet::Model::GraphPlayer.new(asset, graph, root_motion_node: 0)
    _, first = player.advance(0.6.seconds)
    first.translation.z.should be_close(2.4_f32, 0.05_f32)

    # Second step crosses the 1.0s loop boundary (0.6 -> 1.2 => wrapped to 0.2).
    # Must still yield +2.4 forward, not -1.6 backward!
    _, wrapped = player.advance(0.6.seconds)
    wrapped.translation.z.should be_close(2.4_f32, 0.05_f32)
  end

  it "respects weight and bone masks even on the first layer" do
    asset = make_chain_asset
    [0_f32, 0.5_f32, 1_f32].each do |weight|
      layer = Garnet::Animation::GraphLayer.new("base", "walk", [
        Garnet::Animation::StateNode.new("walk", Garnet::Animation::StateMotion.clip("walk")),
      ], weight: weight, mask: Garnet::Animation::BoneMask.new("partial", {"root" => 0.5_f32}))
      graph = Garnet::Animation::AnimationGraph.new([] of Garnet::Animation::ParameterDef, [layer])
      player = Garnet::Model::GraphPlayer.new(asset, graph)
      player.advance(0.5.seconds)
      player.pose.joint_position(0).z.should be_close(weight * 0.5_f32, 0.001_f32)
    end
  end

  it "applies additive layers relative to rest pose instead of overwriting the base layer" do
    asset = make_chain_asset
    base = Garnet::Animation::GraphLayer.new("base", "walk", [
      Garnet::Animation::StateNode.new("walk", Garnet::Animation::StateMotion.clip("walk")),
    ])
    # "wave" translates node 2 from (0,1,0) to (1,1,0) over 1s; rest is (0,1,0).
    # With additive: true and weight 0.5 at t=1.0, node 2 gets +0.5 X on top of base!
    additive = Garnet::Animation::GraphLayer.new("add", "wave", [
      Garnet::Animation::StateNode.new("wave", Garnet::Animation::StateMotion.clip("wave")),
    ], weight: 0.5_f32, additive: true)

    graph = Garnet::Animation::AnimationGraph.new([] of Garnet::Animation::ParameterDef, [base, additive])
    player = Garnet::Model::GraphPlayer.new(asset, graph)
    player.advance(0.5.seconds)
    pose = player.pose

    # Base walk moves root to z = 1.0; additive wave must preserve z = 1.0 and add x = 0.25 on node 2.
    pose.joint_position(0).z.should be_close(1.0_f32, 0.02_f32)
    pose.joint_position(2).z.should be_close(1.0_f32, 0.02_f32)
    pose.joint_position(2).x.should be_close(0.25_f32, 0.02_f32)
  end

  it "strips root rotation when strip_root_rotation is enabled" do
    nodes = [Garnet::Model::Node.new("root", nil, transform: Garnet::Math::Transform3D.new)]
    yaw_90 = Garnet::Math::Quaternion.axis_angle(Garnet::Math::Vec3.new(0_f32, 1_f32, 0_f32), Math::PI.to_f32 / 2_f32)
    turn_clip = Garnet::Model::Clip.new("turn", [
      Garnet::Model::Channel.rotation(0, [0.seconds, 1.second], [Garnet::Math::Quaternion.identity, yaw_90]),
    ])
    asset = Garnet::Model::Asset.new(nodes, clips: [turn_clip])
    base = Garnet::Animation::GraphLayer.new("base", "turn", [
      Garnet::Animation::StateNode.new("turn", Garnet::Animation::StateMotion.clip("turn")),
    ])
    graph = Garnet::Animation::AnimationGraph.new([] of Garnet::Animation::ParameterDef, [base])

    player = Garnet::Model::GraphPlayer.new(asset, graph, root_motion_node: 0)
    player.strip_root_rotation = true
    _, motion = player.advance(0.5.seconds)
    motion.rotation.w.should be < 0.99_f32

    local = player.pose.local_transform(0).as(Garnet::Math::Transform3D)
    local.orientation.w.should be_close(1.0_f32, 1e-4_f32)
  end
end

describe Garnet::Model::PoseLibrary do
  it "transfers named poses relative to the target bind pose, mirrors and bakes them" do
    asset = make_chain_asset
    rest = asset.pose
    delta = Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(1, 1, 0),
      Garnet::Math::Quaternion.axis_angle(Garnet::Math::Vec3.new(0, 0, 1), 0.5_f32))
    edited = rest.with_joint(2, delta)
    rest.branch_mask(2).keys.should eq([2, 3])
    library = Garnet::Model::PoseLibrary.new
    library.capture("reach", edited, Set{"lower"})
    saved = Garnet::Model::PoseLibrary.from_json(library.to_json).poses["reach"]
    target = Garnet::Model::Asset.new([Garnet::Model::Node.new("arm", nil, transform: Garnet::Math::Transform3D.new(Garnet::Math::Vec3.new(0, 3, 0)))])
    mirrored = saved.apply(target, mapping: {"lower" => "arm"}, mirror: true)
    mirrored.joint_position(0).should eq(Garnet::Math::Vec3.new(-1, 3, 0))
    mirrored.local_transform(0).as(Garnet::Math::Transform3D).orientation.z.should be < 0
    expect_raises(ArgumentError, /Missing joint/) { saved.apply(target) }
    clip = asset.bake_poses("reach", {0.seconds => rest, 1.second => saved.apply(asset)})
    clip.channels.size.should eq(2)
    asset.trajectory(clip, 2, 2)[1].x.should be_close(0.5_f32, 0.001_f32)
    asset.pose(1.second, clip: clip).joint_position(3).x.should be_close(edited.joint_position(3).x, 0.001_f32)
    rest.joint_position(2).x.should eq(0)
  end
end
