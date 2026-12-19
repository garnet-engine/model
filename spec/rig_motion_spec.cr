require "spec"
require "../src/garnet-model"

private alias RM = Garnet::Model::RigMotion
private alias RV = Garnet::Math::Vec3
private alias RA = Garnet::Animation

private def sample_rig
  nodes = %w[root upper elbow hand].map_with_index do |name, idx|
    Garnet::Model::Node.new(name, idx.zero? ? nil : idx - 1,
      transform: Garnet::Math::Transform3D.new(RV.new(0_f32, idx.zero? ? 0_f32 : 1_f32, 0_f32)))
  end
  RM.new(Garnet::Model::Asset.new(nodes))
end

describe RM do
  it "locks a hand during a root move and blends out the constraint on a keyed channel" do
    rig = sample_rig
    clip = RA::PropertyClip.new("reach", 1.0)
    clip = rig.key(clip, 0.0, "hand", "two_bone", [1.0, 2.0, 0.0])
    clip = rig.key(clip, 0.0, "hand", "pole", [0.0, 1.0, 1.0])
    clip = rig.key(clip, 0.0, "root", "move", [0.0, 0.0, 0.0])
    clip = rig.key(clip, 1.0, "root", "move", [0.5, 0.0, 0.0])
    clip = rig.key(clip, 0.5, "hand", "weight", [1.0])
    clip = rig.key(clip, 1.0, "hand", "weight", [0.0])
    loaded = RA::PropertyClip.from_json(clip.to_json)
    target = RV.new(1_f32, 2_f32, 0_f32)
    [0.0, 0.5, 0.0].each { |time| (rig.pose(loaded, time).joint_position(3) - target).length.should be < 0.001 }
    rig.pose(loaded, 1.0).joint_position(3).y.should be_close(3, 0.0001)
    expect_raises(ArgumentError, /One solver/) { rig.pose(rig.key(loaded, 0.0, "hand", "aim", [1.0, 1.0, 1.0]), 0.0) }
  end

  it "solves FABRIK, applies joint limits and converts model points through rotated parents" do
    rig = sample_rig
    pose = rig.pose({"$rig/fabrik/hand" => [1.0, 2.0, 0.0], "$rig/length/hand" => [4.0]})
    (pose.joint_position(3) - RV.new(1_f32, 2_f32, 0_f32)).length.should be < 0.01
    pose = rig.pose({"$rig/turn/root" => [0.0, 0.0, 140.0], "$rig/limit/root" => [90.0]})
    pose.joint_position(3).x.should be_close(-3.0, 0.001)
    rig.offset(pose, 3, pose.joint_position(3)).length.should be < 0.001
    expect_raises(ArgumentError, /Chain/) { rig.chain(1, 3) }
    expect_raises(ArgumentError, /Unknown joint/) { rig.pose({"$rig/turn/missing" => [0.0, 0.0, 0.0]}) }
  end
end

describe "Rig bake and playback" do
  it "samples source controls but records the destination joint order and names" do
    rig = sample_rig
    target = RM.new(Garnet::Model::Asset.new([Garnet::Model::Node.new("base", nil)]))
    clip = rig.key(RA::PropertyClip.new("gesture", 1.0), 0.0, "hand", "move", [2.0, 0.0, 0.0])
    result = rig.bake(clip, destination: target) do |pose|
      Garnet::Model::RigPose.capture(pose, Set{"hand"}).apply(target.asset, mapping: {"hand" => "base"})
    end
    result.tracks.map(&.path).should eq(["$rig/move/base"])
    target.pose(result, 0.5).joint_position(0).x.should eq(2)
  end

  it "extracts an imported take without changing the source, reduces linear keys and plays through a masked controller" do
    rig = sample_rig
    take = Garnet::Model::Clip.new("wave", [
      Garnet::Model::Channel.translation(0, [0.seconds, 1.second], [RV.new, RV.new(2_f32, 0_f32, 0_f32)]),
    ])
    clip = rig.bake(RA::PropertyClip.new("reach", 0.5), take)
    clip.tracks.size.should eq(1)
    clip.tracks.first.keyframes.size.should eq(2)
    rig.pose(clip, 0.5).joint_position(0).x.should eq(1.0)
    state = RA::StateNode.new("playing", RA::StateMotion.clip("reach"))
    mask = RA::BoneMask.new("root", {"root" => 0.5_f32})
    layer = RA::GraphLayer.new("base", state.name, [state], mask: mask)
    player = Garnet::Model::GraphPlayer.new(rig.asset, RA::AnimationGraph.new(layers: [layer]), motions: {"reach" => clip})
    player.advance(0.5.seconds)
    player.pose.joint_position(0).x.should be_close(0.5, 0.0001)
    rig.rest.joint_position(0).x.should eq(0)
    pose = rig.capture(clip, 0.5, player.pose, ["root"])
    rig.pose(pose, 0.5).joint_position(0).x.should be_close(0.5, 0.0001)
  end
end

describe "Parent constraints" do
  it "orders chained attachments and rejects indirect hierarchy cycles" do
    rig = RM.new(Garnet::Model::Asset.new(["prop", "socket", "arm/L"].map { |name| Garnet::Model::Node.new(name, nil) }))
    clip = RA::PropertyClip.new("parent", 1.0)
    clip = rig.key(clip, 0.0, "prop", RM.parent_field("socket"), [1.0, 0.0, 0.0])
    clip = rig.key(clip, 0.0, "socket", RM.parent_field("arm/L"), [0.0, 2.0, 0.0])
    clip = rig.key(clip, 0.0, "arm/L", "move", [3.0, 0.0, 0.0])
    rig.pose(clip, 0.0).joint_position(0).should eq(RV.new(4_f32, 2_f32, 0_f32))
    cyclic = rig.key(clip, 0.0, "arm/L", RM.parent_field("prop"), [0.0, 0.0, 0.0])
    expect_raises(ArgumentError, /cycle/) { rig.pose(cyclic, 0.0) }
  end
end
