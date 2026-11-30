require "spec"
require "../src/garnet-model"

describe Garnet::Model::Geometry do
  it "shares a procedural mesh across placements and transports a sweep frame through a turn" do
    v = Garnet::Math::Vec3
    mesh = Garnet::Model::Geometry.tube([v.new, v.new(0_f32, 2_f32, 0_f32), v.new(1_f32, 3_f32, 0_f32)], 0.25_f32, sides: 8)
    mesh.positions.size.should eq(3 * 9 * 3)
    mesh.indices.size.should eq(2 * 8 * 6)
    mesh.uvs.not_nil!.size.should eq(3 * 9 * 2)
    builder = Garnet::Model::Builder.new
    builder.place(mesh, name: "pipe")
    builder.place(mesh, transform: Garnet::Math::Mat4.identity.translate(3_f32, 0_f32, 0_f32), name: "second")
    draws = builder.finish.pose.draws
    draws.size.should eq(2)
    draws[0].mesh.positions.same?(draws[1].mesh.positions).should be_true
    draws[1].transform[0, 3].should eq(3_f32)
  end
end

describe Garnet::Model::Builder do
  it "plays a local translation channel on a procedural group" do
    builder = Garnet::Model::Builder.new
    joint = builder.group(Garnet::Math::Transform3D.new, name: "shoulder")
    builder.place(Garnet::Model::Geometry.box, parent: joint)
    offset = Garnet::Math::Vec3.new(2_f32, 0_f32, 0_f32)
    track = Garnet::Model::Channel.translation(joint, [0.seconds, 1.second], [Garnet::Math::Vec3.new, offset])
    clip = Garnet::Model::Clip.new("reach", [track])
    player = Garnet::Model::Player.new(builder.finish)
    player.play(clip)
    player.advance(0.5.seconds)
    player.pose.draws.first.transform[0, 3].should be_close(1_f32, 0.0001_f32)
  end
end
