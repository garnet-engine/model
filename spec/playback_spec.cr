require "spec"
require "../src/garnet-model"

private def playback_fixture
  times = [0.seconds, 1.second]
  clip = Garnet::Model::Clip.new("walk", [Garnet::Model::Channel.translation(0, times, [Garnet::Math::Vec3.new, Garnet::Math::Vec3.new(8_f32, 0_f32, 0_f32)])])
  Garnet::Model::Asset.new([Garnet::Model::Node.new("joint", nil)], clips: [clip])
end

describe Garnet::Model::Player do
  it "plays clips by name, pauses and seeks with Time::Span" do
    player = Garnet::Model::Player.new(playback_fixture)
    player.paused?.should be_false
    expect_raises(ArgumentError, "run") { player.play("run") }
    player.play("walk")
    player.looping?.should be_false
    player.advance(250.milliseconds)
    player.pause
    player.advance(1.second)
    player.time.should eq(250.milliseconds)
    player.resume
    player.seek(500.milliseconds)
    player.pose.joint_matrix(0)[0, 3].should eq(4_f32)
    player.seek(3.seconds)
    player.time.should eq(1.second)
    player.play("walk", loop: true)
    player.seek(1.25.seconds)
    player.time.should eq(250.milliseconds)
    player.advance(0.5_f32)
    player.time.should eq(750.milliseconds)
  end
end
