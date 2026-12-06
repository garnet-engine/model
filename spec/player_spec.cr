require "spec"
require "../src/garnet-model"

describe "skeletal clip playback" do
  it "advances looping and one-shot clips" do
    asset, short, long = player_fixture
    player = Garnet::Model::Player.new(asset)
    player.play(short, loop: true)
    player.advance(1.25.seconds)
    player.pose.joint_matrix(0)[0, 3].should eq(2_f32)
    player.play(long)
    player.advance(2.seconds)
    player.finished?.should be_true
    player.pose.joint_matrix(0)[0, 3].should eq(24_f32)
  end

  it "instantiates players from an asset" do
    asset, _short, _long = player_fixture
    player = asset.instantiate
    player.asset.should be(asset)
    player.paused?.should be_false
  end

  it "keeps the visible pose continuous when a crossfade is interrupted" do
    asset, short, long = player_fixture
    player = Garnet::Model::Player.new(asset)
    player.play(short)
    player.advance(0.5.seconds)
    player.play(long, fade: 1.second)
    player.advance(0.5.seconds)
    player.pose.joint_matrix(0)[0, 3].should eq(13_f32)
    player.play(short, fade: 1.second)
    player.pose.joint_matrix(0)[0, 3].should eq(13_f32)
    player.advance(1.second)
    player.pose.joint_matrix(0)[0, 3].should eq(8_f32)
  end

  it "advances the outgoing clip during live crossfades" do
    asset, short, long = player_fixture
    player = Garnet::Model::Player.new(asset)
    player.play(short)
    player.advance(0.5.seconds) # short is at x = 4
    player.play(long, fade: 1.second, live_fade: true)
    player.advance(0.5.seconds) # short advances to 1.0s (x = 8), long is at 0.5s (x = 22) => midpoint = 15
    player.pose.joint_matrix(0)[0, 3].should be_close(15_f32, 1e-4_f32)
    player.advance(0.5.seconds)
    player.pose.joint_matrix(0)[0, 3].should be_close(24_f32, 1e-4_f32)
  end
end

private def player_fixture
  asset = Garnet::Model::Asset.new([Garnet::Model::Node.new("joint", nil)])
  times = [0.seconds, 1.second]
  short = Garnet::Model::Clip.new("short", [Garnet::Model::Channel.translation(0, times, [Garnet::Math::Vec3.new, Garnet::Math::Vec3.new(8_f32, 0_f32, 0_f32)])])
  long = Garnet::Model::Clip.new("long", [Garnet::Model::Channel.translation(0, times, [Garnet::Math::Vec3.new(20_f32, 0_f32, 0_f32), Garnet::Math::Vec3.new(24_f32, 0_f32, 0_f32)])])
  {asset, short, long}
end

it "binds an independently loaded clip by unique node names" do
  model = Garnet::Model::Asset.new([
    Garnet::Model::Node.new("root", nil),
    Garnet::Model::Node.new("Hand", 0),
  ])
  source = Garnet::Model::Asset.new([Garnet::Model::Node.new("Hand", nil)])
  translation = Garnet::Model::Channel.translation(0, [0.seconds, 1.second], [
    Garnet::Math::Vec3.new, Garnet::Math::Vec3.new(4_f32, 0_f32, 0_f32),
  ])
  clip = Garnet::Model::Clip.new("Reach", [translation])
  player = Garnet::Model::Player.new(model)
  player.play(model.bind_clip(clip, from: source))
  player.advance(0.5.seconds)
  player.pose.joint_matrix(0)[0, 3].should eq(0_f32)
  player.pose.joint_matrix(1)[0, 3].should eq(2_f32)
end
