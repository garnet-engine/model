require "spec"
require "../src/garnet-model"

alias ModelFixture = Garnet::Model
alias ModelMath = Garnet::Math
alias ModelGraphics = Garnet::Graphics

describe ModelFixture::Asset do
  it "samples cubic tangents in seconds and blends local TRS poses before joint composition" do
    asset = ModelFixture::Asset.new([ModelFixture::Node.new("joint", nil)])
    times = [0.seconds, 2.seconds]
    # In tangent, value, out tangent for each XYZ key.
    data = [0_f32, 0_f32, 0_f32, 0_f32, 0_f32, 0_f32, 2_f32, 0_f32, 0_f32,
            0_f32, 0_f32, 0_f32, 2_f32, 0_f32, 0_f32, 0_f32, 0_f32, 0_f32]
    cubic = ModelFixture::Clip.new("arc", [ModelFixture::Channel.cubic_translation(0, times, data)])
    a = asset.pose(1.second, clip: cubic)
    a.joint_matrix(0)[0, 3].should eq(1.5_f32)
    a.blend(asset.pose, 0.5_f32).joint_matrix(0)[0, 3].should eq(0.75_f32)
  end

  it "poses a shared skeleton for a selected mesh and exposes the same joint frame for attachments" do
    vertices = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 0_f32, 1_f32, 0_f32, 0_f32, 0_f32, 1_f32, 0_f32])
    mesh = ModelGraphics::Mesh3D.new(vertices, ModelGraphics::Stream(UInt32).new([0_u32, 1_u32, 2_u32]))
    weights = ModelFixture::Weights.new([0_u32, 0_u32, 0_u32, 0_u32] * 3, [1_f32, 0_f32, 0_f32, 0_f32] * 3)
    primitive = ModelFixture::Primitive.new(mesh, weights: weights)
    asset = ModelFixture::Asset.new([
      ModelFixture::Node.new("joint", nil),
      ModelFixture::Node.new("body", nil, [primitive], skin: 0),
      ModelFixture::Node.new("cape", nil, [primitive], skin: 0),
    ], [ModelFixture::Skin.new([0], [ModelMath::Mat4.identity])])
    move = ModelFixture::Channel.translation(0, [0.seconds, 1.second], [ModelMath::Vec3.new, ModelMath::Vec3.new(2_f32, 0_f32, 0_f32)])
    pose = asset.pose(0.5.seconds, clip: ModelFixture::Clip.new("move", [move]))
    pose.joint_matrix(0)[0, 3].should eq(1_f32)
    selected = pose.draws(mesh_names: Set{"cape"}, gpu_skinning: false)
    selected.size.should eq(1)
    draw = selected.first
    draw.mesh.positions.to_a.should eq([1_f32, 0_f32, 0_f32, 2_f32, 0_f32, 0_f32, 1_f32, 1_f32, 0_f32])
    mesh.positions.to_a.should eq(vertices.to_a)
    draw.mesh.indices.same?(mesh.indices).should be_true
    gpu = pose.draws(mesh_names: Set{"cape"}).first
    gpu.skin.not_nil!.packed_matrices[12].should eq(1_f32)
    gpu.mesh.positions.same?(mesh.positions).should be_true
  end

  it "keeps every UV set and vertex colours through CPU skinning and morphs" do
    vertices = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 0_f32, 1_f32, 0_f32, 0_f32, 0_f32, 1_f32, 0_f32])
    uv0 = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 1_f32, 0_f32, 0_f32, 1_f32])
    uv1 = ModelGraphics::Stream(Float32).new([0.5_f32, 0.5_f32, 1_f32, 0.5_f32, 0.5_f32, 1_f32])
    colors = ModelGraphics::Stream(Float32).new(Array.new(12, 0.5_f32))
    mesh = ModelGraphics::Mesh3D.new(vertices, ModelGraphics::Stream(UInt32).new([0_u32, 1_u32, 2_u32]),
      uvs: uv0, colors: colors, extra_uvs: [uv1])

    lift = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 1_f32] * 3)
    morph = ModelFixture::MorphSet.new(mesh, [ModelFixture::MorphTarget.new(lift)], [0.5_f32])
    morphed = morph.default_mesh
    morphed.positions.to_a[2].should eq(0.5_f32)
    morphed.uv_set(1).should be(uv1)
    morphed.colors.should be(colors)

    weights = ModelFixture::Weights.new([0_u32, 0_u32, 0_u32, 0_u32] * 3, [1_f32, 0_f32, 0_f32, 0_f32] * 3)
    asset = ModelFixture::Asset.new([
      ModelFixture::Node.new("joint", nil),
      ModelFixture::Node.new("body", nil, [ModelFixture::Primitive.new(mesh, weights: weights)], skin: 0),
    ], [ModelFixture::Skin.new([0], [ModelMath::Mat4.identity])])
    move = ModelFixture::Channel.translation(0, [0.seconds, 1.second], [ModelMath::Vec3.new, ModelMath::Vec3.new(2_f32, 0_f32, 0_f32)])
    skinned = asset.pose(1.second, clip: ModelFixture::Clip.new("move", [move])).draws(gpu_skinning: false).first.mesh
    skinned.positions.to_a.first.should eq(2_f32)
    skinned.uvs.should be(uv0)
    skinned.uv_set(1).should be(uv1)
    skinned.colors.should be(colors)
  end

  it "emits GPU morph target weights by default and supports CPU morph fallback" do
    vertices = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 0_f32, 1_f32, 0_f32, 0_f32, 0_f32, 1_f32, 0_f32])
    mesh = ModelGraphics::Mesh3D.new(vertices, ModelGraphics::Stream(UInt32).new([0_u32, 1_u32, 2_u32]))
    delta = ModelGraphics::Stream(Float32).new([0_f32, 0_f32, 2_f32] * 3)
    morph = ModelFixture::MorphSet.new(mesh, [ModelFixture::MorphTarget.new(delta)], [0.25_f32])
    asset = ModelFixture::Asset.new([ModelFixture::Node.new("face", nil, [ModelFixture::Primitive.new(mesh, morph: morph)])])
    clip = ModelFixture::Clip.new("smile", [ModelFixture::Channel.weights(0, [0.seconds, 1.second], [0_f32, 1_f32], 1)])

    pose = asset.pose(0.5.seconds, clip: clip)
    gpu_draw = pose.draws.first
    gpu_draw.morph_weights.should eq([0.5_f32])
    gpu_draw.mesh.morph_targets.size.should eq(1)
    gpu_draw.mesh.positions.same?(mesh.positions).should be_true

    cpu_draw = pose.draws(gpu_morphs: false).first
    cpu_draw.morph_weights.should be_nil
    cpu_draw.mesh.positions.to_a[2].should be_close(1.0_f32, 1e-5_f32)
  end
end
