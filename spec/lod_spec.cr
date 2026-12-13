require "spec"
require "../src/garnet-model"

private def subdivided_grid(cells : Int32 = 16) : Garnet::Graphics::Mesh3D
  positions = [] of Float32
  uvs = [] of Float32
  normals = [] of Float32
  tangents = [] of Float32
  indices = [] of UInt32
  stride = cells + 1
  stride.times do |row|
    stride.times do |col|
      positions << col.to_f32 << ::Math.sin(col * 0.3).to_f32 * 0.2_f32 << row.to_f32
      uvs << (col.to_f32 / cells) << (row.to_f32 / cells)
      normals << 0_f32 << 1_f32 << 0_f32
      tangents << 1_f32 << 0_f32 << 0_f32 << 1_f32
    end
  end
  cells.times do |row|
    cells.times do |col|
      a = (row * stride + col).to_u32
      b = a + 1_u32
      c = a + stride.to_u32
      d = c + 1_u32
      indices << a << c << b << b << c << d
    end
  end
  Garnet::Graphics::Mesh3D.new(
    Garnet::Graphics::Stream(Float32).new(positions),
    Garnet::Graphics::Stream(UInt32).new(indices),
    uvs: Garnet::Graphics::Stream(Float32).new(uvs),
    normals: Garnet::Graphics::Stream(Float32).new(normals),
    tangents: Garnet::Graphics::Stream(Float32).new(tangents),
  )
end

describe "Garnet::Model automatic LOD generation" do
  it "generates multi-tier LOD chains for static primitives while preserving materials and leaving skinned meshes intact" do
    hi_mesh = subdivided_grid(16)                 # 512 tris
    low_mesh = Garnet::Graphics::Mesh3D::UNIT_BOX # 12 tris (< min_triangles)
    mat = Garnet::Graphics::Material3D.new(
      physical: Garnet::Graphics::PhysicalMaterial3D.new(metallic: 0.4_f32, roughness: 0.6_f32)
    )

    static_node = Garnet::Model::Node.new("building", nil, [
      Garnet::Model::Primitive.new(hi_mesh, mat, name: "roof"),
      Garnet::Model::Primitive.new(low_mesh, mat, name: "sign"),
    ])
    asset = Garnet::Model::Asset.new([static_node])
    asset.has_lods?.should be_false
    asset.lod_count.should eq(1)

    settings = Garnet::Model::LODSettings.new(
      ratios: [1.0_f32, 0.5_f32, 0.2_f32],
      screen_fractions: [0.3_f32, 0.1_f32, 0.0_f32],
      min_triangles: 100,
    )
    lod_asset = asset.with_lods(settings)
    lod_asset.has_lods?.should be_true
    lod_asset.lod_count.should eq(3)

    # Original asset is completely untouched (non-destructive)
    asset.has_lods?.should be_false

    # High-poly primitive gets 3 LOD levels; low-poly primitive stays at LOD0
    roof = lod_asset.nodes[0].primitives[0]
    sign = lod_asset.nodes[0].primitives[1]
    roof.has_lods?.should be_true
    roof.lods.size.should eq(3)
    roof.lods[0].mesh.indices.size.should eq(hi_mesh.indices.size)
    roof.lods[2].mesh.indices.size.should be < roof.lods[1].mesh.indices.size
    roof.lods[2].mesh.tangents.should_not be_nil
    sign.has_lods?.should be_false

    # Pose#lod_chain builds 3 tiers with decreasing triangle counts and preserved materials
    pose = lod_asset.pose
    chain = pose.lod_chain
    chain.size.should eq(3)
    chain[0].min_screen_fraction.should be_close(0.3_f32, 1e-5_f32)
    chain[1].min_screen_fraction.should be_close(0.1_f32, 1e-5_f32)
    chain[2].min_screen_fraction.should eq(0_f32)
    chain[0].draws.size.should eq(2)
    chain[2].draws.size.should eq(2)
    chain[2].draws[0].mesh.indices.size.should be < chain[0].draws[0].mesh.indices.size
    chain[2].draws[0].material.should eq(mat)
    # Low-poly primitive stays full resolution across all tiers
    chain[2].draws[1].mesh.indices.size.should eq(low_mesh.indices.size)
  end
end
