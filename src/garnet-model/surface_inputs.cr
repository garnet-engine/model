module Garnet::Model
  record TextureInput, source : Garnet::Content::Source, sampler : G::Sampler3D, tex_coord : Int32 = 0,
    offset : Tuple(Float32, Float32) = {0_f32, 0_f32}, scale : Tuple(Float32, Float32) = {1_f32, 1_f32}, rotation : Float32 = 0_f32

  # Authored inputs available to material pipelines alongside the portable draw style.
  record SurfaceInputs, name : String? = nil, metallic : Float32 = 1_f32, roughness : Float32 = 1_f32,
    metallic_roughness_texture : TextureInput? = nil,
    normal_texture : TextureInput? = nil, normal_scale : Float32 = 1_f32,
    occlusion_texture : TextureInput? = nil, occlusion_strength : Float32 = 1_f32,
    emissive_texture : TextureInput? = nil, emissive : Garnet::Color = Garnet::Color::BLACK, emissive_strength : Float32 = 1_f32
end
