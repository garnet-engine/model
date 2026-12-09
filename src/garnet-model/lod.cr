require "./asset"

module Garnet::Model
  # Parameters for automatic QEM LOD chain generation across static model primitives.
  record LODSettings,
    ratios : Array(Float32) = [1.0_f32, 0.5_f32, 0.22_f32, 0.08_f32],
    screen_fractions : Array(Float32) = [0.35_f32, 0.14_f32, 0.05_f32, 0.0_f32],
    min_triangles : Int32 = 256,
    preserve_seams : Bool = true,
    lock_boundaries : Bool = false,
    max_error : Float32 = Float32::INFINITY do
    def screen_fraction_for(index : Int32, count : Int32) : Float32
      return 0_f32 if count <= 1 || index >= count - 1
      if frac = @screen_fractions[index]?
        frac
      else
        (0.35_f32 / (2.5_f32 ** index)).clamp(0.01_f32, 0.9_f32)
      end
    end
  end

  # One posed LOD tier ready for scene extraction (`Scene::Components::Drawables3D.with_lods`).
  record PoseLODTier, draws : Array(G::Draw3D), min_screen_fraction : Float32 = 0_f32, error : Float32 = 0_f32

  struct Primitive
    # Generates a QEM LOD chain for this primitive when it is static (not skinned
    # or morphed) and has at least `settings.min_triangles` triangles.
    def with_lods(settings : LODSettings = LODSettings.new, *, force : Bool = false) : Primitive
      return self if !force && has_lods?
      return self if @weights || @morph
      tris = @mesh.indices.size // 3
      return self if tris < settings.min_triangles || settings.ratios.size <= 1

      chain = G::MeshSimplifier.build_lod_chain(
        @mesh,
        settings.ratios,
        preserve_seams: settings.preserve_seams,
        lock_boundaries: settings.lock_boundaries,
        max_error: settings.max_error,
      )
      levels = chain.map_with_index do |entry, idx|
        LODLevel.new(entry.mesh, settings.screen_fraction_for(idx, chain.size), entry.error, entry.ratio)
      end
      Primitive.new(@mesh, @material, @name, @weights, @morph, @surface_inputs, levels)
    end
  end

  class Asset
    # Returns true if any primitive in this asset carries multiple LOD tiers.
    def has_lods? : Bool
      @nodes.any?(&.primitives.any?(&.has_lods?))
    end

    # Maximum number of LOD tiers across the asset's primitives (at least 1).
    def lod_count : Int32
      max = 1
      @nodes.each do |node|
        node.primitives.each do |primitive|
          count = primitive.lods.size
          max = count if count > max
        end
      end
      max
    end

    # Non-destructively returns a copy of this asset with QEM LOD chains generated
    # for all eligible static primitives (leaving skinned/morphed primitives untouched).
    def with_lods(settings : LODSettings = LODSettings.new, *, force : Bool = false) : Asset
      lod_nodes = @nodes.map do |node|
        if node.skin || node.primitives.empty?
          node
        else
          prims = node.primitives.map(&.with_lods(settings, force: force))
          Node.new(node.name, node.parent, prims, transform: node.transform, skin: node.skin)
        end
      end
      Asset.new(lod_nodes, @skins, @clips, warnings: @warnings)
    end
  end

  class Pose
    # Returns true if any primitive in the posed asset carries multiple LOD tiers.
    def has_lods? : Bool
      @nodes.any?(&.primitives.any?(&.has_lods?))
    end

    # Maximum number of LOD tiers across the posed asset's primitives (at least 1).
    def lod_count : Int32
      max = 1
      @nodes.each do |node|
        node.primitives.each do |primitive|
          count = primitive.lods.size
          max = count if count > max
        end
      end
      max
    end

    # Emits draws at LOD tier *level* (0 = full fidelity; coarser tiers clamp per primitive).
    def lod_draws(level : Int32, transform : M::Mat4 = M::Mat4.identity, mesh_names : Set(String)? = nil, *,
                  gpu_skinning : Bool = true, gpu_morphs : Bool = true) : Array(G::Draw3D)
      return draws(transform, mesh_names, gpu_skinning: gpu_skinning, gpu_morphs: gpu_morphs) if level <= 0
      result = [] of G::Draw3D
      @nodes.each_with_index do |node, index|
        palette = nil
        node.primitives.each_with_index do |primitive, primitive_index|
          next unless primitive_selected?(node, primitive, mesh_names)
          if primitive.weights || primitive.morph || !primitive.has_lods?
            palette ||= node_skin_palette(node, index) if primitive.weights
            result << build_primitive_draw(primitive, index, primitive_index, transform * @world[index],
              palette, gpu_skinning, gpu_morphs)
          else
            result << G::Draw3D.new(primitive.lod_mesh(level), transform * @world[index], material: primitive.material)
          end
        end
      end
      result
    end

    # Builds the full posed multi-LOD chain (`[LOD0, LOD1, ...]`) with screen-fraction
    # thresholds and max geometric error per tier.
    def lod_chain(transform : M::Mat4 = M::Mat4.identity, mesh_names : Set(String)? = nil, *,
                  gpu_skinning : Bool = true, gpu_morphs : Bool = true) : Array(PoseLODTier)
      count = lod_count
      Array(PoseLODTier).new(count) do |tier|
        tier_draws = lod_draws(tier, transform, mesh_names, gpu_skinning: gpu_skinning, gpu_morphs: gpu_morphs)
        frac = 0_f32
        max_err = 0_f32
        found_frac = false
        @nodes.each do |node|
          node.primitives.each do |primitive|
            next unless primitive_selected?(node, primitive, mesh_names)
            next unless level_info = primitive.lods[tier]?
            if !found_frac || level_info.min_screen_fraction > frac
              frac = level_info.min_screen_fraction
              found_frac = true
            end
            max_err = level_info.error if level_info.error > max_err
          end
        end
        frac = 0_f32 if tier == count - 1
        PoseLODTier.new(tier_draws, frac, max_err)
      end
    end
  end
end
