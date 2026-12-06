module Garnet::Model
  record MorphTarget, positions : G::Stream(Float32)? = nil, normals : G::Stream(Float32)? = nil

  # Retains the base mesh and additive deltas. Default weights are baked once,
  # and a GPU morph-target `Mesh3D` is built lazily when target count fits
  # `Graphics::Mesh3D::MAX_MORPH_TARGETS`.
  class MorphSet
    getter base : G::Mesh3D
    getter default_mesh : G::Mesh3D
    getter defaults : G::Stream(Float32)
    @gpu_mesh : G::Mesh3D?
    @gpu_mesh_built = false

    def initialize(@base : G::Mesh3D, targets : Enumerable(MorphTarget), weights : Indexable(Float32))
      @targets = targets.to_a.dup
      unless weights.size <= @targets.size && weights.all?(&.finite?) && @targets.all? { |target|
               (!target.positions || target.positions.not_nil!.size == @base.positions.size) &&
               (!target.normals || target.normals.not_nil!.size == @base.normals.try(&.size))
             }
        raise ArgumentError.new("Morph targets must match their base mesh and have finite weights")
      end
      @defaults = G::Stream(Float32).new(Array(Float32).new(size) { |i| weights[i]? || 0_f32 })
      @default_mesh = deform(@defaults.to_a)
    end

    def size : Int32
      @targets.size
    end

    # Returns a `Graphics::Mesh3D` carrying `Graphics::MorphTarget3D` streams
    # for GPU vertex-shader morphing, or `nil` when `@targets` is empty or
    # exceeds `Graphics::Mesh3D::MAX_MORPH_TARGETS`.
    def gpu_mesh : G::Mesh3D?
      return @gpu_mesh if @gpu_mesh_built
      @gpu_mesh_built = true
      return if @targets.empty? || @targets.size > G::Mesh3D::MAX_MORPH_TARGETS
      zero_positions : G::Stream(Float32)? = nil
      gpu_targets = @targets.map do |target|
        pos = target.positions || (zero_positions ||= G::Stream(Float32).new(Array(Float32).new(@base.positions.size, 0_f32)))
        G::MorphTarget3D.new(pos, target.normals)
      end
      @gpu_mesh = G::Mesh3D.new(
        @base.positions, @base.indices,
        @base.uvs, @base.normals, @base.colors,
        extra_uvs: @base.extra_uvs,
        tangents: @base.tangents,
        morph_targets: gpu_targets,
      )
    end

    protected def mesh(weights : Indexable(Float32)) : G::Mesh3D
      return default_mesh if weights.each_with_index.all? { |weight, i| weight == defaults[i] }
      deform(weights)
    end

    private def deform(weights : Indexable(Float32)) : G::Mesh3D
      return @base if weights.all?(&.zero?)
      positions = @base.positions.to_a
      normals = @base.normals.try(&.to_a)
      @targets.each_with_index do |target, i|
        weight = weights[i]
        next if weight.zero?
        if delta = target.positions
          positions.map_with_index! { |value, j| value + delta[j] * weight }
        end
        if normals && (delta = target.normals)
          normals.map_with_index! { |value, j| value + delta[j] * weight }
        end
      end
      @base.with_positions(G::Stream(Float32).new(positions), normals.try { |values| G::Stream(Float32).new(values) })
    end
  end
end
