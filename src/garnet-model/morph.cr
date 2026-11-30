module Garnet::Model
  record MorphTarget, positions : G::Stream(Float32)? = nil, normals : G::Stream(Float32)? = nil

  # Retains the base mesh and additive deltas. Default weights are baked once.
  class MorphSet
    getter default_mesh : G::Mesh3D
    getter defaults : G::Stream(Float32)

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
      G::Mesh3D.new(G::Stream(Float32).new(positions), @base.indices, uvs: @base.uvs,
        normals: normals.try { |values| G::Stream(Float32).new(values) })
    end
  end
end
