module Garnet::Model
  alias M = Garnet::Math
  alias G = Garnet::Graphics

  class Weights
    private record Influence, joints : StaticArray(UInt32, 4), weights : StaticArray(Float32, 4)
    @vertices = [] of Influence
    @binding : G::SkinBinding3D?

    def initialize(joints : Indexable(UInt32), weights : Indexable(Float32))
      unless joints.size > 0 && joints.size == weights.size && joints.size % 4 == 0
        raise ArgumentError.new("Skinning requires four paired joint indices and weights per vertex")
      end
      (joints.size // 4).times do |vertex|
        offset = vertex * 4
        values = StaticArray(Float32, 4).new { |i| weights[offset + i] }
        sum = values.sum
        unless values.all? { |weight| weight.finite? && weight >= 0 } && sum.finite? && sum > 0
          raise ArgumentError.new("Expected finite nonnegative skin weights with a positive sum")
        end
        @vertices << Influence.new(StaticArray(UInt32, 4).new { |i| joints[offset + i] }, values.map { |weight| weight / sum })
      end
    end

    def size : Int32
      @vertices.size
    end

    def fits?(joint_count : Int32) : Bool
      @vertices.all? { |vertex| vertex.joints.all? { |joint| joint < joint_count } }
    end

    protected def binding : G::SkinBinding3D
      @binding ||= G::SkinBinding3D.new(@vertices.flat_map(&.joints.to_a), @vertices.flat_map(&.weights.to_a))
    end

    protected def deform(positions : G::Stream(Float32), palette : Array(M::Mat4), direction = false) : G::Stream(Float32)
      geometry = positions.to_a
      output = Array(Float32).new(geometry.size)
      @vertices.each_with_index do |influence, vertex|
        offset = vertex * 3
        x, y, z = geometry[offset], geometry[offset + 1], geometry[offset + 2]
        px = py = pz = 0_f32
        influence.weights.each_with_index do |weight, slot|
          next if weight == 0
          matrix = palette[influence.joints[slot]]
          tx, ty, tz, _ = matrix.transform(x, y, z, direction ? 0_f32 : 1_f32)
          px += tx * weight
          py += ty * weight
          pz += tz * weight
        end
        output << px << py << pz
      end
      G::Stream(Float32).new(output)
    end
  end

  # One mesh detail level for a `Primitive` (LOD0 is full fidelity, higher indices are coarser).
  record LODLevel, mesh : G::Mesh3D, min_screen_fraction : Float32 = 0_f32, error : Float32 = 0_f32, ratio : Float32 = 1_f32

  record Primitive, mesh : G::Mesh3D, material : G::Material3D = G::Material3D.new,
    name : String? = nil, weights : Weights? = nil, morph : MorphSet? = nil, surface_inputs : SurfaceInputs? = nil,
    lods : Array(LODLevel) = [] of LODLevel do
    def has_lods? : Bool
      @lods.size > 1
    end

    def lod_mesh(level : Int32) : G::Mesh3D
      return @mesh if @lods.empty? || level <= 0
      @lods[level.clamp(0, @lods.size - 1)].mesh
    end
  end

  class Skin
    @joints : Array(Int32)
    @inverse_bind : Array(M::Mat4)

    def initialize(joints : Enumerable(Int32), inverse_bind : Enumerable(M::Mat4))
      @joints, @inverse_bind = joints.to_a.dup, inverse_bind.to_a.dup
      unless !@joints.empty? && @joints.uniq.size == @joints.size &&
             @inverse_bind.size == @joints.size && @inverse_bind.all?(&.affine_3d?)
        raise ArgumentError.new("Expected unique joints and matching affine inverse bind matrices")
      end
    end

    def joints : Indexable(Int32)
      @joints
    end

    protected def palette(world : Array(M::Mat4), mesh_inverse : M::Mat4) : Array(M::Mat4)
      @joints.map_with_index { |joint, slot| mesh_inverse * world[joint] * @inverse_bind[slot] }
    end
  end

  class Node
    getter name : String?, parent : Int32?, transform : M::Transform3D | M::Mat4, skin : Int32?
    @primitives : Array(Primitive)

    def initialize(@name, @parent, primitives : Enumerable(Primitive) = [] of Primitive,
                   @transform = M::Transform3D.new, @skin = nil)
      @primitives = primitives.to_a.dup
      raise ArgumentError.new("Expected affine model node transform") if (matrix = transform.as?(M::Mat4)) && !matrix.affine_3d?
    end

    def primitives : Indexable(Primitive)
      @primitives
    end
  end

  # Collects model nodes, geometry, and animation data shared across poses.
  class Asset
    @nodes : Array(Node)
    @skins : Array(Skin)
    @clips : Array(Clip)
    @warnings : Array(String)

    def initialize(nodes : Enumerable(Node), skins : Enumerable(Skin) = [] of Skin, clips : Enumerable(Clip) = [] of Clip,
                   *, warnings : Enumerable(String) = [] of String)
      @nodes, @skins, @clips = nodes.to_a.dup, skins.to_a.dup, clips.to_a.dup
      @warnings = warnings.to_a.dup
      @nodes.each_with_index do |node, index|
        if (parent = node.parent) && !(0 <= parent < index)
          raise ArgumentError.new("Model nodes must be ordered parent before children")
        end
        if skin = node.skin
          unless 0 <= skin < @skins.size && node.primitives.all? { |p| p.weights.try(&.fits?(@skins[skin].joints.size)) && p.weights.not_nil!.size == p.mesh.vertex_count }
            raise ArgumentError.new("Model skin does not match node primitives")
          end
        end
      end
      unless @skins.all? { |skin| skin.joints.all? { |joint| 0 <= joint < @nodes.size } }
        raise ArgumentError.new("Skin joint must refer to a model node")
      end
      @clips.each { |clip| validate_clip(clip) }
    end

    def nodes : Indexable(Node)
      @nodes
    end

    def clips : Indexable(Clip)
      @clips
    end

    def warnings : Indexable(String)
      @warnings
    end

    # Index of the first node named *name*, or `nil`.
    def node_index?(name : String) : Int32?
      @nodes.index(&.name.==(name))
    end

    # Resolves bone names from a `Hash(String, Float32)` mask to node indices.
    def bone_mask(weights : Hash(String, Float32)) : Hash(Int32, Float32)
      result = {} of Int32 => Float32
      @nodes.each_with_index do |node, index|
        if (name = node.name) && (weight = weights[name]?)
          result[index] = weight.clamp(0_f32, 1_f32)
        end
      end
      result
    end

    # Share tracks across compatible rigs whose node indices differ.
    def bind_clip(clip : Clip, *, from source : Asset, nodes : Hash(Int32, Int32) = {} of Int32 => Int32) : Clip
      source.validate_clip(clip)
      names = @nodes.map(&.name)
      source_names = source.nodes.map(&.name)
      targets = nodes.dup
      used = Set(Int32).new
      clip.channels.map(&.node).uniq.each do |index|
        target = targets[index]?
        unless target
          name = source_names[index]
          if name && source_names.count(name) == 1 && names.count(name) == 1
            target = names.index(name)
          end
        end
        unless target && 0 <= target < @nodes.size && used.add?(target)
          raise ArgumentError.new("Animation node #{index} needs a unique target in the receiving rig")
        end
        targets[index] = target
      end
      rebound = Clip.new(clip.name, clip.channels.map { |channel| Channel.for_node(channel, targets[channel.node]) })
      validate_clip(rebound)
      rebound
    end

    # Creates a `Player` for this asset, like `Spine::Asset#instantiate` and
    # `Effekseer::Asset#instantiate`. Same as `Player.new(asset)`.
    def instantiate : Player
      Player.new(self)
    end

    def pose(time : Time::Span = Time::Span.zero, *, clip : Clip? = nil, loop : Bool = false) : Pose
      local = @nodes.map(&.transform)
      morphs = {} of Int32 => Array(Float32)
      if clip
        validate_clip(clip)
        time = (time.total_seconds % clip.duration.total_seconds).seconds if loop && clip.duration > Time::Span.zero
        clip.channels.each do |channel|
          if channel.morph_arity
            morphs[channel.node] = channel.sample_weights(time)
          else
            local[channel.node] = channel.apply(local[channel.node].as(M::Transform3D), time)
          end
        end
      end
      Pose.new(@nodes, @skins, local, morphs)
    end

    protected def validate_clip(clip : Clip) : Nil
      clip.channels.each do |channel|
        node = @nodes[channel.node]? if channel.node >= 0
        raise ArgumentError.new("Animation channel refers to an absent model node") unless node
        if arity = channel.morph_arity
          if node.primitives.empty? || node.primitives.any? { |primitive| primitive.morph.try(&.size) != arity }
            raise ArgumentError.new("Morph track does not match node targets")
          end
        elsif !node.transform.is_a?(M::Transform3D)
          raise ArgumentError.new("Transform channels require TRS model nodes")
        end
      end
    end
  end

  class Pose
    @deformed = {} of Tuple(Int32, Int32) => G::Mesh3D
    @morphed = {} of Tuple(Int32, Int32) => G::Mesh3D
    @world : Array(M::Mat4)

    protected def initialize(@nodes : Array(Node), @skins : Array(Skin), @local : Array(M::Transform3D | M::Mat4),
                             @morphs : Hash(Int32, Array(Float32)))
      @world = Array(M::Mat4).new(@nodes.size)
      @nodes.each_with_index do |node, i|
        transform = @local[i]
        matrix = transform.is_a?(M::Mat4) ? transform : transform.matrix
        if parent = node.parent
          matrix = @world[parent] * matrix
        end
        @world << matrix
      end
    end

    def blend(other : self, amount : Float32) : self
      raise ArgumentError.new("Expected poses of the same model and blend amount in 0..1") unless @nodes.same?(other.@nodes) && 0 <= amount <= 1
      return self if amount == 0
      return other if amount == 1
      local = @local.map_with_index do |transform, i|
        if transform.is_a?(M::Transform3D)
          next_value = other.@local[i].as(M::Transform3D)
          M::Transform3D.new(transform.position + (next_value.position - transform.position) * amount,
            transform.orientation.slerp(next_value.orientation, amount),
            transform.scale + (next_value.scale - transform.scale) * amount)
        else
          transform
        end
      end
      morphs = {} of Int32 => Array(Float32)
      (@morphs.keys | other.@morphs.keys).each do |node|
        defaults = @nodes[node].primitives.first.morph.not_nil!.defaults
        from = @morphs[node]? || defaults.to_a
        to = other.@morphs[node]? || defaults.to_a
        morphs[node] = from.map_with_index { |weight, i| weight + (to[i] - weight) * amount }
      end
      self.class.new(@nodes, @skins, local, morphs)
    end

    def joint_matrix(node : Int32) : M::Mat4
      raise IndexError.new unless 0 <= node < @world.size
      @world[node]
    end

    def joint_position(node : Int32) : M::Vec3
      matrix = joint_matrix(node)
      M::Vec3.new(matrix[0, 3], matrix[1, 3], matrix[2, 3])
    end

    def local_transform(node : Int32) : M::Transform3D | M::Mat4
      raise IndexError.new unless 0 <= node < @local.size
      @local[node]
    end

    def node_count : Int32
      @nodes.size
    end

    def node_parent(node : Int32) : Int32?
      raise IndexError.new unless 0 <= node < @nodes.size
      @nodes[node].parent
    end

    # Returns a new pose with *local* transforms replacing the current ones.
    def with_local(local : Array(M::Transform3D | M::Mat4)) : self
      raise ArgumentError.new("Local transform count must match node count") unless local.size == @nodes.size
      self.class.new(@nodes, @skins, local, @morphs)
    end

    # Copies `#local_transform` array so callers such as IK solvers can adjust joints cleanly.
    def copy_local : Array(M::Transform3D | M::Mat4)
      @local.dup
    end

    # Blends *other* onto `self` with per-node *mask* weights (`amount * (mask[i]? || 0)`).
    def blend(other : self, amount : Float32, mask : Hash(Int32, Float32)) : self
      raise ArgumentError.new("Expected poses of the same model and blend amount in 0..1") unless @nodes.same?(other.@nodes) && 0 <= amount <= 1
      return self if amount == 0 || mask.empty?
      local = @local.map_with_index do |transform, index|
        blend_local_transform(transform, other.@local[index], (mask[index]? || 0_f32) * amount)
      end
      morphs = blend_masked_morphs(other, amount, mask)
      self.class.new(@nodes, @skins, local, morphs)
    end

    # Applies *additive* onto `self` relative to *reference* (typically the
    # asset's rest pose): translation and scale deltas are added scaled by
    # weight, and rotation applies `slerp(identity, ref.conjugate * add, weight)`.
    # When *mask* is supplied, each node uses `amount * (mask[i]? || 0)`.
    def blend_additive(additive : self, reference : self, amount : Float32, mask : Hash(Int32, Float32)? = nil) : self
      unless @nodes.same?(additive.@nodes) && @nodes.same?(reference.@nodes) && 0 <= amount <= 1
        raise ArgumentError.new("Expected poses of the same model and blend amount in 0..1")
      end
      return self if amount == 0 || (mask && mask.empty?)
      local = @local.map_with_index do |transform, index|
        weight = mask ? (mask[index]? || 0_f32) * amount : amount
        blend_additive_transform(transform, additive.@local[index], reference.@local[index], weight)
      end
      morphs = blend_additive_morphs(additive, reference, amount, mask)
      self.class.new(@nodes, @skins, local, morphs)
    end

    # Returns a copy of this pose with root translation (and optionally
    # rotation) stripped on *root_node*.
    def strip_root_motion(root_node : Int32, *, keep_y : Bool = true, strip_rotation : Bool = false) : self
      raise IndexError.new unless 0 <= root_node < @local.size
      transform = @local[root_node]
      return self unless transform.is_a?(M::Transform3D)
      local = @local.dup
      pos = transform.position
      local[root_node] = M::Transform3D.new(
        M::Vec3.new(0_f32, keep_y ? pos.y : 0_f32, 0_f32),
        strip_rotation ? M::Quaternion.identity : transform.orientation,
        transform.scale,
      )
      self.class.new(@nodes, @skins, local, @morphs)
    end

    # Returns a copy of this pose with root translation zeroed on *root_node*
    # (optionally preserving vertical Y height).
    def strip_root_translation(root_node : Int32, *, keep_y : Bool = true) : self
      strip_root_motion(root_node, keep_y: keep_y, strip_rotation: false)
    end

    def draws(transform : M::Mat4 = M::Mat4.identity, mesh_names : Set(String)? = nil, *,
              gpu_skinning : Bool = true, gpu_morphs : Bool = true) : Array(G::Draw3D)
      draws = [] of G::Draw3D
      @nodes.each_with_index do |node, index|
        palette = nil
        node.primitives.each_with_index do |primitive, primitive_index|
          next unless primitive_selected?(node, primitive, mesh_names)
          palette ||= node_skin_palette(node, index) if primitive.weights
          draws << build_primitive_draw(primitive, index, primitive_index, transform * @world[index],
            palette, gpu_skinning, gpu_morphs)
        end
      end
      draws
    end

    private def primitive_selected?(node : Node, primitive : Primitive, mesh_names : Set(String)?) : Bool
      return true unless mesh_names
      name = primitive.name || node.name
      !!(name && mesh_names.includes?(name))
    end

    private def node_skin_palette(node : Node, index : Int32) : Array(M::Mat4)?
      skin = node.skin || return
      inverse = @world[index].inverse_affine_3d? || raise ArgumentError.new("Skinned node transform must be invertible")
      @skins[skin].palette(@world, inverse)
    end

    private def build_primitive_draw(primitive : Primitive, index : Int32, primitive_index : Int32,
                                     world_transform : M::Mat4, palette : Array(M::Mat4)?,
                                     gpu_skinning : Bool, gpu_morphs : Bool) : G::Draw3D
      gpu_pose, cpu_skinning = resolve_skinning(primitive.weights, palette, gpu_skinning)
      mesh, draw_morph_weights = resolve_morph(primitive, index, primitive_index, gpu_morphs && !cpu_skinning)
      if cpu_skinning && (weights = primitive.weights) && palette
        mesh = deform_cpu_skin(mesh, weights, palette, index, primitive_index)
      end
      G::Draw3D.new(mesh, world_transform, material: primitive.material, skin: gpu_pose, morph_weights: draw_morph_weights)
    end

    private def resolve_skinning(weights : Weights?, palette : Array(M::Mat4)?, gpu_skinning : Bool) : Tuple(G::SkinPose3D?, Bool)
      return {nil, false} unless weights && palette
      if gpu_skinning && palette.size <= G::SkinPose3D::MAX_JOINTS
        {G::SkinPose3D.new(weights.binding, palette), false}
      else
        {nil, true}
      end
    end

    private def resolve_morph(primitive : Primitive, index : Int32, primitive_index : Int32,
                              use_gpu_morphs : Bool) : Tuple(G::Mesh3D, Array(Float32)?)
      morph = primitive.morph || return {primitive.mesh, nil}
      active_weights = @morphs[index]?
      if use_gpu_morphs && (gm = morph.gpu_mesh)
        {gm, active_weights || morph.defaults.to_a}
      elsif active_weights
        {@morphed[{index, primitive_index}] ||= morph.mesh(active_weights), nil}
      else
        {primitive.mesh, nil}
      end
    end

    private def deform_cpu_skin(mesh : G::Mesh3D, weights : Weights, palette : Array(M::Mat4),
                                index : Int32, primitive_index : Int32) : G::Mesh3D
      @deformed[{index, primitive_index}] ||= begin
        deformed = weights.deform(mesh.positions, palette)
        normals = mesh.normals.try { |data| weights.deform(data, normal_palette(palette), direction: true) }
        mesh.with_positions(deformed, normals)
      end
    end

    private def blend_local_transform(transform : M::Transform3D | M::Mat4, target : M::Transform3D | M::Mat4,
                                      weight : Float32) : M::Transform3D | M::Mat4
      return transform unless weight > 0_f32 && transform.is_a?(M::Transform3D)
      next_value = target.as(M::Transform3D)
      M::Transform3D.new(
        transform.position + (next_value.position - transform.position) * weight,
        transform.orientation.slerp(next_value.orientation, weight),
        transform.scale + (next_value.scale - transform.scale) * weight,
      )
    end

    private def blend_masked_morphs(other : self, amount : Float32, mask : Hash(Int32, Float32)) : Hash(Int32, Array(Float32))
      morphs = {} of Int32 => Array(Float32)
      (@morphs.keys | other.@morphs.keys).each do |node|
        weight = (mask[node]? || 0_f32) * amount
        if weight > 0_f32
          defaults = @nodes[node].primitives.first.morph.not_nil!.defaults
          from = @morphs[node]? || defaults.to_a
          to = other.@morphs[node]? || defaults.to_a
          morphs[node] = from.map_with_index { |val, idx| val + (to[idx] - val) * weight }
        elsif existing = @morphs[node]?
          morphs[node] = existing
        end
      end
      morphs
    end

    private def blend_additive_transform(transform : M::Transform3D | M::Mat4, add_raw : M::Transform3D | M::Mat4,
                                         ref_raw : M::Transform3D | M::Mat4, weight : Float32) : M::Transform3D | M::Mat4
      return transform unless weight > 0_f32 && transform.is_a?(M::Transform3D)
      add_val = add_raw.as(M::Transform3D)
      ref_val = ref_raw.as(M::Transform3D)
      delta_pos = add_val.position - ref_val.position
      delta_rot = ref_val.orientation.conjugate * add_val.orientation
      delta_scale = add_val.scale - ref_val.scale
      M::Transform3D.new(
        transform.position + delta_pos * weight,
        transform.orientation * M::Quaternion.identity.slerp(delta_rot, weight),
        transform.scale + delta_scale * weight,
      )
    end

    private def blend_additive_morphs(additive : self, reference : self, amount : Float32,
                                      mask : Hash(Int32, Float32)?) : Hash(Int32, Array(Float32))
      morphs = {} of Int32 => Array(Float32)
      (@morphs.keys | additive.@morphs.keys).each do |node|
        weight = mask ? (mask[node]? || 0_f32) * amount : amount
        if weight > 0_f32 && (add_w = additive.@morphs[node]?)
          defaults = @nodes[node].primitives.first.morph.not_nil!.defaults
          base_w = @morphs[node]? || defaults.to_a
          ref_w = reference.@morphs[node]? || defaults.to_a
          morphs[node] = base_w.map_with_index { |val, idx| val + (add_w[idx] - ref_w[idx]) * weight }
        elsif existing = @morphs[node]?
          morphs[node] = existing
        end
      end
      morphs
    end

    private def normal_palette(palette : Array(M::Mat4)) : Array(M::Mat4)
      palette.map do |matrix|
        inverse = matrix.inverse_affine_3d? || M::Mat4.identity
        output = M::Mat4.identity
        3.times { |row| 3.times { |column| output[row, column] = inverse[column, row] } }
        output
      end
    end
  end
end
