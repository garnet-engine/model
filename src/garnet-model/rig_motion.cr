require "./pose_library"
require "./ik"

module Garnet::Model
  # Bind-relative tracks are ordinary editable channels. Targets and poles
  # live in model coordinates, so a planted hand stays still as its root moves.
  class RigMotion
    alias A = Garnet::Animation
    alias Values = Hash(String, Array(Float64))
    PREFIX  = "$rig/"
    FK      = %w[move turn scale]
    SOLVERS = %w[two_bone fabrik aim]
    getter asset : Asset
    getter rest : Pose
    getter joints : Hash(String, Int32)

    def initialize(@asset)
      @rest = asset.pose
      @joints = rest.named_joints
    end

    def self.path(name : String, field : String) : String
      "#{PREFIX}#{field}/#{name}"
    end

    # The target name stays in the path so retargeting is independent of node order.
    def self.parent_field(source : String) : String
      "parent:" + source.gsub("%", "%25").gsub("/", "%2F")
    end

    def self.parent_source(field : String) : String
      field.lchop("parent:").gsub("%2F", "/").gsub("%25", "%")
    end

    def self.rigged?(clip : A::PropertyClip) : Bool
      clip.tracks.any?(&.path.starts_with?(PREFIX)) || clip.links.any?(&.target.starts_with?(PREFIX))
    end

    def self.vector(v : M::Vec3) : Array(Float64)
      [v.x.to_f64, v.y.to_f64, v.z.to_f64]
    end

    # Store a rotation vector in degrees. Pick the short arc unless an import
    # supplies a previous sample to unwrap across 180 degrees.
    def self.turn(q : M::Quaternion, previous : M::Vec3? = nil) : M::Vec3
      axis = M::Vec3.new(q.x, q.y, q.z)
      unit = axis.normalized? || previous.try(&.normalized?) || return M::Vec3.new
      degrees = (360 * ::Math.atan2(axis.length, q.w) / ::Math::PI).to_f32
      angle = previous.try(&.dot(unit)) || 0_f32
      unit * (degrees + 360_f32 * ((angle - degrees) / 360_f32).round)
    end

    def self.rotation(v : M::Vec3) : M::Quaternion
      return M::Quaternion.new if v.length < 1e-6_f32
      M::Quaternion.axis_angle(v, (v.length * ::Math::PI / 180).to_f32)
    end

    def chain(index : Int32, count : Int32) : Array(Int32)
      raise ArgumentError.new("A chain needs at least two joints") if count < 2 || count > rest.node_count
      nodes = [index]
      while nodes.size < count
        parent = rest.node_parent(nodes.last) || raise ArgumentError.new("Chain extends above the root")
        nodes << parent
      end
      nodes.reverse!
    end

    def to_local(pose : Pose, index : Int32, point : M::Vec3) : M::Vec3
      parent = pose.node_parent(index) || return point
      inverse = pose.joint_matrix(parent).inverse_affine_3d? || raise ArgumentError.new("Singular parent transform")
      inverse.transform_point(point)
    end

    def offset(pose : Pose, index : Int32, point : M::Vec3) : M::Vec3
      to_local(pose, index, point) - local_bind(index).position
    end

    def key(clip : A::PropertyClip, time : Float64, name : String, field : String, values : Array(Float64)) : A::PropertyClip
      raise ArgumentError.new("Unknown joint #{name}") unless joints.has_key?(name)
      check(field, values)
      path = RigMotion.path(name, field)
      existing = clip.track?(path).try(&.keyframes.find { |key| (key.time - time).abs < A::PropertyClip::TIME_EPSILON })
      key = existing ? existing.copy_with(values: values) : A::PropertyKeyframe.new(time, values)
      A::ClipEdits.set_keyframe(clip, path, key)
    end

    def pose(clip : A::PropertyClip, time : Float64) : Pose
      pose(clip.sample(time, wrap: false))
    end

    def pose(values : Values) : Pose
      controls = {} of String => Values
      order = [] of String
      values.each do |path, data|
        next unless path.starts_with?(PREFIX)
        field, _, name = path.lchop(PREFIX).partition('/')
        raise ArgumentError.new("Unknown joint #{name}") unless joints.has_key?(name)
        check(field, data)
        (controls[name] ||= Values.new)[field] = data
        order << name if SOLVERS.includes?(field) || field.starts_with?("parent:")
      end
      raise ArgumentError.new("One solver per joint. Remove the existing constraint first.") unless order.uniq.size == order.size
      locals = rest.copy_local
      controls.each { |name, fields| locals[joints[name]] = transformed(joints[name], fields) }
      current = rest.with_local(locals)
      followers = order.select { |name| controls[name].keys.any?(&.starts_with?("parent:")) }
      (order - followers).each { |name| current = solve(current, joints[name], controls[name]) }
      controls.each do |name, fields|
        next unless limit = fields["limit"]?
        current = clamp_rotation(current, joints[name], limit.first)
      end
      follow(current, followers, controls)
    end

    private def ancestors(index)
      result = [] of Int32
      while index
        result << index
        index = rest.node_parent(index)
      end
      result
    end

    # Parent constraints read solved model transforms. Resolve both the source
    # and the destination's ancestors before computing the local transform.
    private def follow(current, followers, controls)
      return current if followers.empty?
      pending = followers.to_h do |name|
        fields = controls[name]
        field = fields.keys.find!(&.starts_with?("parent:"))
        source = RigMotion.parent_source(field)
        src = joints[source]? || raise ArgumentError.new("Unknown parent #{source}")
        index = joints[name]
        dependencies = ancestors(src) + ancestors(rest.node_parent(index))
        {index, {src, dependencies, vec(fields[field]), fields["weight"]?.try(&.first.to_f32) || 1_f32}}
      end
      until pending.empty?
        index = pending.keys.find { |i| pending[i][1].none? { |dep| pending.has_key?(dep) } }
        raise ArgumentError.new("Parent constraint cycle") unless index
        src, _, offset, weight = pending[index]
        pending.delete(index)
        current = parent_pose(current, index, src, offset, weight)
      end
      current
    end

    private def parent_pose(pose, index, src, offset, weight)
      source = pose.joint_matrix(src)
      position = to_local(pose, index, source.transform_point(offset))
      rotation = M::Quaternion.from_matrix(source)
      if parent = rest.node_parent(index)
        rotation = M::Quaternion.from_matrix(pose.joint_matrix(parent)).conjugate * rotation
      end
      local = pose.local_transform(index).as(M::Transform3D)
      factor = weight.clamp(0_f32, 1_f32)
      pose.with_joint(index, M::Transform3D.new(local.position + (position - local.position) * factor,
        local.orientation.slerp(rotation, factor), local.scale))
    end

    # Record local offsets from bind, keeping every other joint and channel.
    def capture(clip : A::PropertyClip, at : Float64, pose : Pose, names : Enumerable(String)) : A::PropertyClip
      rest.blend(pose, 0_f32)
      updated = clip
      names.each do |name|
        old = clip.track?(RigMotion.path(name, "turn")).try { |track| vec(track.sample(at)) }
        parts(pose, joints[name], old).each { |field, value| updated = key(updated, at, name, field, RigMotion.vector(value)) }
      end
      updated
    end

    # Bake into ordinary clip channels. The imported asset stays immutable.
    def bake(clip : A::PropertyClip, source : Clip? = nil, *, rate : Float64 = clip.frame_rate,
             tolerance : Float64 = 1e-5, destination : RigMotion = self, & : Pose -> Pose) : A::PropertyClip
      duration = source ? source.duration.total_seconds : clip.duration
      raise ArgumentError.new("Invalid bake range") unless rate.in?(1.0..1000.0) && duration > 0 && duration * rate <= 100_000
      raise ArgumentError.new("Invalid tolerance") unless tolerance.finite? && tolerance >= 0
      samples = {} of String => Array(A::PropertyKeyframe)
      turns = {} of String => M::Vec3
      count = (duration * rate).ceil.to_i
      (0..count).each do |step|
        time = step == count ? duration : step / rate
        sample = source ? asset.pose(time.seconds, clip: source) : pose(clip, time)
        destination.collect_frame(samples, turns, yield(sample), time)
      end
      raise ArgumentError.new("Unlink driven rig channels before baking") if clip.links.any? { |link| ([link.source, link.target] + link.inputs.values).any?(&.starts_with?(PREFIX)) }
      kept = clip.tracks.reject(&.path.starts_with?(PREFIX))
      samples.each do |path, frames|
        next if frames.all?(&.values.all? { |number| number.abs <= tolerance })
        kept << A::PropertyTrack.new(path, A::ClipEdits.reduce_linear(frames, tolerance))
      end
      clip.with(tracks: kept, duration: duration, frame_rate: rate)
    end

    def bake(clip : A::PropertyClip, source : Clip? = nil, *, rate : Float64 = clip.frame_rate,
             tolerance : Float64 = 1e-5) : A::PropertyClip
      bake(clip, source, rate: rate, tolerance: tolerance) { |sample| sample }
    end

    private def parts(pose, index, previous)
      delta = pose.joint_delta(index)
      turn = RigMotion.turn(M::Quaternion.new(*delta.rotation), previous)
      {"move" => M::Vec3.new(*delta.position), "turn" => turn, "scale" => M::Vec3.new(*delta.scale)}
    end

    protected def collect_frame(samples, turns, pose, time)
      joints.each do |name, index|
        channels = parts(pose, index, turns[name]?)
        turns[name] = channels["turn"]
        channels.each do |field, value|
          keys = samples[RigMotion.path(name, field)] ||= [] of A::PropertyKeyframe
          keys << A::PropertyKeyframe.new(time, RigMotion.vector(value))
        end
      end
    end

    private def check(field, values)
      if field == "length" && !(values.first?.try { |size| size.finite? && size == size.round && 2 <= size <= rest.node_count })
        raise ArgumentError.new("Invalid chain length")
      end
      arity = case field
              when .starts_with?("parent:")                                     then 3
              when "move", "scale", "turn", "pole", "aim", "two_bone", "fabrik" then 3
              when "limit", "weight", "length"                                  then 1
              else                                                                   raise ArgumentError.new("Unknown rig channel #{field}")
              end
      unless values.size == arity && values.all?(&.to_f32.finite?)
        raise ArgumentError.new("Expected #{arity} finite values for #{field}")
      end
    end

    private def local_bind(index)
      rest.local_transform(index).as(M::Transform3D)
    end

    private def vec(data : Array(Float64)?) : M::Vec3
      return M::Vec3.new unless data
      M::Vec3.new(data[0].to_f32, data[1].to_f32, data[2].to_f32)
    end

    private def transformed(index, fields)
      bind = local_bind(index)
      M::Transform3D.new(bind.position + vec(fields["move"]?),
        bind.orientation * RigMotion.rotation(vec(fields["turn"]?)), bind.scale + vec(fields["scale"]?))
    end

    private def solve(current, index, fields)
      weight = fields["weight"]?.try(&.first.to_f32.clamp(0_f32, 1_f32)) || 1_f32
      return current if weight.zero?
      if target = fields["two_bone"]?
        nodes = chain(index, 3)
        pole = fields["pole"]?.try { |data| vec(data) }
        IK.two_bone(current, nodes[0], nodes[1], index, vec(target), pole: pole, weight: weight)
      elsif target = fields["aim"]?
        IK.aim(current, index, vec(target), weight: weight)
      else
        count = fields["length"]?.try(&.first.round.to_i) || 3
        IK.fabrik(current, chain(index, count), vec(fields["fabrik"]), weight: weight)
      end
    end

    private def clamp_rotation(pose, index, maximum)
      transform = pose.local_transform(index).as(M::Transform3D)
      bind = local_bind(index)
      turn = RigMotion.turn(bind.orientation.conjugate * transform.orientation)
      return pose if turn.length <= maximum.clamp(0.0, 180.0)
      limited = turn * (maximum.clamp(0.0, 180.0).to_f32 / turn.length)
      pose.with_joint(index, M::Transform3D.new(transform.position, bind.orientation * RigMotion.rotation(limited), transform.scale))
    end
  end
end
