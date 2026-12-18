require "json"
require "./asset"

module Garnet::Model
  class Pose
    def with_joint(index : Int32, transform : M::Transform3D) : self
      raise ArgumentError.new("Cannot key a matrix node") unless local_transform(index).is_a?(M::Transform3D)
      local = copy_local
      local[index] = transform
      with_local(local)
    end

    # Include the named root and all its descendants, using the rig's parent order.
    def branch_mask(root : Int32, weight : Float32 = 1_f32) : Hash(Int32, Float32)
      raise ArgumentError.new("Invalid branch mask") unless 0 <= root < node_count && 0 <= weight <= 1
      mask = {root => weight}
      @nodes.each_with_index do |node, index|
        mask[index] = weight if node.parent.try { |parent| mask.has_key?(parent) }
      end
      mask
    end

    def named_joints : Hash(String, Int32)
      joints = {} of String => Int32
      @nodes.each_with_index do |node, index|
        name = node.name || next
        next unless node.transform.is_a?(M::Transform3D)
        raise ArgumentError.new("Ambiguous joint #{name}") if joints.has_key?(name)
        joints[name] = index
      end
      joints
    end

    def joint_delta(index : Int32) : JointDelta
      value = local_transform(index).as(M::Transform3D)
      bind = @nodes[index].transform.as(M::Transform3D)
      JointDelta.between(bind, value)
    end
  end

  # Bind-relative offsets keep limb lengths and local rest orientations on the target.
  record JointDelta, position : Tuple(Float32, Float32, Float32),
    rotation : Tuple(Float32, Float32, Float32, Float32), scale : Tuple(Float32, Float32, Float32) do
    include JSON::Serializable

    def self.between(bind : M::Transform3D, value : M::Transform3D) : self
      offset = value.position - bind.position
      rotation = bind.orientation.conjugate * value.orientation
      scale = value.scale - bind.scale
      new({offset.x, offset.y, offset.z}, {rotation.x, rotation.y, rotation.z, rotation.w}, {scale.x, scale.y, scale.z})
    end

    def apply(bind : M::Transform3D, mirror : Bool, distance : Float32) : M::Transform3D
      sign = mirror ? -1_f32 : 1_f32
      offset = M::Vec3.new(position[0]*sign, position[1], position[2])
      turn = M::Quaternion.new(rotation[0], rotation[1]*sign, rotation[2]*sign, rotation[3])
      M::Transform3D.new(bind.position + offset * distance, bind.orientation * turn, bind.scale + M::Vec3.new(*scale))
    end
  end

  record RigPose, joints : Hash(String, JointDelta) do
    include JSON::Serializable

    def self.capture(pose : Pose, only : Set(String)? = nil) : self
      indices = pose.named_joints
      names = only || indices.keys.to_set
      new(names.to_h { |name| {name, pose.joint_delta(indices[name]? || raise ArgumentError.new("Missing joint #{name}"))} })
    end

    def apply(asset : Asset, *, mapping = {} of String => String, mirror = false, distance = 1_f32, onto : Pose? = nil) : Pose
      raise ArgumentError.new("Invalid translation scale") unless distance.finite? && distance >= 0
      bind = asset.pose
      pose = onto || bind
      bind.blend(pose, 0_f32) if onto
      local = pose.copy_local
      targets = bind.named_joints
      used = Set(String).new
      joints.each do |name, delta|
        target = mapping.fetch(name, name)
        raise ArgumentError.new("Duplicate target #{target}") unless used.add?(target)
        index = targets[target]? || raise ArgumentError.new("Missing joint #{target}")
        local[index] = delta.apply(bind.local_transform(index).as(M::Transform3D), mirror, distance)
      end
      pose.with_local(local)
    end
  end

  class PoseLibrary
    include JSON::Serializable
    getter poses = {} of String => RigPose

    def initialize
    end

    def capture(name : String, pose : Pose, only : Set(String)? = nil)
      raise ArgumentError.new("Empty pose name") if name.strip.empty?
      @poses[name] = RigPose.capture(pose, only)
    end
  end

  class Asset
    # Bake selected FK poses or IK solutions to ordinary channels, leaving
    # imported clips intact. Skip constant rest channels; keep the final time.
    def bake_poses(name : String, frames : Hash(Time::Span, Pose), *, only : Set(String)? = nil) : Clip
      raise ArgumentError.new("Expected non-negative key times") if frames.empty? || frames.keys.min < Time::Span.zero
      rest = pose
      frames.each_value { |frame| rest.blend(frame, 0_f32) }
      times = frames.keys.sort!
      indices = rest.named_joints
      channels = [] of Channel
      (only || indices.keys.to_set).each do |joint|
        index = indices[joint]? || raise ArgumentError.new("Missing joint #{joint}")
        bind = rest.local_transform(index).as(M::Transform3D)
        keys = times.map { |time| frames[time].local_transform(index).as(M::Transform3D) }
        channels << Channel.translation(index, times, keys.map(&.position)) if keys.any? { |key| key.position != bind.position }
        channels << Channel.rotation(index, times, keys.map(&.orientation)) if keys.any? { |key| key.orientation != bind.orientation }
        channels << Channel.scale(index, times, keys.map(&.scale)) if keys.any? { |key| key.scale != bind.scale }
      end
      if channels.empty?
        joint = only.try(&.first?) || indices.first_key? || raise ArgumentError.new("No named joints")
        index = indices[joint]
        channels << Channel.translation(index, [times.last], [rest.local_transform(index).as(M::Transform3D).position])
      end
      Clip.new(name, channels)
    end

    def trajectory(clip : Clip, root : Int32, steps : Int32 = 60) : Array(M::Vec3)
      raise ArgumentError.new("At least one step required") unless steps > 0
      Array.new(steps + 1) { |i| pose((clip.duration.total_seconds * i / steps).seconds, clip: clip).joint_position(root) }
    end
  end
end
